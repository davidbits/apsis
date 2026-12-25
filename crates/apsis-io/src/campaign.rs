//! A Monte Carlo campaign as CSV files (ADR 0039, 0010, 0057): the branches and their summary, both opening with
//! the same `#` lines, and the spread along time. Numbers are written in the shortest form that parses back to the
//! same bits.

use crate::{
    record::{RecordError, frame, names},
    scenario::Scenario,
    trajectory::{self, TrajectoryError, unit},
};
use apsis_core::{estimate::Covariance, frame::FrameId};
use apsis_sim::campaign::{Campaign, Outcome, QUANTILES, Scale, Spread, Summary, Variation};
use apsis_sim::{random::GENERATOR, schedule::Event, snapshot, world::SpacecraftId};
use hifitime::Epoch;
use nalgebra::{Matrix6, Vector6};
use sha2::{Digest, Sha256};
use std::io::{self, Read, Write};
use std::{fs::File, mem::discriminant, path::Path, path::PathBuf};

/// The format version of the branches and summary files.
pub const VERSION: u16 = 1;

const STATE: [&str; 6] = ["dx_m", "dy_m", "dz_m", "dvx_m_s", "dvy_m_s", "dvz_m_s"];
const END: [&str; 7] = ["x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "propellant_kg"];

/// The `(spacecraft, detector id)` of each event column of the outputs, in order: each spacecraft's
/// detectors, then each pair's, at its first spacecraft. Give it to `apsis_sim::campaign::record`.
#[must_use]
pub fn event_columns(s: &Scenario) -> Vec<(SpacecraftId, u32)> {
    let own = s
        .detectors
        .iter()
        .zip(0..)
        .flat_map(|(l, i)| l.iter().map(move |d| (SpacecraftId(i), d.id)));
    own.chain(s.pairs.iter().map(|p| (p.pair[0], p.id))).collect()
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().fold(String::new(), |s, b| s + &format!("{b:02x}"))
}

/// The names of the inputs the campaign draws, in column order, and of the outputs of its branches.
fn columns(s: &Scenario, c: &Campaign) -> (Vec<String>, Vec<String>) {
    let (config, events) = (s.plan.world.config(), s.plan.schedule.events());
    let name = |id: SpacecraftId| config[id.0 as usize].name.clone();
    // The i-th maneuver or burn of its spacecraft, from its global index.
    let event = |g: usize| {
        let (id, burn) = (events[g].spacecraft(), matches!(events[g], Event::Burn(..)));
        let same =
            |e: &&Event| e.spacecraft() == id && discriminant(*e) == discriminant(&events[g]);
        let i = events[..g].iter().filter(same).count();
        format!("{}.{}{i}", name(id), if burn { "burn" } else { "maneuver" })
    };
    let inputs = c.variations.iter().flat_map(|v| {
        let (who, qs): (_, &[&str]) = match *v {
            Variation::State(id, _) => (name(id), &STATE),
            Variation::Scale(id, Scale::Cd, _) => (name(id), &["drag_coefficient"]),
            Variation::Scale(id, Scale::Cr, _) => (name(id), &["radiation_coefficient"]),
            Variation::Scale(id, Scale::DryMass, _) => (name(id), &["dry_mass"]),
            Variation::Scale(id, Scale::Propellant, _) => (name(id), &["propellant"]),
            Variation::Magnitude(g, _) => (event(g), &["magnitude"]),
            Variation::Pointing(g, _) => (event(g), &["pointing_a_rad", "pointing_b_rad"]),
            Variation::Start(g, _) => (event(g), &["start_s"]),
        };
        qs.iter().map(|q| format!("{who}.{q}")).collect::<Vec<_>>()
    });
    let ends = config.iter().flat_map(|k| END.map(|q| format!("{}.{q}", k.name)));
    let firsts = event_columns(s)
        .into_iter()
        .map(|(id, d)| format!("{}.{}.first_s", name(id), s.physics.detectors[d as usize].name));
    let constraints = s.physics.constraints.iter().flat_map(|t| {
        [format!("{}.margin_{}", t.name, unit(&t.kind)), format!("{}.violated_s", t.name)]
    });
    (inputs.collect(), ends.chain(firsts).chain(constraints).collect())
}

fn record(s: &Scenario, c: &Campaign, n: usize) -> Result<String, io::Error> {
    let digest = snapshot::digest(&s.plan, &s.physics).map_err(io::Error::other)?;
    let variations = postcard::to_allocvec(&c.variations).map_err(io::Error::other)?;
    let integrators: Vec<_> = s.plan.world.config().iter().map(|k| k.integrator).collect();
    let orbit = &s.plan.world.state().spacecraft[0].orbit;
    let et = |e: hifitime::Epoch| e.to_et_duration().total_nanoseconds();
    Ok(format!(
        "# apsis-campaign {VERSION} {} {}\n# generator {GENERATOR}\n# seed {}\n# count {n}\n# digest {}\n\
         # variations {}\n# t0_et_ns {}\n# end_et_ns {}\n# forces {}\n# integrator {}\n\
         # no process noise (ADR 0036)\n# |r| < 3/sqrt(n) is noise\n\
         # not varied: maneuver epochs, isp, areas, gravity\n",
        orbit.frame.centre,
        orbit.frame.orientation,
        c.seed,
        hex(&digest),
        hex(&Sha256::digest(variations)),
        et(orbit.epoch),
        et(s.plan.end),
        serde_json::to_string(&s.physics.forces)?,
        serde_json::to_string(&integrators)?,
    ))
}

fn table(mut out: impl Write, record: &str, rows: &[Vec<String>]) -> Result<(), TrajectoryError> {
    out.write_all(record.as_bytes())?;
    let mut csv = csv::Writer::from_writer(out);
    rows.iter().try_for_each(|row| csv.write_record(row))?;
    Ok(csv.flush()?)
}

/// Writes the campaign `c` of scenario `s`, run as the outcomes `o` (one per branch, in order) and summarised
/// as `m`: `branches` has a row per branch, `summary` a row per output column.
#[allow(clippy::cast_precision_loss)]
pub fn write_csv(
    branches: impl Write,
    summary: impl Write,
    s: &Scenario,
    c: &Campaign,
    o: &[Outcome],
    m: &Summary,
) -> Result<(), TrajectoryError> {
    let (record, (inputs, outputs)) = (record(s, c, o.len())?, columns(s, c));
    let num = |x: f64| format!("{x:?}");
    let mut rows = vec![
        ["branch".to_owned()].into_iter().chain(inputs.iter().chain(&outputs).cloned()).collect(),
    ];
    rows.extend(o.iter().zip(0..).map(|(b, k): (_, u64)| {
        [k.to_string()]
            .into_iter()
            .chain(b.inputs.iter().chain(&b.outputs).copied().map(num))
            .collect()
    }));
    table(branches, &record, &rows)?;
    let head = ["column", "valid", "mean", "sd", "sem"].map(String::from).into_iter();
    let head = head.chain(QUANTILES.map(|p| format!("q{p}")));
    let head = head.chain(["fraction", "fraction_low", "fraction_high"].map(String::from));
    let mut rows = vec![head.chain(inputs.iter().map(|i| format!("r_{i}"))).collect()];
    for (name, x) in outputs.iter().zip(&m.columns) {
        let sem = x.sd / (x.valid as f64).sqrt();
        let all = [x.mean, x.sd, sem].into_iter().chain(x.quantiles).chain(x.fraction);
        let all = all.chain(x.correlation.iter().copied()).map(num);
        rows.push([name.clone(), x.valid.to_string()].into_iter().chain(all).collect());
    }
    table(summary, &record, &rows)
}

/// The version of the spread file the writer writes and the reader accepts.
pub const SPREAD_VERSION: u16 = 1;

const SPREAD_TAG: &str = "# apsis-spread";

/// One spacecraft of one sample of a spread file, in the file's frame.
#[derive(Clone, Debug, PartialEq)]
pub struct SpreadRow {
    /// The spacecraft.
    pub spacecraft: SpacecraftId,
    /// The sample's epoch.
    pub epoch: Epoch,
    /// The branches' mean less the nominal, m and m/s.
    pub mean: Vector6<f64>,
    /// The branches' sample covariance (over n - 1).
    pub covariance: Covariance,
}

/// A spread file read back.
#[derive(Debug, PartialEq)]
pub struct Spreads {
    /// The frame of every row.
    pub frame: FrameId,
    /// n, the number of branches.
    pub branches: usize,
    /// In the file's order: by sample, then spacecraft.
    pub rows: Vec<SpreadRow>,
    /// The file's digest is the plan's; `false` when it was taken under another [`snapshot::VERSION`], so that
    /// an edit of the scenario cannot be told.
    pub checked: bool,
}

/// The spread file of the campaign written to `out`.
#[must_use]
pub fn spread_path(out: &Path) -> PathBuf {
    out.with_extension("spread.csv")
}

/// (row, column) of each covariance column, as in the covariance file.
fn upper() -> impl Iterator<Item = (usize, usize)> {
    (0..6).flat_map(|i| (i..6).map(move |j| (i, j)))
}

fn spread_columns() -> String {
    let entries = upper().map(|(i, j)| format!("c{}{}", i + 1, j + 1));
    let columns = ["et_ns", "spacecraft"].into_iter().chain(STATE).map(String::from);
    columns.chain(entries).collect::<Vec<_>>().join(",")
}

fn plan_digest(s: &Scenario) -> Result<String, TrajectoryError> {
    Ok(hex(&snapshot::digest(&s.plan, &s.physics).map_err(io::Error::other)?))
}

/// Writes `spread`, of `n` branches, whose samples are at `epochs` in the scenario's frame: the line
/// `# apsis-spread <version> <snapshot version> <plan digest> <centre> <orientation> <n>`, the column line
/// `et_ns,spacecraft,dx_m,..,dvz_m_s,c11,..,c66` and a row per sample and spacecraft that has a spread.
pub fn write_spread_csv(
    mut out: impl Write,
    s: &Scenario,
    n: usize,
    epochs: &[Epoch],
    spread: &Spread,
) -> Result<(), TrajectoryError> {
    let (digest, FrameId { centre, orientation }) = (plan_digest(s)?, frame(s));
    let version = snapshot::VERSION;
    writeln!(out, "{SPREAD_TAG} {SPREAD_VERSION} {version} {digest} {centre} {orientation} {n}")?;
    writeln!(out, "{}", spread_columns())?;
    let mut csv = csv::Writer::from_writer(out);
    let names = names(s);
    for (sample, &epoch) in epochs.iter().enumerate() {
        let et_ns = trajectory::et_ns(epoch)?.to_string();
        for (name, id) in names.iter().zip(0..) {
            let Some((mean, p)) = spread.at(sample, SpacecraftId(id)) else { continue };
            let values = mean.iter().copied().chain(upper().map(|ij| p[ij]));
            let row = [et_ns.clone(), name.clone()].into_iter();
            csv.write_record(row.chain(values.map(|x| x.to_string())))?;
        }
    }
    Ok(csv.flush()?)
}

fn decode_spread(s: &Scenario, input: impl Read) -> Result<Spreads, TrajectoryError> {
    let text = trajectory::whole(input)?;
    let first = text.lines().next().and_then(|l| l.strip_prefix(SPREAD_TAG));
    let fields: Vec<_> = first.ok_or(TrajectoryError::NotTrajectory)?.split_whitespace().collect();
    let malformed = || TrajectoryError::Malformed(1);
    let [version, encoding, digest, centre, orientation, n] = fields[..] else {
        return Err(malformed());
    };
    let version: u16 = version.parse().map_err(|_| malformed())?;
    if version != SPREAD_VERSION {
        return Err(TrajectoryError::UnsupportedVersion(version));
    }
    if digest.len() != 64 || !digest.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(malformed());
    }
    let checked = encoding.parse::<u16>().map_err(|_| malformed())? == snapshot::VERSION;
    if checked && digest != plan_digest(s)? {
        return Err(TrajectoryError::PlanMismatch);
    }
    let frame = FrameId {
        centre: centre.parse().map_err(|_| malformed())?,
        orientation: orientation.parse().map_err(|_| malformed())?,
    };
    let branches = n.parse().map_err(|_| malformed())?;
    let names = names(s);
    let rows = trajectory::rows(&text, &spread_columns(), |r, n| {
        let (ns, sc, mean, values): (i64, String, [f64; 6], [f64; 21]) =
            r.deserialize(None).map_err(|_| TrajectoryError::Malformed(n))?;
        let id = names.iter().zip(0..).find_map(|(name, i)| (*name == sc).then_some(i));
        let id = id.ok_or_else(|| TrajectoryError::UnknownName(format!("{sc} at line {n}")))?;
        let mut p = Matrix6::zeros();
        upper().zip(values).for_each(|(ij, x)| p[ij] = x);
        Ok(SpreadRow {
            spacecraft: SpacecraftId(id),
            epoch: trajectory::epoch(ns),
            mean: mean.into(),
            covariance: Covariance::pack(&p),
        })
    })?;
    Ok(Spreads { frame, branches, rows, checked })
}

/// Reads a spread file; `None` if there is none, as for a campaign older than its spread.
pub fn read_spread(s: &Scenario, path: &Path) -> Result<Option<Spreads>, RecordError> {
    let at = |source| RecordError::File { path: path.into(), source };
    let file = match File::open(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        file => file.map_err(|e| at(e.into()))?,
    };
    decode_spread(s, file).map(Some).map_err(at)
}
