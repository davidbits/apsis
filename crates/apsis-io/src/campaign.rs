//! A Monte Carlo campaign as two CSV files, the branches and their summary (ADR 0039, 0010), both opening with
//! the same `#` lines; numbers are written in the shortest form that parses back to the same bits.

use crate::scenario::Scenario;
use crate::trajectory::{TrajectoryError, write_constraints_csv};
use apsis_sim::campaign::{Campaign, Outcome, QUANTILES, Scale, Summary, Variation};
use apsis_sim::{random::GENERATOR, schedule::Event, snapshot, world::SpacecraftId};
use sha2::{Digest, Sha256};
use std::io::{self, Write};
use std::mem::discriminant;

/// The format version of both files.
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
fn columns(s: &Scenario, c: &Campaign) -> Result<(Vec<String>, Vec<String>), TrajectoryError> {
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
    // The margins file of the constraints, for its `constraint` and `unit` columns.
    let (terms, mut margins) = (&s.physics.constraints, vec![]);
    let names: Vec<_> = config.iter().map(|k| k.name.clone()).collect();
    write_constraints_csv(io::sink(), &mut margins, &names, terms, &[], &vec![None; terms.len()])?;
    let mut margins = csv::ReaderBuilder::new().comment(Some(b'#')).from_reader(&*margins);
    let mut outputs: Vec<_> = ends.chain(firsts).collect();
    for row in margins.records() {
        let row = row?;
        outputs
            .extend([format!("{}.margin_{}", &row[0], &row[2]), format!("{}.violated_s", &row[0])]);
    }
    Ok((inputs.collect(), outputs))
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
    let (record, (inputs, outputs)) = (record(s, c, o.len())?, columns(s, c)?);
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
