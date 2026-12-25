//! The files a run writes beside its `--out` path (ADR 0022, 0024, 0054, 0057): their names, writers and readers.

use crate::{scenario::Scenario, trajectory, trajectory::CONSTRAINTS_VERSION};
use apsis_core::{frame::FrameId, subsystem::Mode, subsystem::SubsystemState};
use apsis_sim::schedule::{Event, Fate, Outcome};
use apsis_sim::world::SpacecraftId;
use apsis_sim::world::SpacecraftState as State;
use apsis_sim::{constraint::Violation, run::StateEvent, snapshot, subsystem::Change};
use hifitime::{Duration, Epoch};
use std::{fs, fs::File, io, io::BufRead, io::BufReader, io::Read, path::Path, path::PathBuf};
use trajectory::{TrajectoryError, write_constraints_csv};

/// Why a run's file cannot be written or read.
#[derive(Debug, thiserror::Error)]
pub enum RecordError {
    /// The file at `path` cannot be opened, read or written.
    #[error("{}", path.display())]
    File {
        /// The file.
        path: PathBuf,
        /// What failed.
        #[source]
        source: TrajectoryError,
    },
    /// What was to be written cannot be encoded.
    #[error(transparent)]
    Encode(#[from] TrajectoryError),
}

pub(crate) fn at<E: Into<TrajectoryError>>(path: &Path) -> impl FnOnce(E) -> RecordError {
    move |e| RecordError::File { path: path.into(), source: e.into() }
}

/// Where a run writes: the other files are named after `path`.
#[derive(Clone)]
pub struct Output {
    /// The `--out` path.
    pub path: PathBuf,
    /// Trajectories are binary, not CSV.
    pub binary: bool,
}

/// The spacecraft's names, by id.
#[must_use]
pub fn names(s: &Scenario) -> Vec<String> {
    s.plan.world.config().iter().map(|c| c.name.clone()).collect()
}

/// The trajectory of the spacecraft `name`.
#[must_use]
pub fn track_path(out: &Output, name: &str) -> PathBuf {
    out.path.with_extension(format!("{name}.{}", if out.binary { "bin" } else { "csv" }))
}

/// A trajectory file of `states`, all in `frame`.
pub fn encode(out: &Output, frame: FrameId, states: &[State]) -> Result<Vec<u8>, TrajectoryError> {
    let mut bytes = vec![];
    if out.binary {
        trajectory::write_binary(&mut bytes, frame, states)?;
    } else {
        trajectory::write_csv(&mut bytes, frame, states)?;
    }
    Ok(bytes)
}

/// Reads a trajectory file, in the form `out` says.
pub fn read_track(out: &Output, path: &Path) -> Result<Vec<State>, RecordError> {
    let file = File::open(path).map_err(at(path))?;
    let read = if out.binary { trajectory::read_binary(file) } else { trajectory::read_csv(file) };
    read.map_err(at(path))
}

/// The frame of the scenario's states.
#[must_use]
pub fn frame(s: &Scenario) -> FrameId {
    s.plan.world.state().spacecraft[0].orbit.frame
}

/// The state events file.
#[must_use]
pub fn events_path(out: &Output) -> PathBuf {
    out.path.with_extension("events.csv")
}

fn detector_names(s: &Scenario) -> Vec<String> {
    s.physics.detectors.iter().map(|d| d.name.clone()).collect()
}

/// The state events file of `events`.
pub fn encode_events(s: &Scenario, events: &[StateEvent]) -> Result<Vec<u8>, TrajectoryError> {
    let mut bytes = vec![];
    trajectory::write_events_csv(&mut bytes, frame(s), &names(s), &detector_names(s), events)?;
    Ok(bytes)
}

/// Reads a state events file.
pub fn read_events(s: &Scenario, path: &Path) -> Result<Vec<StateEvent>, RecordError> {
    let file = File::open(path).map_err(at(path))?;
    trajectory::read_events_csv(file, &names(s), &detector_names(s)).map_err(at(path))
}

/// The violations and margins files.
#[must_use]
pub fn constraint_paths(out: &Output) -> [PathBuf; 2] {
    ["violations.csv", "margins.csv"].map(|e| out.path.with_extension(e))
}

/// The violations and margins files of `p`.
pub fn encode_constraints(s: &Scenario, p: &Product) -> Result<[Vec<u8>; 2], TrajectoryError> {
    let (mut v, mut m, terms) = (vec![], vec![], &s.physics.constraints);
    write_constraints_csv(&mut v, &mut m, &names(s), terms, &p.violations, &p.least)?;
    Ok([v, m])
}

/// Reads a violations file.
pub fn read_violations(s: &Scenario, path: &Path) -> Result<Vec<Violation>, RecordError> {
    let file = File::open(path).map_err(at(path))?;
    trajectory::read_violations_csv(file, &s.physics.constraints).map_err(at(path))
}

/// Reads a margins file: each constraint's least margin, in its unit, and its epoch, in the scenario's order.
pub fn read_margins(s: &Scenario, path: &Path) -> Result<Vec<Option<(f64, Epoch)>>, RecordError> {
    let terms = &s.physics.constraints;
    let read = || -> Result<_, TrajectoryError> {
        let mut input = BufReader::new(File::open(path)?);
        let mut tag = String::new();
        input.read_line(&mut tag)?;
        if tag != format!("# apsis-margins {CONSTRAINTS_VERSION}\n") {
            return Err(TrajectoryError::NotTrajectory);
        }
        let rows = csv::Reader::from_reader(input)
            .deserialize::<(String, String, String, Option<f64>, Option<i64>, u64)>()
            .collect::<Result<Vec<_>, _>>()?;
        if rows.len() != terms.len() {
            return Err(TrajectoryError::MarginsLength(rows.len(), terms.len()));
        }
        let epoch = |ns| Epoch::from_et_duration(Duration::from_truncated_nanoseconds(ns));
        rows.into_iter()
            .zip(terms)
            .map(|((name, _, _, least, at, _), term)| {
                if name != term.name {
                    return Err(TrajectoryError::UnknownName(name));
                }
                Ok(least.zip(at.map(epoch)))
            })
            .collect()
    };
    read().map_err(at(path))
}

/// The mode changes file.
#[must_use]
pub fn changes_path(out: &Output) -> PathBuf {
    out.path.with_extension("changes.csv")
}

/// The subsystem levels file of the spacecraft `name`.
#[must_use]
pub fn subsystems_path(out: &Output, name: &str) -> PathBuf {
    out.path.with_extension(format!("{name}.subsystems.csv"))
}

/// Whether any spacecraft has subsystems, and so whether there is a changes file.
#[must_use]
pub fn has_subsystems(s: &Scenario) -> bool {
    s.plan.world.config().iter().any(|c| c.subsystems.is_some())
}

/// The subsystem levels file of `states`.
pub fn encode_subsystems(modes: &[Mode], states: &[State]) -> Result<Vec<u8>, TrajectoryError> {
    let mut bytes = vec![];
    trajectory::write_subsystems_csv(&mut bytes, modes, states)?;
    Ok(bytes)
}

/// Reads a subsystem levels file.
pub fn read_subsystems(path: &Path) -> Result<Vec<SubsystemState>, RecordError> {
    let file = File::open(path).map_err(at(path))?;
    trajectory::read_subsystems_csv(file).map_err(at(path))
}

/// The mode changes file of `changes`.
pub fn encode_changes(s: &Scenario, changes: &[Change]) -> Result<Vec<u8>, TrajectoryError> {
    let mut bytes = vec![];
    trajectory::write_changes_csv(&mut bytes, s.plan.world.config(), changes)?;
    Ok(bytes)
}

/// Reads a mode changes file.
pub fn read_changes(s: &Scenario, path: &Path) -> Result<Vec<Change>, RecordError> {
    let file = File::open(path).map_err(at(path))?;
    trajectory::read_changes_csv(file, s.plan.world.config()).map_err(at(path))
}

/// The version of the outcomes file the writer writes and the reader accepts.
pub const OUTCOMES_VERSION: u16 = 1;

const OUTCOMES_TAG: &str = "# apsis-outcomes";
const OUTCOME_COLUMNS: &str = "spacecraft,index,event,start_et_ns,end_et_ns,outcome";

/// An outcomes file read back.
#[derive(Debug, PartialEq)]
pub struct Outcomes {
    /// In the file's order.
    pub rows: Vec<Outcome>,
    /// The file's digest is the plan's; `false` when it was taken under another [`snapshot::VERSION`], so that
    /// an edit of the scenario cannot be told.
    pub checked: bool,
}

/// The outcomes file.
#[must_use]
pub fn outcomes_path(out: &Output) -> PathBuf {
    out.path.with_extension("outcomes.csv")
}

/// The covariance file, there when a spacecraft has a covariance.
#[must_use]
pub fn covariance_path(out: &Output) -> PathBuf {
    out.path.with_extension("covariance.csv")
}

pub(crate) fn digest(s: &Scenario) -> Result<String, TrajectoryError> {
    let digest = snapshot::digest(&s.plan, &s.physics).map_err(io::Error::other)?;
    Ok(digest.map(|b| format!("{b:02x}")).concat())
}

/// `maneuver` or `burn`: what the `index`th of them is for `id`, in schedule order.
fn event_word(s: &Scenario, id: SpacecraftId, index: usize) -> Option<&'static str> {
    let words = s.plan.schedule.events().iter().filter_map(|e| match e {
        Event::Maneuver(c, _) => Some((*c, "maneuver")),
        Event::Burn(c, _) => Some((*c, "burn")),
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => None,
    });
    words.filter(|w| w.0 == id).nth(index).map(|w| w.1)
}

fn modes(s: &Scenario, id: SpacecraftId) -> &[Mode] {
    let config = s.plan.world.config().get(id.0 as usize);
    config.and_then(|c| c.subsystems.as_ref()).map_or(&[], |s| &s.modes)
}

const FATE_WORDS: [(Fate, &str); 8] = [
    (Fate::Applied, "applied"),
    (Fate::Completed, "burned:duration"),
    (Fate::Depleted, "burned:propellant"),
    (Fate::Cut, "burned:thruster"),
    (Fate::Open, "burned:open"),
    (Fate::Failed, "skipped:thruster"),
    (Fate::Empty, "skipped:propellant"),
    (Fate::Grounded, "skipped:grounded"),
];

/// Every fate and its word, a [`Fate::Mode`] for each of `modes`: a fate not here is neither written nor read.
fn fate_words(modes: &[Mode]) -> impl Iterator<Item = (Fate, String)> {
    let mode = |(j, m): (u16, &Mode)| (Fate::Mode(j), format!("skipped:mode:{}", m.name));
    FATE_WORDS.into_iter().map(|(f, w)| (f, w.into())).chain((0..).zip(modes).map(mode))
}

/// Where [`fate_words`] has `fate`: a `match`, so that a new variant does not compile until it is placed.
fn fate_slot(fate: Fate) -> usize {
    match fate {
        Fate::Applied => 0,
        Fate::Completed => 1,
        Fate::Depleted => 2,
        Fate::Cut => 3,
        Fate::Open => 4,
        Fate::Failed => 5,
        Fate::Empty => 6,
        Fate::Grounded => 7,
        Fate::Mode(j) => FATE_WORDS.len() + usize::from(j),
    }
}

fn encode_outcomes(s: &Scenario, outcomes: &[Outcome]) -> Result<Vec<u8>, TrajectoryError> {
    let (version, digest) = (snapshot::VERSION, digest(s)?);
    let mut bytes =
        format!("{OUTCOMES_TAG} {OUTCOMES_VERSION} {version} {digest}\n{OUTCOME_COLUMNS}\n")
            .into_bytes();
    let mut csv = csv::Writer::from_writer(&mut bytes);
    for o in outcomes {
        let unknown = || TrajectoryError::UnknownName(format!("{o:?}"));
        let craft = s.plan.world.config().get(o.spacecraft.0 as usize).ok_or_else(unknown)?;
        let event = event_word(s, o.spacecraft, o.index).ok_or_else(unknown)?;
        let entry = fate_words(modes(s, o.spacecraft)).nth(fate_slot(o.fate));
        let fate = entry.filter(|w| w.0 == o.fate).ok_or_else(unknown)?.1;
        let (start, end) = (trajectory::et_ns(o.start)?, trajectory::et_ns(o.end)?);
        csv.serialize((&craft.name, o.index, event, start, end, fate))?;
    }
    csv.flush()?;
    drop(csv);
    Ok(bytes)
}

/// Checks the first line of `text`, `<tag> <version> <snapshot version> <plan digest>` and `N` more fields,
/// against the version `want` and the plan of `s`. Gives those fields, and whether the digest was compared: it is
/// not when taken under another [`snapshot::VERSION`].
pub(crate) fn plan_header<'a, const N: usize>(
    s: &Scenario,
    text: &'a str,
    (tag, want): (&str, u16),
) -> Result<([&'a str; N], bool), TrajectoryError> {
    let first = text.lines().next().and_then(|l| l.strip_prefix(tag));
    let fields: Vec<_> = first.ok_or(TrajectoryError::NotTrajectory)?.split_whitespace().collect();
    let malformed = || TrajectoryError::Malformed(1);
    let [version, encoding, found, ref rest @ ..] = fields[..] else { return Err(malformed()) };
    let rest = rest.try_into().map_err(|_| malformed())?;
    let version: u16 = version.parse().map_err(|_| malformed())?;
    if version != want {
        return Err(TrajectoryError::UnsupportedVersion(version));
    }
    if found.len() != 64 || !found.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(malformed());
    }
    let checked = encoding.parse::<u16>().map_err(|_| malformed())? == snapshot::VERSION;
    if checked && found != digest(s)? {
        return Err(TrajectoryError::PlanMismatch);
    }
    Ok((rest, checked))
}

fn decode_outcomes(s: &Scenario, input: impl Read) -> Result<Outcomes, TrajectoryError> {
    let text = trajectory::whole(input)?;
    let ([], checked) = plan_header(s, &text, (OUTCOMES_TAG, OUTCOMES_VERSION))?;
    let names = names(s);
    let rows = trajectory::rows(&text, OUTCOME_COLUMNS, |r, n| {
        let (sc, index, event, start, end, word): (String, usize, String, i64, i64, String) =
            r.deserialize(None).map_err(|_| TrajectoryError::Malformed(n))?;
        let unknown = |what| TrajectoryError::UnknownName(format!("{what} at line {n}"));
        let id = names.iter().zip(0..).find_map(|(name, i)| (*name == sc).then_some(i));
        let spacecraft = SpacecraftId(id.ok_or_else(|| unknown(sc))?);
        if event_word(s, spacecraft, index) != Some(&event) {
            return Err(unknown(format!("{event} {index}")));
        }
        let fate = fate_words(modes(s, spacecraft)).find(|w| w.1 == word).map(|w| w.0);
        let (start, end) = (trajectory::epoch(start), trajectory::epoch(end));
        let fate = fate.ok_or_else(|| unknown(word))?;
        Ok(Outcome { spacecraft, index, start, end, fate })
    })?;
    Ok(Outcomes { rows, checked })
}

/// Reads an outcomes file; `None` if there is none, as for a run older than its outcomes.
pub fn read_outcomes(s: &Scenario, path: &Path) -> Result<Option<Outcomes>, RecordError> {
    let file = match File::open(path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        file => file.map_err(at(path))?,
    };
    decode_outcomes(s, file).map(Some).map_err(at(path))
}

/// What a run produced.
pub struct Product {
    /// Samples of each spacecraft, by id.
    pub tracks: Vec<Vec<State>>,
    /// State events, in time order.
    pub events: Vec<StateEvent>,
    /// Constraint violations.
    pub violations: Vec<Violation>,
    /// Least margin of each constraint and its epoch.
    pub least: Vec<Option<(f64, Epoch)>>,
    /// Mode changes.
    pub changes: Vec<Change>,
    /// How each maneuver and burn decided so far went, by end epoch.
    pub outcomes: Vec<Outcome>,
}

/// Writes every file of `p` except snapshots, replacing existing ones.
pub fn write_tracks(out: &Output, s: &Scenario, p: &Product) -> Result<(), RecordError> {
    let mut files = vec![
        (events_path(out), encode_events(s, &p.events)?),
        (outcomes_path(out), encode_outcomes(s, &p.outcomes)?),
    ];
    let craft = s.plan.world.config();
    for (c, states) in craft.iter().zip(&p.tracks) {
        files.push((track_path(out, &c.name), encode(out, frame(s), states)?));
        if let Some(subsystems) = &c.subsystems {
            let bytes = encode_subsystems(&subsystems.modes, states)?;
            files.push((subsystems_path(out, &c.name), bytes));
        }
    }
    if has_subsystems(s) {
        files.push((changes_path(out), encode_changes(s, &p.changes)?));
    }
    if !s.constraints.is_empty() {
        files.extend(constraint_paths(out).into_iter().zip(encode_constraints(s, p)?));
    }
    if p.tracks.iter().flatten().any(|t| t.covariance.is_some()) {
        let (names, mut bytes) = (names(s), vec![]);
        let rows = (0..p.tracks[0].len())
            .flat_map(|k| names.iter().zip(&p.tracks).map(move |(n, t)| (n.as_str(), &t[k])));
        trajectory::write_covariance_csv(&mut bytes, frame(s), rows)?;
        files.push((covariance_path(out), bytes));
    }
    for (path, bytes) in files {
        fs::write(&path, bytes).map_err(at(&path))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_listed_fate_is_at_its_slot() {
        let mode = |name: &str| {
            let name = name.into();
            Mode { name, load: 1.0, data: 0.0, pointing: None, thrust: false, transmit: true }
        };
        for (slot, (fate, _)) in fate_words(&[mode("a"), mode("b")]).enumerate() {
            assert_eq!(fate_slot(fate), slot, "{fate:?}");
        }
    }
}
