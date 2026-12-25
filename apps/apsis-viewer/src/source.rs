//! What the viewer shows and where it comes from (ADR 0057).

use apsis_io::record::{self, Output, RecordError};
use apsis_io::scenario::{ConstraintKind, ConstraintTerm, Scenario};
use apsis_io::trajectory::read_covariance_csv;
use apsis_net::session::{self, Parts, Prediction, Reply, Session};
use apsis_sim::branch::{Origin, Provenance};
use apsis_sim::constraint::Violation;
use apsis_sim::run::{Plan, RunError};
use apsis_sim::{
    schedule::Event as Scheduled, schedule::Outcome, snapshot::SnapshotError, snapshot::digest,
    twin::Input, world::SpacecraftState, world::WorldState,
};
use hifitime::{Epoch, Unit};
use std::{collections::HashMap, fs::File, io, path::Path, sync::Arc, thread::JoinHandle, vec};
use tokio::sync::oneshot::{self, error::TryRecvError};
use tokio::sync::{mpsc, mpsc::error::TrySendError, watch};

/// The scenario behind what is shown: what the session does not publish.
pub type Scene = Arc<Scenario>;

/// A plan and its published digest.
pub type Planned = Arc<(Plan, [u8; 32])>;

/// Where what is shown at an epoch comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// A finished run's files.
    Recorded,
    /// What a prediction of a session said of the time before now: not the truth.
    Past,
    /// The latest prediction, its plan's start included.
    Predicted,
    /// A prediction of a plan before the latest, where the latest prediction has not got yet.
    Outdated,
}

/// A plan and as much of its prediction as is known.
#[derive(Clone)]
pub struct Predicted {
    /// What the prediction was computed from.
    pub plan: Planned,
    /// Its parts, in order.
    pub parts: Parts,
}

impl Predicted {
    /// The epoch of its last world.
    #[must_use]
    pub fn reach(&self) -> Epoch {
        let last = self.parts.iter().rev().find_map(|p| p.last.as_ref().or(p.samples.last()));
        epoch(last.unwrap_or(self.plan.0.world.state()))
    }

    /// Whether its run has ended, by an error too.
    #[must_use]
    pub fn ended(&self) -> bool {
        self.parts.last().is_some_and(|p| p.stop.is_some())
    }

    /// What became of its maneuvers and burns so far; `None` for a run older than its outcomes file.
    #[must_use]
    pub fn outcomes(&self) -> Option<Vec<Outcome>> {
        let all: Option<Vec<_>> = self.parts.iter().map(|p| p.outcomes.as_deref()).collect();
        all.map(|all| all.concat())
    }

    /// The violations that have ended in it, then those that are open where it has got to.
    pub fn violations(&self) -> impl Iterator<Item = &Violation> {
        let open = self.parts.last().into_iter().flat_map(|p| &p.open);
        self.parts.iter().flat_map(|p| &p.violations).chain(open)
    }
}

/// Each constraint's least margin over `parts` and its epoch, in the scenario's order; empty before the first.
#[must_use]
pub fn least(parts: &[Arc<Prediction>]) -> Vec<Option<(f64, Epoch)>> {
    let mut all = vec![];
    for part in parts {
        all.resize(part.least.len().max(all.len()), None);
        for (least, new) in all.iter_mut().zip(&part.least) {
            let lower = |new: &(f64, Epoch)| least.is_none_or(|old: (f64, Epoch)| new.0 < old.0);
            *least = new.filter(lower).or(*least);
        }
    }
    all
}

/// The maneuvers and burns of `plan`, in its order, each with what `outcomes` has of it.
#[must_use]
pub fn decided(plan: &Plan, outcomes: &[Outcome]) -> Vec<(Scheduled, Option<Outcome>)> {
    let of: HashMap<_, _> = outcomes.iter().map(|o| ((o.spacecraft, o.index), *o)).collect();
    let mut counts = HashMap::new();
    let events = plan.schedule.events().iter();
    let own = events.filter(|e| matches!(e, Scheduled::Maneuver(..) | Scheduled::Burn(..)));
    let with = own.map(|event| {
        let count = counts.entry(event.spacecraft()).or_insert(0);
        let outcome = of.get(&(event.spacecraft(), *count)).copied();
        *count += 1;
        (*event, outcome)
    });
    with.collect()
}

/// The time in which one prediction is shown.
#[derive(Clone)]
pub struct Stretch {
    /// The prediction, which may be of more time.
    pub of: Predicted,
    /// Its state here.
    pub state: State,
    /// The first and the last epoch.
    pub span: (Epoch, Epoch),
}

/// A violation of a limit on a duration that an outdated prediction had and the latest has not, though only the start
/// of the plan has moved, from which such a limit counts (ADR 0057, the live session, item 4).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Uncounted {
    /// As the outdated prediction had it.
    pub violation: Violation,
    /// The start it counted from.
    pub since: Epoch,
}

/// How a session is.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Health {
    /// How it ended: `Err` with why the record could not be kept; `None` while it runs.
    pub ended: Option<Result<(), String>>,
    /// Why the last input that was fed to it was refused.
    pub refused: Option<String>,
}

/// What a frame draws.
#[derive(Clone)]
pub struct Shown {
    /// The latest accepted plan and its digest.
    pub plan: Planned,
    /// The parts of its prediction; empty before the first.
    pub prediction: Parts,
    /// Predictions of plans before it, the newest first, each reaching farther than all that are newer.
    pub older: Vec<Predicted>,
    /// What was shown of the time before the plan's start, in order.
    pub past: Vec<Stretch>,
    /// Violations that only the count's new start has cleared.
    pub uncounted: Vec<Uncounted>,
    /// Whether the plan is known to be that of the files, by its digest; a session's own always is.
    pub checked: bool,
    /// Of the session; `None` for a finished run.
    pub live: Option<Health>,
}

fn epoch(world: &WorldState) -> Epoch {
    world.spacecraft[0].orbit.epoch
}

fn start(plan: &Plan) -> Epoch {
    epoch(plan.world.state())
}

const TICK: Unit = Unit::Nanosecond;

/// What of `of` is needed to show it in `span`, as one part: the samples up to the first after it, for what is between
/// two, and what happened up to its end.
fn cut(of: &Predicted, span: (Epoch, Epoch)) -> Predicted {
    let samples: Vec<_> = of.parts.iter().flat_map(|p| p.samples.iter().chain(&p.last)).collect();
    // The plan's world is before the first: without another before the span it is the one before it.
    let from = samples.partition_point(|w| epoch(w) <= span.0).saturating_sub(1);
    let to = samples.partition_point(|w| epoch(w) < span.1);
    let samples = samples[from.min(to)..(to + 1).min(samples.len())].iter().copied().cloned();
    let begun = |v: &&Violation| v.start.is_none_or(|start| start <= span.1);
    let events = of.parts.iter().flat_map(|p| &p.events);
    let changes = of.parts.iter().flat_map(|p| &p.changes);
    let part = of.parts.first().map(|first| Prediction {
        provenance: first.provenance,
        samples: samples.collect(),
        events: events.filter(|e| e.state.epoch <= span.1).copied().collect(),
        violations: of.violations().filter(begun).copied().collect(),
        open: vec![],
        least: vec![],
        stop: None,
        changes: changes.filter(|c| c.epoch <= span.1).copied().collect(),
        // Later ones too: an impulse before the first sample after the span is in that sample.
        outcomes: of.outcomes(),
        last: None,
    });
    Predicted { plan: of.plan.clone(), parts: part.map(Arc::new).into_iter().collect() }
}

impl Shown {
    /// The latest plan and its prediction.
    #[must_use]
    pub fn latest(&self) -> Predicted {
        Predicted { plan: self.plan.clone(), parts: self.prediction.clone() }
    }

    /// The start of the latest plan: the last estimate's epoch.
    #[must_use]
    pub fn now(&self) -> Epoch {
        start(&self.plan.0)
    }

    /// Whether what is ahead of now is all of plans before the latest.
    #[must_use]
    pub fn stale(&self) -> bool {
        self.prediction.is_empty() && !self.older.is_empty()
    }

    /// What is shown when, in order: at every epoch one prediction.
    #[must_use]
    pub fn stretches(&self) -> Vec<Stretch> {
        let state = if self.live.is_some() { State::Predicted } else { State::Recorded };
        let latest = self.latest();
        let mut reach = latest.reach();
        let mut all = self.past.clone();
        all.push(Stretch { of: latest, state, span: (self.now(), reach) });
        for of in &self.older {
            let span = (reach + 1 * TICK, of.reach());
            reach = span.1;
            all.push(Stretch { of: of.clone(), state: State::Outdated, span });
        }
        all
    }

    /// Goes on to `plan`: what was shown before its start is past, and the prediction outdated.
    fn restart(&mut self, plan: Planned) {
        let now = start(&plan.0);
        let gone = self.stretches().into_iter().filter(|s| s.span.0 < now);
        let past = gone.map(|s| {
            if s.state == State::Past && s.span.1 < now {
                return s;
            }
            let span = (s.span.0, s.span.1.min(now - 1 * TICK));
            Stretch { of: cut(&s.of, span), state: State::Past, span }
        });
        self.past = past.collect();
        if !self.prediction.is_empty() {
            self.older.insert(0, self.latest());
        }
        if later(&plan.0, now) != later(&self.plan.0, now) {
            self.uncounted.clear();
        }
        (self.plan, self.prediction) = (plan, Parts::default());
        self.older.retain(|old| old.reach() > now);
    }

    /// Drops the outdated predictions that the latest has overtaken, by its end too, but for violations that it has
    /// only stopped counting towards; `limits` are the scenario's constraints.
    fn overtake(&mut self, limits: &[ConstraintTerm]) {
        let latest = self.latest();
        let mut reach = latest.reach();
        let (kept, dropped) = std::mem::take(&mut self.older).into_iter().partition(|old| {
            let farther = !latest.ended() && old.reach() > reach;
            reach = reach.max(old.reach());
            farther
        });
        self.older = kept;
        let dropped: Vec<Predicted> = dropped;
        let now = self.now();
        let again = |a: &Violation, b: &Violation| {
            a.constraint == b.constraint
                && a.start.is_none_or(|a| b.end.is_none_or(|b| a <= b))
                && b.start.is_none_or(|b| a.end.is_none_or(|a| b <= a))
        };
        for old in dropped.iter().filter(|old| later(&old.plan.0, now) == later(&self.plan.0, now))
        {
            for &violation in old.violations() {
                if !matches!(limits[violation.constraint].kind, ConstraintKind::Band(..))
                    && !self.uncounted.iter().any(|u| again(&u.violation, &violation))
                {
                    self.uncounted.push(Uncounted { violation, since: start(&old.plan.0) });
                }
            }
        }
        self.uncounted.retain(|Uncounted { violation, .. }| {
            violation.end.is_none_or(|end| end > now)
                && !latest.violations().any(|v| again(v, violation))
        });
    }
}

/// The events of `plan` after `now`.
fn later(plan: &Plan, now: Epoch) -> Vec<Scheduled> {
    plan.schedule.events().iter().filter(|e| e.epoch() > now).copied().collect()
}

// The files keep whole nanoseconds of ET.
fn same(a: Epoch, b: Epoch) -> bool {
    (a - b).abs() <= 1 * Unit::Microsecond
}

/// Why the rows `track` of spacecraft `i` are not a run of `plan`; `rows` is how many its other tracks have.
fn unlike(plan: &Plan, i: usize, track: &[SpacecraftState], rows: Option<usize>) -> Option<String> {
    let start = &plan.world.state().spacecraft[i];
    let [first, .., last] = track else {
        return Some(format!("a run has at least two states, and this file holds {}", track.len()));
    };
    // The first row has the impulses at the start in it, unless they were skipped (ADR 0050).
    let own = plan.schedule.events().iter().filter(|e| e.spacecraft().0 as usize == i);
    let mut impulses = own.filter_map(|e| match e {
        Scheduled::Maneuver(_, m) if m.epoch == start.orbit.epoch => Some(m),
        _ => None,
    });
    let flown = impulses.try_fold(start.orbit, |orbit, m| {
        start.attitude.map_or(*m, |a| m.to_inertial(&a.orientation)).apply(&orbit)
    });
    // The files keep every digit, so only the rounding of the sums is allowed for, a few units in the last place.
    let rounding = 8.0 * f64::EPSILON * start.orbit.velocity.norm();
    let velocity = first.orbit.velocity;
    let flown = flown.is_ok_and(|orbit| (velocity - orbit.velocity).norm() <= rounding);
    let differs = [
        ("epoch", !same(first.orbit.epoch, start.orbit.epoch)),
        ("position", first.orbit.position != start.orbit.position),
        ("velocity", velocity != start.orbit.velocity && !flown),
        ("propellant", (first.propellant_mass - start.propellant_mass).abs() > 0.0),
    ];
    if let Some((what, _)) = differs.into_iter().find(|d| d.1) {
        return Some(format!(
            "not a run of this scenario: the {what} of its first row is not the scenario's at the start; was \
             the scenario edited after the run?"
        ));
    }
    let cut = !same(last.orbit.epoch, plan.end) || rows.is_some_and(|rows| rows != track.len());
    cut.then(|| CUT.to_owned())
}

const CUT: &str = "cut: it ends before the scenario's plan does";

fn refuse(path: &Path, why: &str) -> RecordError {
    let source = io::Error::new(io::ErrorKind::InvalidData, why).into();
    RecordError::File { path: path.into(), source }
}

/// Gives the rows of `tracks` the covariances in the run's file; a run older than that file has none.
fn covariances(
    s: &Scenario,
    out: &Output,
    tracks: &mut [Vec<SpacecraftState>],
) -> Result<(), RecordError> {
    let path = record::covariance_path(out);
    let file = match File::open(&path) {
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(()),
        file => file.map_err(|e| RecordError::File { path: path.clone(), source: e.into() })?,
    };
    let rows = read_covariance_csv(file, &record::names(s))
        .map_err(|source| RecordError::File { path: path.clone(), source })?;
    let mut read = vec![0; tracks.len()];
    for (id, at, p) in rows {
        let id = id.0 as usize;
        let row = tracks[id].get_mut(read[id]).filter(|row| same(row.orbit.epoch, at));
        row.ok_or_else(|| refuse(&path, "its rows are not at the epochs of the tracks"))?
            .covariance = Some(p);
        read[id] += 1;
    }
    let whole = read.iter().zip(tracks).all(|(read, track)| [0, track.len()].contains(read));
    whole.then_some(()).ok_or_else(|| refuse(&path, CUT))
}

/// Each spacecraft's rows, with its levels and covariances; every track goes from the plan's start to its end.
fn tracks(s: &Scenario, out: &Output) -> Result<Vec<Vec<SpacecraftState>>, RecordError> {
    let mut tracks = Vec::<Vec<_>>::new();
    for (i, c) in s.plan.world.config().iter().enumerate() {
        let path = record::track_path(out, &c.name);
        let mut track = record::read_track(out, &path)?;
        if let Some(why) = unlike(&s.plan, i, &track, tracks.first().map(Vec::len)) {
            return Err(refuse(&path, &why));
        }
        if c.subsystems.is_some() {
            let path = record::subsystems_path(out, &c.name);
            let levels = record::read_subsystems(&path)?;
            if levels.len() != track.len() {
                return Err(refuse(&path, CUT));
            }
            track.iter_mut().zip(levels).for_each(|(state, z)| state.subsystems = Some(z));
        }
        tracks.push(track);
    }
    covariances(s, out, &mut tracks)?;
    Ok(tracks)
}

/// Reads what `apsis run --out` wrote for `scenario`; files that are not those of a
/// whole run of it are refused. The
/// samples start after the plan's start, and an end off the output grid is `last`, as a session has them.
///
/// Of the prediction, the files do not give: `provenance`, set to the unchanged plan forked at its start, and
/// `stop`, `Ok` as of a finished run.
///
/// # Panics
/// If a plan does not serialise.
pub fn files(scenario: Scenario, out: &Output) -> Result<(Scene, Shown), RecordError> {
    let tracks = tracks(&scenario, out)?;
    let start = scenario.plan.world.state().spacecraft[0].orbit.epoch;
    // The first row is the plan's start.
    let mut samples: Vec<_> = (1..tracks[0].len())
        .map(|k| WorldState { spacecraft: tracks.iter().map(|t| t[k]).collect() })
        .collect();
    let on_grid = start + scenario.plan.output * samples.len() as f64;
    let last = samples.pop_if(|w| !same(w.spacecraft[0].orbit.epoch, on_grid));
    // After the tracks, whose first rows tell what was edited.
    let outcomes = record::read_outcomes(&scenario, &record::outcomes_path(out))?;
    let checked = outcomes.as_ref().is_some_and(|outcomes| outcomes.checked);
    let events = record::read_events(&scenario, &record::events_path(out))?;
    let (violations, least) = if scenario.constraints.is_empty() {
        (vec![], vec![])
    } else {
        let [violations, margins] = record::constraint_paths(out);
        (
            record::read_violations(&scenario, &violations)?,
            record::read_margins(&scenario, &margins)?,
        )
    };
    let changes = if record::has_subsystems(&scenario) {
        record::read_changes(&scenario, &record::changes_path(out))?
    } else {
        vec![]
    };
    let published = digest(&scenario.plan, &scenario.physics).expect("a plan serialises");
    let plan = digest(&scenario.plan, &()).expect("a plan serialises");
    let origin = Origin { plan, fork: Some(start) };
    let prediction = Prediction {
        provenance: Provenance { origin, until: None },
        samples,
        events,
        violations,
        open: vec![],
        least,
        stop: Some(Ok(())),
        changes,
        outcomes: outcomes.map(|outcomes| outcomes.rows),
        last,
    };
    let plan = Arc::new((scenario.plan.clone(), published));
    let prediction = [Arc::new(prediction)].into();
    let (older, past, uncounted) = (vec![], vec![], vec![]);
    let shown = Shown { plan, prediction, older, past, uncounted, checked, live: None };
    Ok((Arc::new(scenario), shown))
}

/// Inputs that are fed to a session, each when the prediction before it has ended.
struct Feed {
    waiting: vec::IntoIter<Input>,
    /// How many were sent.
    sent: usize,
    answer: Option<oneshot::Receiver<Result<[u8; 32], RunError>>>,
    /// Of the prediction after the last one, how many parts are taken.
    parts: usize,
}

/// A session live in this process.
pub struct Live {
    inputs: mpsc::Sender<(Input, Option<Reply>)>,
    estimate: watch::Receiver<Planned>,
    prediction: watch::Receiver<Parts>,
    /// `None` once it has ended.
    thread: Option<JoinHandle<Result<(), SnapshotError>>>,
    scene: Scene,
    /// The digest of the shown plan alone, as `Origin` has it: the published one is of plan and physics.
    origin: [u8; 32],
    /// The parts read last.
    read: Parts,
    feed: Feed,
    /// As of the last [`Live::poll`].
    pub shown: Shown,
}

impl Live {
    /// Starts a session on `scenario`, recording to `record`.
    ///
    /// # Panics
    /// If a plan does not serialise.
    #[must_use]
    pub fn open(scenario: Scenario, record: File) -> (Scene, Self) {
        let live = Self::of(session::spawn(scenario, record));
        (live.scene.clone(), live)
    }

    /// Shows `session`.
    ///
    /// # Panics
    /// If a plan does not serialise.
    #[must_use]
    pub fn of(session: Session) -> Self {
        let Session { inputs, estimate, prediction, thread, scenario: scene, .. } = session;
        let plan = estimate.borrow().clone();
        let origin = digest(&plan.0, &()).expect("a plan serialises");
        let shown = Shown {
            plan,
            prediction: Parts::default(),
            older: vec![],
            past: vec![],
            uncounted: vec![],
            checked: true,
            live: Some(Health::default()),
        };
        let waiting = vec![].into_iter();
        let feed = Feed { waiting, sent: 0, answer: None, parts: usize::MAX };
        let (thread, read) = (Some(thread), Parts::default());
        Self { inputs, estimate, prediction, thread, scene, origin, read, feed, shown }
    }

    /// The scenario of the session.
    #[must_use]
    pub fn scene(&self) -> &Scene {
        &self.scene
    }

    /// Has [`Live::poll`] send `inputs`, each once the prediction of the plan before it has ended, and take no more
    /// than the first `parts` of the prediction after the last: what is shown then follows from the scenario and the
    /// inputs alone.
    pub fn feed(&mut self, inputs: Vec<Input>, parts: usize) {
        self.feed = Feed { waiting: inputs.into_iter(), sent: 0, answer: None, parts };
    }

    /// Whether nothing more is to come but by an input: all is fed, and the prediction has ended or has as many parts
    /// as are to be taken; or the session has ended.
    #[must_use]
    pub fn settled(&self) -> bool {
        let fed = self.feed.waiting.len() == 0 && self.feed.answer.is_none();
        let enough = self.shown.prediction.len() >= self.feed.parts;
        self.thread.is_none() || fed && (enough || self.shown.latest().ended())
    }

    /// Takes the answer to the input fed last and sends the next; says whether the answer was a refusal.
    fn advance(&mut self) -> bool {
        let mut refused = false;
        if let Some(answer) = &mut self.feed.answer {
            let why = match answer.try_recv() {
                Err(TryRecvError::Empty) => return false,
                Ok(Ok(_)) => None,
                Ok(Err(why)) => Some(why.to_string()),
                Err(TryRecvError::Closed) => Some("the session ended".to_owned()),
            };
            self.feed.answer = None;
            if let Some(why) = why {
                refused = true;
                let why = format!("input {} was refused: {why}", self.feed.sent);
                self.shown.live.get_or_insert_default().refused = Some(why);
            }
        } else if self.shown.latest().ended()
            && let Some(input) = self.feed.waiting.as_slice().first()
            && let Ok(answer) = self.submit(input.clone())
        {
            self.feed.waiting.next();
            self.feed.sent += 1;
            self.feed.answer = Some(answer);
        }
        refused
    }

    /// Takes `parts` if they are of the shown plan.
    fn take(&mut self, parts: &Parts) -> bool {
        // Also before the answer to the last input: its plan and the first parts may be out by then.
        let most = if self.feed.waiting.len() == 0 { self.feed.parts } else { usize::MAX };
        let parts = if parts.len() > most { parts[..most].into() } else { parts.clone() };
        if parts.first().is_none_or(|p| p.provenance.origin.plan != self.origin)
            || parts.len() <= self.shown.prediction.len()
        {
            return false;
        }
        self.shown.prediction = parts;
        self.shown.overtake(&self.scene.physics.constraints);
        true
    }

    /// Takes what the session has published, without blocking it; says whether what is shown has changed. A prediction
    /// of a plan before the latest that was not seen while that was the latest is not taken.
    ///
    /// # Panics
    /// If a plan does not serialise.
    pub fn poll(&mut self) -> bool {
        // Before the channels, so that what the thread published last is still read.
        let ended = self.thread.take_if(|thread| thread.is_finished());
        // The answer before the plan, which is published before it.
        let mut changed = self.advance();
        // The prediction first: its plan was published before it, so the plan read next is never older.
        // Each borrow ends with its statement: a held `Ref` blocks the twin.
        let parts = self.prediction.borrow().clone();
        let plan = self.estimate.borrow().clone();
        if !Arc::ptr_eq(&parts, &self.read) || !Arc::ptr_eq(&plan, &self.shown.plan) {
            changed |= self.take(&parts);
            if !Arc::ptr_eq(&plan, &self.shown.plan) {
                self.origin = digest(&plan.0, &()).expect("a plan serialises");
                self.shown.restart(plan);
                self.take(&parts);
                changed = true;
            }
            self.read = parts;
        }
        if let Some(thread) = ended {
            let how = thread.join().map_err(|_| "its thread panicked".to_owned());
            let how = how.and_then(|how| how.map_err(|why| format!("its record: {why}")));
            self.shown.live.get_or_insert_default().ended = Some(how);
            changed = true;
        }
        changed
    }

    /// Sends `input` without blocking; the receiver gets the new plan's digest, or why the input was refused.
    #[expect(clippy::result_large_err, clippy::type_complexity, reason = "ADR 0057's signature")]
    pub fn submit(
        &self,
        input: Input,
    ) -> Result<oneshot::Receiver<Result<[u8; 32], RunError>>, TrySendError<(Input, Option<Reply>)>>
    {
        let (reply, answer) = oneshot::channel();
        self.inputs.try_send((input, Some(reply))).map(|()| answer)
    }

    /// Ends the inputs and waits for the twin, whose record is whole then. The prediction under way is cancelled, as
    /// nobody reads it any more.
    ///
    /// # Panics
    /// If the twin thread panicked.
    pub fn close(self) -> Result<(), SnapshotError> {
        drop((self.inputs, self.prediction));
        self.thread.map_or(Ok(()), |t| t.join().expect("the twin thread does not panic"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_core::event::Shadow;
    use apsis_io::scenario::{Format, parse};
    use apsis_sim::schedule::Schedule;
    use apsis_sim::world::{SpacecraftId, World};
    use std::time::{Duration, Instant};

    /// Polls until the latest plan's prediction is shown; the bound only stops a hang.
    fn predicted(live: &mut Live) -> Parts {
        let deadline = Instant::now() + Duration::from_secs(15);
        loop {
            live.poll();
            if live.shown.latest().ended() {
                return live.shown.prediction.clone();
            }
            assert!(Instant::now() < deadline, "no prediction");
            std::thread::yield_now();
        }
    }

    #[test]
    fn an_old_prediction_is_stale_until_the_new_one_is_taken() {
        let text = include_str!("../../../scenarios/leo-24h.toml");
        let null = File::create("/dev/null").expect("opens");
        let mut live = Live::open(parse(text, Format::Toml).expect("valid"), null).1;
        let (old, first) = (predicted(&mut live), live.shown.plan.1);
        // Holds `poll` at the old prediction, however soon the predictor publishes the new one.
        let (_, held) = watch::channel(old.clone());
        let real = std::mem::replace(&mut live.prediction, held);
        let input = Input::Cancel(live.shown.plan.0.schedule.events()[0]);
        live.submit(input).expect("room").blocking_recv().expect("answered").expect("accepted");
        live.poll();
        assert!(live.shown.stale() && live.shown.prediction.is_empty());
        let [outdated] = &live.shown.older[..] else { panic!("one is outdated") };
        assert_eq!((outdated.plan.1, outdated.parts.len()), (first, old.len()));
        let states: Vec<_> = live.shown.stretches().iter().map(|s| s.state).collect();
        assert_eq!(states, [State::Predicted, State::Outdated]);
        live.prediction = real;
        let new = predicted(&mut live)[0].provenance.origin.plan;
        assert_eq!(Ok(new), digest(&live.shown.plan.0, &()));
        assert!(live.shown.older.is_empty());
        live.close().expect("recorded");
    }

    /// A session that has published all it will of its plan, waiting for the answer that is sent by what is returned.
    fn asked() -> (Live, oneshot::Sender<Result<[u8; 32], RunError>>) {
        let text = include_str!("../../../scenarios/leo-24h.toml");
        let null = File::create("/dev/null").expect("opens");
        let mut live = Live::open(parse(text, Format::Toml).expect("valid"), null).1;
        predicted(&mut live);
        let (reply, answer) = oneshot::channel();
        live.feed.answer = Some(answer);
        (live, reply)
    }

    #[test]
    fn a_refusal_changes_what_is_shown() {
        let (mut live, reply) = asked();
        reply.send(Err(RunError::InvalidPlan)).expect("awaited");
        assert!(live.poll());
        assert!(live.shown.live.as_ref().is_some_and(|health| health.refused.is_some()));
        assert!(!live.poll(), "said once");
        live.close().expect("recorded");
    }

    #[test]
    fn an_answer_that_is_awaited_or_accepts_changes_nothing_by_itself() {
        let (mut live, reply) = asked();
        assert!(!live.poll());
        reply.send(Ok([0; 32])).expect("awaited");
        assert!(!live.poll() && live.feed.answer.is_none());
        live.close().expect("recorded");
    }

    #[test]
    fn no_more_than_the_parts_asked_for_are_taken_before_the_last_answer_is_read() {
        let (mut live, _reply) = asked();
        live.feed.parts = 2;
        let input = Input::Cancel(live.shown.plan.0.schedule.events()[0]);
        let plan = live.submit(input).expect("room").blocking_recv().expect("answered");
        let deadline = Instant::now() + Duration::from_secs(15);
        let old = live.shown.prediction.clone();
        while Arc::ptr_eq(&live.read, &old) || live.read.len() < 4 {
            live.poll();
            assert!(Instant::now() < deadline, "no prediction");
            std::thread::yield_now();
        }
        live.poll();
        assert_eq!((Ok(live.shown.plan.1), live.shown.prediction.len()), (plan, 2));
        live.close().expect("recorded");
    }

    #[test]
    fn a_violation_that_only_a_new_start_of_the_count_has_cleared_stays_until_the_schedule_changes()
    {
        let plan = parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml);
        let plan = plan.expect("valid").plan;
        let first = start(&plan);
        let hour = |k: i64| first + k * Unit::Hour;
        // The same world, an hour later each time.
        let at = |k: i64, schedule: &Schedule| -> Planned {
            let mut world = plan.world.state().clone();
            world.spacecraft[0].orbit.epoch = hour(k);
            let world = World::new(plan.world.config().clone(), world).expect("consistent");
            Arc::new((Plan { world, schedule: schedule.clone(), ..plan.clone() }, [0; 32]))
        };
        let parts = |plan: &Planned, violations: Vec<Violation>| -> Parts {
            let origin = Origin { plan: [0; 32], fork: None };
            let mut end = plan.0.world.state().clone();
            end.spacecraft[0].orbit.epoch = hour(24);
            let part = Prediction {
                provenance: Provenance { origin, until: None },
                samples: vec![end],
                events: vec![],
                violations,
                open: vec![],
                least: vec![],
                stop: Some(Ok(())),
                changes: vec![],
                outcomes: None,
                last: None,
            };
            [Arc::new(part)].into()
        };
        let kind = ConstraintKind::LongestEclipse(399, Shadow::Umbra, 3600.0);
        let limits = [ConstraintTerm { name: "dark".into(), spacecraft: SpacecraftId(0), kind }];
        let (start, end) = (Some(hour(10)), Some(hour(11)));
        let violation = Violation { constraint: 0, start, end, worst: -1.0, at: hour(11) };
        let same = &plan.schedule;
        let other = Schedule::new(vec![Scheduled::Command(SpacecraftId(0), hour(5), 0)]);
        let plans = [at(0, same), at(1, same), at(2, &other)];
        let mut shown = Shown {
            plan: plans[0].clone(),
            prediction: parts(&plans[0], vec![violation]),
            older: vec![],
            past: vec![],
            uncounted: vec![],
            checked: true,
            live: Some(Health::default()),
        };
        shown.restart(plans[1].clone());
        shown.prediction = parts(&plans[1], vec![]);
        shown.overtake(&limits);
        assert_eq!(shown.uncounted, [Uncounted { violation, since: first }]);
        // Counted again, it is the prediction's own.
        let mut again = shown.clone();
        again.prediction = parts(&plans[1], vec![violation]);
        again.overtake(&limits);
        assert_eq!(again.uncounted, []);
        shown.restart(plans[2].clone());
        shown.prediction = parts(&plans[2], vec![]);
        shown.overtake(&limits);
        assert_eq!(shown.uncounted, [], "another schedule");
    }
}
