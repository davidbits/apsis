//! A twin session (ADR 0040): a std twin thread works on the scenario and its [`Twin`], a predictor thread scoped on
//! it drains one fork at a time, publishing it in parts (ADR 0057); each input is recorded with its plan's digest
//! before anything is published.
//! A third thread answers [`Question`]s, which the twin thread and the record never see.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use apsis_io::{scenario::Scenario, session::Recorder};
use apsis_sim::branch::{Branch, Origin, Provenance};
use apsis_sim::constraint::{Constraint, Fold, Limit, Violation};
use apsis_sim::run::{Plan, Run, RunError, StateEvent};
use apsis_sim::schedule::Outcome;
use apsis_sim::snapshot::{SnapshotError, digest};
use apsis_sim::subsystem::Change;
use apsis_sim::{
    twin::{Edit, Input, Twin},
    world::WorldState,
};
use hifitime::{Duration, Epoch};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::thread::{self, JoinHandle};
use std::{fs::File, io::Write};
use tokio::sync::{mpsc, oneshot, watch};

/// Inputs the channel holds before a sender waits for room.
pub const CAPACITY: usize = 1024;

/// Where the twin answers an input: the digest of the new plan, or why it was refused.
pub type Reply = oneshot::Sender<Result<[u8; 32], RunError>>;

/// The parts of one prediction published so far, in order; empty before the first.
pub type Parts = Arc<[Arc<Prediction>]>;

/// A plan's fork, or the one part that says why it has none.
type Fork<'a> = Result<Branch<'a>, Box<Prediction>>;

/// What a part adds to one fork of a plan, drained: samples and state events after the part before, or from the fork
/// on. A part closes when it holds 1/32 of the samples before it, at least 1 and at most 1024, or the run ends.
#[derive(Debug)]
pub struct Prediction {
    /// Where the fork came from.
    pub provenance: Provenance,
    /// The world at each sample.
    pub samples: Vec<WorldState>,
    /// The state events, in order.
    pub events: Vec<StateEvent>,
    /// The violations the run ended, as emitted; a `constraint` is its place in the scenario's list. When the run
    /// stops on an error, those still open are in `open` only.
    pub violations: Vec<Violation>,
    /// The violations open at this part's end, or at the last sample before an error, by constraint: no `end`, `worst`
    /// so far, no `start` if open at the fork. Every entry is judged from completed integrator steps only, so it lags
    /// by up to a step, and a duration limit is measured to the start of the step under way; a least contact per day is
    /// never open. Not sent over the wire yet.
    pub open: Vec<Violation>,
    /// Each constraint's least margin of the run up to this part's end, in its unit, and its epoch, in that list's
    /// order; empty when `stop` is an error.
    pub least: Vec<Option<(f64, Epoch)>>,
    /// How the run ended, or why the plan has no fork, in the last part only; never [`RunError::Cancelled`], no part
    /// follows that.
    pub stop: Option<Result<(), RunError>>,
    /// The subsystem changes from the fork on, in the run's order; empty without subsystems. Not sent over the wire yet.
    pub changes: Vec<Change>,
    /// What became of the maneuvers and burns decided in this part, a burn in the part where it ends, in the run's
    /// order; `None` when not computed, never from a session. Not sent over the wire yet.
    pub outcomes: Option<Vec<Outcome>>,
    /// The world at the plan's end, at its orbits' epoch, when that is not a sample, in the last part only; `None` on
    /// the output grid or when `stop` is an error. Not sent over the wire yet.
    pub last: Option<WorldState>,
}

/// What a plan would predict after `edits`.
pub struct Question {
    /// The plan and its digest, as [`Session::estimate`] gives them.
    pub plan: Arc<(Plan, [u8; 32])>,
    /// Applied in order to a copy of the plan.
    pub edits: Vec<Input>,
    /// The prediction, or why an edit was refused; closed unanswered when a newer question or the session's end
    /// supersedes this one. Dropping the receiver abandons the question.
    pub reply: oneshot::Sender<Result<Prediction, RunError>>,
}

/// The handles to a running session.
pub struct Session {
    /// Inputs in arrival order, each with the reply it wants; the session ends when every sender is dropped.
    pub inputs: mpsc::Sender<(Input, Option<Reply>)>,
    /// The latest accepted plan and its digest.
    pub estimate: watch::Receiver<Arc<(Plan, [u8; 32])>>,
    /// The latest prediction as far as it has got; each value holds all its parts. Once every receiver is dropped, the
    /// running prediction is cancelled.
    pub prediction: watch::Receiver<Parts>,
    /// Questions about plans beside the session's; only the newest waiting is answered.
    pub questions: Sender<Question>,
    pub drafts: Drafts,
    /// The twin thread: `Ok` once the inputs end, else the record error.
    pub thread: JoinHandle<Result<(), SnapshotError>>,
    /// The scenario the session runs; its plan is the starting one, [`Session::estimate`] the latest.
    pub scenario: Arc<Scenario>,
}

/// Starts a session on `scenario`, recording to `record`.
///
/// # Panics
/// If a plan does not serialise.
#[must_use]
pub fn spawn(scenario: Scenario, record: File) -> Session {
    let (inputs, taken) = mpsc::channel::<(Input, Option<Reply>)>(CAPACITY);
    let first = digest(&scenario.plan, &scenario.physics).expect("a plan serialises");
    let (estimate_out, estimate) = watch::channel(Arc::new((scenario.plan.clone(), first)));
    let (prediction_out, prediction) = watch::channel(Parts::default());
    let (questions, asked) = channel();
    let (wake, start) = (questions.clone(), estimate.borrow().clone());
    let scenario = Arc::new(scenario);
    let shared = scenario.clone();
    let thread = thread::spawn(move || {
        let (forks, drained) = channel::<(Fork, Arc<AtomicBool>)>();
        let (s, ended) = (&*shared, &AtomicBool::new(false));
        thread::scope(move |scope| {
            let _end = End(ended, wake, start);
            scope.spawn(move || answer(s, &asked, ended));
            scope.spawn(move || predict(drained, &s.constraints, &prediction_out));
            serve(s, record, taken, &forks, &estimate_out)
        })
    });
    Session { inputs, estimate, prediction, questions, drafts: Drafts::default(), thread, scenario }
}

/// The twin thread's work: takes inputs until they end, recording each, and cancels the running fork if it fails.
fn serve<'a, W: Write>(
    s: &'a Scenario,
    record: W,
    mut taken: mpsc::Receiver<(Input, Option<Reply>)>,
    forks: &Sender<(Fork<'a>, Arc<AtomicBool>)>,
    estimate_out: &watch::Sender<Arc<(Plan, [u8; 32])>>,
) -> Result<(), SnapshotError> {
    let mut record = Recorder::new(record, &s.plan, &s.physics)?;
    let mut twin = twin(s, s.plan.clone());
    let mut running = Arc::<AtomicBool>::default();
    post(&mut running, fork(&twin), forks);
    let ended = (|| {
        while let Some((input, reply)) = taken.blocking_recv() {
            let outcome = twin
                .apply(&input)
                .map(|()| digest(twin.plan(), &s.physics).expect("a plan serialises"));
            let accepted = outcome.as_ref().ok().copied();
            record.append(&input, accepted)?;
            if let Some(plan) = accepted {
                estimate_out.send_replace(Arc::new((twin.plan().clone(), plan)));
                post(&mut running, fork(&twin), forks);
            }
            // Last: a client that has its reply sees the estimate its request produced.
            if let Some(reply) = reply {
                let _ = reply.send(outcome);
            }
        }
        Ok(())
    })();
    if ended.is_err() {
        running.store(true, Relaxed);
    }
    ended
}

/// A twin at `plan` under the scenario's models.
fn twin(s: &Scenario, plan: Plan) -> Twin<'_> {
    Twin::new(plan, &s.forces, &s.detectors, &s.pairs, &s.process_noise)
        .with_environment(&s.environment)
}

/// The fork of the twin's plan.
fn fork<'a>(twin: &Twin<'a>) -> Fork<'a> {
    twin.fork().map_err(|e| {
        // `Origin`'s digest, of the plan alone.
        let plan = digest(twin.plan(), &()).expect("a plan serialises");
        let provenance = Provenance { origin: Origin { plan, fork: None }, until: None };
        Box::new(Prediction { stop: Some(Err(e)), ..empty(provenance) })
    })
}

/// Cancels the running fork for a new plan, then queues the new plan's.
fn post<'a>(
    running: &mut Arc<AtomicBool>,
    fork: Fork<'a>,
    forks: &Sender<(Fork<'a>, Arc<AtomicBool>)>,
) {
    running.store(true, Relaxed);
    *running = Arc::default();
    let _ = forks.send((fork, running.clone()));
}

/// Drains each fork in order, publishing its parts until the twin cancels it for a newer plan.
fn predict<'a>(
    forks: Receiver<(Fork<'a>, Arc<AtomicBool>)>,
    constraints: &'a [Constraint],
    out: &watch::Sender<Parts>,
) {
    for (fork, cancel) in forks {
        let mut parts = vec![];
        let mut publish = |part| {
            parts.push(Arc::new(part));
            out.send_replace(parts.as_slice().into());
        };
        match fork {
            Ok(branch) => {
                let unread = || {
                    if out.is_closed() {
                        cancel.store(true, Relaxed);
                    }
                };
                grow(branch, constraints, &cancel, true, unread, publish);
            }
            Err(refused) if !cancel.load(Relaxed) => publish(*refused),
            Err(_) => {}
        }
    }
}

/// A part of a prediction from `provenance` with nothing in it.
fn empty(provenance: Provenance) -> Prediction {
    Prediction {
        provenance,
        samples: vec![],
        events: vec![],
        violations: vec![],
        open: vec![],
        least: vec![],
        stop: None,
        changes: vec![],
        outcomes: Some(vec![]),
        last: None,
    }
}

/// Drains `branch`, calling `between` after each sample and `publish` with each part, the only one unless `split`; no
/// part follows once `cancel` is set.
fn grow<'a>(
    mut branch: Branch<'a>,
    constraints: &'a [Constraint],
    cancel: &AtomicBool,
    split: bool,
    mut between: impl FnMut(),
    mut publish: impl FnMut(Prediction),
) {
    branch.constrain(constraints);
    let provenance = branch.provenance();
    let (mut part, mut out) = (empty(provenance), 0);
    let stop = (|| {
        let mut run = branch.start()?;
        run.cancel_on(cancel);
        let mut sampled = None;
        while let Some(world) = run.next_sample()? {
            sampled = Some(world.spacecraft[0].orbit.epoch);
            part.samples.push(world.clone());
            part.events.extend_from_slice(run.events());
            part.violations.extend_from_slice(run.violations());
            // Now, not when the part closes: after an error the run is past what it has delivered.
            part.open = open(&run, constraints);
            part.changes.extend_from_slice(run.changes());
            part.outcomes.get_or_insert_default().extend_from_slice(run.outcomes());
            between();
            // ADR 0057: the grain.
            if split && part.samples.len() >= (out / 32).clamp(1, 1024) {
                part.least = run.least();
                out += part.samples.len();
                let next = Prediction { open: part.open.clone(), ..empty(provenance) };
                publish(std::mem::replace(&mut part, next));
            }
        }
        part.events.extend_from_slice(run.events());
        part.violations.extend_from_slice(run.violations());
        // The run has closed them into `violations`.
        part.open.clear();
        part.changes.extend_from_slice(run.changes());
        part.outcomes.get_or_insert_default().extend_from_slice(run.outcomes());
        part.least = run.least();
        // The drained run is at the plan's end.
        let end = run.world().state();
        part.last = (Some(end.spacecraft[0].orbit.epoch) != sampled).then(|| end.clone());
        Ok(())
    })();
    if !matches!(stop, Err(RunError::Cancelled)) {
        part.stop = Some(stop);
        publish(part);
    }
}

/// The violations of `constraints` that `run`, at a sample, has open.
fn open(run: &Run, constraints: &[Constraint]) -> Vec<Violation> {
    let at = run.checkpoint();
    let tallies = constraints.iter().zip(at.constraints).enumerate();
    let open = tallies.filter_map(|(c, (k, mut tally))| {
        let fold = match k.limit {
            Limit::Band(..) => Fold::Level,
            Limit::LongestGap(_, l) | Limit::LongestEclipse(_, l) => Fold::Longest(l),
            // Judged by whole windows.
            Limit::LeastContactPerDay(..) => return None,
        };
        // The tally holds the steps before the one under way, not up to the sample: a duration measured to the
        // sample could break a limit that the step under way shows met.
        let craft = &at.spacecraft[k.spacecraft.0 as usize];
        let folded = craft.segment.epoch + Duration::from_seconds(craft.step_start.t);
        tally.close(fold, c, folded)
    });
    open.collect()
}

/// Answers the newest question waiting until `ended`, abandoning a fork that is superseded or no longer awaited.
fn answer(s: &Scenario, questions: &Receiver<Question>, ended: &AtomicBool) {
    let mut next = None;
    while let Some(first) = next.take().or_else(|| questions.recv().ok()) {
        let Question { plan, edits, reply } = questions.try_iter().last().unwrap_or(first);
        if ended.load(Relaxed) {
            break;
        }
        let mut twin = twin(s, plan.0.clone());
        let fork = edits.iter().try_for_each(|edit| twin.apply(edit)).and_then(|()| twin.fork());
        let answered = fork.map(|fork| {
            let (cancel, mut answer) = (AtomicBool::new(false), None);
            let between = || {
                next = questions.try_iter().last().or_else(|| next.take());
                cancel.store(next.is_some() || reply.is_closed(), Relaxed);
            };
            grow(fork, &s.constraints, &cancel, false, between, |whole| answer = Some(whole));
            answer
        });
        // `None`: the fork was abandoned.
        if let Some(answered) = answered.transpose() {
            let _ = reply.send(answered);
        }
    }
}

/// Ends the question thread when the twin thread's work ends, by panic too: the flag, then a question to wake it.
struct End<'a>(&'a AtomicBool, Sender<Question>, Arc<(Plan, [u8; 32])>);

impl Drop for End<'_> {
    fn drop(&mut self) {
        self.0.store(true, Relaxed);
        let (reply, _) = oneshot::channel();
        let _ = self.1.send(Question { plan: self.2.clone(), edits: vec![], reply });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
    use apsis_core::{force::Segment, propagator::EventFunction};
    use apsis_io::scenario::{Format, parse};
    use apsis_sim::constraint::{Level, Limit};
    use apsis_sim::{run::Detector, schedule::Event, world::SpacecraftId};
    use hifitime::Unit;
    use nalgebra::Vector6;
    use std::sync::Mutex;
    use std::task::{Context, Wake, Waker};

    fn scenario() -> Scenario {
        parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
    }

    #[test]
    fn a_fork_posted_cancelled_publishes_nothing() {
        let s = scenario();
        let twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
        let (forks, drained) = channel();
        let cancelled = Arc::new(AtomicBool::new(true));
        let provenance = twin.fork().expect("forks").provenance();
        let refused = Box::new(empty(provenance));
        forks.send((fork(&twin), cancelled.clone())).expect("open");
        forks.send((Err(refused), cancelled)).expect("open");
        drop(forks);
        let (out, published) = watch::channel(Parts::default());
        predict(drained, &[], &out);
        assert!(published.borrow().is_empty());
    }

    #[test]
    fn a_fork_with_its_flag_clear_publishes_its_prediction() {
        let s = scenario();
        let twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
        let (branch, (forks, drained)) = (twin.fork().expect("forks"), channel());
        let provenance = branch.provenance();
        forks.send((Ok(branch), Arc::default())).expect("open");
        drop(forks);
        let (out, published) = watch::channel(Parts::default());
        predict(drained, &[], &out);
        let parts = published.borrow();
        let end = parts.last().expect("published");
        assert_eq!((end.provenance, &end.stop), (provenance, &Some(Ok(()))));
    }

    /// The prediction of `s`'s fork after `inputs`, under `constraint`.
    fn constrained(s: &Scenario, inputs: &[Input], constraint: Constraint) -> Prediction {
        let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
        for i in inputs {
            twin.apply(i).expect("accepted");
        }
        let (fork, mut whole) = (twin.fork().expect("forks"), None);
        grow(fork, &[constraint], &AtomicBool::new(false), false, || (), |p| whole = Some(p));
        whole.expect("published")
    }

    fn band(level: Level, max: f64) -> Constraint {
        let limit = Limit::Band(level, f64::NEG_INFINITY, max);
        Constraint { spacecraft: SpacecraftId(0), limit }
    }

    #[test]
    fn a_refused_constraint_publishes_only_the_refusal() {
        let itself = band(Level::Range(SpacecraftId(0)), 1.0);
        let p = constrained(&scenario(), &[], itself);
        assert_eq!(p.stop, Some(Err(RunError::InvalidPlan)));
        assert!(p.samples.is_empty() && p.violations.is_empty() && p.least.is_empty());
    }

    #[test]
    fn a_run_that_fails_mid_way_lists_no_open_violation_and_no_margin() {
        let s = scenario();
        let epoch = s.plan.world.state().spacecraft[0].orbit.epoch + 5000 * Unit::Second;
        // A speed whose square overflows: the run cannot go on past the maneuver.
        let delta_v = [1e200, 0.0, 0.0].into();
        let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
        let wild = Input::Schedule(Event::Maneuver(SpacecraftId(0), m));
        // Broken from the start: |r| - 0 is over 0 m.
        let p = constrained(&s, &[wild], band(Level::Altitude(1.0), 0.0));
        assert!(matches!(p.stop, Some(Err(_))) && !p.samples.is_empty(), "{:?}", p.stop);
        assert!(p.violations.is_empty() && p.least.is_empty() && p.last.is_none());
    }

    #[test]
    fn a_plan_without_a_fork_still_cancels_the_running_one() {
        let s = scenario();
        let twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
        let (forks, queued) = channel();
        let mut running = Arc::<AtomicBool>::default();
        let old = running.clone();
        let provenance = twin.fork().expect("forks").provenance();
        let stop = Some(Err(RunError::InvalidPlan));
        post(&mut running, Err(Box::new(Prediction { stop, ..empty(provenance) })), &forks);
        let (queued, _) = queued.try_recv().expect("queued");
        let told = queued.err().and_then(|part| part.stop);
        assert!(old.load(Relaxed) && told == Some(Err(RunError::InvalidPlan)));
    }

    #[test]
    fn a_new_fork_cancels_the_old_flag_and_runs_under_its_own() {
        let s = scenario();
        let twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
        let (forks, queued) = channel();
        let mut running = Arc::<AtomicBool>::default();
        let old = running.clone();
        post(&mut running, fork(&twin), &forks);
        let (_, flag) = queued.try_recv().expect("queued");
        assert!(old.load(Relaxed) && !flag.load(Relaxed) && Arc::ptr_eq(&flag, &running));
    }

    #[test]
    fn of_two_posted_forks_with_the_first_cancelled_only_the_second_is_published() {
        let s = scenario();
        let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
        let (forks, drained) = channel();
        let mut running = Arc::<AtomicBool>::default();
        post(&mut running, fork(&twin), &forks);
        twin.apply(&Input::Cancel(s.plan.schedule.events()[0])).expect("accepted");
        let second = twin.fork().expect("forks");
        let provenance = second.provenance();
        post(&mut running, Ok(second), &forks);
        drop(forks);
        let (out, published) = watch::channel(Parts::default());
        predict(drained, &[], &out);
        assert_eq!(published.borrow().last().map(|p| p.provenance), Some(provenance));
    }

    struct FailsAfter(usize);

    impl Write for FailsAfter {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0 = self.0.checked_sub(bytes.len()).ok_or(std::io::ErrorKind::StorageFull)?;
            Ok(bytes.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn a_record_failure_cancels_the_running_fork() {
        let s = scenario();
        let (forks, queued) = channel();
        let (inputs, taken) = mpsc::channel(1);
        inputs.blocking_send((Input::Cancel(s.plan.schedule.events()[0]), None)).expect("open");
        let (out, _) = watch::channel(Arc::new((s.plan.clone(), [0; 32])));
        // The header is 42 bytes; the first frame does not fit.
        let ended = serve(&s, FailsAfter(42), taken, &forks, &out);
        assert!(matches!(ended, Err(SnapshotError::Io(_))));
        let (_, flag) = queued.try_recv().expect("the starting plan's fork");
        assert!(flag.load(Relaxed));
    }

    /// Woken by the reply, on the sending thread: notes whether the estimate was already out.
    struct OnReply(watch::Receiver<Arc<(Plan, [u8; 32])>>, AtomicBool);

    impl Wake for OnReply {
        fn wake(self: Arc<Self>) {
            self.1.store(self.0.has_changed().expect("open"), Relaxed);
        }
    }

    #[test]
    fn the_estimate_is_published_before_the_reply_is_sent() {
        let s = scenario();
        let (out, estimate) = watch::channel(Arc::new((s.plan.clone(), [0; 32])));
        let seen = Arc::new(OnReply(estimate, AtomicBool::new(false)));
        let (reply, mut answer) = oneshot::channel();
        let waker = Waker::from(seen.clone());
        assert!(
            std::pin::Pin::new(&mut answer).poll(&mut Context::from_waker(&waker)).is_pending()
        );
        let (inputs, taken) = mpsc::channel(1);
        let input = Input::Cancel(s.plan.schedule.events()[0]);
        inputs.blocking_send((input, Some(reply))).expect("open");
        drop(inputs);
        serve(&s, std::io::sink(), taken, &channel().0, &out).expect("recorded");
        assert!(seen.1.load(Relaxed));
    }

    /// Sends its question the first time a run evaluates it.
    struct Asks(Mutex<Option<(Sender<Question>, Question)>>);

    impl EventFunction for Asks {
        fn value(&self, _: &Segment, _: f64, _: &Vector6<f64>) -> f64 {
            if let Some((questions, newer)) = self.0.lock().expect("sole user").take() {
                questions.send(newer).expect("open");
            }
            1.0
        }
    }

    #[test]
    fn a_newer_question_abandons_the_fork_it_supersedes() {
        let mut s = scenario();
        let (questions, asked) = channel();
        let plan = Arc::new((s.plan.clone(), [0; 32]));
        let ask = || {
            let (reply, answered) = oneshot::channel();
            (Question { plan: plan.clone(), edits: vec![], reply }, answered)
        };
        let ((older, mut superseded), (newer, mut answered)) = (ask(), ask());
        let function = Box::new(Asks(Mutex::new(Some((questions.clone(), newer)))));
        s.detectors = vec![vec![Detector { id: 0, function }]];
        questions.send(older).expect("open");
        drop(questions);
        answer(&s, &asked, &AtomicBool::new(false));
        assert_eq!(superseded.try_recv().err(), Some(oneshot::error::TryRecvError::Closed));
        assert!(answered.try_recv().is_ok_and(|p| p.is_ok()));
    }
}

/// Opens drafts on a session; the default belongs to no session and its drafts are never answered.
#[derive(Clone, Default)]
pub struct Drafts(());

impl Drafts {
    pub fn open(&self) -> Draft {
        unimplemented!()
    }
}

/// One edit against the session's current plan; dropping it discards the draft.
pub struct Draft {
    pub drafted: watch::Receiver<Option<Arc<Drafted>>>,
}

impl Draft {
    pub fn set(&self, edit: Edit) {
        unimplemented!()
    }
}

pub struct Drafted {
    pub edit: Edit,
    pub on: Arc<(Plan, [u8; 32])>,
    pub plan: Arc<Plan>,
    pub outcome: Result<Parts, RunError>,
}
