//! A twin session (ADR 0040): a std twin thread works on the scenario and its [`Twin`], a predictor thread scoped on
//! it drains one fork at a time, publishing it in parts (ADR 0057); each input is recorded with its plan's digest
//! before anything is published.
//! Each [`Draft`] has a scoped thread of its own, which the twin thread and the record never see.

use apsis_io::{scenario::Scenario, session::Recorder};
use apsis_sim::branch::{Branch, Origin, Provenance};
use apsis_sim::constraint::{Constraint, Fold, Limit, Violation, margin};
use apsis_sim::run::{Plan, Run, RunError, StateEvent};
use apsis_sim::schedule::Outcome;
use apsis_sim::snapshot::{SnapshotError, digest};
use apsis_sim::subsystem::Change;
use apsis_sim::{
    twin::{Edit, Input, Twin},
    world::WorldState,
};
use hifitime::{Duration, Epoch, TimeScale};
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::{fs::File, io::Write};
use tokio::runtime::{Builder, Runtime};
use tokio::select;
use tokio::sync::{mpsc, oneshot, watch};

/// Inputs the channel holds before a sender waits for room.
pub const CAPACITY: usize = 1024;

/// Where the twin answers an input: the digest of the new plan, or why it was refused.
pub type Reply = oneshot::Sender<Result<[u8; 32], RunError>>;

/// The parts of one prediction published so far, in order; empty before the first.
pub type Parts = Arc<[Arc<Prediction>]>;

/// A plan's fork, or the one part that says why it has none.
type Fork<'a> = Result<Branch<'a>, Box<Prediction>>;

/// A plan and its digest.
type Planned = Arc<(Plan, [u8; 32])>;

/// The other ends of a [`Draft`]'s channels.
type Opened = (watch::Receiver<Option<Edit>>, watch::Sender<Option<Arc<Drafted>>>);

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
    /// never open. A run that fails before the plan's second sample has the bands broken at the first. Not sent over
    /// the wire yet.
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

/// Opens drafts on a session; the default belongs to no session and its drafts are never answered.
#[derive(Clone, Default)]
pub struct Drafts(Option<mpsc::UnboundedSender<Opened>>);

impl Drafts {
    /// A draft without an edit yet.
    #[must_use]
    pub fn open(&self) -> Draft {
        let ((edits, taken), (out, drafted)) = (watch::channel(None), watch::channel(None));
        if let Some(session) = &self.0 {
            // An ended session drops `out`, which closes `drafted`.
            let _ = session.send((taken, out));
        }
        Draft { edits, drafted }
    }
}

/// One edit against the session's current plan; dropping it discards the draft.
pub struct Draft {
    edits: watch::Sender<Option<Edit>>,
    /// The latest answer as far as it has got, `None` before the first; predicted again on each new plan. Closed once
    /// the draft or the session has ended.
    pub drafted: watch::Receiver<Option<Arc<Drafted>>>,
}

impl Draft {
    /// Replaces the whole edit; the prediction of the one before ends after the sample under way.
    pub fn set(&self, edit: Edit) {
        self.edits.send_replace(Some(edit));
    }
}

/// What a plan would predict after an edit.
pub struct Drafted {
    /// The edit answered.
    pub edit: Edit,
    /// The session's plan it is applied to, and that plan's digest.
    pub on: Arc<(Plan, [u8; 32])>,
    /// The edited plan, or `on`'s when the edit is refused.
    pub plan: Arc<Plan>,
    /// The parts so far, without covariance, from the last sample before the edit on, up to which `on`'s prediction
    /// holds; or why [`Twin::apply`] refuses the edit.
    pub outcome: Result<Parts, RunError>,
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
    /// Edits predicted beside the session's plan; they are no readers of `prediction`.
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
    let (drafts, mut opened) = mpsc::unbounded_channel();
    let mut plans = estimate.clone();
    let scenario = Arc::new(scenario);
    let shared = scenario.clone();
    let thread = thread::spawn(move || {
        let (forks, drained) = channel::<(Fork, Arc<AtomicBool>)>();
        let (s, reached) = (&*shared, &Mutex::default());
        let runtime = &Builder::new_current_thread().build().expect("no driver to fail");
        thread::scope(move |scope| {
            scope.spawn(move || predict(drained, &s.constraints, reached, &prediction_out));
            scope.spawn(move || {
                // `serve`'s end closes `plans`, by panic too; first, so that no stream of handles outlasts it.
                while let Some(handle) = runtime.block_on(async {
                    select! {
                        biased;
                        () = async { while plans.changed().await.is_ok() {} } => None,
                        handle = opened.recv() => handle,
                    }
                }) {
                    let plans = plans.clone();
                    scope.spawn(move || draft(s, reached, plans, handle, runtime));
                }
            });
            serve(s, record, taken, &forks, &estimate_out)
        })
    });
    Session { inputs, estimate, prediction, drafts: Drafts(Some(drafts)), thread, scenario }
}

/// The twin thread's work: takes inputs until they end, recording each, and cancels the running fork if it fails.
fn serve<'a, W: Write>(
    s: &'a Scenario,
    record: W,
    mut taken: mpsc::Receiver<(Input, Option<Reply>)>,
    forks: &Sender<(Fork<'a>, Arc<AtomicBool>)>,
    estimate_out: &watch::Sender<Planned>,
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

/// Drains each fork in order, publishing its parts until the twin cancels it for a newer plan; `reached` holds the
/// latest plan's fork and one at the end of each part, for the drafts.
fn predict<'a>(
    forks: Receiver<(Fork<'a>, Arc<AtomicBool>)>,
    constraints: &'a [Constraint],
    reached: &Mutex<Vec<Branch<'a>>>,
    out: &watch::Sender<Parts>,
) {
    for (fork, cancel) in forks {
        let mut parts = vec![];
        let mut publish = |part| {
            parts.push(Arc::new(part));
            out.send_replace(parts.as_slice().into());
        };
        match fork {
            Ok(mut branch) => {
                branch.constrain(constraints);
                *reached.lock().expect("no holder panics") = vec![branch.clone()];
                let stale = || out.is_closed() || cancel.load(Relaxed);
                grow(branch.provenance(), branch, constraints, stale, |part, run| {
                    let fork = run.and_then(Run::fork);
                    reached.lock().expect("no holder panics").extend(fork);
                    publish(part);
                });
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

/// Drains `branch`, which has `constraints`, calling `publish` with each part and the run at its end, `None` for the
/// last part; once `stale`, asked before each sample, no part follows.
fn grow<'a>(
    provenance: Provenance,
    branch: Branch<'a>,
    constraints: &[Constraint],
    stale: impl Fn() -> bool,
    mut publish: impl FnMut(Prediction, Option<&Run<'a>>),
) {
    let (mut part, mut out) = (empty(provenance), 0);
    let stop = (|| {
        let mut run = branch.start()?;
        // For a run that fails before its next sample. No step is folded yet at the plan's first.
        let at = run.checkpoint();
        part.open = if at.next_sample == 1 {
            broken(&at.world, constraints)
        } else {
            open(&run, constraints)
        };
        let mut sampled = None;
        // Not `Run::cancel_on`: the forks of `run` would borrow the flag.
        while let Some(world) = if stale() { Err(RunError::Cancelled) } else { run.next_sample() }?
        {
            sampled = Some(world.spacecraft[0].orbit.epoch);
            part.samples.push(world.clone());
            part.events.extend_from_slice(run.events());
            part.violations.extend_from_slice(run.violations());
            // Now, not when the part closes: after an error the run is past what it has delivered.
            part.open = open(&run, constraints);
            part.changes.extend_from_slice(run.changes());
            part.outcomes.get_or_insert_default().extend_from_slice(run.outcomes());
            // ADR 0057: the grain.
            if part.samples.len() >= (out / 32).clamp(1, 1024) {
                part.least = run.least();
                out += part.samples.len();
                let next = Prediction { open: part.open.clone(), ..empty(provenance) };
                publish(std::mem::replace(&mut part, next), Some(&run));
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
        publish(part, None);
    }
}

/// The bands of `constraints` that `world`, a plan's first sample, is outside of.
fn broken(world: &WorldState, constraints: &[Constraint]) -> Vec<Violation> {
    let at = world.spacecraft[0].orbit.epoch;
    let bands = constraints.iter().enumerate().filter_map(|(constraint, k)| {
        let Limit::Band(level, min, max) = &k.limit else { return None };
        let worst = margin(level, *min, *max, k.spacecraft, world).filter(|&g| g < 0.0)?;
        Some(Violation { constraint, start: None, end: None, worst, at })
    });
    bands.collect()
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

/// Answers the newest edit of one draft on the newest plan, until the handle or the session ends.
fn draft<'a>(
    s: &'a Scenario,
    reached: &Mutex<Vec<Branch<'a>>>,
    mut plans: watch::Receiver<Planned>,
    (mut edits, out): Opened,
    runtime: &Runtime,
) {
    let mut kept = None;
    // The session's end first, then the handle's: neither a stream of edits nor one of plans outlasts them.
    while runtime
        .block_on(async {
            select! { biased; plan = plans.changed() => plan, edit = edits.changed() => edit }
        })
        .is_ok()
        && edits.has_changed().is_ok()
    {
        let Some(edit) = edits.borrow_and_update().clone() else { continue };
        let on = plans.borrow_and_update().clone();
        let stale =
            || !matches!((edits.has_changed(), plans.has_changed()), (Ok(false), Ok(false)));
        let mut edited = twin(s, on.0.clone());
        let branch = edited
            .apply(&Input::Edit(edit.clone()))
            .and_then(|()| fork_before(s, reached, &mut kept, (&on.0, &edited), &edit, stale));
        let plan = Arc::new(edited.plan().clone());
        let publish = |outcome| {
            let (edit, on, plan) = (edit.clone(), on.clone(), plan.clone());
            out.send_replace(Some(Arc::new(Drafted { edit, on, plan, outcome })));
        };
        match branch {
            Ok((provenance, branch)) => {
                let mut parts = vec![];
                grow(provenance, branch, &s.constraints, stale, |part, _| {
                    parts.push(Arc::new(part));
                    publish(Ok(parts.as_slice().into()));
                });
            }
            Err(refused) => publish(Err(refused)),
        }
    }
}

/// `edited`, which is `plan` after `edit`, from `plan`'s last sample before the edit on, without covariance. That fork
/// is taken or run to from the last one before the edit in `reached` or `kept`, then kept. If `plan` has no fork, it
/// is `edited`'s.
fn fork_before<'a>(
    s: &'a Scenario,
    reached: &Mutex<Vec<Branch<'a>>>,
    kept: &mut Option<(Origin, Branch<'a>)>,
    (plan, edited): (&Plan, &Twin<'a>),
    edit: &Edit,
    stale: impl Fn() -> bool,
) -> Result<(Provenance, Branch<'a>), RunError> {
    let first = |twin: &Twin<'a>| {
        let mut branch = twin.fork()?;
        branch.constrain(&s.constraints);
        Ok::<_, RunError>((branch.provenance().origin, branch))
    };
    let Ok(start) = first(&twin(s, plan.clone())) else {
        let (_, mut branch) = first(edited)?;
        branch.without_covariance();
        return Ok((branch.provenance(), branch));
    };
    let epochs =
        edit.remove.iter().chain(&edit.add).map(|e| e.epoch().to_time_scale(TimeScale::ET));
    // By duration: `Epoch`'s own order ties some epochs 1 ns apart.
    let from = epochs.min_by_key(|e| e.duration).unwrap_or(start.1.plan().end);
    let usable = |o: Origin| o.plan == start.0.plan && o.fork < Some(from);
    let reached = reached.lock().expect("no holder panics");
    let nearest = reached.iter().rfind(|b| usable(b.provenance().origin)).cloned();
    drop(reached);
    let forks = nearest.map(|b| (b.provenance().origin, b)).into_iter().chain(kept.take());
    let nearest = forks.filter(|f| usable(f.0)).max_by_key(|f| f.0.fork);
    let (origin, mut before) = nearest.unwrap_or(start);
    before.without_covariance();
    let mut fork = advance(before, from, stale);
    // The session's plan, not the one without covariance.
    let origin = Origin { fork: fork.provenance().origin.fork, ..origin };
    *kept = Some((origin, fork.clone()));
    fork.edit(edit)?;
    Ok((Provenance { origin, until: fork.provenance().until }, fork))
}

/// The fork of `branch` at its last sample before `from`, or before the error of a plan that fails earlier, or where
/// it is once `stale`.
fn advance(branch: Branch<'_>, from: Epoch, stale: impl Fn() -> bool) -> Branch<'_> {
    let output = branch.plan().output;
    // The fork `most` samples on at the furthest, or how many came before an error.
    let ahead = |most: usize| {
        let mut run = branch.clone().start().map_err(|_| 0_usize)?;
        for taken in 0..most {
            if stale() || run.origin().fork.is_none_or(|at| from - at <= output) {
                break;
            }
            run.next_sample().map_err(|_| taken)?;
        }
        run.fork().ok_or(0)
    };
    // A run that has failed is past its last sample: a second one stops there. A run that cannot start has no sample.
    ahead(usize::MAX).or_else(&ahead).unwrap_or(branch)
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
    use apsis_io::scenario::{Format, parse};
    use apsis_sim::constraint::{Level, Limit};
    use apsis_sim::{schedule::Event, world::SpacecraftId};
    use hifitime::Unit;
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
        predict(drained, &[], &Mutex::default(), &out);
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
        predict(drained, &[], &Mutex::default(), &out);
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
        let (constraints, mut parts) = ([constraint], vec![]);
        let mut fork = twin.fork().expect("forks");
        fork.constrain(&constraints);
        grow(fork.provenance(), fork, &constraints, || false, |part, _| parts.push(part));
        let mut whole = parts.pop().expect("published");
        whole.samples.splice(0..0, parts.iter().flat_map(|p| p.samples.clone()));
        whole.violations.splice(0..0, parts.iter().flat_map(|p| p.violations.clone()));
        whole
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
        predict(drained, &[], &Mutex::default(), &out);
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

    /// What the predictor has reached at the end of `plan`.
    fn reached(s: &Scenario, plan: Plan) -> Mutex<Vec<Branch<'_>>> {
        let (forks, drained) = channel();
        forks.send((fork(&twin(s, plan)), Arc::default())).expect("open");
        drop(forks);
        let (reached, (out, _reader)) = (Mutex::default(), watch::channel(Parts::default()));
        predict(drained, &[], &reached, &out);
        reached
    }

    #[test]
    fn a_draft_starts_from_the_nearest_known_fork_before_its_edit() {
        let s = scenario();
        let (reached, mut kept) = (reached(&s, s.plan.clone()), None);
        let filed = s.plan.schedule.events()[0];
        let edit = Edit { remove: vec![filed], add: vec![] };
        let mut edited = twin(&s, s.plan.clone());
        edited.apply(&Input::Edit(edit.clone())).expect("accepted");
        // Samples from the fork to the edit; a stale draft runs no further than the fork it found.
        let mut before = |reached: &Mutex<_>, stale: bool| {
            let found = fork_before(&s, reached, &mut kept, (&s.plan, &edited), &edit, || stale);
            let at = found.expect("forks").0.origin.fork.expect("sampled");
            (filed.epoch() - at).to_seconds() / s.plan.output.to_seconds()
        };
        // 360 samples precede the edit: a part there holds 1/32 of them, 11.
        let found = before(&reached, true);
        assert!(found > 1.0 && found <= 12.0, "{found}");
        // Run to the last sample before the edit, then kept there.
        for last in [before(&reached, false), before(&Mutex::default(), true)] {
            assert!(last > 0.0 && last <= 1.0, "{last}");
        }
    }

    #[test]
    fn a_plan_that_fails_before_the_edit_forks_at_its_last_sample_whatever_is_reached() {
        let s = scenario();
        let filed = s.plan.schedule.events()[0];
        let epoch = s.plan.world.state().spacecraft[0].orbit.epoch + 5000 * Unit::Second;
        // A speed whose square overflows: the run cannot go on past the maneuver.
        let delta_v = [1e200, 0.0, 0.0].into();
        let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
        let mut wild = twin(&s, s.plan.clone());
        wild.apply(&Input::Schedule(Event::Maneuver(SpacecraftId(0), m))).expect("accepted");
        let plan = wild.plan().clone();
        let mut plain = Run::new(plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid");
        let mut last = None;
        let error = loop {
            match plain.next_sample() {
                Ok(world) => last = world.map(|w| w.spacecraft[0].orbit.epoch),
                Err(error) => break error,
            }
        };
        let edit = Edit { remove: vec![filed], add: vec![] };
        wild.apply(&Input::Edit(edit.clone())).expect("accepted");
        let known = reached(&s, plan.clone());
        assert!(known.lock().expect("no holder panics").len() > 1);
        for reached in [&known, &Mutex::default()] {
            let found = fork_before(&s, reached, &mut None, (&plan, &wild), &edit, || false);
            let ((provenance, branch), mut parts) = (found.expect("forks"), vec![]);
            assert_eq!((provenance.origin.fork, provenance.until.is_some()), (last, true));
            grow(provenance, branch, &[], || false, |part, _| parts.push(part));
            let [part] = &parts[..] else { panic!("{} parts", parts.len()) };
            assert_eq!(part.samples, vec![]);
            assert_eq!(part.stop.as_ref().and_then(|s| s.as_ref().err()), Some(&error));
        }
    }

    #[test]
    fn an_ended_session_or_a_dropped_handle_leaves_a_waiting_edit_unanswered() {
        let s = scenario();
        let runtime = Builder::new_current_thread().build().expect("builds");
        for session_ends in [true, false] {
            let (session, plans) = watch::channel(Arc::new((s.plan.clone(), [0; 32])));
            let ((edits, taken), (out, drafted)) = (watch::channel(None), watch::channel(None));
            // The filed burn twice, so refused: one more round, which a client's next edit would find, would answer.
            let remove = s.plan.schedule.events().repeat(2);
            edits.send_replace(Some(Edit { remove, add: vec![] }));
            if session_ends {
                drop(session);
            } else {
                drop(edits);
            }
            draft(&s, &Mutex::default(), plans, (taken, out), &runtime);
            assert!(drafted.borrow().is_none(), "session ends: {session_ends}");
        }
    }
}
