//! Drafts in a session (ADR 0057, "Amendment: the live session", item 3). Every expected value is a plain [`Run`] of
//! the plan a [`Twin`] makes with the same edit, and every comparison is of bits (tolerance zero: ADR 0057, item 3).
//! No test waits on a clock: it waits on `drafted`, or holds a run at a detector.
//!
//! Assumed, where the ADR does not say:
//! - A draft's fork is the last sample strictly before the edit's earliest epoch, and `provenance.until` is that epoch.
//! - A draft's parts are counted from its own fork: the first holds one sample.
//! - `Drafted::plan` is the edited plan with or without its covariance.
//! - An empty edit is answered with a tail of the plan's prediction, from a fork of the implementation's choice.
//! - Every accepted input, a `Cancel` too, has each draft predicted again.
//! - Dropping a handle ends its thread after the sample under way, and the thread's end closes `drafted`, for a clone
//!   of the receiver too.
//! - `set` after the session's end does nothing.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Control, ControlState, Law, Sensors, Target, Wheel};
use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::{force::Segment, propagator::EventFunction};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_net::session::{Draft, Drafted, Drafts, Parts, Session, spawn};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation};
use apsis_sim::optimise::Element;
use apsis_sim::run::{Detector, Plan, Run, RunError, StateEvent};
use apsis_sim::schedule::{Event, Outcome};
use apsis_sim::snapshot::digest;
use apsis_sim::subsystem::Change;
use apsis_sim::{branch::BranchError, twin::*, world::*};
use hifitime::{Duration, Epoch, TimeScale, Unit};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3, Vector6};
use std::sync::atomic::{AtomicIsize, AtomicUsize, Ordering::SeqCst};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::{fs::File, sync::Arc, sync::Mutex};
use tokio::sync::{oneshot, watch};

const ID: SpacecraftId = SpacecraftId(0);

fn load(toml: &str) -> Scenario {
    parse(toml, Format::Toml).expect("valid")
}

fn scenario() -> Scenario {
    load(include_str!("../../../scenarios/leo-24h.toml"))
}

/// The start in ET, as the run counts: a sum from it is a sample's epoch.
fn start(s: &Scenario) -> Epoch {
    s.plan.world.state().spacecraft[0].orbit.epoch.to_time_scale(TimeScale::ET)
}

/// The equator crossings.
struct Node;

impl EventFunction for Node {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[2]
    }
}

fn node() -> Detector {
    Detector { id: 0, function: Box::new(Node) }
}

/// `leo-24h` with the equator crossings and a semi-major axis ceiling that its burn at 6 h breaks.
fn watched() -> Scenario {
    let level = Level::Element(Element::SemiMajorAxis, 3.986_004_418e14);
    let limit = Limit::Band(level, f64::NEG_INFINITY, 6_886_000.0);
    let constraints = vec![Constraint { spacecraft: ID, limit }];
    Scenario { constraints, detectors: vec![vec![node()]], ..scenario() }
}

fn covariance() -> Covariance {
    Covariance::new(&Matrix6::identity()).expect("positive definite")
}

/// [`watched`] with a covariance in its plan.
fn uncertain() -> Scenario {
    let mut s = watched();
    s.plan.world.spacecraft_mut(ID).expect("one craft").covariance = Some(covariance());
    s
}

/// An impulse along the velocity, `after` the start of `leo-24h`, m/s.
fn impulse(after: Duration, dv: f64) -> Event {
    let epoch = start(&scenario()) + after;
    let m = ImpulsiveManeuver { epoch, delta_v: [0.0, dv, 0.0].into(), axes: Axes::Rtn };
    Event::Maneuver(ID, m)
}

/// The burn `leo-24h` files, at 6 h.
fn filed() -> Event {
    scenario().plan.schedule.events()[0]
}

fn edit(remove: &[Event], add: &[Event]) -> Edit {
    Edit { remove: remove.to_vec(), add: add.to_vec() }
}

/// An edit that adds one impulse.
fn add(after: Duration, dv: f64) -> Edit {
    edit(&[], &[impulse(after, dv)])
}

/// The filed burn made 4 m/s.
fn resized() -> Edit {
    edit(&[filed()], &[impulse(6 * Unit::Hour, 4.0)])
}

fn earliest(e: &Edit) -> Epoch {
    e.remove.iter().chain(&e.add).map(Event::epoch).min().expect("an event")
}

fn twin(s: &Scenario) -> Twin<'_> {
    Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise)
        .with_environment(&s.environment)
}

/// The plan of `s` after `inputs`.
fn committed(s: &Scenario, inputs: &[Input]) -> Plan {
    let mut twin = twin(s);
    for input in inputs {
        twin.apply(input).expect("accepted");
    }
    twin.plan().clone()
}

/// Why the twin refuses the last of `inputs`.
fn refusal(s: &Scenario, inputs: &[Input]) -> RunError {
    let (last, before) = inputs.split_last().expect("inputs");
    let mut twin = twin(s);
    for input in before {
        twin.apply(input).expect("accepted");
    }
    twin.apply(last).expect_err("refused")
}

/// The digest of `plan` without its covariances.
fn bare(plan: &Plan) -> [u8; 32] {
    let mut plan = plan.clone();
    for id in (0..).map(SpacecraftId).take(plan.world.state().spacecraft.len()) {
        plan.world.spacecraft_mut(id).expect("known").covariance = None;
    }
    digest(&plan, &()).expect("serialises")
}

/// What a run delivers, from one of its samples on.
#[derive(Debug, Default)]
struct Tail {
    samples: Vec<WorldState>,
    events: Vec<StateEvent>,
    violations: Vec<Violation>,
    changes: Vec<Change>,
    outcomes: Vec<Outcome>,
    least: Vec<Option<(f64, Epoch)>>,
    last: Option<WorldState>,
}

impl Tail {
    fn told(&mut self, run: &Run) {
        self.events.extend_from_slice(run.events());
        self.violations.extend_from_slice(run.violations());
        self.changes.extend_from_slice(run.changes());
        self.outcomes.extend_from_slice(run.outcomes());
    }
}

/// The plain run of `plan` under the models of `s`: its last sample before `from` and what it delivers after.
fn plain(s: &Scenario, plan: Plan, from: Epoch) -> (Option<Epoch>, Tail) {
    let (f, d, p) = (&s.forces, &s.detectors, &s.pairs);
    let mut run = Run::with_subsystems(plan, f, d, p, &s.environment, None).expect("valid");
    run.constrain(&s.constraints).expect("accepted");
    let (mut fork, mut sampled, mut tail) = (None, None, Tail::default());
    while let Some(world) = run.next_sample().expect("runs").cloned() {
        let epoch = world.spacecraft[0].orbit.epoch;
        sampled = Some(epoch);
        if epoch < from {
            fork = sampled;
        } else {
            tail.samples.push(world);
            tail.told(&run);
        }
    }
    tail.told(&run);
    tail.least = run.least();
    let end = run.world().state();
    tail.last = (Some(end.spacecraft[0].orbit.epoch) != sampled).then(|| end.clone());
    (fork, tail)
}

fn parts(d: &Drafted) -> &Parts {
    d.outcome.as_ref().expect("not refused")
}

/// The parts of a finished draft as one.
fn joined(d: &Drafted) -> Tail {
    let (end, before) = parts(d).split_last().expect("parts");
    assert!(before.iter().all(|p| p.stop.is_none() && p.last.is_none()));
    assert_eq!(end.stop, Some(Ok(())));
    let all = || parts(d).iter();
    Tail {
        samples: all().flat_map(|p| p.samples.clone()).collect(),
        events: all().flat_map(|p| p.events.clone()).collect(),
        violations: all().flat_map(|p| p.violations.clone()).collect(),
        changes: all().flat_map(|p| p.changes.clone()).collect(),
        outcomes: all().flat_map(|p| p.outcomes.clone().expect("of a run")).collect(),
        least: end.least.clone(),
        last: end.last.clone(),
    }
}

fn assert_tail(got: &Tail, want: &Tail) {
    assert_eq!(got.samples.len(), want.samples.len());
    for (k, (got, want)) in got.samples.iter().zip(&want.samples).enumerate() {
        assert_eq!(got, want, "sample {k}");
    }
    assert_eq!((&got.events, &got.violations), (&want.events, &want.violations));
    assert_eq!((&got.changes, &got.outcomes), (&want.changes, &want.outcomes));
    assert_eq!((&got.least, &got.last), (&want.least, &want.last));
}

/// Checks a finished draft against the plain run of `plan`, from the fork before its edit; returns that run.
fn assert_draft(d: &Drafted, s: &Scenario, plan: &Plan) -> Tail {
    let from = earliest(&d.edit);
    let (fork, mut want) = plain(s, plan.clone(), from);
    // The commit keeps a covariance, an estimate's too; a draft has none (ADR 0057, item 3). Nothing else differs.
    for world in want.samples.iter_mut().chain(&mut want.last) {
        world.spacecraft.iter_mut().for_each(|c| c.covariance = None);
    }
    assert_ne!(want.samples.len(), 0);
    for part in parts(d).iter() {
        assert_eq!((part.provenance.origin.fork, part.provenance.until), (fork, Some(from)));
    }
    assert_eq!(bare(&d.plan), bare(plan));
    assert_tail(&joined(d), &want);
    want
}

fn block_on<T>(future: impl Future<Output = T>) -> T {
    tokio::runtime::Builder::new_current_thread().build().expect("builds").block_on(future)
}

/// The first finished answer that `wanted` accepts: a refusal, or parts up to the one with `stop`.
fn settled(draft: &mut Draft, wanted: impl Fn(&Drafted) -> bool) -> Arc<Drafted> {
    let done = |d: &Drafted| {
        d.outcome.as_ref().map_or(true, |p| p.last().is_some_and(|p| p.stop.is_some()))
    };
    let found = draft.drafted.wait_for(|d| d.as_ref().is_some_and(|d| wanted(d) && done(d)));
    block_on(found).expect("the draft lives").clone().expect("answered")
}

/// The finished answer to `e`.
fn answer(draft: &mut Draft, e: &Edit) -> Arc<Drafted> {
    draft.set(e.clone());
    settled(draft, |d| d.edit == *e)
}

/// Waits until the draft's thread is gone.
fn closed(mut drafted: watch::Receiver<Option<Arc<Drafted>>>) {
    block_on(async { while drafted.changed().await.is_ok() {} });
}

fn open(s: Scenario) -> Session {
    spawn(s, File::create("/dev/null").expect("opens"))
}

fn send(session: &Session, input: Input) {
    let (reply, outcome) = oneshot::channel();
    session.inputs.blocking_send((input, Some(reply))).expect("session runs");
    outcome.blocking_recv().expect("answered").expect("accepted");
}

/// Waits until the prediction of a session that has had no input is whole.
fn predicted(session: &Session) {
    let mut prediction = session.prediction.clone();
    let whole = |p: &Parts| p.last().is_some_and(|p| p.stop.is_some());
    block_on(prediction.wait_for(whole)).expect("session runs");
}

fn end(session: Session) {
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
}

/// Drafts `e` alone on `s` and checks it against the commit; returns the answer and the plain run.
fn drafted(s: fn() -> Scenario, e: &Edit) -> (Arc<Drafted>, Tail) {
    let session = open(s());
    let got = answer(&mut session.drafts.open(), e);
    assert_eq!(got.on.1, session.estimate.borrow().1);
    let want = assert_draft(&got, &s(), &committed(&s(), &[Input::Edit(e.clone())]));
    end(session);
    (got, want)
}

#[test]
fn a_draft_gives_the_committed_plans_samples_from_the_last_one_before_the_edit() {
    let cases = [
        ("the filed burn replaced", resized()),
        ("on a sample", add(3 * Unit::Hour, 2.0)),
        ("between two samples", add(5 * Unit::Hour + 30 * Unit::Second, 2.0)),
        ("before the second sample", add(30 * Unit::Second, 2.0)),
        ("a removal alone", edit(&[filed()], &[])),
        ("a burn moved later", edit(&[filed()], &[impulse(10 * Unit::Hour, 10.0)])),
        ("at the plan's end", add(scenario().plan.end - start(&scenario()), 2.0)),
    ];
    let session = open(watched());
    let mut reused = session.drafts.clone().open();
    for (name, e) in cases {
        println!("{name}");
        let plan = committed(&watched(), &[Input::Edit(e.clone())]);
        let fresh = answer(&mut session.drafts.open(), &e);
        assert_draft(&fresh, &watched(), &plan);
        // The same handle, set again: the fork it kept does not serve another epoch.
        assert_draft(&answer(&mut reused, &e), &watched(), &plan);
    }
    end(session);
}

#[test]
fn a_draft_grows_in_parts_from_one_sample() {
    let (got, want) = drafted(watched, &resized());
    assert!(!want.events.is_empty() && !want.outcomes.is_empty());
    let parts = parts(&got);
    assert!(parts.len() > 1 && parts[0].samples.len() == 1);
}

#[test]
fn a_violation_begun_before_the_fork_stays_in_the_draft() {
    let (got, want) = drafted(watched, &add(10 * Unit::Hour, -10.0));
    let fork = parts(&got)[0].provenance.origin.fork.expect("forked");
    let [violation] = want.violations[..] else { panic!("{:?}", want.violations) };
    assert!(violation.start.expect("begun") < fork && violation.end.is_some_and(|e| e > fork));
}

#[test]
fn an_edit_that_breaks_a_constraint_shows_its_violation_and_margin() {
    let (_, want) = drafted(watched, &edit(&[filed()], &[impulse(10 * Unit::Hour, 10.0)]));
    assert_eq!(want.violations.len(), 1);
    assert!(matches!(want.least[..], [Some((m, _))] if m < 0.0), "{:?}", want.least);
}

#[test]
fn a_draft_has_no_covariance_and_the_committed_orbits_bits() {
    let e = resized();
    let session = open(uncertain());
    let got = answer(&mut session.drafts.open(), &e);
    end(session);
    let plan = committed(&uncertain(), &[Input::Edit(e.clone())]);
    let (_, want) = plain(&uncertain(), plan, earliest(&e));
    let got = joined(&got);
    assert!(want.samples.iter().all(|w| w.spacecraft[0].covariance.is_some()));
    assert!(got.samples.iter().all(|w| w.spacecraft[0].covariance.is_none()));
    let orbits = |t: &Tail| t.samples.iter().map(|w| w.spacecraft[0].orbit).collect::<Vec<_>>();
    assert_eq!(orbits(&got), orbits(&want));
    assert_eq!((got.violations, got.least), (want.violations, want.least));
}

fn power() -> Scenario {
    load(include_str!("../../../scenarios/leo-power.toml"))
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_draft_with_subsystems_gives_the_committed_levels_and_changes() {
    let command = Event::Command(ID, start(&power()) + Unit::Hour, 1);
    let (_, want) = drafted(power, &edit(&[], &[command]));
    assert!(!want.changes.is_empty() && want.samples[0].spacecraft[0].subsystems.is_some());
}

/// `leo-power`'s orbit for 600 s, its craft turned to the RTN axes by three wheels every 500 ms instead of its
/// subsystems.
fn wheeled() -> Scenario {
    let mut s = power();
    let inertia = Matrix3::from_diagonal(&Vector3::new(100.0, 150.0, 200.0));
    let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
    let control = Control {
        period: 500 * Unit::Millisecond,
        law: Law::Regulator { bandwidth: 0.05, damping: 0.7 },
        target: Target::Rtn(UnitQuaternion::identity()),
        sensors: Sensors { attitude: 1e-5, rate: 1e-6, bias: Vector3::zeros(), seed: 7, stream: 1 },
        wheels: axes.map(|axis| Wheel { axis, inertia: 0.05, torque: 0.2, speed: 628.0 }).to_vec(),
        couples: vec![],
        dump: None,
    };
    let mut config = s.plan.world.config()[0].clone();
    config.subsystems = None;
    config.mass_properties = Some(MassProperties::new(inertia, Matrix3::zeros()).expect("valid"));
    config.control = Some(control);
    let mut state = s.plan.world.state().clone();
    let craft = &mut state.spacecraft[0];
    craft.subsystems = None;
    let orientation = UnitQuaternion::identity();
    craft.attitude = Some(Attitude { orientation, rate: Vector3::zeros() });
    let momentum = [1.0, -0.5, 0.5, 0.0, 0.0, 0.0];
    craft.control = Some(ControlState { momentum, propellant: 0.0, dumping: false });
    s.plan.end = craft.orbit.epoch + 600 * Unit::Second;
    s.plan.output = 10 * Unit::Second;
    s.plan.world = World::new([config].into(), state).expect("parts match");
    s
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_draft_with_a_controller_gives_the_committed_wheels() {
    let epoch = start(&wheeled()) + 305 * Unit::Second;
    let delta_v = [0.0, 1.0, 0.0].into();
    let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Rtn };
    let (_, want) = drafted(wheeled, &edit(&[], &[Event::Maneuver(ID, m)]));
    let momentum = |w: &WorldState| w.spacecraft[0].control.expect("controlled").momentum;
    assert_ne!(momentum(&want.samples[0]), momentum(want.samples.last().expect("samples")));
}

#[test]
fn an_empty_edit_is_answered_with_the_plans_own_samples() {
    let session = open(watched());
    let got = answer(&mut session.drafts.open(), &Edit::default());
    end(session);
    let got = joined(&got);
    let (_, want) = plain(&watched(), watched().plan, start(&watched()));
    assert_ne!(got.samples.len(), 0);
    let skipped = want.samples.len() - got.samples.len();
    assert_eq!(got.samples, want.samples[skipped..]);
    assert_eq!(got.least, want.least);
}

/// Holds the run that makes the evaluation it is armed for, until released.
struct Gate {
    countdown: AtomicIsize,
    evaluations: AtomicUsize,
    held: Sender<()>,
    released: Mutex<Receiver<()>>,
}

struct Gated(Arc<Gate>);

impl EventFunction for Gated {
    fn value(&self, _: &Segment, t: f64, _: &Vector6<f64>) -> f64 {
        let gate = &*self.0;
        gate.evaluations.fetch_add(1, SeqCst);
        // Only a run under way, not the first sample that the twin takes of each plan.
        if t > 0.0 && gate.countdown.fetch_sub(1, SeqCst) == 1 {
            gate.held.send(()).expect("the test waits");
            gate.released.lock().expect("sole user").recv().expect("released");
        }
        1.0
    }
}

/// [`watched`] behind a gate, with what tells of a held run and what releases it.
fn gated() -> (Scenario, Arc<Gate>, Receiver<()>, Sender<()>) {
    let (held, waiting) = channel();
    let (release, released) = channel();
    let released = Mutex::new(released);
    let (countdown, evaluations) = (AtomicIsize::new(0), AtomicUsize::new(0));
    let gate = Arc::new(Gate { countdown, evaluations, held, released });
    let mut s = watched();
    s.detectors[0].push(Detector { id: 1, function: Box::new(Gated(gate.clone())) });
    (s, gate, waiting, release)
}

/// Evaluations before a hold, and more than any one sample makes: a day is thousands.
const HOLD: usize = 200;

#[test]
fn an_edit_set_before_the_first_part_is_out_is_predicted_the_same() {
    let (s, gate, waiting, release) = gated();
    gate.countdown.store(1, SeqCst);
    let session = open(s);
    waiting.recv().expect("held");
    assert_eq!(session.prediction.borrow().len(), 0);
    let e = resized();
    let mut draft = session.drafts.open();
    draft.set(e.clone());
    release.send(()).expect("held");
    let got = settled(&mut draft, |_| true);
    assert_draft(&got, &watched(), &committed(&watched(), &[Input::Edit(e)]));
    end(session);
}

#[test]
fn a_newer_set_wins_and_ends_the_older_prediction() {
    let (s, gate, waiting, release) = gated();
    let session = open(s);
    predicted(&session);
    let (older, newer) = (resized(), add(6 * Unit::Hour, -3.0));
    let count = || gate.evaluations.load(SeqCst);
    let before = count();
    answer(&mut session.drafts.open(), &newer);
    let alone = count() - before;
    // Uncancelled, the older draft adds at least `alone` less the run up to the fork, which is under HOLD (a part
    // holds 1/32 of the samples before it). That must pass the 3 HOLD the bound below allows.
    assert!(alone > 4 * HOLD, "{alone}: too short a run to tell");

    let mut draft = session.drafts.open();
    let before = count();
    gate.countdown.store(HOLD.try_into().expect("small"), SeqCst);
    draft.set(older);
    waiting.recv().expect("held");
    draft.set(newer.clone());
    release.send(()).expect("held");
    let got = settled(&mut draft, |d| d.edit == newer);
    let used = count() - before;
    assert!(used < alone + 3 * HOLD, "{used} against {alone}");
    assert_draft(&got, &watched(), &committed(&watched(), &[Input::Edit(newer.clone())]));
    end(session);
    let left = draft.drafted.borrow().clone().expect("answered");
    assert_eq!(left.edit, newer);
}

#[test]
fn drafts_side_by_side_do_not_disturb_each_other() {
    let (s, gate, waiting, release) = gated();
    let session = open(s);
    predicted(&session);
    let (a, b) = (resized(), add(3 * Unit::Hour, 1.0));
    let (mut first, mut second) = (session.drafts.open(), session.drafts.open());
    gate.countdown.store(HOLD.try_into().expect("small"), SeqCst);
    first.set(a.clone());
    waiting.recv().expect("held");
    // Answered while the first is held: each has its own thread.
    let other = answer(&mut second, &b);
    release.send(()).expect("held");
    let got = settled(&mut first, |d| d.edit == a);
    assert_draft(&got, &watched(), &committed(&watched(), &[Input::Edit(a)]));
    assert_draft(&other, &watched(), &committed(&watched(), &[Input::Edit(b)]));
    end(session);
    let unchanged = second.drafted.borrow().clone().expect("answered");
    assert!(Arc::ptr_eq(&unchanged, &other));
}

#[test]
fn a_draft_is_answered_with_no_reader_of_the_predictions() {
    let session = open(watched());
    let Session { inputs, prediction, drafts, thread, .. } = session;
    drop(prediction);
    let e = resized();
    let got = answer(&mut drafts.open(), &e);
    assert_draft(&got, &watched(), &committed(&watched(), &[Input::Edit(e)]));
    drop(inputs);
    thread.join().expect("no panic").expect("recorded");
}

/// An estimate at `hours` into `leo-24h`, 100 m from its plan.
fn estimate(hours: i64) -> Input {
    let s = scenario();
    let t = start(&s) + hours * Unit::Hour;
    let mut run = Run::new(s.plan, &s.forces, &[], &[]).expect("valid");
    let mut orbit = loop {
        let orbit = run.next_sample().expect("runs").expect("reached").spacecraft[0].orbit;
        if orbit.epoch >= t {
            break orbit;
        }
    };
    orbit.position.x += 100.0;
    let given =
        EstimatedState { state: orbit, covariance: covariance(), provenance: Provenance::Given };
    Input::Estimate(ID, given)
}

#[test]
fn an_estimate_before_the_edit_has_the_draft_predicted_on_the_new_plan() {
    let e = resized();
    let session = open(watched());
    let mut draft = session.drafts.open();
    let old = answer(&mut draft, &e);
    send(&session, estimate(1));
    let digest = session.estimate.borrow().1;
    let got = settled(&mut draft, |d| d.on.1 == digest);
    assert_ne!(old.on.1, digest);
    assert_eq!(got.edit, e);
    assert_draft(&got, &watched(), &committed(&watched(), &[estimate(1), Input::Edit(e)]));
    end(session);
}

#[test]
fn an_estimate_while_a_draft_runs_has_it_predicted_on_the_new_plan() {
    let (s, gate, waiting, release) = gated();
    let session = open(s);
    predicted(&session);
    let e = resized();
    let mut draft = session.drafts.open();
    gate.countdown.store(HOLD.try_into().expect("small"), SeqCst);
    draft.set(e.clone());
    waiting.recv().expect("held");
    send(&session, estimate(1));
    let digest = session.estimate.borrow().1;
    release.send(()).expect("held");
    let got = settled(&mut draft, |d| d.on.1 == digest);
    assert_draft(&got, &watched(), &committed(&watched(), &[estimate(1), Input::Edit(e)]));
    end(session);
}

/// Drafts `e`, moves the plan by `input` and checks the refusal; then a later edit is answered on the new plan.
fn outdated(e: &Edit, input: &Input, want: BranchError) {
    let session = open(watched());
    let mut draft = session.drafts.open();
    answer(&mut draft, e);
    send(&session, input.clone());
    let digest = session.estimate.borrow().1;
    let got = settled(&mut draft, |d| d.on.1 == digest);
    let refused = got.outcome.as_ref().err();
    assert_eq!(refused, Some(&RunError::Branch(want)));
    assert_eq!(refused, Some(&refusal(&watched(), &[input.clone(), Input::Edit(e.clone())])));
    assert_eq!(got.edit, *e);
    let later = add(12 * Unit::Hour, 1.0);
    let got = answer(&mut draft, &later);
    let plan = committed(&watched(), &[input.clone(), Input::Edit(later)]);
    assert_draft(&got, &watched(), &plan);
    end(session);
}

#[test]
fn an_estimate_past_an_epoch_of_the_edit_refuses_the_draft() {
    outdated(&resized(), &estimate(7), BranchError::Outside);
}

#[test]
fn a_draft_that_removes_a_cancelled_event_is_refused() {
    let e = edit(&[filed()], &[impulse(10 * Unit::Hour, 10.0)]);
    outdated(&e, &Input::Cancel(filed()), BranchError::NoSuchEvent);
}

/// Drafts `e` and checks that it is refused as the twin refuses it.
fn assert_refused(session: &Session, s: &Scenario, e: &Edit, want: &RunError) {
    let got = answer(&mut session.drafts.open(), e);
    assert_eq!(got.outcome.as_ref().err(), Some(want), "{e:?}");
    assert_eq!(&refusal(s, &[Input::Edit(e.clone())]), want, "{e:?}");
    assert_eq!(got.on.1, session.estimate.borrow().1);
}

/// A burn of 20 N on `axes` for `seconds`, `after` the start of `leo-24h`.
fn burn(after: Duration, seconds: i64, axes: Axes) -> Event {
    let thrust = Thrust { force: [0.0, 0.0, 20.0].into(), isp: 300.0, axes };
    let (start, duration) = (start(&scenario()) + after, seconds * Unit::Second);
    Event::Burn(ID, FiniteBurn { start, duration, thrust })
}

/// `leo-24h` with propellant.
fn fuelled() -> Scenario {
    load(
        &include_str!("../../../scenarios/leo-24h.toml")
            .replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 100.0"),
    )
}

#[test]
fn an_edit_the_twin_refuses_is_refused_with_its_error() {
    let branch = RunError::Branch;
    let Event::Maneuver(_, m) = impulse(Unit::Hour * 2, 1.0) else { unreachable!() };
    let stranger = Event::Maneuver(SpacecraftId(7), m);
    let overlapping = [burn(Unit::Hour * 1, 600, Axes::Rtn), burn(Unit::Hour * 1, 300, Axes::Rtn)];
    let cases = [
        (add(Unit::Second * 0, 1.0), branch(BranchError::Outside)),
        (add(Unit::Hour * 25, 1.0), branch(BranchError::Outside)),
        (edit(&[impulse(Unit::Hour * 1, 1.0)], &[]), branch(BranchError::NoSuchEvent)),
        (edit(&[filed(), filed()], &[]), branch(BranchError::NoSuchEvent)),
        (edit(&[], &[stranger]), branch(BranchError::Spacecraft)),
        (
            edit(&[filed()], &[impulse(Unit::Hour * 1, 1.0), stranger]),
            branch(BranchError::Spacecraft),
        ),
        (edit(&[], &overlapping), RunError::InvalidPlan),
    ];
    let session = open(fuelled());
    for (e, want) in cases {
        assert_refused(&session, &fuelled(), &e, &want);
    }
    end(session);
}

/// `leo-tumble` without its burn, with a covariance.
fn tumbling() -> Scenario {
    let toml = include_str!("../../../scenarios/leo-tumble.toml");
    let kept: Vec<_> = toml.lines().filter(|l| !l.starts_with("burns")).collect();
    let mut s = load(&kept.join("\n"));
    s.plan.world.spacecraft_mut(ID).expect("one craft").covariance = Some(covariance());
    s
}

#[test]
fn a_body_axes_burn_on_a_craft_with_covariance_is_refused_though_the_draft_drops_it() {
    let e = edit(&[], &[burn(Unit::Hour * 1, 300, Axes::Body)]);
    let session = open(tumbling());
    assert_refused(&session, &tumbling(), &e, &RunError::InvalidPlan);
    end(session);
    // The covariance alone is what refuses it.
    let mut free = tumbling();
    free.plan.world.spacecraft_mut(ID).expect("one craft").covariance = None;
    twin(&free).apply(&Input::Edit(e)).expect("accepted without one");
}

#[test]
fn a_draft_repairs_a_plan_that_does_not_run() {
    // Burns of one spacecraft must not overlap, which `Input::Schedule` does not check.
    let (first, second) =
        (burn(Unit::Hour * 1, 600, Axes::Rtn), burn(Unit::Hour * 1, 300, Axes::Rtn));
    let inputs = [Input::Schedule(first), Input::Schedule(second)];
    let session = open(fuelled());
    for input in &inputs {
        send(&session, input.clone());
    }
    let e = edit(&[second], &[]);
    let got = answer(&mut session.drafts.open(), &e);
    end(session);
    let plan = committed(&fuelled(), &[&inputs[..], &[Input::Edit(e)]].concat());
    // The fork is the edited plan's first sample.
    let (_, mut want) = plain(&fuelled(), plan, start(&fuelled()));
    want.samples.remove(0);
    assert_tail(&joined(&got), &want);
}

#[test]
fn a_dropped_handle_ends_its_thread() {
    let session = open(watched());
    let mut draft = session.drafts.open();
    answer(&mut draft, &resized());
    let watch = draft.drafted.clone();
    drop(draft);
    closed(watch);
    end(session);
}

#[test]
fn a_handle_dropped_mid_run_abandons_its_prediction() {
    let (s, gate, waiting, release) = gated();
    let session = open(s);
    predicted(&session);
    let draft = session.drafts.open();
    gate.countdown.store(HOLD.try_into().expect("small"), SeqCst);
    draft.set(resized());
    waiting.recv().expect("held");
    let (watch, held_at) = (draft.drafted.clone(), gate.evaluations.load(SeqCst));
    drop(draft);
    release.send(()).expect("held");
    closed(watch);
    let after = gate.evaluations.load(SeqCst) - held_at;
    assert!(after < HOLD, "{after} evaluations after the drop");
    end(session);
}

#[test]
fn the_sessions_end_ends_every_drafts_thread() {
    let (s, gate, waiting, release) = gated();
    let session = open(s);
    predicted(&session);
    let (mut idle, unset, running) =
        (session.drafts.open(), session.drafts.open(), session.drafts.open());
    answer(&mut idle, &resized());
    gate.countdown.store(HOLD.try_into().expect("small"), SeqCst);
    running.set(resized());
    waiting.recv().expect("held");
    drop(session.inputs);
    release.send(()).expect("held");
    session.thread.join().expect("no panic").expect("recorded");
    for draft in [&idle, &unset, &running] {
        closed(draft.drafted.clone());
    }
    idle.set(add(Unit::Hour * 1, 1.0));
}

#[test]
fn drafts_change_neither_the_record_nor_what_is_published() {
    let orbit = scenario().plan.world.state().spacecraft[0].orbit;
    let given =
        EstimatedState { state: orbit, covariance: covariance(), provenance: Provenance::Given };
    let inputs = [
        Input::Estimate(ID, given),
        Input::Edit(resized()),
        Input::Edit(resized()),
        Input::Schedule(impulse(Unit::Hour * 2, 0.1)),
    ];
    let run = |name: &str, drafting: bool| {
        let path = format!("{}/../../target/net-{name}.rec", env!("CARGO_MANIFEST_DIR"));
        let session = spawn(watched(), File::create(&path).expect("creates"));
        let mut draft = drafting.then(|| session.drafts.open());
        for input in &inputs {
            let (reply, outcome) = oneshot::channel();
            session.inputs.blocking_send((input.clone(), Some(reply))).expect("session runs");
            let _ = outcome.blocking_recv().expect("answered");
            if let Some(draft) = &mut draft {
                // One accepted, one refused.
                answer(draft, &add(Unit::Hour * 9, 1.0));
                answer(draft, &add(Unit::Hour * 30, 1.0));
            }
        }
        let prediction = session.prediction.clone();
        let estimate = session.estimate.borrow().1;
        // The join drains the last plan's fork: a whole prediction before it may be an older plan's.
        end(session);
        let samples: Vec<_> = prediction.borrow().iter().flat_map(|p| p.samples.clone()).collect();
        (std::fs::read(path).expect("reads"), estimate, samples)
    };
    assert_eq!(run("drafting", true), run("undrafted", false));
}

#[test]
fn a_draft_of_no_session_is_never_answered() {
    let draft = Drafts::default().open();
    draft.set(Edit { remove: vec![], add: vec![impulse(Unit::Hour * 1, 1.0)] });
    draft.set(Edit::default());
    assert!(draft.drafted.borrow().is_none());
    assert!(!matches!(draft.drafted.has_changed(), Ok(true)));
}
