//! Sessions on `leo-24h` (ADR 0040): replies, record, estimate, prediction, a full channel, cancellation.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::filter::{Measurement, Observation};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::{force::Segment, propagator::EventFunction};
use apsis_io::{scenario::*, session::*};
use apsis_net::session::{CAPACITY, Drafted, Parts, Prediction, Session, spawn};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation, margin};
use apsis_sim::optimise::Element;
use apsis_sim::snapshot::SnapshotError;
use apsis_sim::subsystem::Change;
use apsis_sim::{branch::*, run::*, schedule::*, snapshot::digest, twin::*, world::*};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix6, Vector6};
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::{fs::File, sync::Arc, sync::Mutex};
use tokio::sync::oneshot;

fn scenario() -> Scenario {
    parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
}

fn maneuver(seconds: i64) -> Input {
    let epoch = scenario().plan.world.state().spacecraft[0].orbit.epoch + seconds * Unit::Second;
    let m = ImpulsiveManeuver { epoch, delta_v: [0.0, 0.01, 0.0].into(), axes: Axes::Rtn };
    Input::Schedule(Event::Maneuver(SpacecraftId(0), m))
}

fn inputs() -> [Input; 4] {
    let orbit = scenario().plan.world.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let given = EstimatedState { state: orbit, covariance, provenance: Provenance::Given };
    let (filed, estimate) =
        (scenario().plan.schedule.events()[0], Input::Estimate(SpacecraftId(0), given));
    [estimate, Input::Cancel(filed), Input::Cancel(filed), maneuver(5000)]
}

/// A session that has taken `inputs` and ended: what it answered, recorded and last published.
struct Done {
    replies: Vec<Result<[u8; 32], RunError>>,
    path: String,
    estimate: Arc<(Plan, [u8; 32])>,
    parts: Parts,
    /// `parts` joined.
    prediction: Option<Whole>,
}

/// The parts of a finished prediction as one; `stop` is its error's text.
struct Whole {
    provenance: apsis_sim::branch::Provenance,
    samples: Vec<WorldState>,
    events: Vec<StateEvent>,
    violations: Vec<Violation>,
    least: Vec<Option<(f64, Epoch)>>,
    stop: Option<Result<(), String>>,
    changes: Vec<Change>,
    outcomes: Vec<Outcome>,
    last: Option<WorldState>,
}

/// `None` without any part.
fn joined(parts: &[Arc<Prediction>]) -> Option<Whole> {
    let (end, before) = parts.split_last()?;
    assert!(before.iter().all(|p| p.stop.is_none() && p.last.is_none()) && end.stop.is_some());
    Some(Whole {
        provenance: end.provenance,
        samples: parts.iter().flat_map(|p| p.samples.clone()).collect(),
        events: parts.iter().flat_map(|p| p.events.clone()).collect(),
        violations: parts.iter().flat_map(|p| p.violations.clone()).collect(),
        least: end.least.clone(),
        stop: end.stop.as_ref().map(|s| s.as_ref().map_err(ToString::to_string).copied()),
        changes: parts.iter().flat_map(|p| p.changes.clone()).collect(),
        outcomes: parts.iter().flat_map(|p| p.outcomes.clone().expect("of a run")).collect(),
        last: end.last.clone(),
    })
}

fn run(name: &str, inputs: &[Input]) -> Done {
    run_on(scenario(), name, inputs)
}

fn run_on(s: Scenario, name: &str, inputs: &[Input]) -> Done {
    let path = format!("{}/../../target/net-{name}.rec", env!("CARGO_MANIFEST_DIR"));
    let session = spawn(s, File::create(&path).expect("creates"));
    let (estimate, prediction) = (session.estimate.clone(), session.prediction.clone());
    let mut replies = vec![];
    for input in inputs {
        let (reply, outcome) = tokio::sync::oneshot::channel();
        session.inputs.blocking_send((input.clone(), Some(reply))).expect("session runs");
        replies.push(outcome);
    }
    let replies = replies.into_iter().map(|r| r.blocking_recv().expect("answered")).collect();
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
    let parts = prediction.borrow().clone();
    let prediction = joined(&parts);
    Done { replies, path, estimate: estimate.borrow().clone(), parts, prediction }
}

fn recorded(s: &Scenario, path: &str) -> Vec<Frame> {
    read(File::open(path).expect("opens"), &s.plan, &s.physics).expect("reads")
}

fn origin(s: &Scenario, plan: &Plan) -> Origin {
    Run::new(plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid").origin()
}

#[test]
fn replies_carry_the_digest_or_the_error_and_the_record_folds_to_them() {
    let done = run("replies", &inputs());
    let s = scenario();
    let frames = recorded(&s, &done.path);
    assert_eq!(frames.iter().map(|f| f.0.clone()).collect::<Vec<_>>(), inputs());
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    for ((input, recorded), reply) in frames.iter().zip(&done.replies) {
        let folded = twin.apply(input).map(|()| digest(twin.plan(), &s.physics).expect("ok"));
        assert_eq!((&folded, folded.as_ref().ok()), (reply, recorded.as_ref()));
    }
    assert_eq!(done.replies[2], Err(RunError::Branch(BranchError::NoSuchEvent)));
}

#[test]
fn estimate_holds_the_last_accepted_plan_and_its_digest() {
    let done = run("estimate", &inputs());
    assert_eq!(Ok(done.estimate.1), done.replies[3]);
    assert_eq!(digest(&done.estimate.0, &scenario().physics).ok(), Some(done.estimate.1));
}

#[test]
fn a_prediction_is_published_for_the_last_plan() {
    let done = run("prediction", &inputs());
    let (s, published) = (scenario(), done.prediction.expect("published"));
    assert!(published.provenance.current(&origin(&s, &done.estimate.0)));
    assert!(!published.provenance.current(&origin(&s, &s.plan)));
    assert!(published.samples.len() > 100);
    assert_eq!(published.stop, Some(Ok(())));
}

/// `leo-24h` with its semi-major axis held in each [min, max], m; its burn at 6 h raises it by some 18 km.
fn bounded(bands: &[(f64, f64)]) -> Scenario {
    let level = Level::Element(Element::SemiMajorAxis, 3.986_004_418e14);
    let constraint = |&(min, max)| Constraint {
        spacecraft: SpacecraftId(0),
        limit: Limit::Band(level, min, max),
    };
    Scenario { constraints: bands.iter().map(constraint).collect(), ..scenario() }
}

const CEILING: (f64, f64) = (f64::NEG_INFINITY, 6_886_000.0);

#[test]
fn a_prediction_carries_the_violations_and_margins_of_its_run() {
    let bands = [CEILING, (6_886_000.0, f64::INFINITY)];
    let published = run_on(bounded(&bands), "constraints", &[]).prediction.expect("published");
    let s = bounded(&bands);
    let mut plain = Run::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid");
    plain.constrain(&s.constraints).expect("accepted");
    let mut violations = vec![];
    while plain.next_sample().expect("runs").is_some() {
        violations.extend_from_slice(plain.violations());
    }
    violations.extend_from_slice(plain.violations());
    // The floor is broken until the burn, the ceiling from it to the end.
    let ends: Vec<_> =
        violations.iter().map(|v| (v.constraint, v.start.is_some(), v.end.is_some())).collect();
    assert_eq!(ends, [(1, false, true), (0, true, false)]);
    // Equal nonzero finite doubles have equal bits.
    assert_eq!(published.violations, violations);
    assert_eq!(published.least, plain.least());
}

#[test]
fn a_newer_plan_that_removes_the_violation_predicts_none_and_a_positive_margin() {
    let burn = scenario().plan.schedule.events()[0].epoch() - Unit::Second * 1;
    let back =
        ImpulsiveManeuver { epoch: burn, delta_v: [0.0, -10.0, 0.0].into(), axes: Axes::Rtn };
    let input = Input::Schedule(Event::Maneuver(SpacecraftId(0), back));
    let published = run_on(bounded(&[CEILING]), "removed", &[input]).prediction.expect("published");
    assert_eq!(published.violations, []);
    assert!(matches!(published.least[..], [Some((m, _))] if m > 0.0), "{:?}", published.least);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_session_with_subsystems_takes_a_measurement_and_predicts_its_plan() {
    let power =
        || parse(include_str!("../../../scenarios/leo-power.toml"), Format::Toml).expect("valid");
    let orbit = power().plan.world.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let given = EstimatedState { state: orbit, covariance, provenance: Provenance::Given };
    let fix = Observation {
        epoch: orbit.epoch + 600 * Unit::Second,
        frame: orbit.frame,
        // The start position 600 s late is thousands of km off: this sigma keeps it inside the gate.
        measurement: Measurement::Position { r: orbit.position, sigma: 1e8 },
    };
    let id = SpacecraftId(0);
    let done = run_on(power(), "power", &[Input::Estimate(id, given), Input::Observe(id, fix)]);
    assert!(done.replies.iter().all(Result::is_ok), "{:?}", done.replies);
    let (s, published) = (power(), done.prediction.expect("published"));
    let plan = done.estimate.0.clone();
    let run = Run::with_subsystems(plan, &s.forces, &[], &[], &s.environment, None);
    assert!(published.provenance.current(&run.expect("valid").origin()));
    assert_eq!(published.stop, Some(Ok(())));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_prediction_carries_the_subsystem_changes_of_its_run() {
    // Samples every 4 h of 6: the changes come both from a sample's call and from the last one.
    let power = || {
        let mut s =
            parse(include_str!("../../../scenarios/leo-power.toml"), Format::Toml).expect("valid");
        s.plan.output = 4 * Unit::Hour;
        s
    };
    let published = run_on(power(), "changes", &[]).prediction.expect("published");
    let s = power();
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let run = Run::with_subsystems(s.plan, &s.forces, &[], &[], &s.environment, None);
    let (mut plain, mut changes) = (run.expect("valid"), vec![]);
    while plain.next_sample().expect("runs").is_some() {
        changes.extend_from_slice(plain.changes());
    }
    changes.extend_from_slice(plain.changes());
    let split = start + 4 * Unit::Hour;
    assert!(changes.iter().any(|c| c.epoch <= split) && changes.iter().any(|c| c.epoch > split));
    assert_eq!(published.changes, changes);
}

#[test]
fn a_prediction_carries_the_end_only_when_it_is_not_a_sample() {
    let end = scenario().plan.end;
    // The output step is 60 s; 30 s is shorter than one, so that run has no sample after the fork's.
    let start = scenario().plan.world.state().spacecraft[0].orbit.epoch;
    let cases = [
        ("on", end, false),
        ("off", end - 30 * Unit::Second, true),
        ("short", start + 30 * Unit::Second, true),
    ];
    for (name, end, off) in cases {
        let ending = || {
            let mut s = scenario();
            s.plan.end = end;
            s.plan.schedule = apsis_sim::schedule::Schedule::new(vec![]);
            s
        };
        let published = run_on(ending(), name, &[]).prediction.expect("published");
        let s = ending();
        let plain = Run::new(s.plan, &s.forces, &s.detectors, &s.pairs).expect("valid");
        let want = plain.finish().expect("runs").state().clone();
        assert_eq!(published.last, off.then_some(want), "{name}");
    }
}

/// The equator crossings.
struct Node;

impl EventFunction for Node {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[2]
    }
}

#[test]
fn a_prediction_carries_the_events_after_its_last_sample() {
    // Samples at 10 h and 20 h of 24: the later events are found by the call that ends the run.
    let watched = || {
        let mut s = scenario();
        s.plan.output = 10 * Unit::Hour;
        s.detectors = vec![vec![Detector { id: 0, function: Box::new(Node) }]];
        s
    };
    let published = run_on(watched(), "events", &[]).prediction.expect("published");
    let s = watched();
    let last = s.plan.world.state().spacecraft[0].orbit.epoch + 20 * Unit::Hour;
    let mut plain = Run::new(s.plan, &s.forces, &s.detectors, &s.pairs).expect("valid");
    plain.next_sample().expect("runs");
    let mut events = vec![];
    while plain.next_sample().expect("runs").is_some() {
        events.extend_from_slice(plain.events());
    }
    events.extend_from_slice(plain.events());
    assert!(events.iter().any(|e| e.state.epoch > last));
    assert_eq!(published.events, events);
}

#[test]
fn a_full_channel_loses_nothing() {
    let all: Vec<_> = (100..).take(CAPACITY + 200).map(maneuver).collect();
    let done = run("full", &all);
    assert_eq!(
        recorded(&scenario(), &done.path).iter().map(|f| f.0.clone()).collect::<Vec<_>>(),
        all
    );
}

#[test]
fn a_session_without_inputs_predicts_its_starting_plan() {
    let (s, done) = (scenario(), run("none", &[]));
    let published = done.prediction.expect("published");
    assert!(published.provenance.current(&origin(&s, &s.plan)));
}

#[test]
fn the_same_inputs_give_byte_identical_records() {
    let record = |name| std::fs::read(run(name, &inputs()).path).expect("reads");
    assert_eq!(record("twin-a"), record("twin-b"));
}

#[test]
fn a_session_record_keeps_its_bytes() {
    const RECORD: [u8; 32] = [
        0x50, 0x56, 0xb8, 0xfe, 0xf8, 0x9a, 0xc8, 0xad, 0xa2, 0x01, 0xbf, 0xdc, 0xa1, 0xfd, 0xd1,
        0xc5, 0x9b, 0xec, 0x08, 0xc7, 0x29, 0xbf, 0x2a, 0xb7, 0xe9, 0xb6, 0xb4, 0x39, 0x86, 0x40,
        0x5a, 0xb4,
    ];
    let bytes = std::fs::read(run("pinned", &inputs()).path).expect("reads");
    // A failure means the bytes of the record or the plan's encoding changed.
    // Moved with `VERSION` 22: the record's header and frames hold plan digests, and the plan gained `vehicle` and
    // `phase`; the inputs' own bytes did not change.
    assert_eq!(digest(&scenario().plan, &bytes).expect("serialises"), RECORD);
}

#[test]
fn dropping_every_sender_ends_the_thread_ok() {
    let session = spawn(scenario(), File::create("/dev/null").expect("opens"));
    drop(session.inputs);
    assert!(matches!(session.thread.join(), Ok(Ok(()))));
}

#[test]
fn a_record_that_cannot_be_written_ends_the_session_with_its_error() {
    let session = spawn(scenario(), File::create("/dev/full").expect("opens"));
    assert!(matches!(session.thread.join(), Ok(Err(SnapshotError::Io(_)))));
}

/// Ends the session and returns its last prediction.
fn end(session: Session) -> Option<Whole> {
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
    joined(&session.prediction.borrow())
}

fn quiet() -> Session {
    spawn(scenario(), File::create("/dev/null").expect("opens"))
}

/// The parts of the finished draft of `edit` on the plan of `session` after `input`.
fn drafted(session: &Session, input: &Input, edit: Edit) -> Parts {
    let (reply, outcome) = oneshot::channel();
    session.inputs.blocking_send((input.clone(), Some(reply))).expect("session runs");
    outcome.blocking_recv().expect("answered").expect("accepted");
    let mut draft = session.drafts.open();
    draft.set(edit);
    let runtime = tokio::runtime::Builder::new_current_thread().build().expect("builds");
    let ended = |d: &Arc<Drafted>| {
        d.outcome.as_ref().map_or(true, |p| p.last().is_some_and(|p| p.stop.is_some()))
    };
    let found = runtime.block_on(draft.drafted.wait_for(|d| d.as_ref().is_some_and(ended)));
    let found = found.expect("the draft lives").clone().expect("answered");
    found.outcome.as_ref().expect("accepted").clone()
}

fn later(seconds: i64) -> Edit {
    let Input::Schedule(event) = maneuver(seconds) else { unreachable!() };
    Edit { remove: vec![], add: vec![event] }
}

#[test]
fn a_draft_without_covariance_names_the_sessions_plan_with_it() {
    let session = quiet();
    let got = drafted(&session, &inputs()[0], later(5000));
    let plan = session.estimate.borrow().0.clone();
    end(session);
    assert!(plan.world.state().spacecraft[0].covariance.is_some());
    assert_eq!(got[0].provenance.origin.plan, origin(&scenario(), &plan).plan);
}

#[test]
fn a_draft_of_a_plan_that_fails_before_the_edit_ends_with_the_plans_error() {
    let session = quiet();
    let got = joined(&drafted(&session, &wild(), later(10_000))).expect("parts");
    end(session);
    let want = run_on(scenario(), "wild-edit", &[wild(), Input::Edit(later(10_000))]);
    let want = want.prediction.expect("published");
    assert!(matches!(got.stop, Some(Err(_))));
    assert_eq!(got.stop, want.stop);
    // The plan's samples hold up to the error: the draft forks at the last of them and adds none.
    let last = want.samples.last().map(|w| w.spacecraft[0].orbit.epoch);
    assert_eq!((got.provenance.origin.fork, got.samples.len()), (last, 0));
}

#[test]
fn a_draft_that_fails_in_its_first_step_keeps_the_violation_open_at_its_fork() {
    // Broken from the start: no semi-major axis is under 0 m.
    let broken = || bounded(&[(f64::NEG_INFINITY, 0.0)]);
    let Input::Schedule(overflows) = wild() else { unreachable!() };
    let cases = [
        ("the plan fails before the edit", wild(), later(10_000)),
        ("the edit fails", maneuver(20_000), Edit { remove: vec![], add: vec![overflows] }),
    ];
    for (name, input, edit) in cases {
        let session = spawn(broken(), File::create("/dev/null").expect("opens"));
        let got = drafted(&session, &input, edit.clone());
        end(session);
        let want = run_on(broken(), "open-draft", &[input, Input::Edit(edit)]).parts;
        let (got, want) = (got.last().expect("a part"), want.last().expect("a part"));
        assert!(got.samples.is_empty() && matches!(got.stop, Some(Err(_))), "{name}");
        assert_eq!((got.open.len(), &got.open), (1, &want.open), "{name}");
    }
}

#[test]
fn a_plan_that_fails_before_its_second_sample_lists_the_bands_broken_at_its_first() {
    let Input::Schedule(Event::Maneuver(id, mut m)) = wild() else { unreachable!() };
    let orbit = scenario().plan.world.state().spacecraft[0].orbit;
    m.epoch = orbit.epoch + 30 * Unit::Second;
    let overflows = Event::Maneuver(id, m);
    let under = |max: f64| (f64::NEG_INFINITY, max);
    let world = scenario().plan.world.state().clone();
    let Limit::Band(level, ..) = bounded(&[CEILING]).constraints[0].limit else { unreachable!() };
    let bound = -margin(&level, f64::NEG_INFINITY, 0.0, id, &world).expect("an orbit");
    // Only the second is broken: a level on its bound is met.
    let bands = || bounded(&[CEILING, under(0.0), under(bound)]);
    let own = run_on(bands(), "open-first", &[Input::Schedule(overflows)]).parts;
    let session = spawn(bands(), File::create("/dev/null").expect("opens"));
    let edit = Edit { remove: vec![], add: vec![overflows] };
    let draft = drafted(&session, &maneuver(20_000), edit);
    end(session);
    // Vis-viva: the margin under 0 m is -a.
    let a = 1.0 / (2.0 / orbit.position.norm() - orbit.velocity.norm_squared() / 3.986_004_418e14);
    for parts in [own, draft] {
        let [part] = &parts[..] else { panic!("{} parts", parts.len()) };
        assert!(part.samples.is_empty() && matches!(part.stop, Some(Err(_))));
        let [open] = part.open[..] else { panic!("{:?}", part.open) };
        assert_eq!((open.constraint, open.start, open.end, open.at), (1, None, None, orbit.epoch));
        // Rounding of 7e6 m in a few operations.
        assert!((open.worst + a).abs() < 1e-7, "{} against {a}", open.worst);
    }
}

#[test]
fn a_session_ends_while_a_client_keeps_opening_drafts() {
    let Session { inputs, drafts, thread, .. } = quiet();
    let (told, (flooding, flooded)) = (Arc::new(AtomicBool::new(false)), channel());
    let stop = told.clone();
    let client = std::thread::spawn(move || {
        for opened in 1.. {
            drop(drafts.clone().open());
            if opened == 1000 {
                flooding.send(()).expect("the test waits");
            }
            if stop.load(Relaxed) {
                break;
            }
        }
    });
    flooded.recv().expect("opened");
    drop(inputs);
    // Handles taken before the session's end was seen would keep this waiting for as long as the client opens them.
    thread.join().expect("no panic").expect("recorded");
    told.store(true, Relaxed);
    client.join().expect("no panic");
}

#[test]
fn the_parts_grow_with_the_run_and_joined_are_a_plain_run() {
    // A ceiling the burn breaks and the equator crossings.
    let watched = || {
        let mut s = bounded(&[CEILING]);
        s.detectors = vec![vec![Detector { id: 0, function: Box::new(Node) }]];
        s
    };
    let parts = run_on(watched(), "parts", &[]).parts;
    // ADR 0057: a day at 60 s is 174 parts.
    assert_eq!(parts.len(), 174);
    let s = watched();
    let mut plain = Run::new(s.plan, &s.forces, &s.detectors, &s.pairs).expect("valid");
    plain.constrain(&s.constraints).expect("accepted");
    // A fork's samples follow its start.
    plain.next_sample().expect("runs");
    let (mut out, mut events, mut violations) = (0, vec![], vec![]);
    for (k, part) in parts.iter().enumerate() {
        let grain = (out / 32).clamp(1, 1024);
        let n = part.samples.len();
        assert!(if k + 1 < parts.len() { n == grain } else { n <= grain }, "part {k}: {n}");
        let (mut own_events, mut own_violations) = (vec![], vec![]);
        for sample in &part.samples {
            assert_eq!(plain.next_sample().expect("runs"), Some(sample));
            own_events.extend_from_slice(plain.events());
            own_violations.extend_from_slice(plain.violations());
        }
        if part.stop.is_some() {
            assert_eq!(plain.next_sample().expect("runs"), None);
            own_events.extend_from_slice(plain.events());
            own_violations.extend_from_slice(plain.violations());
        }
        assert_eq!((&part.events, &part.violations), (&own_events, &own_violations), "part {k}");
        assert_eq!(part.least, plain.least(), "part {k}");
        events.extend(own_events);
        violations.extend(own_violations);
        out += n;
    }
    assert!(!events.is_empty() && !violations.is_empty());
    assert_eq!(parts.last().expect("parts").stop, Some(Ok(())));
}

#[test]
fn a_part_holds_at_most_1024_samples() {
    let mut s = scenario();
    s.plan.output = 1 * Unit::Second;
    let parts = run_on(s, "cap", &[]).parts;
    let most = parts.iter().map(|p| p.samples.len()).max();
    assert_eq!(most, Some(1024));
}

/// A speed whose square overflows: the run cannot go on past the maneuver.
fn wild() -> Input {
    let epoch = scenario().plan.world.state().spacecraft[0].orbit.epoch + 5000 * Unit::Second;
    let delta_v = [1e200, 0.0, 0.0].into();
    let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
    Input::Schedule(Event::Maneuver(SpacecraftId(0), m))
}

#[test]
fn a_run_that_fails_mid_way_has_its_error_in_the_last_part_only() {
    let done = run_on(bounded(&[CEILING]), "wild", &[wild()]);
    let (s, published) = (bounded(&[CEILING]), done.prediction.expect("published"));
    let mut plain =
        Run::new(done.estimate.0.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid");
    // A fork's samples follow its start.
    plain.next_sample().expect("runs");
    let (mut samples, mut events) = (vec![], vec![]);
    let failed = loop {
        match plain.next_sample() {
            Ok(Some(w)) => samples.push(w.clone()),
            Ok(None) => panic!("the run ends"),
            Err(e) => break e,
        }
        events.extend_from_slice(plain.events());
    };
    assert_eq!(
        (published.stop, published.samples, published.events),
        (Some(Err(failed.to_string())), samples, events)
    );
    assert!(done.parts.len() > 1 && done.parts[0].least[0].is_some());
    assert!(published.least.is_empty() && published.last.is_none());
}

/// Holds the run that evaluates it the 200th time since the last hold, until released.
struct Gate(Mutex<(usize, Sender<()>, Receiver<()>)>);

impl EventFunction for Gate {
    fn value(&self, _: &Segment, _: f64, _: &Vector6<f64>) -> f64 {
        let (count, held, released) = &mut *self.0.lock().expect("sole user");
        *count += 1;
        if *count == 200 {
            *count = 0;
            // Closed channels: the test is done with the gate.
            let _ = held.send(());
            let _ = released.recv();
        }
        1.0
    }
}

#[test]
fn estimates_faster_than_a_prediction_still_publish_each_plans_start() {
    let (held, waiting) = channel();
    let (release, released) = channel();
    let mut s = scenario();
    let function = Box::new(Gate(Mutex::new((0, held, released))));
    s.detectors = vec![vec![Detector { id: 0, function }]];
    let session = spawn(s, File::create("/dev/null").expect("opens"));
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let mut orbit = scenario().plan.world.state().spacecraft[0].orbit;
    for _ in 0..3 {
        waiting.recv().expect("held");
        let parts = session.prediction.borrow().clone();
        let plan = session.estimate.borrow().clone();
        let first = parts.first().expect("a part before the run ends");
        assert!(first.provenance.current(&origin(&scenario(), &plan.0)));
        assert!(parts.iter().all(|p| p.stop.is_none() && !p.samples.is_empty()));
        orbit.position.x += 1.0;
        let given = EstimatedState { state: orbit, covariance, provenance: Provenance::Given };
        let (reply, outcome) = oneshot::channel();
        let input = Input::Estimate(SpacecraftId(0), given);
        session.inputs.blocking_send((input, Some(reply))).expect("session runs");
        outcome.blocking_recv().expect("answered").expect("accepted");
        release.send(()).expect("held");
    }
    drop((waiting, release));
    end(session).expect("the last plan's prediction is finished");
}

#[test]
fn a_replayed_record_gives_the_same_predictions() {
    let first = run("replayed", &inputs());
    let frames: Vec<_> =
        recorded(&scenario(), &first.path).into_iter().map(|f| f.0.clone()).collect();
    let again = run("replay", &frames);
    assert_eq!(format!("{:?}", again.parts), format!("{:?}", first.parts));
}

#[test]
fn a_session_gives_the_scenario_it_runs() {
    let session = quiet();
    let s = session.scenario.clone();
    let digests = (digest(&s.plan, &s.physics).ok(), Some(session.estimate.borrow().1));
    assert_eq!((&s.physics, digests.0), (&scenario().physics, digests.1));
    end(session);
}

/// `leo-24h` with propellant, an impulse at 30 s, a 1800 s burn from 6 h and an impulse at the plan's end.
fn scheduled() -> Scenario {
    let toml = include_str!("../../../scenarios/leo-24h.toml")
        .replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 100.0");
    let mut s = parse(&toml, Format::Toml).expect("valid");
    // Off the 60 s grid: the last impulse is told only by the call that ends the run.
    s.plan.end -= 30 * Unit::Second;
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let impulse = |epoch| {
        let (delta_v, axes) = ([0.0, 0.01, 0.0].into(), Axes::Rtn);
        Event::Maneuver(SpacecraftId(0), ImpulsiveManeuver { epoch, delta_v, axes })
    };
    let thrust = Thrust { force: [0.0, 1.0, 0.0].into(), isp: 300.0, axes: Axes::Rtn };
    let (from, duration) = (start + 6 * Unit::Hour, 1800 * Unit::Second);
    let burn = Event::Burn(SpacecraftId(0), FiniteBurn { start: from, duration, thrust });
    s.plan.schedule =
        Schedule::new(vec![impulse(start + 30 * Unit::Second), burn, impulse(s.plan.end)]);
    s
}

#[test]
fn the_outcomes_of_the_parts_joined_are_those_of_a_plain_run() {
    let done = run_on(scheduled(), "outcomes", &[]);
    let s = scheduled();
    let mut plain = Run::new(s.plan, &s.forces, &s.detectors, &s.pairs).expect("valid");
    let mut want = vec![];
    while plain.next_sample().expect("runs").is_some() {
        want.extend_from_slice(plain.outcomes());
    }
    want.extend_from_slice(plain.outcomes());
    let fates: Vec<_> = want.iter().map(|o| o.fate).collect();
    assert_eq!(fates, [Fate::Applied, Fate::Completed, Fate::Applied]);
    assert_eq!(done.prediction.expect("published").outcomes, want);
    // The burn starts before the part that tells of its end.
    let told =
        |p: &&Arc<Prediction>| p.outcomes.iter().flatten().any(|o| o.fate == Fate::Completed);
    let part = done.parts.iter().find(told).expect("told");
    assert!(part.samples[0].spacecraft[0].orbit.epoch > want[1].start);
}

#[test]
fn a_plan_without_maneuvers_predicts_no_outcomes_in_every_part() {
    let mut s = scenario();
    s.plan.schedule = Schedule::new(vec![]);
    let parts = run_on(s, "unscheduled", &[]).parts;
    assert!(!parts.is_empty() && parts.iter().all(|p| p.outcomes == Some(vec![])));
}

#[test]
fn an_outdated_predictions_outcomes_are_not_in_its_successors() {
    let (held, waiting) = channel();
    let (release, released) = channel();
    let mut s = scheduled();
    let early = s.plan.schedule.events()[0];
    let function = Box::new(Gate(Mutex::new((0, held, released))));
    s.detectors = vec![vec![Detector { id: 0, function }]];
    let session = spawn(s, File::create("/dev/null").expect("opens"));
    waiting.recv().expect("held");
    let outdated = session.prediction.borrow().clone();
    let told: Vec<_> = outdated.iter().flat_map(|p| p.outcomes.iter().flatten()).collect();
    assert_eq!(told.iter().map(|o| o.start).collect::<Vec<_>>(), [early.epoch()]);
    let (reply, outcome) = oneshot::channel();
    session.inputs.blocking_send((Input::Cancel(early), Some(reply))).expect("session runs");
    outcome.blocking_recv().expect("answered").expect("accepted");
    release.send(()).expect("held");
    drop((waiting, release));
    let published = end(session).expect("finished");
    let left = scheduled().plan.schedule.events()[1..].iter().map(Event::epoch).collect::<Vec<_>>();
    assert_eq!(published.outcomes.iter().map(|o| o.start).collect::<Vec<_>>(), left);
}

#[test]
fn an_accepted_edit_cancels_the_running_fork_and_predicts_the_edited_plan() {
    let (held, waiting) = channel();
    let (release, released) = channel();
    let mut s = scheduled();
    let early = s.plan.schedule.events()[0];
    let function = Box::new(Gate(Mutex::new((0, held, released))));
    s.detectors = vec![vec![Detector { id: 0, function }]];
    let session = spawn(s, File::create("/dev/null").expect("opens"));
    waiting.recv().expect("held");
    let (reply, outcome) = oneshot::channel();
    let edit = Input::Edit(Edit { remove: vec![early], add: vec![] });
    session.inputs.blocking_send((edit, Some(reply))).expect("session runs");
    outcome.blocking_recv().expect("answered").expect("accepted");
    let edited = digest(&session.estimate.borrow().0, &()).expect("serialises");
    release.send(()).expect("held");
    // The next hold is in the edited plan's run; uncancelled, the old one would still be under way.
    waiting.recv().expect("held");
    let under_way = session.prediction.borrow().last().expect("a part").provenance.origin.plan;
    assert_eq!(under_way, edited);
    release.send(()).expect("held");
    drop((waiting, release));
    let published = end(session).expect("finished");
    let left = scheduled().plan.schedule.events()[1..].iter().map(Event::epoch).collect::<Vec<_>>();
    assert_eq!(published.outcomes.iter().map(|o| o.start).collect::<Vec<_>>(), left);
}

#[test]
fn a_plan_that_cannot_fork_says_why_in_its_only_part() {
    let s = scheduled();
    let Event::Burn(id, burn) = s.plan.schedule.events()[1] else { panic!("the burn") };
    // Burns of one spacecraft must not overlap, which `Schedule` does not check.
    let second = Event::Burn(id, FiniteBurn { start: burn.start + 60 * Unit::Second, ..burn });
    let done = run_on(s, "no-fork", &[Input::Schedule(second)]);
    assert!(done.replies[0].is_ok(), "{:?}", done.replies);
    let [part] = &done.parts[..] else { panic!("{} parts", done.parts.len()) };
    assert_eq!(part.stop, Some(Err(RunError::InvalidPlan)));
    assert_eq!(part.provenance.origin.plan, digest(&done.estimate.0, &()).expect("serialises"));
    assert!(part.samples.is_empty() && part.least.is_empty());
}

/// An impulse along the velocity at `hours` into the plan, m/s.
fn prograde(hours: i64, dv: f64) -> Input {
    let epoch = scenario().plan.world.state().spacecraft[0].orbit.epoch + hours * Unit::Hour;
    let m = ImpulsiveManeuver { epoch, delta_v: [0.0, dv, 0.0].into(), axes: Axes::Rtn };
    Input::Schedule(Event::Maneuver(SpacecraftId(0), m))
}

#[test]
fn each_part_lists_the_violation_open_at_its_end_until_it_is_closed() {
    // The filed burn at 6 h breaks the ceiling, 10 h mends it, 14 h breaks it again, less deeply.
    let edits = [prograde(10, -10.0), prograde(14, 9.0)];
    let done = run_on(bounded(&[CEILING]), "twice", &edits);
    let published = done.prediction.expect("published");
    let s = bounded(&[CEILING]);
    let mut plain =
        Run::new(done.estimate.0.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid");
    plain.constrain(&s.constraints).expect("accepted");
    let mut want = vec![];
    while plain.next_sample().expect("runs").is_some() {
        want.extend_from_slice(plain.violations());
    }
    want.extend_from_slice(plain.violations());
    let [first, second] = want[..] else { panic!("{want:?}") };
    assert!(first.end.is_some() && second.end.is_none() && second.worst > first.worst);
    assert_eq!(published.violations, want);
    let inside = listed_while_under_way(&done.parts, &want, 600 * Unit::Second);
    assert!(inside.iter().all(|&n| n > 0), "{inside:?}");
}

/// Checks that each part but the last lists a violation of `want`, the run's only constraint's, when it ends more than
/// `margin` inside it, and none when more than that outside all; counts for each the parts inside it.
fn listed_while_under_way(
    parts: &[Arc<Prediction>],
    want: &[Violation],
    margin: hifitime::Duration,
) -> Vec<usize> {
    let (last, before) = parts.split_last().expect("parts");
    let mut inside = vec![0; want.len()];
    for part in before {
        let at = part.samples.last().expect("samples").spacecraft[0].orbit.epoch;
        let within = |v: &Violation, by| {
            v.start.is_some_and(|s| s + by <= at) && v.end.is_none_or(|e| at <= e - by)
        };
        for (v, count) in want.iter().zip(&mut inside) {
            if within(v, margin) {
                let [open] = part.open[..] else { panic!("{:?}", part.open) };
                assert_eq!((open.start, open.end), (v.start, None));
                assert!(open.worst < 0.0 && open.worst >= v.worst, "{open:?}");
                *count += 1;
            }
        }
        if !want.iter().any(|v| within(v, -margin)) {
            assert_eq!(part.open, []);
        }
    }
    assert_eq!(last.open, []);
    inside
}

#[test]
fn a_run_that_fails_keeps_the_open_violation_in_its_last_part() {
    let whole = run_on(bounded(&[CEILING]), "open-whole", &[]).parts;
    let start = scenario().plan.world.state().spacecraft[0].orbit.epoch;
    let end = |p: &Arc<Prediction>| p.samples.last().expect("samples").spacecraft[0].orbit.epoch;
    // Right after a part's last sample, well after the burn: the failing part has no sample of its own.
    let at = whole.iter().map(end).find(|&e| e > start + 8 * Unit::Hour).expect("a part");
    // A speed whose square overflows: the run cannot go on past the maneuver.
    let delta_v = [1e200, 0.0, 0.0].into();
    let epoch = at + 30 * Unit::Second;
    let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
    let wild = Input::Schedule(Event::Maneuver(SpacecraftId(0), m));
    let parts = run_on(bounded(&[CEILING]), "open-wild", &[wild]).parts;
    let [.., before, last] = &parts[..] else { panic!("{} parts", parts.len()) };
    assert!(matches!(last.stop, Some(Err(_))) && last.samples.is_empty(), "{:?}", last.stop);
    let [open] = last.open[..] else { panic!("{:?}", last.open) };
    let burn = scenario().plan.schedule.events()[0].epoch();
    assert!((open.start.expect("begun") - burn).abs() < 1 * Unit::Microsecond);
    assert_eq!(Some((open.worst, open.at)), before.least[0]);
    assert_eq!(last.violations, []);
}

#[test]
fn with_every_reader_dropped_the_prediction_is_cancelled_and_the_record_is_whole() {
    let (held, waiting) = channel();
    let (release, released) = channel();
    let mut s = scenario();
    let function = Box::new(Gate(Mutex::new((0, held, released))));
    s.detectors = vec![vec![Detector { id: 0, function }]];
    let path = format!("{}/../../target/net-unread.rec", env!("CARGO_MANIFEST_DIR"));
    let session = spawn(s, File::create(&path).expect("creates"));
    waiting.recv().expect("held");
    drop(session.prediction);
    for input in inputs() {
        let (reply, outcome) = oneshot::channel();
        session.inputs.blocking_send((input, Some(reply))).expect("session runs");
        let _ = outcome.blocking_recv().expect("answered");
    }
    release.send(()).expect("held");
    // Without a releaser the gate no longer holds; it still tells of each 200 evaluations.
    drop(release);
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
    // The last plan's day is thousands of evaluations; cancelled, it takes one sample.
    assert_eq!(waiting.try_iter().count(), 0);
    let read = run("read", &inputs());
    assert_eq!(std::fs::read(path).expect("reads"), std::fs::read(read.path).expect("reads"));
}

/// `leo-24h` on the ephemeris, with `entries` before its spacecraft.
fn on_ephemeris(entries: &str) -> Scenario {
    let eph = "ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }";
    let toml = include_str!("../../../scenarios/leo-24h.toml")
        .replace(", mu_m3_s2 = 3.986004418e14", "")
        .replacen("[[spacecraft]]", &format!("{eph}\n{entries}\n[[spacecraft]]"), 1);
    parse(&toml, Format::Toml).expect("valid")
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn no_part_lists_an_eclipse_as_too_long_that_ends_within_its_limit() {
    let eclipsed = |limit: f64| {
        on_ephemeris(&format!(
            "constraints = [{{ eclipse = {{ name = \"e\", spacecraft = \"leo\", body = 399, \
             shadow = \"penumbra\", at_most_s = {limit} }} }}]"
        ))
    };
    let violations = |limit| {
        let s = eclipsed(limit);
        let mut plain = Run::new(s.plan, &s.forces, &s.detectors, &s.pairs).expect("valid");
        plain.constrain(&s.constraints).expect("accepted");
        let mut all = vec![];
        while plain.next_sample().expect("runs").is_some() {
            all.extend_from_slice(plain.violations());
        }
        all.extend_from_slice(plain.violations());
        all
    };
    // A violation of 1 s runs from 1 s into its eclipse to its end.
    let seconds = |v: &Violation| (v.end.expect("ends") - v.start.expect("begins")).to_seconds();
    let longest = 1.0 + violations(1.0).iter().map(seconds).fold(0.0, f64::max);
    assert_eq!(violations(longest + 1.0), []);
    let parts = run_on(eclipsed(longest + 1.0), "eclipse", &[]).parts;
    assert_eq!(parts.iter().flat_map(|p| &p.open).collect::<Vec<_>>(), Vec::<&Violation>::new());
    // Under a limit they break, an eclipse under way is listed: a step is under 300 s here.
    let limit = longest / 2.0;
    let parts = run_on(eclipsed(limit), "eclipse-half", &[]).parts;
    let inside = listed_while_under_way(&parts, &violations(limit), 300 * Unit::Second);
    assert!(inside.iter().sum::<usize>() > 0, "{inside:?}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn no_part_lists_a_daily_contact_as_open() {
    // A whole day of contact with one station: every stretch without it counts against the window.
    let entries = "stations = [{ name = \"turin\", latitude_deg = 45.0, longitude_deg = 7.5, height_m = 300.0, \
        min_elevation_deg = 0.0 }]\n\
        constraints = [{ contact = { name = \"c\", spacecraft = \"leo\", stations = [\"turin\"], \
        at_least_s = 86400.0 } }]";
    let parts = run_on(on_ephemeris(entries), "contact", &[]).parts;
    assert!(parts.iter().any(|p| !p.violations.is_empty()), "the day is judged, and broken");
    assert!(parts.iter().all(|p| p.open.is_empty()));
}
