//! Sessions on `leo-24h` (ADR 0040): replies, record, estimate, prediction, a full channel, cancellation.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::filter::{Measurement, Observation};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::{force::Segment, propagator::EventFunction};
use apsis_io::{scenario::*, session::*};
use apsis_net::session::{CAPACITY, Prediction, spawn};
use apsis_sim::constraint::{Constraint, Level, Limit};
use apsis_sim::optimise::Element;
use apsis_sim::snapshot::SnapshotError;
use apsis_sim::{branch::*, run::*, schedule::Event, snapshot::digest, twin::*, world::*};
use hifitime::Unit;
use nalgebra::{Matrix6, Vector6};
use std::{fs::File, sync::Arc};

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
    prediction: Option<Arc<Prediction>>,
}

fn run(name: &str, inputs: &[Input]) -> Done {
    run_on(scenario(), name, inputs)
}

fn run_on(s: Scenario, name: &str, inputs: &[Input]) -> Done {
    let path = format!("{}/../../target/net-{name}.rec", env!("CARGO_MANIFEST_DIR"));
    let session = spawn(s, File::create(&path).expect("creates"));
    let (estimate, prediction) = (session.estimate.clone(), session.prediction.clone());
    let mut replies = vec![];
    for &input in inputs {
        let (reply, outcome) = tokio::sync::oneshot::channel();
        session.inputs.blocking_send((input, Some(reply))).expect("session runs");
        replies.push(outcome);
    }
    let replies = replies.into_iter().map(|r| r.blocking_recv().expect("answered")).collect();
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
    Done {
        replies,
        path,
        estimate: estimate.borrow().clone(),
        prediction: prediction.borrow().clone(),
    }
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
    assert_eq!(frames.iter().map(|f| f.0).collect::<Vec<_>>(), inputs());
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
    assert_eq!(published.stop, Ok(()));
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
    assert_eq!(published.stop, Ok(()));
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
    assert_eq!(recorded(&scenario(), &done.path).iter().map(|f| f.0).collect::<Vec<_>>(), all);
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
        0x17, 0x30, 0x3a, 0x90, 0xac, 0xf2, 0xfc, 0x47, 0x2b, 0xe1, 0xe3, 0x87, 0x6d, 0xc4, 0x85,
        0x9d, 0xc1, 0x35, 0xc7, 0x48, 0x6e, 0x51, 0x2f, 0x31, 0x37, 0xa8, 0xfc, 0xa0, 0x84, 0x58,
        0xa1, 0x7a,
    ];
    let bytes = std::fs::read(run("pinned", &inputs()).path).expect("reads");
    // A failure means the bytes of the record or the plan's encoding changed.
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
