//! Sessions on `leo-24h` (ADR 0040): replies, record, estimate, prediction, a full channel, cancellation.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_io::{scenario::*, session::*};
use apsis_net::session::{CAPACITY, Prediction, spawn};
use apsis_sim::{branch::*, run::*, schedule::Event, snapshot::digest, twin::*, world::*};
use hifitime::Unit;
use nalgebra::Matrix6;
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
    seen: Vec<[u8; 32]>,
}

fn run(name: &str, inputs: &[Input]) -> Done {
    let path = format!("{}/../../target/net-{name}.rec", env!("CARGO_MANIFEST_DIR"));
    let session = spawn(scenario(), File::create(&path).expect("creates"));
    let (estimate, mut prediction) = (session.estimate.clone(), session.prediction.clone());
    let collector = std::thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_current_thread().build().expect("runtime");
        let mut seen = vec![];
        rt.block_on(async {
            while prediction.changed().await.is_ok() {
                let published = prediction.borrow_and_update().clone().expect("published");
                seen.push(published.provenance.origin.plan);
            }
        });
        (seen, prediction.borrow().clone())
    });
    let mut replies = vec![];
    for &input in inputs {
        let (reply, outcome) = tokio::sync::oneshot::channel();
        session.inputs.blocking_send((input, Some(reply))).expect("session runs");
        replies.push(outcome);
    }
    let replies = replies.into_iter().map(|r| r.blocking_recv().expect("answered")).collect();
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
    let (seen, prediction) = collector.join().expect("collects");
    Done { replies, path, estimate: estimate.borrow().clone(), prediction, seen }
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
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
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

#[test]
fn a_full_channel_loses_nothing() {
    let all: Vec<_> = (100..).take(CAPACITY + 200).map(maneuver).collect();
    let done = run("full", &all);
    assert_eq!(recorded(&scenario(), &done.path).iter().map(|f| f.0).collect::<Vec<_>>(), all);
}

#[test]
fn a_new_plan_cancels_the_prediction_of_the_old_one() {
    let all: Vec<_> = (1..=20).map(|k| maneuver(100 * k)).collect();
    let done = run("cancel", &all);
    let s = scenario();
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
    let mut order = vec![origin(&s, &s.plan).plan];
    for input in &all {
        twin.apply(input).expect("accepted");
        order.push(origin(&s, twin.plan()).plan);
    }
    let rank = |p| order.iter().position(|o| o == p).expect("a known plan");
    let ranks: Vec<_> = done.seen.iter().map(rank).collect();
    assert!(ranks.is_sorted());
    assert_eq!(ranks.last(), Some(&all.len()));
}

#[test]
fn the_same_inputs_give_byte_identical_records() {
    let record = |name| std::fs::read(run(name, &inputs()).path).expect("reads");
    assert_eq!(record("twin-a"), record("twin-b"));
}

#[test]
fn dropping_every_sender_ends_the_thread_ok() {
    let session = spawn(scenario(), File::create("/dev/null").expect("opens"));
    drop(session.inputs);
    assert!(matches!(session.thread.join(), Ok(Ok(()))));
}
