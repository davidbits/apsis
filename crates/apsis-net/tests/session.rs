//! Sessions on `leo-24h` (ADR 0040): replies, record, estimate, prediction, a full channel, cancellation.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_io::session::read;
use apsis_net::session::{CAPACITY, Reply, Session, spawn};
use apsis_sim::branch::BranchError;
use apsis_sim::run::{Run, RunError};
use apsis_sim::schedule::Event;
use apsis_sim::snapshot::digest;
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::SpacecraftId;
use hifitime::Unit;
use nalgebra::Matrix6;
use std::fs::File;
use tokio::sync::oneshot;

const TARGET: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../target");

fn scenario() -> Scenario {
    parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
}

fn start(name: &str) -> (Session, String) {
    let path = format!("{TARGET}/net-session-{name}.rec");
    (spawn(scenario(), File::create(&path).expect("creates")), path)
}

fn maneuver(seconds: i64) -> Input {
    let epoch = scenario().plan.world.state().spacecraft[0].orbit.epoch + seconds * Unit::Second;
    let m = ImpulsiveManeuver { epoch, delta_v: [0.0, 0.01, 0.0].into(), axes: Axes::Rtn };
    Input::Schedule(Event::Maneuver(SpacecraftId(0), m))
}

fn estimate() -> Input {
    let orbit = scenario().plan.world.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    Input::Estimate(
        SpacecraftId(0),
        EstimatedState { state: orbit, covariance, provenance: Provenance::Given },
    )
}

fn send(session: &Session, input: &Input) -> oneshot::Receiver<Result<[u8; 32], RunError>> {
    let (reply, outcome): (Reply, _) = oneshot::channel();
    session.inputs.blocking_send((*input, Some(reply))).expect("session runs");
    outcome
}

fn inputs() -> [Input; 4] {
    let filed = scenario().plan.schedule.events()[0];
    [estimate(), Input::Cancel(filed), Input::Cancel(filed), maneuver(5000)]
}

fn finish(session: Session) {
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
}

#[test]
fn replies_carry_the_digest_or_the_error_and_the_record_folds_to_them() {
    let (session, path) = start("replies");
    let replies: Vec<_> =
        inputs().map(|i| send(&session, &i).blocking_recv().expect("answered")).into();
    finish(session);
    let s = scenario();
    let frames = read(File::open(path).expect("opens"), &s.plan, &s.physics).expect("reads");
    assert_eq!(frames.iter().map(|f| f.0).collect::<Vec<_>>(), inputs());
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
    for ((input, recorded), reply) in frames.iter().zip(&replies) {
        let folded =
            twin.apply(input).map(|()| digest(twin.plan(), &s.physics).expect("serialises"));
        assert_eq!(folded, *reply);
        assert_eq!(folded.ok(), *recorded);
    }
    assert_eq!(replies[2], Err(RunError::Branch(BranchError::NoSuchEvent)));
    assert!(replies[0].is_ok() && replies[1].is_ok() && replies[3].is_ok());
}

#[test]
fn estimate_holds_the_last_accepted_plan_and_its_digest() {
    let (session, _) = start("estimate");
    let last = inputs()
        .map(|i| send(&session, &i).blocking_recv().expect("answered"))
        .into_iter()
        .rev()
        .find_map(Result::ok);
    let estimate = session.estimate.clone();
    finish(session);
    let held = estimate.borrow();
    assert_eq!(Some(held.1), last);
    assert_eq!(digest(&held.0, &scenario().physics).expect("serialises"), held.1);
}

#[test]
fn a_prediction_is_published_for_the_last_plan() {
    let (session, _) = start("prediction");
    let _ = inputs().map(|i| send(&session, &i).blocking_recv());
    let (estimate, prediction) = (session.estimate.clone(), session.prediction.clone());
    finish(session);
    let s = scenario();
    let live = |plan| Run::new(plan, &s.forces, &s.detectors, &s.pairs).expect("valid").origin();
    let published = prediction.borrow().clone().expect("published");
    assert!(published.provenance.current(&live(estimate.borrow().0.clone())));
    assert!(!published.provenance.current(&live(s.plan.clone())));
    assert!(published.samples.len() > 100);
    assert_eq!(published.stop, Ok(()));
}

#[test]
fn a_full_channel_loses_nothing() {
    let (session, path) = start("full");
    let count = i64::try_from(CAPACITY).expect("fits") + 200;
    for k in 0..count {
        session.inputs.blocking_send((maneuver(100 + k), None)).expect("session runs");
    }
    finish(session);
    let s = scenario();
    let frames = read(File::open(path).expect("opens"), &s.plan, &s.physics).expect("reads");
    assert_eq!(i64::try_from(frames.len()), Ok(count));
    assert!(frames.iter().all(|f| f.1.is_some()));
}

#[test]
fn a_new_plan_cancels_the_prediction_of_the_old_one() {
    let (session, _) = start("cancel");
    let mut prediction = session.prediction.clone();
    let collector = std::thread::spawn(move || {
        let rt = tokio::runtime::Builder::new_current_thread().build().expect("runtime");
        let mut seen = vec![];
        rt.block_on(async {
            while prediction.changed().await.is_ok() {
                seen.push(
                    prediction
                        .borrow_and_update()
                        .clone()
                        .expect("published")
                        .provenance
                        .origin
                        .plan,
                );
            }
        });
        seen
    });
    let epochs = (1..=20).map(|k| maneuver(100 * k)).collect::<Vec<_>>();
    let sent: Vec<_> = epochs.iter().map(|i| send(&session, i)).collect();
    assert!(sent.into_iter().all(|r| r.blocking_recv().expect("answered").is_ok()));
    finish(session);
    let s = scenario();
    let origin = |plan: &_| {
        Run::new(Clone::clone(plan), &s.forces, &s.detectors, &s.pairs)
            .expect("valid")
            .origin()
            .plan
    };
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
    let mut order = vec![origin(&s.plan)];
    for input in &epochs {
        twin.apply(input).expect("accepted");
        order.push(origin(twin.plan()));
    }
    let ranks: Vec<_> = collector
        .join()
        .expect("collects")
        .iter()
        .map(|p| order.iter().position(|o| o == p).expect("a known plan"))
        .collect();
    assert!(ranks.is_sorted());
    assert_eq!(ranks.last(), Some(&epochs.len()));
}

#[test]
fn the_same_inputs_give_byte_identical_records() {
    let record = |name| {
        let (session, path) = start(name);
        let _ = inputs().map(|i| send(&session, &i).blocking_recv());
        finish(session);
        std::fs::read(path).expect("reads")
    };
    assert_eq!(record("twin-a"), record("twin-b"));
}

#[test]
fn dropping_every_sender_ends_the_thread_ok() {
    let (session, _) = start("drop");
    let other = session.inputs.clone();
    drop(other);
    drop(session.inputs);
    assert!(matches!(session.thread.join(), Ok(Ok(()))));
}
