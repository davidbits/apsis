//! A live session on `leo-24h`, headless.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_net::session::Prediction;
use apsis_sim::branch::BranchError;
use apsis_sim::run::RunError;
use apsis_sim::snapshot::{SnapshotError, digest};
use apsis_sim::{schedule::Event, twin::Input, world::SpacecraftId, world::WorldState};
use apsis_viewer::source::Live;
use hifitime::{Epoch, Unit};
use nalgebra::Matrix6;
use std::time::{Duration, Instant};
use std::{fs::File, sync::Arc};

fn scenario(duration_s: &str) -> Scenario {
    let text = include_str!("../../../scenarios/leo-24h.toml");
    let text = text.replace("duration_s = 86400.0", &format!("duration_s = {duration_s}"));
    parse(&text, Format::Toml).expect("valid")
}

fn open(duration_s: &str) -> Live {
    Live::open(scenario(duration_s), File::create("/dev/null").expect("opens")).1
}

fn epoch(world: &WorldState) -> Epoch {
    world.spacecraft[0].orbit.epoch
}

/// Polls until the latest plan's prediction is shown; the bound, under a mutant's 20 s, only stops a hang.
fn predicted(live: &mut Live) -> Arc<Prediction> {
    let deadline = Instant::now() + Duration::from_secs(15);
    loop {
        live.poll();
        if let Some(prediction) = live.shown.prediction.clone().filter(|_| !live.shown.stale) {
            return prediction;
        }
        assert!(Instant::now() < deadline, "no prediction");
        std::thread::yield_now();
    }
}

fn accept(live: &Live, input: &Input) -> [u8; 32] {
    live.submit(*input).expect("room").blocking_recv().expect("answered").expect("accepted")
}

/// An inertial impulse along x, 5000 s after the shown plan's start.
fn maneuver(live: &Live, delta_v: f64) -> Event {
    let epoch = epoch(live.shown.plan.0.world.state()) + 5000 * Unit::Second;
    let delta_v = [delta_v, 0.0, 0.0].into();
    Event::Maneuver(SpacecraftId(0), ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial })
}

#[test]
fn it_opens_showing_the_scenarios_plan_and_no_prediction() {
    let s = scenario("86400.0");
    let (events, physics) = (s.plan.schedule.events().to_vec(), s.physics.clone());
    let published = digest(&s.plan, &s.physics).expect("serialises");
    let (scene, live) = Live::open(s, File::create("/dev/null").expect("opens"));
    assert_eq!((live.shown.plan.0.schedule.events(), live.shown.plan.1), (&*events, published));
    assert!(live.shown.prediction.is_none() && live.shown.predicted.is_none());
    assert!(!live.shown.stale && live.shown.past.is_empty() && scene.ephemeris.is_none());
    assert_eq!((scene.physics, scene.mu), (physics, Some(3.986_004_418e14)));
    live.close().expect("recorded");
}

#[test]
fn the_first_prediction_arrives_with_the_plan_it_was_computed_from() {
    let mut live = open("86400.0");
    let prediction = predicted(&mut live);
    assert_eq!(prediction.stop, Ok(()));
    assert_eq!(Ok(prediction.provenance.origin.plan), digest(&live.shown.plan.0, &()));
    assert_eq!(live.shown.predicted.as_ref().map(|p| p.1), Some(live.shown.plan.1));
    live.close().expect("recorded");
}

#[test]
fn after_an_accepted_input_the_old_prediction_is_stale_until_the_new_one_arrives() {
    // Ten days: the new prediction takes far longer than the one poll after the reply.
    let mut live = open("864000.0");
    let (old, first) = (predicted(&mut live), live.shown.plan.1);
    accept(&live, &Input::Schedule(maneuver(&live, 1.0)));
    live.poll();
    assert!(live.shown.stale);
    assert_eq!(live.shown.prediction.as_ref().map(|p| p.provenance), Some(old.provenance));
    assert_eq!(live.shown.predicted.as_ref().map(|p| p.1), Some(first));
    assert_ne!(predicted(&mut live).provenance, old.provenance);
    assert_eq!(live.shown.predicted.as_ref().map(|p| p.1), Some(live.shown.plan.1));
    live.close().expect("recorded");
}

#[test]
fn the_samples_before_an_estimates_epoch_are_kept_as_past() {
    let mut live = open("86400.0");
    let old = predicted(&mut live);
    let t = epoch(live.shown.plan.0.world.state()) + 3600 * Unit::Second;
    let orbit = old.samples.iter().find(|w| epoch(w) == t).expect("sampled").spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let given = EstimatedState { state: orbit, covariance, provenance: Provenance::Given };
    accept(&live, &Input::Estimate(SpacecraftId(0), given));
    predicted(&mut live);
    let before: Vec<Epoch> = old.samples.iter().map(epoch).filter(|&e| e < t).collect();
    // An hour of samples at 60 s, with or without one at the start itself.
    assert!(before.len() >= 59);
    assert_eq!(live.shown.past.iter().map(epoch).collect::<Vec<_>>(), before);
    live.close().expect("recorded");
}

#[test]
fn a_prediction_that_stops_on_an_error_is_shown_with_it() {
    let mut live = open("86400.0");
    // A speed whose square overflows: the run cannot go on past the maneuver.
    accept(&live, &Input::Schedule(maneuver(&live, 1e200)));
    let prediction = predicted(&mut live);
    assert!(prediction.stop.is_err(), "{:?}", prediction.stop);
    assert_ne!(prediction.samples.len(), 0);
    live.close().expect("recorded");
}

#[test]
fn an_accepted_inputs_reply_is_the_new_plans_digest() {
    let mut live = open("86400.0");
    let first = live.shown.plan.1;
    let reply = accept(&live, &Input::Cancel(live.shown.plan.0.schedule.events()[0]));
    live.poll();
    assert_eq!(reply, live.shown.plan.1);
    assert_ne!(reply, first);
    live.close().expect("recorded");
}

#[test]
fn a_refused_inputs_reply_is_its_error_and_the_plan_is_unchanged() {
    let mut live = open("86400.0");
    let first = live.shown.plan.1;
    let absent = Input::Cancel(maneuver(&live, 1.0));
    let reply = live.submit(absent).expect("room").blocking_recv().expect("answered");
    assert_eq!(reply, Err(RunError::Branch(BranchError::NoSuchEvent)));
    live.poll();
    assert_eq!((live.shown.plan.1, live.shown.plan.0.schedule.events().len()), (first, 1));
    live.close().expect("recorded");
}

#[test]
fn closing_returns_the_record_error() {
    let full = File::options().write(true).open("/dev/full").expect("opens");
    let (_, live) = Live::open(scenario("86400.0"), full);
    assert!(matches!(live.close(), Err(SnapshotError::Io(_))));
}
