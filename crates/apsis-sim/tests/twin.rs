//! The live plan (ADR 0040): an estimate equals `Run::new` on the replaced world bit for bit, edits equal the plan
//! written so, refusals change nothing. Two spacecraft with point-mass gravity, a burn on the first and maneuvers
//! on the second; the plan spans 1500 s.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_sim::branch::BranchError::{NoSuchEvent, Outside, Spacecraft};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::digest;
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix6, Vector3};

const MU: f64 = 3.986004418e14;
const SPAN: f64 = 1500.0;

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

fn burn(start: f64, duration: f64) -> Event {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    let b = FiniteBurn { start: at(start), duration: duration * Unit::Second, thrust };
    Event::Burn(SpacecraftId(0), b)
}

fn maneuver_at(epoch: Epoch) -> Event {
    let m = ImpulsiveManeuver { epoch, delta_v: [1.0, 5.0, -4.0].into(), axes: Axes::Rtn };
    Event::Maneuver(SpacecraftId(1), m)
}

fn maneuver(s: f64) -> Event {
    maneuver_at(at(s))
}

fn plan(events: Vec<Event>) -> Plan {
    let state = |r: f64, k: f64| State {
        epoch: at(0.0),
        frame: FrameId::EARTH_J2000,
        position: Vector3::x() * r,
        velocity: Vector3::y() * k * (MU / r).sqrt(),
    };
    let covariance = Covariance::new(&(Matrix6::identity() * 1e4)).ok();
    let spacecraft = [state(6.878e6, 1.005), state(7e6, 1.1)].map(|orbit| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance,
        attitude: None,
        subsystems: None,
    });
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method, max_steps: 1_000_000 },
        mass_properties: None,
        subsystems: None,
    };
    let world =
        World::new([config.clone(), config].into(), WorldState { spacecraft: spacecraft.into() });
    let (end, output) = (at(SPAN), 60 * Unit::Second);
    Plan { world: world.expect("equal lengths"), end, output, schedule: Schedule::new(events) }
}

fn base() -> Plan {
    plan(vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0)])
}

fn forces() -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..2).map(|_| vec![Box::new(PointMass { mu: MU }) as _]).collect()
}

fn id(plan: &Plan) -> [u8; 32] {
    digest(plan, &MU).expect("serialises")
}

fn samples(plan: Plan, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<Option<WorldState>> {
    let mut run = Run::new(plan, forces, &[], &[]).expect("valid plan");
    let mut out = vec![];
    while out.last().is_none_or(Option::is_some) {
        out.push(run.next_sample().expect("propagates").cloned());
    }
    out
}

#[test]
fn an_estimate_equals_run_new_on_the_replaced_world_and_keeps_the_others() {
    let (f, scale) = (forces(), Matrix6::identity() * 25.0);
    // (estimate epoch, schedule of the new plan written by hand)
    let cases = [
        (0.0, vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0)]),
        (600.0, vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0)]),
        (780.0, vec![burn(780.0, 120.0), maneuver(1020.0), maneuver(1300.0)]),
        (900.0, vec![maneuver(1020.0), maneuver(1300.0)]),
        (1020.0, vec![maneuver(1300.0)]),
        (1080.0, vec![maneuver(1300.0)]),
    ];
    for (t, later) in cases {
        let kept: Vec<_> =
            base().schedule.events().iter().filter(|e| e.epoch() <= at(t)).copied().collect();
        let cut = Plan { end: at(t), schedule: Schedule::new(kept), ..base() };
        let mut world = Run::new(cut, &f, &[], &[]).expect("valid").finish().expect("propagates");
        let mut state = world.state().spacecraft[0].orbit;
        state.position += Vector3::new(100.0, -50.0, 20.0);
        let covariance = Covariance::new(&scale).expect("positive definite");
        let e = EstimatedState { state, covariance, provenance: Provenance::Given };
        let s = world.spacecraft_mut(SpacecraftId(0)).expect("two spacecraft");
        (s.orbit, s.covariance) = (state, Some(covariance));
        let hand = Plan { world, end: at(t + SPAN), schedule: Schedule::new(later), ..base() };

        let mut twin = Twin::new(base(), &f, &[], &[], &[]);
        twin.apply(&Input::Estimate(SpacecraftId(0), e)).expect("inside the plan");
        assert_eq!(id(twin.plan()), id(&hand), "plan at {t}");
        assert_eq!(samples(twin.plan().clone(), &f), samples(hand, &f), "run at {t}");
    }
}

#[test]
fn an_estimate_leaves_the_others_propagated_with_their_covariance_and_propellant() {
    let f = forces();
    let cut = Plan { end: at(780.0), schedule: Schedule::new(vec![burn(600.0, 300.0)]), ..base() };
    let old = Run::new(cut, &f, &[], &[]).expect("valid").finish().expect("propagates");
    let state = old.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    twin.apply(&Input::Estimate(
        SpacecraftId(0),
        EstimatedState { state, covariance, provenance: Provenance::Given },
    ))
    .expect("inside the plan");
    let new = twin.plan().world.state();
    assert_eq!(new.spacecraft[1], old.state().spacecraft[1]);
    assert_ne!(new.spacecraft[1].covariance, base().world.state().spacecraft[1].covariance);
    assert_eq!(new.spacecraft[0].propellant_mass, old.state().spacecraft[0].propellant_mass);
    assert!(new.spacecraft[0].propellant_mass < 200.0);
}

#[test]
fn schedule_and_cancel_give_the_plan_written_so() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let (added, last) = (maneuver(1400.0), maneuver(SPAN));
    twin.apply(&Input::Schedule(added)).expect("inside");
    twin.apply(&Input::Schedule(last)).expect("the end is inside");
    assert_eq!(
        id(twin.plan()),
        id(&plan(vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0), added, last]))
    );
    twin.apply(&Input::Cancel(maneuver(1020.0))).expect("scheduled");
    twin.apply(&Input::Cancel(added)).expect("scheduled");
    twin.apply(&Input::Cancel(last)).expect("scheduled");
    assert_eq!(id(twin.plan()), id(&plan(vec![burn(600.0, 300.0), maneuver(1300.0)])));
}

#[test]
fn an_event_outside_the_span_or_not_scheduled_is_refused_and_changes_nothing() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let past_end = maneuver_at(at(SPAN) + Unit::Nanosecond);
    let refusals = [
        (Input::Schedule(maneuver(0.0)), Outside),
        (Input::Schedule(past_end), Outside),
        (Input::Cancel(maneuver(0.0)), Outside),
        (Input::Cancel(maneuver(1000.0)), NoSuchEvent),
    ];
    for (input, error) in refusals {
        assert_eq!(twin.apply(&input), Err(RunError::Branch(error)));
        assert_eq!(id(twin.plan()), before);
    }
}

#[test]
fn an_event_for_an_unknown_spacecraft_is_refused_and_the_plan_still_forks() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let Event::Maneuver(_, m) = maneuver(1400.0) else { unreachable!() };
    let unknown = Input::Schedule(Event::Maneuver(SpacecraftId(2), m));
    assert_eq!(twin.apply(&unknown), Err(RunError::Branch(Spacecraft)));
    assert_eq!(id(twin.plan()), before);
    twin.fork().expect("the plan still runs");
}

#[test]
fn an_estimate_outside_the_plan_or_of_another_spacecraft_or_frame_is_refused_and_changes_nothing() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let state = base().world.state().spacecraft[0].orbit;
    let estimate = |state| EstimatedState { state, covariance, provenance: Provenance::Given };
    let early = State { epoch: at(-1.0), ..state };
    let other_frame = State { frame: FrameId::EARTH_ITRF93, ..state };
    let refusals = [(0, early, Outside), (2, state, Spacecraft), (0, other_frame, Spacecraft)];
    for (i, state, error) in refusals {
        assert_eq!(
            twin.apply(&Input::Estimate(SpacecraftId(i), estimate(state))),
            Err(RunError::Branch(error))
        );
        assert_eq!(id(twin.plan()), before);
    }
}

/// A twin fed three inputs with an estimate among them, and the fork it made before them.
fn fold(f: &[Vec<Box<dyn ForceModel>>]) -> (Twin<'_>, apsis_sim::branch::Provenance) {
    let state = State { epoch: at(300.0), ..base().world.state().spacecraft[0].orbit };
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let estimate = EstimatedState { state, covariance, provenance: Provenance::Given };
    let inputs = [
        Input::Schedule(maneuver(1400.0)),
        Input::Estimate(SpacecraftId(0), estimate),
        Input::Cancel(maneuver(1300.0)),
    ];
    let mut twin = Twin::new(base(), f, &[], &[], &[]);
    let fork = twin.fork().expect("plan runs").provenance();
    inputs.iter().try_for_each(|i| twin.apply(i)).expect("accepted");
    (twin, fork)
}

#[test]
fn equal_inputs_give_equal_plans() {
    let f = forces();
    assert_eq!(id(fold(&f).0.plan()), id(fold(&f).0.plan()));
}

#[test]
fn an_estimate_outdates_a_fork_of_the_old_plan() {
    let f = forces();
    let (twin, fork) = fold(&f);
    let origin = |plan: Plan| {
        let mut run = Run::new(plan, &f, &[], &[]).expect("valid");
        run.next_sample().expect("propagates");
        run.origin()
    };
    assert!(fork.current(&origin(base())));
    assert!(!fork.current(&origin(twin.plan().clone())));
    assert_eq!(twin.fork().expect("plan runs").provenance().origin, origin(twin.plan().clone()));
}
