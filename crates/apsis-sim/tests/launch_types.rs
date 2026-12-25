//! The launch types of ADR 0051 before a run flies them: a part's separation, and the refusals.

use apsis_core::ascent::{Firing, Vehicle};
use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Action, Event, Schedule};
use apsis_sim::twin::{Edit, Input, Twin};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::Matrix6;

const STACK: SpacecraftId = SpacecraftId(0);

fn at(t: i64) -> Epoch {
    Epoch::from_et_seconds(0.0) + Unit::Second * t
}

fn step(t: i64, action: Action) -> Event {
    Event::Ascent(STACK, at(t), action)
}

fn vehicle() -> Vehicle {
    Vehicle { liftoff: at(0), azimuth: 0.0, steering: vec![], aero: vec![] }
}

/// Three craft in low orbit for 10 s with `events`; with a `vehicle`, the first's, the others are attached to it.
fn plan(vehicle: Option<Vehicle>, events: Vec<Event>) -> Plan {
    let orbit = CartesianState {
        epoch: at(0),
        frame: FrameId::EARTH_J2000,
        position: [7e6, 0.0, 0.0].into(),
        velocity: [0.0, 7.5e3, 0.0].into(),
    };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 1.0,
        drag: None,
        radiation: None,
        integrator: Integrator {
            method: Method::Dop853 { rtol: 1e-9, atol: 1e-9 },
            max_steps: 1000,
        },
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let state = SpacecraftState {
        orbit,
        propellant_mass: 1.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let phase = vehicle.as_ref().map_or(Phase::Free, |_| Phase::Attached(STACK));
    let part = SpacecraftState { phase, ..state };
    let config = [SpacecraftConfig { vehicle, ..config.clone() }, config.clone(), config];
    let spacecraft = vec![state, part, part];
    Plan {
        world: World::new(config.into(), WorldState { spacecraft }).expect("equal lengths"),
        end: at(10),
        output: Unit::Second * 1,
        schedule: Schedule::new(events),
    }
}

fn forces() -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..3).map(|_| vec![Box::new(PointMass { mu: 3.986e14 }) as _]).collect()
}

fn ascent() -> Event {
    let firing = Firing { thrust: 1.0, slope: 0.0, isp: 300.0, exit_area: 0.0 };
    step(5, Action::Fire(STACK, firing))
}

#[test]
fn separation_is_the_epoch_of_the_parts_own_separate() {
    let events = vec![ascent(), step(7, Action::Separate(SpacecraftId(1)))];
    let plan = plan(Some(vehicle()), events);
    let found = [0, 1, 2].map(|i| plan.separation(SpacecraftId(i)));
    assert_eq!(found, [None, Some(at(7)), None]);
}

#[test]
fn a_run_refuses_a_vehicle_and_an_ascent_step() {
    let f = forces();
    let refused = |p| Run::new(p, &f, &[], &[]).err();
    assert_eq!(refused(plan(None, vec![])), None);
    assert_eq!(refused(plan(Some(vehicle()), vec![])), Some(RunError::InvalidPlan));
    assert_eq!(refused(plan(None, vec![ascent()])), Some(RunError::InvalidPlan));
}

#[test]
fn a_branch_edited_to_launch_does_not_start() {
    let f = forces();
    let mut run = Run::new(plan(None, vec![]), &f, &[], &[]).expect("valid plan");
    run.next_sample().expect("first sample");
    let fork = run.fork().expect("at a sample");

    let mut scheduled = fork.clone();
    scheduled.schedule(ascent()).expect("an edit of the schedule");
    assert_eq!(scheduled.start().err(), Some(RunError::InvalidPlan));

    let mut configured = fork;
    let config = configured.plan().world.config()[0].clone();
    let config = SpacecraftConfig { vehicle: Some(vehicle()), ..config };
    configured.configure(STACK, config, 1.0).expect("an edit of the config");
    assert_eq!(configured.start().err(), Some(RunError::InvalidPlan));
}

#[test]
fn a_twin_refuses_a_vehicle_and_an_ascent_step() {
    let f = forces();
    let launch = Twin::new(plan(Some(vehicle()), vec![]), &f, &[], &[], &[]);
    assert_eq!(launch.fork().err(), Some(RunError::InvalidPlan));

    let mut twin = Twin::new(plan(None, vec![]), &f, &[], &[], &[]);
    let edit = Input::Edit(Edit { remove: vec![], add: vec![ascent()] });
    assert_eq!(twin.apply(&edit), Err(RunError::InvalidPlan));
    assert_eq!(twin.apply(&Input::Schedule(ascent())), Err(RunError::InvalidPlan));
    assert_eq!(twin.plan().schedule.events(), []);

    // Before the step: the plan cut there would not hold it.
    let mut twin = Twin::new(plan(None, vec![ascent()]), &f, &[], &[], &[]);
    let orbit = twin.plan().world.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let state = CartesianState { epoch: at(1), ..orbit };
    let estimate = EstimatedState { state, covariance, provenance: Provenance::Given };
    assert_eq!(twin.apply(&Input::Estimate(STACK, estimate)), Err(RunError::InvalidPlan));
    assert_eq!(twin.plan().world.state().spacecraft[0].orbit, orbit);
}
