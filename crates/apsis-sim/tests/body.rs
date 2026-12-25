//! Body-axes events in the run (ADR 0049) against `Propagator` arcs chained by hand, compared as `Debug` text.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver as Impulse, Thrust};
use apsis_core::propagator::{Checkpoint, Integrator, Method, Propagator, RawAttitude};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3};
use std::iter::from_fn;

const MU: f64 = 3.986004418e14;
const DRY: f64 = 800.0;
const PROP: f64 = 200.0;
const LEO: f64 = 6.878e6;
const END: f64 = 1530.0;
const ID: SpacecraftId = SpacecraftId(0);

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

fn orbit() -> State {
    let (v, i) = (1.005 * (MU / LEO).sqrt(), 51.6_f64.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * LEO, velocity }
}

fn forces(n: usize) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

fn integrator() -> Integrator {
    Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 }
}

fn mass_properties() -> MassProperties {
    let diag = |d: [f64; 3]| Matrix3::from_diagonal(&d.into());
    MassProperties::new(diag([100.0, 150.0, 200.0]), diag([0.2, 0.1, 0.3])).expect("physical")
}

fn tumble() -> Attitude {
    let orientation = UnitQuaternion::from_scaled_axis(Vector3::new(0.2, -0.4, 0.7));
    Attitude { orientation, rate: Vector3::repeat(1.0_f64.to_radians()) }
}

fn burn() -> FiniteBurn {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Body };
    FiniteBurn { start: at(600.5), duration: 300 * Unit::Second, thrust }
}

fn impulse() -> Impulse {
    Impulse { epoch: at(800.5), delta_v: [3.0, -4.0, 12.0].into(), axes: Axes::Body }
}

fn plan(crafts: &[bool], (burn_on, impulse_on): (bool, bool)) -> Plan {
    let config = crafts.iter().map(|&spin| SpacecraftConfig {
        name: "s".into(),
        dry_mass: DRY,
        drag: None,
        radiation: None,
        integrator: integrator(),
        mass_properties: spin.then(mass_properties),
        subsystems: None,
        control: None,
        vehicle: None,
    });
    let state = |&spin: &bool| SpacecraftState {
        orbit: orbit(),
        propellant_mass: PROP,
        covariance: None,
        attitude: spin.then(tumble),
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let world = WorldState { spacecraft: crafts.iter().map(state).collect() };
    let (b, i) = (Event::Burn(ID, burn()), Event::Maneuver(ID, impulse()));
    let events = [burn_on.then_some(b), impulse_on.then_some(i)];
    Plan {
        world: World::new(config.collect::<Vec<_>>().into(), world).expect("paired"),
        end: at(END),
        output: 60 * Unit::Second,
        schedule: Schedule::new(events.into_iter().flatten().collect()),
    }
}

fn with_covariance(mut p: Plan) -> Plan {
    let p0 = Covariance::new(&(Matrix6::identity() * 2.5)).expect("positive definite");
    p.world.spacecraft_mut(ID).expect("in world").covariance = Some(p0);
    p
}

fn drain(mut run: Run) -> Vec<WorldState> {
    let mut states: Vec<_> = from_fn(|| run.next_sample().expect("propagates").cloned()).collect();
    states.push(run.finish().expect("propagates").state().clone());
    states
}

fn run(p: &Plan) -> Vec<WorldState> {
    drain(Run::new(p.clone(), &forces(p.world.state().spacecraft.len()), &[], &[]).expect("valid"))
}

fn whole(w: &[WorldState], i: usize) -> Vec<String> {
    w.iter().map(|w| format!("{:?}", w.spacecraft[i])).collect()
}

/// The world's spacecraft at each sample and the attitude at each arc's end, from arcs cut at the burn and impulse.
fn chain(burn_on: bool, impulse: Option<Impulse>) -> (Vec<String>, Vec<Attitude>) {
    let burn = burn_on.then(burn);
    let stops = burn.iter().flat_map(|b| [b.start, b.stop(PROP)]);
    let mut cuts: Vec<_> = stops.chain(impulse.map(|i| i.epoch)).chain([at(END)]).collect();
    cuts.sort();
    let samples: Vec<_> = (1..=25).map(|k| at(60.0 * f64::from(k))).chain([at(END)]).collect();
    let (mut s, mut prop, mut a, mut from) = (orbit(), PROP, tumble(), at(0.0));
    let (mut out, mut ends) = (vec![], vec![]);
    for until in cuts {
        let dt = (until - from).to_seconds();
        let thrust = burn.filter(|b| b.start <= from && from < b.stop(PROP)).map(|b| b.thrust);
        let left = |t: f64| thrust.map_or(prop, |th| (prop - th.mass_flow() * t).max(0.0));
        let inertia = Some(mass_properties().at(prop));
        let (drag, radiation, flight) = (None, None, None);
        let (epoch, frame, mass) = (from, s.frame, DRY + prop);
        let segment = Segment { epoch, frame, mass, thrust, drag, radiation, inertia, flight };
        let raw = RawAttitude { q: a.orientation.into_inner(), rate: a.rate, h: 0.0 };
        let start = Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0, phi: None, attitude: Some(raw) };
        let f = forces(1);
        let mut p = Propagator::restore(segment, &f[0], &integrator(), dt, start).expect("arc");
        for sample in samples.iter().filter(|&&t| from < t && t <= until) {
            let t = (*sample - from).to_seconds();
            while p.checkpoint().t < t && !p.step().expect("steps") {}
            let reached = p.checkpoint();
            let y =
                if reached.t > t { p.interpolate(t).expect("inside the step") } else { reached.y };
            let (position, velocity) = (y.fixed_rows::<3>(0).into(), y.fixed_rows::<3>(3).into());
            let orbit = State { epoch: *sample, frame, position, velocity };
            let (propellant_mass, attitude) = (left(t), p.attitude(t).expect("inside the step"));
            let state = SpacecraftState {
                orbit,
                propellant_mass,
                covariance: None,
                attitude,
                subsystems: None,
                control: None,
                phase: Phase::Free,
            };
            out.push(format!("{state:?}"));
        }
        while !p.step().expect("steps") {}
        a = p.attitude(dt).expect("inside the step").expect("has an attitude");
        (s, prop, from) = (State { epoch: until, ..p.state() }, left(dt), until);
        ends.push(a);
        if let Some(i) = impulse.filter(|i| i.epoch == until) {
            s = i.to_inertial(&a.orientation).apply(&s).expect("inertial now");
        }
    }
    (out, ends)
}

#[test]
fn a_body_impulse_has_the_chained_arcs_samples_with_the_first_arcs_end_attitude_turning_it() {
    let want = chain(false, Some(impulse())).0;
    assert_eq!(whole(&run(&plan(&[true], (false, true)))[1..], 0), want);
}

#[test]
fn a_body_impulse_adds_the_body_vector_turned_by_the_attitude_not_the_body_vector() {
    let mut p = plan(&[true], (false, false));
    let before = run(&p)[10].spacecraft[0];
    let m = Impulse { epoch: at(600.0), ..impulse() };
    p.schedule = Schedule::new(vec![Event::Maneuver(ID, m)]);
    let added = run(&p)[10].spacecraft[0].orbit.velocity - before.orbit.velocity;
    let turned = before.attitude.expect("tumbles").orientation * m.delta_v;
    // 21.5 m/s from the body vector, of 26 at most; one arc integrated twice differs by ~1e-9 m/s (rtol 1e-13 of 7.6 km/s).
    assert!((turned - m.delta_v).norm() > 1.0);
    assert!((added - turned).norm() < 1e-7);
}

#[test]
fn a_body_burn_has_the_chained_arcs_samples_the_burns_arc_restored_with_the_body_thrust() {
    assert_eq!(whole(&run(&plan(&[true], (true, false)))[1..], 0), chain(true, None).0);
}

#[test]
fn a_body_impulse_in_a_body_burn_has_the_chained_arcs_samples_the_burns_arc_split_in_two() {
    assert_eq!(whole(&run(&plan(&[true], (true, true)))[1..], 0), chain(true, Some(impulse())).0);
}

#[test]
fn a_body_impulse_with_a_covariance_has_the_covariance_of_the_inertial_impulse_it_turns_into() {
    let turned = impulse().to_inertial(&chain(false, Some(impulse())).1[0].orientation);
    let [body, inertial] = [impulse(), turned].map(|m| {
        let mut p = with_covariance(plan(&[true], (false, false)));
        p.schedule = Schedule::new(vec![Event::Maneuver(ID, m)]);
        run(&p)
    });
    assert!(body.iter().all(|w| w.spacecraft[0].covariance.is_some()));
    assert_eq!(whole(&body, 0), whole(&inertial, 0));
}

#[test]
fn resume_after_every_sample_of_a_body_burn_ends_at_the_same_world() {
    let (p, f) = (plan(&[true], (true, false)), forces(1));
    let (want, mut run) = (whole(&run(&p), 0), Run::new(p.clone(), &f, &[], &[]).expect("valid"));
    for k in 0..want.len() {
        let rest = Run::resume(p.clone(), &f, &[], &[], run.checkpoint()).expect("valid");
        assert_eq!(whole(&drain(rest), 0), want[k..], "resumed from {k}");
        run.next_sample().expect("propagates");
    }
}

#[test]
fn a_fork_taken_during_a_body_burn_drained_equals_the_run_continued() {
    let (p, f) = (plan(&[true], (true, false)), forces(1));
    let (want, mut run) = (whole(&run(&p), 0), Run::new(p, &f, &[], &[]).expect("valid plan"));
    for k in 0..=15 {
        run.next_sample().expect("propagates");
        if k >= 11 {
            // Samples 11 (660 s) to 15 (900 s) are in the burn, 600.5 s to 900.5 s.
            let fork = run.fork().expect("forks").start().expect("valid branch");
            assert_eq!(whole(&drain(fork), 0), want[k + 1..], "fork after sample {k}");
        }
    }
}

#[test]
fn a_spacecraft_without_attitude_beside_a_body_burner_keeps_the_bits_it_has_alone() {
    let both = run(&plan(&[true, false], (true, true)));
    assert_eq!(whole(&both, 1), whole(&run(&plan(&[false], (false, false))), 0));
}

fn refused(p: Plan) -> Option<RunError> {
    Run::new(p, &forces(1), &[], &[]).err()
}

#[test]
fn a_body_impulse_without_an_attitude_is_an_invalid_plan() {
    assert_eq!(refused(plan(&[false], (false, true))), Some(RunError::InvalidPlan));
}

#[test]
fn a_body_burn_without_an_attitude_is_an_invalid_plan() {
    assert_eq!(refused(plan(&[false], (true, false))), Some(RunError::InvalidPlan));
}

#[test]
fn a_body_burn_with_a_covariance_is_an_invalid_plan() {
    assert_eq!(refused(with_covariance(plan(&[true], (true, false)))), Some(RunError::InvalidPlan));
}

/// `Branch::schedule` checks only the epoch; `Branch::start` is `Run::resume`, whose error is `InvalidPlan`.
#[test]
fn a_branch_scheduling_a_body_burn_without_attitude_is_an_invalid_plan_when_started() {
    let (f, p) = (forces(1), plan(&[false], (false, false)));
    let mut run = Run::new(p, &f, &[], &[]).expect("valid plan");
    run.next_sample().expect("propagates");
    let mut branch = run.fork().expect("forks");
    branch.schedule(Event::Burn(ID, burn())).expect("inside the branch");
    assert_eq!(branch.start().err(), Some(RunError::InvalidPlan));
}
