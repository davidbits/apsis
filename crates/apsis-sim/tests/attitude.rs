//! Attitude in the run (ADR 0049) against `Propagator` (T-0284) arcs chained by hand. Floats are compared as `Debug` text,
//! which prints them exactly and tells -0.0 from 0.0; events are off the 60 s samples, except in the last test.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver as Impulse, Thrust};
use apsis_core::propagator::{Checkpoint, Integrator, Method, Propagator, RawAttitude};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::run::{Plan, Run, RunCheckpoint};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{read, write};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3};
use std::{fmt::Debug, iter::from_fn};

const MU: f64 = 3.986004418e14;
const DRY: f64 = 800.0;
const PROP: f64 = 200.0;
const LEO: f64 = 6.878e6;
const END: f64 = 1530.0; // The plan's end, s: off the 60 s output, so the final world is not also a sample.

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

/// Radius `r` m at 1.005 times circular speed, inclination 51.6 deg, velocity perpendicular to the radius.
fn orbit(r: f64) -> State {
    let (v, i) = (1.005 * (MU / r).sqrt(), 51.6_f64.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn forces(n: usize) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

fn integrator() -> Integrator {
    Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 }
}

/// Moments 100, 150, 200 kg m^2 dry plus 0.2, 0.1, 0.3 m^2 per kg: 260 <= 285 (half the trace) at 200 kg is physical.
fn mass_properties() -> MassProperties {
    let diag = |d: [f64; 3]| Matrix3::from_diagonal(&d.into());
    MassProperties::new(diag([100.0, 150.0, 200.0]), diag([0.2, 0.1, 0.3])).expect("physical")
}

/// A degree a second about each body axis, from an orientation off every axis.
fn tumble() -> Attitude {
    let orientation = UnitQuaternion::from_scaled_axis(Vector3::new(0.2, -0.4, 0.7));
    Attitude { orientation, rate: Vector3::repeat(1.0_f64.to_radians()) }
}

/// ADR 0016's engine with a radial and a normal part, 300 s from 600.5 s: it ends inside the run.
fn burn() -> FiniteBurn {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    FiniteBurn { start: at(600.5), duration: 300 * Unit::Second, thrust }
}

fn impulse() -> Impulse {
    Impulse { epoch: at(800.5), delta_v: [0.0, 10.0, 0.0].into(), axes: Axes::Rtn }
}

fn events((burn_on, impulse_on): (bool, bool)) -> Vec<Event> {
    let (id, b, i) = (SpacecraftId(0), burn_on.then(burn), impulse_on.then(impulse));
    [b.map(|b| Event::Burn(id, b)), i.map(|i| Event::Maneuver(id, i))]
        .into_iter()
        .flatten()
        .collect()
}

fn plan(crafts: &[(f64, bool)], on: (bool, bool)) -> Plan {
    let config = crafts.iter().map(|&(_, spin)| SpacecraftConfig {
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
    let state = |&(r, spin): &(f64, bool)| SpacecraftState {
        orbit: orbit(r),
        propellant_mass: PROP,
        covariance: None,
        attitude: spin.then(tumble),
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let world = WorldState { spacecraft: crafts.iter().map(state).collect() };
    Plan {
        world: World::new(config.collect::<Vec<_>>().into(), world).expect("paired"),
        end: at(END),
        output: 60 * Unit::Second,
        schedule: Schedule::new(events(on)),
    }
}

fn tumbling() -> Plan {
    plan(&[(LEO, true)], (true, true))
}

fn drain(mut run: Run) -> Vec<WorldState> {
    let mut states: Vec<_> = from_fn(|| run.next_sample().expect("propagates").cloned()).collect();
    states.push(run.finish().expect("propagates").state().clone());
    states
}

fn run(p: &Plan) -> Vec<WorldState> {
    drain(Run::new(p.clone(), &forces(p.world.state().spacecraft.len()), &[], &[]).expect("valid"))
}

fn part<T: Debug>(w: &[WorldState], i: usize, f: impl Fn(&SpacecraftState) -> T) -> Vec<String> {
    w.iter().map(|w| format!("{:?}", f(&w.spacecraft[i]))).collect()
}

/// Orbit, propellant and covariance of spacecraft 0: all of it but the attitude.
fn core(states: &[WorldState]) -> Vec<String> {
    part(states, 0, |s| (s.orbit, s.propellant_mass, s.covariance))
}

fn attitudes(p: &Plan) -> Vec<String> {
    part(&run(p)[1..=25], 0, |s| s.attitude)
}

fn lines(run: Run) -> Vec<String> {
    part(&drain(run), 0, |s| *s)
}

/// [`tumbling`]'s run, whose attitude has left its start, so that a run ignoring it cannot equal itself.
fn uninterrupted() -> Vec<String> {
    let states = run(&tumbling());
    assert_ne!(states.last().expect("final").spacecraft[0].attitude, Some(tumble()));
    part(&states, 0, |s| *s)
}

/// The attitude at 60 s, 120 s ... 1500 s and the plan's end from `Propagator` arcs cut at the burn's start and
/// stop and the impulse. Each starts from the previous end's stored unit attitude, with its start's propellant tensor.
fn chain(burn_on: bool, impulse: Option<Impulse>) -> Vec<String> {
    let burn = burn_on.then(burn);
    let stops = burn.iter().flat_map(|b| [b.start, b.stop(PROP)]);
    let mut cuts: Vec<_> = stops.chain(impulse.map(|i| i.epoch)).chain([at(END)]).collect();
    cuts.sort();
    let samples: Vec<_> = (1..=25).map(|k| at(60.0 * f64::from(k))).chain([at(END)]).collect();
    let (mut s, mut prop, mut a, mut from, mut out) = (orbit(LEO), PROP, tumble(), at(0.0), vec![]);
    for until in cuts {
        let dt = (until - from).to_seconds();
        let thrust = burn.filter(|b| b.start <= from && from < b.stop(PROP)).map(|b| b.thrust);
        let inertia = Some(mass_properties().at(prop));
        let (drag, radiation, flight) = (None, None, None);
        let (epoch, frame, mass) = (from, s.frame, DRY + prop);
        let segment = Segment { epoch, frame, mass, thrust, drag, radiation, inertia, flight };
        let raw = RawAttitude { q: a.orientation.into_inner(), rate: a.rate, h: 0.0 };
        let start = Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0, phi: None, attitude: Some(raw) };
        let f = forces(1);
        let mut p = Propagator::restore(segment, &f[0], &integrator(), dt, start).expect("arc");
        for t in samples.iter().filter(|&&t| from < t && t <= until) {
            let t = (*t - from).to_seconds();
            while p.checkpoint().t < t && !p.step().expect("steps") {}
            out.push(format!("{:?}", p.attitude(t).expect("inside the step")));
        }
        while !p.step().expect("steps") {}
        a = p.attitude(dt).expect("inside the step").expect("has an attitude");
        s = State { epoch: until, ..p.state() };
        prop = thrust.map_or(prop, |th| (prop - th.mass_flow() * dt).max(0.0));
        if let Some(i) = impulse.filter(|i| i.epoch == until) {
            s = i.apply(&s).expect("at its epoch");
        }
        from = until;
    }
    out
}

#[test]
fn a_coasting_spacecrafts_samples_have_the_chained_arcs_attitude() {
    let p = plan(&[(LEO, true)], (false, false));
    assert_eq!(attitudes(&p), chain(false, None)[..25]);
    assert_eq!(part(&run(&p)[..1], 0, |s| s.attitude), part(&run(&p)[..1], 0, |_| Some(tumble())));
}

#[test]
fn across_an_impulse_the_samples_have_two_chained_arcs_attitude_the_second_from_the_stored_unit() {
    assert_eq!(
        attitudes(&plan(&[(LEO, true)], (false, true))),
        chain(false, Some(impulse()))[..25]
    );
}

#[test]
fn across_a_finite_burn_the_samples_have_the_chained_arcs_attitude_at_each_arcs_inertia() {
    assert_eq!(attitudes(&plan(&[(LEO, true)], (true, false))), chain(true, None)[..25]);
}

#[test]
fn coasting_leaves_the_orbit_and_propellant_the_same_bits_with_and_without_the_attitude() {
    let [spin, plain] = [true, false].map(|s| core(&run(&plan(&[(LEO, s)], (false, false)))));
    assert_eq!(spin, plain);
}

#[test]
fn a_burn_leaves_the_orbit_and_propellant_the_same_bits_with_and_without_the_attitude() {
    let [spin, plain] = [true, false].map(|s| core(&run(&plan(&[(LEO, s)], (true, true)))));
    assert_eq!(spin, plain);
}

#[test]
fn the_covariance_is_the_same_bits_with_and_without_the_attitude() {
    let [spin, plain] = [true, false].map(|s| {
        let mut p = plan(&[(LEO, s)], (true, false));
        let p0 = Covariance::new(&(Matrix6::identity() * 2.5)).expect("positive definite");
        p.world.spacecraft_mut(SpacecraftId(0)).expect("in world").covariance = Some(p0);
        run(&p)
    });
    assert!(spin.iter().all(|w| w.spacecraft[0].covariance.is_some()));
    assert_eq!(core(&spin), core(&plain));
}

#[test]
fn each_of_two_spacecraft_with_one_attitude_equals_itself_run_alone() {
    let both = run(&plan(&[(LEO, false), (26.56e6, true)], (true, false)));
    let alone = [plan(&[(LEO, false)], (true, false)), plan(&[(26.56e6, true)], (false, false))];
    for (i, p) in alone.iter().enumerate() {
        assert_eq!(part(&both, i, |s| *s), part(&run(p), 0, |s| *s), "spacecraft {i}");
    }
}

fn checkpoints(p: &Plan, f: &[Vec<Box<dyn ForceModel>>]) -> Vec<RunCheckpoint> {
    let mut run = Run::new(p.clone(), f, &[], &[]).expect("valid plan");
    let first = run.checkpoint();
    let next = || run.next_sample().expect("propagates").is_some().then(|| run.checkpoint());
    Some(first).into_iter().chain(from_fn(next)).collect()
}

#[test]
fn resume_after_every_sample_ends_at_the_same_world_attitude_included() {
    let (p, f, want) = (tumbling(), forces(1), uninterrupted());
    for (k, cp) in checkpoints(&p, &f).into_iter().enumerate() {
        let resumed = Run::resume(p.clone(), &f, &[], &[], cp).expect("valid checkpoint");
        assert_eq!(lines(resumed), want[k..], "resumed from {k}");
    }
}

#[test]
fn a_snapshot_written_mid_run_and_read_back_resumes_to_the_same_world() {
    let (p, f, want) = (tumbling(), forces(1), uninterrupted());
    let all = checkpoints(&p, &f);
    // Checkpoint k follows sample k - 1, at 60 (k - 1) s: 12 (660 s) is in the burn before the impulse (800.5 s), 15 (840 s)
    // after it and in the burn (to 900.5 s), 20 (1140 s) after the burn.
    for k in [12, 15, 20] {
        let mut file = vec![];
        write(&mut file, &p, &[MU], &all[k]).expect("writes to memory");
        let back = read(&file[..], &p, &[MU]).expect("own snapshot reads");
        assert_eq!(back, all[k], "checkpoint {k}");
        let resumed = Run::resume(p.clone(), &f, &[], &[], back).expect("valid checkpoint");
        assert_eq!(lines(resumed), want[k..], "snapshot at {k}");
    }
}

#[test]
fn a_fork_after_every_sample_drained_equals_the_run_continued() {
    let (f, want) = (forces(1), uninterrupted());
    let mut run = Run::new(tumbling(), &f, &[], &[]).expect("valid plan");
    let mut forks = vec![];
    while run.next_sample().expect("propagates").is_some() {
        forks.extend(run.fork());
    }
    assert_eq!(forks.len(), 26);
    for (k, b) in forks.into_iter().enumerate() {
        assert_eq!(lines(b.start().expect("valid branch")), want[k + 1..], "fork after sample {k}");
    }
}

#[test]
fn finish_alone_returns_the_chained_arcs_attitude_at_the_plans_end() {
    let f = forces(1);
    let end = Run::new(tumbling(), &f, &[], &[]).expect("valid plan").finish().expect("propagates");
    assert_eq!(part(&[end.state().clone()], 0, |s| s.attitude), chain(true, Some(impulse()))[25..]);
}

#[test]
fn a_sample_on_an_impulse_epoch_is_taken_after_it_with_the_preceding_arcs_attitude() {
    let on_sample = Impulse { epoch: at(600.0), ..impulse() };
    let mut p = plan(&[(LEO, true)], (false, false));
    p.schedule = Schedule::new(vec![Event::Maneuver(SpacecraftId(0), on_sample)]);
    assert_eq!(attitudes(&p), chain(false, Some(on_sample))[..25]);
}
