//! The run over a world (ADRs 0011, 0015) against `kepler::propagate` chained through each spacecraft's burns.

use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver as Burn};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::subsystem::{Failure, Mode, SubsystemState, Subsystems};
use apsis_core::{frame::FrameId, kepler, state::CartesianState as State};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::Vector3;
use std::{ops::Range, slice::from_ref, sync::Arc};

const MU: f64 = 3.986004418e14;
/// The ADR 0011 prototype measured at most 1.2e-5 m at rtol = atol = 1e-13; 1e-4 m leaves a factor of 8.
const POSITION_TOL: f64 = 1e-4;
/// The prototype measured at most 1.5e-7 m/s at the looser rtol = atol = 1e-12; 1e-6 m/s leaves a factor of 6.
const VELOCITY_TOL: f64 = 1e-6;

/// Prototype position tolerances, m: ADR 0011's LEO figure for spacecraft 0 and 1; 1e-3 for spacecraft 2
/// (e = 0.69), ten times the 1.015e-4 the T-0057 worker measured on it over 24 h (DOP853 truncation at
/// rtol = atol = 1e-13, bit-identical to its run alone). Velocity keeps its tolerance: the orbit gives no scaling.
const PROTOTYPE_POSITION_TOL: [f64; 3] = [POSITION_TOL, POSITION_TOL, 1e-3];

fn secs(n: i64) -> Duration {
    n * Unit::Second
}

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

/// Radius `r` m at `k` times circular speed, inclination `deg`, velocity perpendicular to the radius.
fn orbit(r: f64, k: f64, deg: f64) -> State {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: start(), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn initial() -> State {
    orbit(6.878e6, 1.005, 51.6)
}

fn three() -> [State; 3] {
    [initial(), orbit(26.56e6, 1.0, 55.0), orbit(7e6, 1.3, 63.4)]
}

/// Dry mass 1 kg, no propellant: point-mass gravity ignores mass, the propagator wants it positive.
fn world(orbits: &[State], method: Method) -> World {
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let config: Arc<[_]> = orbits
        .iter()
        .map(|_| SpacecraftConfig {
            name: "s".into(),
            dry_mass: 1.0,
            drag: None,
            radiation: None,
            integrator,
            mass_properties: None,
            subsystems: None,
            control: None,
            vehicle: None,
        })
        .collect();
    let spacecraft = orbits.iter().map(|&orbit| SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    World::new(config, WorldState { spacecraft: spacecraft.collect() }).expect("equal lengths")
}

fn forces(n: usize) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

fn burn(at: Duration, axes: Axes, dv: [f64; 3]) -> Burn {
    Burn { epoch: start() + at, delta_v: dv.into(), axes }
}

/// 10 m/s transverse at 7 h 13 min 37.123456789 s, between the samples at 7:13 and 7:14.
fn prototype_burn() -> Burn {
    let at = 7 * Unit::Hour + 13 * Unit::Minute + secs(37) + 123_456_789 * Unit::Nanosecond;
    burn(at, Axes::Rtn, [0.0, 10.0, 0.0])
}

fn world_plan(orbits: &[State], output: Duration, end: Duration, burns: &[(u32, Burn)]) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let events = burns.iter().map(|&(id, b)| Event::Maneuver(SpacecraftId(id), b));
    Plan {
        world: world(orbits, method),
        end: start() + end,
        output,
        schedule: Schedule::new(events.collect()),
    }
}

fn plan(output: Duration, end: Duration, burns: &[Burn]) -> Plan {
    world_plan(&[initial()], output, end, &burns.iter().map(|&b| (0, b)).collect::<Vec<_>>())
}

fn day_plan(output: Duration) -> Plan {
    plan(output, 24 * Unit::Hour, &[prototype_burn()])
}

/// Six burns, interleaved and not in epoch order: off the grid on 0 and 2, one on the 3 h sample, and
/// at 9:41:20.5 one on 0 between two on 2.
fn burns() -> [(u32, Burn); 6] {
    let shared = 9 * Unit::Hour + 41 * Unit::Minute + secs(20) + 500 * Unit::Millisecond;
    let rtn = |at, dv| burn(at, Axes::Rtn, dv);
    [
        (0, prototype_burn()),
        (2, rtn(shared, [0.0, 10.0, 0.0])),
        (0, rtn(shared, [2.0, 0.0, 3.0])),
        (2, rtn(3600 * Unit::Second + secs(437) + 250 * Unit::Millisecond, [1.0, 5.0, -4.0])),
        (2, rtn(shared, [0.0, 0.0, 10.0])),
        (0, burn(3 * Unit::Hour, Axes::Inertial, [3.0, 0.0, 4.0])),
    ]
}

/// Spacecraft `id`'s burns in epoch order, same-epoch ones in input order.
fn burns_of(id: usize) -> Vec<Burn> {
    let mut own: Vec<_> = burns().into_iter().filter(|b| b.0 as usize == id).map(|b| b.1).collect();
    own.sort_by_key(|b| b.epoch);
    own
}

fn prototype(output: Duration, burns: &[(u32, Burn)]) -> Plan {
    world_plan(&three(), output, 24 * Unit::Hour, burns)
}

fn drain(mut run: Run) -> (Vec<WorldState>, World) {
    let mut samples = vec![];
    while let Some(s) = run.next_sample().expect("propagates") {
        samples.push(s.clone());
    }
    (samples, run.finish().expect("propagates"))
}

fn run_world(plan: Plan) -> (Vec<WorldState>, World) {
    let n = plan.world.state().spacecraft.len();
    drain(Run::new(plan, &forces(n), &[], &[]).expect("valid plan"))
}

fn track(samples: &[WorldState], i: usize) -> Vec<State> {
    samples.iter().map(|s| s.spacecraft[i].orbit).collect()
}

/// Epoch, orbit and propellant bit patterns of spacecraft `ids` in each state: `==` would equate -0.0 and 0.0.
fn bits(states: &[WorldState], ids: Range<usize>) -> Vec<(Epoch, Vec<u64>)> {
    let words = |s: &SpacecraftState| {
        let (o, m) = (&s.orbit, s.propellant_mass);
        (o.epoch, o.position.iter().chain(&o.velocity).chain([&m]).map(|x| x.to_bits()).collect())
    };
    states.iter().flat_map(|w| w.spacecraft[ids.clone()].iter().map(words)).collect()
}

/// The samples followed by the final state.
fn with_end(samples: &[WorldState], end: &World) -> Vec<WorldState> {
    [samples, from_ref(end.state())].concat()
}

/// Spacecraft 0's samples and final orbit of a one-spacecraft world.
fn pull(plan: Plan) -> (Vec<State>, State) {
    let (samples, last) = run_world(plan);
    (track(&samples, 0), last.state().spacecraft[0].orbit)
}

/// The analytical state at `epoch` from `from`, with each burn at or before it applied to the coasting state.
/// The orbit is Earth-centred, so it advances over the TT seconds elapsed (ADR 0043).
fn reference(from: &State, burns: &[Burn], epoch: Epoch) -> State {
    let coast = |s: &State, to: Epoch| State {
        epoch: to,
        ..kepler::propagate(s, MU, (to.to_tt_duration() - s.epoch.to_tt_duration()).to_seconds())
    };
    let mut s = *from;
    for b in burns.iter().filter(|b| b.epoch <= epoch) {
        s = b.apply(&coast(&s, b.epoch)).expect("burn at its epoch");
    }
    coast(&s, epoch)
}

fn fits(s: &State, from: &State, burns: &[Burn], position_tol: f64) -> bool {
    let want = reference(from, burns, s.epoch);
    (s.position - want.position).norm() < position_tol
        && (s.velocity - want.velocity).norm() < VELOCITY_TOL
}

fn matches(s: &State, burns: &[Burn]) -> bool {
    fits(s, &initial(), burns, POSITION_TOL)
}

/// The 11th sample of a 20 min run, which is at 10 min.
fn at_10(burns: &[Burn]) -> State {
    pull(plan(secs(60), secs(1200), burns)).0[10]
}

#[test]
fn samples_sit_on_the_grid_in_the_plan_frame_and_the_last_ends_at_or_before_end() {
    let burns = [prototype_burn()];
    for end in [24 * Unit::Hour, 24 * Unit::Hour + secs(17)] {
        let (samples, last) = pull(plan(secs(60), end, &burns));
        assert_eq!(samples.len(), 1441);
        for (k, s) in (0..).zip(&samples) {
            assert_eq!((s.epoch, s.frame), (start() + secs(60) * k, initial().frame));
        }
        assert!(last.epoch == start() + end && matches(&last, &burns));
    }
}

#[test]
fn every_sample_matches_the_chained_solution_and_the_burn_shows_in_the_later_one() {
    let (samples, last) = pull(day_plan(secs(60)));
    assert!(samples.iter().chain([&last]).all(|s| matches(s, &[prototype_burn()])));
    assert!(matches(&samples[433], &[]));
    // Over the 23 s coast gravity (n^2 = 1.2e-6 /s^2) shifts the 10 m/s by n^2 dv t^2 / 2 = 3e-3 m/s.
    let dv =
        (samples[434].velocity - reference(&initial(), &[], samples[434].epoch).velocity).norm();
    assert!((dv - 10.0).abs() < 1e-2, "{dv}");
}

#[test]
fn burn_on_a_sample_epoch_is_in_that_sample_and_not_the_one_before() {
    for (k, at) in [(0, 0), (10, 600), (20, 1200)] {
        let b = burn(secs(at), Axes::Inertial, [3.0, 0.0, 4.0]);
        let (samples, last) = pull(plan(secs(60), secs(1200), &[b]));
        assert!(k == 0 || matches(&samples[k - 1], &[]), "before {at}");
        assert!(matches(&samples[k], &[b]) && matches(&last, &[b]), "at {at}");
    }
}

#[test]
fn same_epoch_burns_apply_in_input_order_each_to_the_previous_result() {
    let rtn = |dv| burn(secs(600), Axes::Rtn, dv);
    let [a, b] = [rtn([0.0, 10.0, 0.0]), rtn([0.0, 0.0, 10.0])];
    let (in_order, swapped) = (at_10(&[a, b]), at_10(&[b, a]));
    assert!(matches(&in_order, &[a, b]) && matches(&swapped, &[b, a]));
    // A radial burn would commute with the transverse one. A normal one tilts the transverse axis by
    // dv_N / v, so the orders differ by dv_T * dv_N / v = 100 / 7.6e3 = 1.3e-2 m/s; assert a tenth of it.
    assert!((in_order.velocity - swapped.velocity).norm() > 1e-3);
}

#[test]
fn two_inertial_burns_at_one_epoch_equal_one_burn_of_their_sum() {
    let [a, b] = [[1.0, 2.0, 3.0], [4.0, -5.0, 6.0]].map(|dv| burn(secs(600), Axes::Inertial, dv));
    let sum = burn(secs(600), Axes::Inertial, [5.0, -3.0, 9.0]);
    // Summing first rounds differently from adding twice: 1e-9 m/s is about 1e3 ulp of 7.6 km/s.
    assert!((at_10(&[a, b]).velocity - at_10(&[sum]).velocity).norm() < 1e-9);
}

#[test]
fn final_state_is_bit_identical_at_any_output_rate() {
    let [a, b, c] =
        [7, 60, 3600].map(|n| bits(from_ref(run_world(day_plan(secs(n))).1.state()), 0..1));
    assert!(a == b && b == c);
}

/// A run resumed from the checkpoint after every sample gives the straight run's later samples and end.
fn assert_resumes_identically(p: &Plan) {
    let n = p.world.state().spacecraft.len();
    let f = forces(n);
    let (samples, last) = run_world(p.clone());
    assert_eq!(bits(&run_world(p.clone()).0, 0..n), bits(&samples, 0..n), "a fresh run differs");
    let mut run = Run::new(p.clone(), &f, &[], &[]).expect("valid plan");
    let mut at = vec![run.checkpoint()];
    while let Some(s) = run.next_sample().expect("propagates").cloned() {
        at.push(run.checkpoint());
        assert_eq!(at.last().map(|cp| &cp.world), Some(&s));
    }
    assert_eq!(at.len(), samples.len() + 1);
    for (k, cp) in at.into_iter().enumerate() {
        let copy = cp.clone();
        assert_eq!((&copy, copy.spacecraft.len()), (&cp, f.len()), "clone {k}");
        let (rest, end) =
            drain(Run::resume(p.clone(), &f, &[], &[], cp).expect("valid checkpoint"));
        let (got, want) = (with_end(&rest, &end), with_end(&samples[k..], &last));
        assert_eq!(bits(&got, 0..n), bits(&want, 0..n), "{k}");
    }
}

#[test]
fn resume_from_a_checkpoint_after_every_sample_is_bit_identical() {
    // The burn at 7:13:37 lies between samples 43 and 44, so this resumes before, just before and after it.
    assert_resumes_identically(&day_plan(secs(600)));
}

#[test]
fn each_spacecraft_integrates_with_its_own_method_as_it_would_alone_and_resumes() {
    let methods = [Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, Method::Rk4 { step: 10.0 }];
    let alone =
        methods.map(|m| Plan { world: world(&[initial()], m), ..plan(secs(60), secs(7200), &[]) });
    let config: Arc<[_]> = alone.iter().map(|p| p.world.config()[0].clone()).collect();
    let state = WorldState { spacecraft: vec![alone[0].world.state().spacecraft[0]; 2] };
    let both =
        Plan { world: World::new(config, state).expect("equal lengths"), ..alone[0].clone() };
    let samples = run_world(both.clone()).0;
    for (i, p) in alone.into_iter().enumerate() {
        assert_eq!(bits(&samples, i..i + 1), bits(&run_world(p).0, 0..1));
    }
    assert_resumes_identically(&both);
}

#[test]
fn resume_of_the_prototype_world_is_bit_identical() {
    assert_resumes_identically(&prototype(secs(600), &burns()));
}

#[test]
fn prototype_world_matches_each_spacecrafts_chained_solution_at_every_sample_in_id_order() {
    let (samples, last) = run_world(prototype(secs(60), &burns()));
    assert_eq!(samples.len(), 1441);
    for (k, s) in (0..).zip(&samples) {
        for (i, sc) in s.spacecraft.iter().enumerate() {
            assert_eq!(sc.orbit.epoch, start() + secs(60) * k);
            assert!(
                fits(&sc.orbit, &three()[i], &burns_of(i), PROTOTYPE_POSITION_TOL[i]),
                "sample {k} of {i}"
            );
        }
    }
    for (i, sc) in last.state().spacecraft.iter().enumerate() {
        assert!(
            sc.orbit.epoch == start() + 24 * Unit::Hour
                && fits(&sc.orbit, &three()[i], &burns_of(i), PROTOTYPE_POSITION_TOL[i])
        );
    }
}

#[test]
fn each_spacecraft_is_bit_identical_to_the_same_spacecraft_run_alone() {
    let (samples, last) = run_world(prototype(secs(60), &burns()));
    for (i, orbit) in three().iter().enumerate() {
        let own: Vec<_> =
            burns().into_iter().filter(|b| b.0 as usize == i).map(|b| (0, b.1)).collect();
        let (alone, end) = run_world(world_plan(&[*orbit], secs(60), 24 * Unit::Hour, &own));
        let (got, want) = (with_end(&samples, &last), with_end(&alone, &end));
        assert_eq!(bits(&got, i..i + 1), bits(&want, 0..1), "{i}");
    }
}

#[test]
fn same_epoch_burns_on_one_spacecraft_apply_in_input_order() {
    let (_, last) = run_world(prototype(secs(60), &burns()));
    let (end, init) = (&last.state().spacecraft[2].orbit, &three()[2]);
    let mut swapped = burns_of(2);
    swapped.swap(1, 2);
    let tol = PROTOTYPE_POSITION_TOL[2];
    assert!(fits(end, init, &burns_of(2), tol) && !fits(end, init, &swapped, tol));
}

#[test]
fn a_burn_on_another_spacecraft_at_the_same_epoch_leaves_spacecraft_2_unchanged() {
    let (samples, last) = run_world(prototype(secs(60), &burns()));
    let without_burn_on_zero: Vec<_> =
        burns().into_iter().enumerate().filter(|b| b.0 != 2).map(|b| b.1).collect();
    let (rest, rest_last) = run_world(prototype(secs(60), &without_burn_on_zero));
    let (got, want) = (with_end(&samples, &last), with_end(&rest, &rest_last));
    assert_eq!(bits(&got, 2..3), bits(&want, 2..3));
}

#[test]
fn world_is_the_plans_before_a_sample_then_that_sample_and_finish_keeps_configuration_and_propellant()
 {
    let (p, f) = (prototype(secs(600), &burns()), forces(3));
    let mut run = Run::new(p.clone(), &f, &[], &[]).expect("valid plan");
    assert_eq!(run.world().state(), p.world.state());
    // Sample 0 is at the start epoch, so it is the plan's state; sample 1 is not.
    let zero = run.next_sample().expect("propagates").cloned();
    assert_eq!((zero.as_ref(), run.world().state()), (Some(p.world.state()), p.world.state()));
    let one = run.next_sample().expect("propagates").cloned();
    assert_eq!(one.as_ref(), Some(run.world().state()));
    assert_ne!(one.as_ref(), Some(p.world.state()));
    let end = run.finish().expect("propagates");
    assert!(Arc::ptr_eq(end.config(), p.world.config()));
    for (was, now) in p.world.state().spacecraft.iter().zip(&end.state().spacecraft) {
        assert_eq!((now.orbit.epoch, now.propellant_mass), (p.end, was.propellant_mass));
    }
}

#[test]
fn invalid_plans_are_rejected() {
    let ev = |id, at| (id, burn(at, Axes::Inertial, [1.0; 3]));
    let one = |at| world_plan(&[initial()], secs(60), secs(120), &[ev(0, at)]);
    let mut skewed = three();
    skewed[1].epoch = start() + Unit::Nanosecond;
    let day = 24 * Unit::Hour;
    let cases = [
        (plan(secs(60), secs(-1), &[]), 1),
        (plan(secs(0), secs(120), &[]), 1),
        (plan(secs(-60), secs(120), &[]), 1),
        (one(-1 * Unit::Nanosecond), 1),
        (one(secs(120) + Unit::Nanosecond), 1),
        (world_plan(&[], secs(60), day, &[]), 0),
        (world_plan(&skewed, secs(60), day, &[]), 3),
        (world_plan(&three(), secs(60), day, &[ev(3, secs(60))]), 3),
        (world_plan(&three(), secs(60), day, &[]), 2),
        (world_plan(&three(), secs(60), day, &[]), 4),
    ];
    let mut errors: Vec<_> =
        cases.into_iter().map(|(p, n)| Run::new(p, &forces(n), &[], &[]).err()).collect();
    let (p, f) = (prototype(secs(60), &[]), forces(3));
    let mut cp = Run::new(p.clone(), &f, &[], &[]).expect("valid plan").checkpoint();
    cp.spacecraft.pop();
    errors.push(Run::resume(p, &f, &[], &[], cp).err());
    for (k, e) in errors.into_iter().enumerate() {
        assert_eq!(e, Some(RunError::InvalidPlan), "case {k}");
    }
}

/// `plan` with one mode and no part on its spacecraft: a valid world that only `Run::with_subsystems` may run (ADR 0050).
fn with_subsystems(mut plan: Plan) -> Plan {
    let mode = Mode {
        name: "nominal".into(),
        load: 0.0,
        data: 0.0,
        pointing: None,
        thrust: true,
        transmit: false,
    };
    let subsystems = Subsystems {
        array: None,
        battery: None,
        storage: None,
        thermal: None,
        modes: vec![mode],
        rules: vec![],
    };
    let mut configs = plan.world.config().to_vec();
    let mut state = plan.world.state().clone();
    configs[0].subsystems = Some(subsystems);
    state.spacecraft[0].subsystems =
        Some(SubsystemState { mode: 0, energy: None, data: None, temperature: None });
    plan.world = World::new(configs.into(), state).expect("paired");
    plan
}

#[test]
fn new_refuses_a_plan_with_subsystems() {
    let err = Run::new(with_subsystems(day_plan(secs(60))), &forces(1), &[], &[]).err();
    assert_eq!(err, Some(RunError::InvalidPlan));
}

#[test]
fn resume_refuses_a_plan_with_subsystems() {
    let (plain, f) = (day_plan(secs(60)), forces(1));
    let at = Run::new(plain, &f, &[], &[]).expect("valid plan").checkpoint();
    let err = Run::resume(with_subsystems(day_plan(secs(60))), &f, &[], &[], at).err();
    assert_eq!(err, Some(RunError::InvalidPlan));
}

/// `day_plan` with a command or a failure of spacecraft 0 a minute in.
fn with_event(failure: bool) -> Plan {
    let mut p = day_plan(secs(60));
    let mut events = p.schedule.events().to_vec();
    let (id, at) = (SpacecraftId(0), start() + 1 * Unit::Minute);
    events.push(if failure {
        Event::Failure(id, at, Failure::Thruster)
    } else {
        Event::Command(id, at, 0)
    });
    p.schedule = Schedule::new(events);
    p
}

#[test]
fn new_and_resume_refuse_a_plan_scheduling_a_command_or_a_failure() {
    let f = forces(1);
    let at = Run::new(day_plan(secs(60)), &f, &[], &[]).expect("valid plan").checkpoint();
    for failure in [false, true] {
        let new = Run::new(with_event(failure), &f, &[], &[]).err();
        let resume = Run::resume(with_event(failure), &f, &[], &[], at.clone()).err();
        assert_eq!((new, resume), (Some(RunError::InvalidPlan), Some(RunError::InvalidPlan)));
    }
}

#[test]
fn propellant_is_unchanged_and_does_not_change_point_mass_samples() {
    let light = plan(secs(60), secs(1200), &[]);
    let mut heavy = light.clone();
    heavy.world.spacecraft_mut(SpacecraftId(0)).expect("in world").propellant_mass = 2.0;
    let [(got, end), (want, last)] = [heavy, light].map(run_world);
    let mut want = with_end(&want, &last);
    for w in &mut want {
        w.spacecraft[0].propellant_mass = 2.0;
    }
    assert_eq!(bits(&with_end(&got, &end), 0..1), bits(&want, 0..1));
}

#[test]
fn zero_step_is_a_propagation_error() {
    let mut p = plan(secs(60), secs(120), &[]);
    p.world = world(&[initial()], Method::Rk4 { step: 0.0 });
    assert!(matches!(
        Run::new(p, &forces(1), &[], &[]).and_then(Run::finish),
        Err(RunError::Propagation(_))
    ));
}
