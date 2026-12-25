//! Targeting and least delta-v (ADR 0052): two-body, DOP853 1e-13, against `optimise_reference.csv` (`optimise_reference.py`, mpmath)
//! and `lambert::solve`. Closed-form times are TT seconds (ADR 0043): the CSV's `*_et` rows place the events at
//! the ET that elapses them. A condition met to its tolerance errs a delta-v by about tolerance / sensitivity:
//! 1e-3 m (1e-2 m over the bi-elliptic 5e5 s) at 1e3 s or more, 1e-7 m/s at 1, under the 1e-6 m/s asked. Plain
//! runs of the closed forms miss by 4e-5 m, 3e-9 m/s (Hohmann), 2e-3 m, 2e-8 m/s (bi-elliptic), 3e-6 m, 4e-9 m/s
//! (rendezvous) and 5e-6 m, 3e-9 m/s after a period, so every tolerance sits 5 to 30 times above the noise.
//! Least delta-v: the plane change's conditions move its delta-v by under 1e-4 (m/s)/m and 1 (m/s)/(m/s), so by 1e-7
//! m/s at their tolerances; a semi-major axis at 6778 km moves 1.8 km per m/s, so 1e-4 m is 6e-8 m/s.

use approx::assert_abs_diff_eq;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::lambert::{Motion, Revolutions, solve as lambert};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver as Maneuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::optimise::{Bound, Condition, Control, Element, OptimiseError, Problem, Quantity};
use apsis_sim::optimise::{Solution, Status, Variable, optimise};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use std::{collections::HashMap, num::NonZeroUsize, sync::LazyLock, sync::atomic::AtomicBool};

type Case = (Plan, Problem);

const MU: f64 = 3.986004418e14;
const SC0: SpacecraftId = SpacecraftId(0);
const SC1: SpacecraftId = SpacecraftId(1);
const I: Axes = Axes::Inertial;
const AXES: [&str; 6] = ["x", "y", "z", "vx", "vy", "vz"];

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn at(t: f64) -> Epoch {
    start() + Duration::from_seconds(t)
}

static DATA: LazyLock<HashMap<&str, f64>> = LazyLock::new(|| {
    let rows = include_str!("data/optimise_reference.csv").lines();
    rows.filter_map(|l| l.split_once(',')).filter_map(|(k, v)| Some((k, v.parse().ok()?))).collect()
});

fn d(key: &str) -> f64 {
    *DATA.get(key).expect("a row of the CSV")
}

/// The state of the CSV rows `<prefix>_x` to `<prefix>_vz`, at the start.
fn orbit(prefix: &str) -> State {
    let [x, y, z, vx, vy, vz] = AXES.map(|k| d(&format!("{prefix}_{k}")));
    let frame = FrameId::EARTH_J2000;
    State { epoch: start(), frame, position: [x, y, z].into(), velocity: [vx, vy, vz].into() }
}

/// Spacecraft starting at the CSV rows `orbits`, one 10 kg-dry, 50 kg-propellant craft each.
fn plan(orbits: &[&str], events: Vec<Event>, end: Epoch) -> Plan {
    plan_with(orbits, 1_000_000, events, end)
}

fn plan_with(orbits: &[&str], max_steps: usize, events: Vec<Event>, end: Epoch) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps };
    let (drag, radiation) = (None, None);
    let c = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 10.0,
        drag,
        radiation,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let state = |k| SpacecraftState {
        orbit: orbit(k),
        propellant_mass: 50.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let spacecraft = orbits.iter().copied().map(state).collect();
    let world =
        World::new(vec![c; orbits.len()].into(), WorldState { spacecraft }).expect("lengths");
    Plan { world, end, output: end - start(), schedule: Schedule::new(events) }
}

fn forces(n: usize) -> &'static [Vec<Box<dyn ForceModel>>] {
    static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
        LazyLock::new(|| (0..2).map(|_| vec![Box::new(PointMass { mu: MU }) as _]).collect());
    &FORCES[..n]
}

/// Forked at sample 0 (the start); `cancel` is the flag's value beforehand.
fn solve(c: &Case, threads: usize, cancel: bool) -> Result<Solution, OptimiseError> {
    solve_mu(c, Some(MU), threads, cancel)
}

fn solve_mu(
    c: &Case,
    mu: Option<f64>,
    threads: usize,
    cancel: bool,
) -> Result<Solution, OptimiseError> {
    let (s, n) = (c.0.schedule.clone(), c.0.world.state().spacecraft.len());
    let mut run = Run::new(c.0.clone(), forces(n), &[], &[]).expect("valid plan");
    run.next_sample().expect("propagates");
    let (fork, threads) =
        (run.fork().expect("after a sample"), NonZeroUsize::new(threads).expect("one"));
    optimise(&c.1, mu, &s, &fork, threads, &AtomicBool::new(cancel))
}

fn go(c: &Case) -> Solution {
    solve(c, 1, false).expect("evaluates")
}

/// The states `[r; v]` at the end of a plain run of `plan`.
fn reached(plan: Plan) -> Vec<Vector6<f64>> {
    let n = plan.world.state().spacecraft.len();
    let mut run = Run::new(plan, forces(n), &[], &[]).expect("valid plan");
    while run.next_sample().expect("propagates").is_some() {}
    run.finish()
        .expect("propagates")
        .state()
        .spacecraft
        .iter()
        .map(|s| s.orbit.to_vector())
        .collect()
}

/// The craft `orbits` run `events` to `t` s, where `conds` (spacecraft, quantity, value, tolerance) are read and
/// `vars` (control, min, max) are free.
fn case(
    orbits: &[&str],
    events: Vec<Event>,
    t: f64,
    vars: &[(Control, f64, f64)],
    conds: &[(u32, Quantity, f64, f64)],
) -> Case {
    let variables =
        vars.iter().map(|&(control, min, max)| Variable { control, min, max }).collect();
    let condition = |&(s, quantity, v, tolerance)| Condition {
        spacecraft: SpacecraftId(s),
        quantity,
        bound: Bound::Equal(v),
        tolerance,
    };
    let p = Problem {
        epoch: at(t),
        variables,
        conditions: conds.iter().map(condition).collect(),
        delta_v: false,
        max_evaluations: 500,
    };
    (plan(orbits, events, at(t)), p)
}

fn impulse(t: f64, dv: [f64; 3], axes: Axes) -> Event {
    Event::Maneuver(SC0, Maneuver { epoch: at(t), delta_v: dv.into(), axes })
}

/// A burn of `f` N along `dir`, isp 100 s.
fn burn(t: f64, seconds: f64, f: f64, dir: [f64; 3]) -> Event {
    let thrust = Thrust { force: Vector3::from(dir).normalize() * f, isp: 100.0, axes: I };
    Event::Burn(SC0, FiniteBurn { start: at(t), duration: Duration::from_seconds(seconds), thrust })
}

/// The chaser's impulses at 600 s and 2600 s (and at 1400 s with `extra`), from zero, to the target's state.
fn rendezvous(extra: bool) -> Case {
    let (t1, t2) = (d("rv_et1"), d("rv_et2"));
    let times = if extra { vec![t1, 1400.0, t2] } else { vec![t1, t2] };
    let free =
        (0..times.len()).flat_map(|k| (0..3).map(move |a| (Control::DeltaV(k, a), -5e3, 5e3)));
    let miss =
        (0..6).map(|k| (0, Quantity::Relative(SC1, k), 0.0, if k < 3 { 1e-4 } else { 1e-7 }));
    let events = times.iter().map(|&t| impulse(t, [0.0; 3], I)).collect();
    case(&["rv_c0", "rv_t0"], events, t2, &free.collect::<Vec<_>>(), &miss.collect::<Vec<_>>())
}

/// RTN impulses at `times` from the circle `key`_c0 to its `key`_final state; each variable is (event, axis,
/// guess, solution), 4 for the 4 conditions on the plane's state.
fn transfer(key: &str, times: &[f64], vars: &[(usize, usize, f64, f64)], tol: f64) {
    let mut dv = vec![[0.0; 3]; times.len()];
    for &(k, a, guess, _) in vars {
        dv[k][a] = guess;
    }
    let events = times.iter().zip(dv).map(|(&t, v)| impulse(t, v, Axes::Rtn)).collect();
    let free: Vec<_> = vars.iter().map(|&(k, a, ..)| (Control::DeltaV(k, a), -5e3, 5e3)).collect();
    let goal = |k: usize| d(&format!("{key}_final_{}", AXES[k]));
    let miss =
        [0, 1, 3, 4].map(|k| (0, Quantity::State(k), goal(k), if k < 2 { tol } else { 1e-7 }));
    let s = go(&case(&[&format!("{key}_c0")], events, times[times.len() - 1], &free, &miss));
    assert_eq!(s.status, Status::Converged);
    let want: Vec<_> = vars.iter().map(|v| v.3).collect();
    assert!(s.x.iter().zip(&want).all(|(x, w)| (x - w).abs() <= 1e-6), "{:?} vs {want:?}", s.x);
}

#[test]
fn hohmann_burns_match_vallado_algorithm_36() {
    let (dv1, dv2) = (d("hohmann_dv1"), d("hohmann_dv2"));
    let vars =
        [(0, 0, 5.0, 0.0), (0, 1, dv1 + 20.0, dv1), (1, 0, -5.0, 0.0), (1, 1, dv2 - 15.0, dv2)];
    transfer("hohmann", &[d("hohmann_et1"), d("hohmann_et2")], &vars, 1e-3);
}

#[test]
fn bi_elliptic_burns_match_vallado_algorithm_37() {
    let (dv, times) = (
        ["bielliptic_dv1", "bielliptic_dv2", "bielliptic_dv3"].map(d),
        ["bielliptic_et1", "bielliptic_et2", "bielliptic_et3"].map(d),
    );
    let vars = [
        (0, 1, dv[0] + 10.0, dv[0]),
        (1, 1, dv[1] - 10.0, dv[1]),
        (2, 1, dv[2] + 10.0, dv[2]),
        (2, 0, 5.0, 0.0),
    ];
    transfer("bielliptic", &times, &vars, 1e-2);
}

#[test]
fn rendezvous_impulses_from_zero_match_lambert() {
    let (c, t) = (orbit("rv_c1"), orbit("rv_t2"));
    let l = lambert(c.position, t.position, d("rv_tof"), MU, Motion::Prograde, Revolutions::Zero);
    let l = l.expect("a transfer");
    let s = go(&rendezvous(false));
    assert_eq!(s.status, Status::Converged);
    let want = [l.v1 - c.velocity, t.velocity - l.v2];
    s.x.iter()
        .zip(want.iter().flatten())
        .for_each(|(x, w)| assert_abs_diff_eq!(*x, *w, epsilon = 1e-6));
}

// 10 N on 60 kg is 1/6 m/s^2 along x. A case is the control, its box, the truth's event, the guess's, the value, the
// component read, when, its sensitivity s0 to the control and the tolerance. Converged within tol the condition
// errs at most tol, so the value by tol / s0, and 5 % more allows what s0 neglects
// (Hill coupling over the longest coast, mass loss), which a plain run of
// the cases puts under 1 %. s0: 100 m/s along x at 600 s read at 610 s: 10 m per m/s
// of delta-v and 100 m per s of epoch; a 60 s burn at 600 s read at 720 s: a d = 10 m/s per s of start,
// a (coast) = 10 per s of duration, a d (coast + d / 2) / (1 + a^2)^1.5 = 886.7 m per rad of a turn toward z (the u1 of x, ADR 0039)
// at a = 0.1, where unit(F + a u1) and a rotation by a differ by a^3/3 = 3e-4 rad, 25 times the bound 1.2e-5.
struct Recovery {
    control: Control,
    bounds: (f64, f64),
    truth: Event,
    guess: Event,
    x: f64,
    component: usize,
    read_at: f64,
    s0: f64,
    tol: f64,
}

fn recoveries() -> [Recovery; 5] {
    let (dv, shift) = (|x| impulse(600.0, [x, 0.0, 0.0], I), |t| impulse(t, [100.0, 0.0, 0.0], I));
    let b = |t, s, z| burn(t, s, 10.0, [1.0, 0.0, z]);
    [
        Recovery {
            control: Control::DeltaV(0, 0),
            bounds: (0.0, 200.0),
            truth: dv(100.0),
            guess: dv(90.0),
            x: 100.0,
            component: 0,
            read_at: 610.0,
            s0: 10.0,
            tol: 1e-3,
        },
        Recovery {
            control: Control::Epoch(0),
            bounds: (-5.0, 5.0),
            truth: shift(600.5),
            guess: shift(600.0),
            x: 0.5,
            component: 0,
            read_at: 610.0,
            s0: 100.0,
            tol: 1e-3,
        },
        Recovery {
            control: Control::Start(0),
            bounds: (-5.0, 5.0),
            truth: b(601.0, 60.0, 0.0),
            guess: b(600.0, 60.0, 0.0),
            x: 1.0,
            component: 0,
            read_at: 720.0,
            s0: 10.0,
            tol: 1e-3,
        },
        Recovery {
            control: Control::Duration(0),
            bounds: (10.0, 100.0),
            truth: b(600.0, 60.0, 0.0),
            guess: b(600.0, 50.0, 0.0),
            x: 60.0,
            component: 0,
            read_at: 720.0,
            s0: 10.0,
            tol: 1e-3,
        },
        Recovery {
            control: Control::Pointing(0, 0),
            bounds: (-0.3, 0.3),
            truth: b(600.0, 60.0, 0.1),
            guess: b(600.0, 60.0, 0.0),
            x: 0.1,
            component: 2,
            read_at: 720.0,
            s0: 886.7,
            tol: 1e-2,
        },
    ]
}

#[test]
fn each_control_is_recovered_from_a_displaced_guess() {
    for r in recoveries() {
        let (q, t, (min, max)) = (r.component, r.read_at, r.bounds);
        let target = reached(plan(&["rv_c0"], vec![r.truth], at(t)))[0][q];
        let s = go(&case(
            &["rv_c0"],
            vec![r.guess],
            t,
            &[(r.control, min, max)],
            &[(0, Quantity::State(q), target, r.tol)],
        ));
        assert_eq!(s.status, Status::Converged, "{:?}", r.control);
        assert_abs_diff_eq!(s.x[0], r.x, epsilon = 1.05 * r.tol / r.s0);
    }
}

// One period of the same semi-major axis returns both spacecraft to their initial states, within the noise above
// (a moves 2 a^2 v dv / mu = 1e-5 m for 3e-9 m/s) times 10; the angles and e, with a = 8e6 m,
// 1e-9. A tolerance of 1e9 leaves every row met at x0.
#[test]
fn each_quantity_is_read_at_a_known_state() {
    let q = |e| Quantity::Element(e);
    let wanted = [
        (Quantity::State(0), "q0_x", 1e-4),
        (Quantity::State(4), "q0_vy", 1e-7),
        (Quantity::Relative(SC1, 1), "q_rel_y", 1e-4),
        (Quantity::Relative(SC1, 5), "q_rel_vz", 1e-7),
        (Quantity::Range(SC1), "q_range", 1e-4),
        (q(Element::SemiMajorAxis), "q_a", 1e-3),
        (q(Element::Eccentricity), "q_e", 1e-9),
        (q(Element::Inclination), "q_i", 1e-9),
        (q(Element::Raan), "q_raan", 1e-9),
        (q(Element::ArgPeriapsis), "q_argp", 1e-9),
        (q(Element::TrueAnomaly), "q_nu", 1e-9),
    ];
    let conds: Vec<_> = wanted.iter().map(|&(q, key, _)| (0, q, d(key), 1e9)).collect();
    let free = [(Control::DeltaV(0, 0), -1.0, 1.0)];
    let s = go(&case(&["q0", "q1"], vec![impulse(60.0, [0.0; 3], I)], d("q_et"), &free, &conds));
    for (value, (_, key, eps)) in s.values.iter().zip(wanted) {
        assert_abs_diff_eq!(*value, d(key), epsilon = eps);
    }
}

#[test]
fn budget_at_ten_evaluations_stops_within_them() {
    let mut c = rendezvous(false);
    c.1.max_evaluations = 10;
    let s = go(&c);
    assert_eq!(s.status, Status::Budget);
    assert!(s.evaluations <= 10, "{} evaluations", s.evaluations);
}

#[test]
fn a_cancel_flag_set_beforehand_gives_cancelled_at_the_guess() {
    let s = solve(&rendezvous(false), 1, true).expect("a status");
    assert_eq!((s.status, s.x, s.values.len()), (Status::Cancelled, vec![0.0; 6], 0));
}

#[test]
fn an_unreachable_target_ends_stalled_inside_its_box() {
    let mut c = rendezvous(false);
    for v in &mut c.1.variables {
        (v.min, v.max) = (-1.0, 1.0);
    }
    let s = go(&c);
    assert_eq!((s.status, s.violated), (Status::Stalled, (0..6).collect::<Vec<_>>()));
    assert!(s.x.iter().all(|x| x.abs() <= 1.0), "{:?}", s.x);
}

#[test]
fn more_variables_than_conditions_take_the_minimum_norm_step() {
    let s = go(&rendezvous(true));
    assert_eq!((s.status, s.violated.len(), s.x.len()), (Status::Converged, 0, 9));
}

// Burn A (122.6 N at isp 100 s burns 0.125 kg/s of 50 kg) lasts 40 s as written and should last 240 s; burn B
// starts 260 s after A. The first Newton step, to about 287 s, overlaps B and fails; its half converges.
// v_x at 380 s moves F / m = 122.6 / (60 - 0.125 x 240) = 4.1 m/s per s of A, so the value errs 1.05 tol / 4.1.
#[test]
fn a_trial_whose_run_fails_is_rejected_and_the_search_goes_on() {
    let events =
        |s| vec![burn(100.0, s, 122.6, [1.0, 0.0, 0.0]), burn(360.0, 10.0, 10.0, [1.0, 0.0, 0.0])];
    let target = reached(plan(&["rv_c0"], events(240.0), at(380.0)))[0][3];
    let s = go(&case(
        &["rv_c0"],
        events(40.0),
        380.0,
        &[(Control::Duration(0), 1.0, 380.0)],
        &[(0, Quantity::State(3), target, 1e-3)],
    ));
    assert_eq!(s.status, Status::Converged);
    assert_abs_diff_eq!(s.x[0], 240.0, epsilon = 1.05e-3 / 4.1);
}

// The branch is extended to 7200 s, where the condition is read, and 10 steps cannot reach it, at the guess.
#[test]
fn a_first_guess_whose_run_fails_is_the_error() {
    let plan = plan_with(&["rv_c0"], 10, vec![impulse(50.0, [0.0; 3], I)], at(100.0));
    let variables = vec![Variable { control: Control::DeltaV(0, 0), min: -1.0, max: 1.0 }];
    let bound = Bound::Equal(0.0);
    let conditions =
        vec![Condition { spacecraft: SC0, quantity: Quantity::State(0), bound, tolerance: 1.0 }];
    let problem =
        Problem { epoch: at(7200.0), variables, conditions, delta_v: false, max_evaluations: 500 };
    assert!(matches!(
        solve(&(plan, problem), 1, false),
        Err(OptimiseError::Run(RunError::Propagation(_)))
    ));
}

#[test]
fn one_thread_eight_threads_and_a_repeat_give_the_same_bits() {
    let c = rendezvous(false);
    let bits = |t| format!("{:?}", solve(&c, t, false).map(|s| (s.x, s.values, s.events)));
    let one = bits(1);
    assert_eq!((bits(8), bits(1)), (one.clone(), one));
}

#[test]
fn the_solved_events_run_from_the_start_meet_the_conditions() {
    let c = rendezvous(false);
    let schedule = Schedule::new(go(&c).events);
    let end = reached(Plan { schedule, ..c.0 });
    for (k, condition) in c.1.conditions.iter().enumerate() {
        let miss = (end[0] - end[1])[k];
        assert!(miss.abs() <= condition.tolerance, "component {k} misses by {miss}");
    }
}

#[test]
fn an_element_condition_without_mu_is_not_finite_at_the_first_guess() {
    let state = (0, Quantity::State(0), 0.0, 1.0);
    let element = (0, Quantity::Element(Element::SemiMajorAxis), 7e6, 1.0);
    let free = [(Control::DeltaV(0, 0), -1.0, 1.0)];
    let c = case(&["rv_c0"], vec![impulse(600.0, [0.0; 3], I)], 1200.0, &free, &[state, element]);
    assert_eq!(solve_mu(&c, None, 1, false), Err(OptimiseError::NotFinite(1)));
}

fn least(mut c: Case) -> Case {
    c.1.delta_v = true;
    c
}

/// The `OpenMDAO` transfer, guessed at a plane-change split of 0; without `normal` the first burn cannot turn the plane.
fn plane_change(normal: bool) -> Case {
    let (t1, t2) = (d("pc_et1"), d("pc_et2"));
    let events = vec![
        impulse(t1, [0.0, d("pc_split0_dv1t"), 0.0], Axes::Rtn),
        impulse(t2, [0.0, d("pc_split0_dv2y"), d("pc_split0_dv2z")], I),
    ];
    let first = if normal { 3 } else { 2 };
    let free = (0..first).map(|a| (0, a)).chain((0..3).map(|a| (1, a)));
    let vars: Vec<_> = free.map(|(k, a)| (Control::DeltaV(k, a), -5e3, 5e3)).collect();
    let miss = [0, 1, 3, 4, 5].map(|k| {
        let goal = d(&format!("pc_final_{}", AXES[k]));
        (0, Quantity::State(k), goal, if k < 2 { 1e-3 } else { 1e-7 })
    });
    case(&["pc_c0"], events, t2, &vars, &miss)
}

/// `c` in least-delta-v mode under `conds` (quantity, bound, tolerance) on the first spacecraft.
fn bounded(mut c: Case, conds: &[(Quantity, Bound, f64)]) -> Case {
    let condition =
        |&(quantity, bound, tolerance)| Condition { spacecraft: SC0, quantity, bound, tolerance };
    c.1.conditions = conds.iter().map(condition).collect();
    least(c)
}

/// Least delta-v of one RTN impulse on the circle at the node, over the components `free` (axis, max).
fn at_node(guess: [f64; 3], free: &[(usize, f64)], conds: &[(Element, Bound, f64)]) -> Case {
    let t = d("pc_et1");
    let vars: Vec<_> = free.iter().map(|&(a, max)| (Control::DeltaV(0, a), -5e3, max)).collect();
    let c = case(&["pc_c0"], vec![impulse(t, guess, Axes::Rtn)], t, &vars, &[]);
    let element = |&(e, bound, tolerance)| (Quantity::Element(e), bound, tolerance);
    bounded(c, &conds.iter().map(element).collect::<Vec<_>>())
}

/// To `raise_a` or more and to `lower_a` or less, each beside an inclination bound. The raise's, 1e-4 rad over
/// `pc_c0`'s 28.5 deg, is passed by the guess's 4 m/s normal impulse (5e-4 rad).
fn semi_major_axis_cases() -> [(&'static str, Case); 2] {
    let one = |key: &str, transverse, a: fn(f64) -> Bound, i| {
        let conds = [
            (Element::SemiMajorAxis, a(d(&format!("{key}_a"))), 1e-4),
            (Element::Inclination, i, 1e-6),
        ];
        at_node([6.0, transverse, 4.0], &[(0, 5e3), (1, 5e3), (2, 5e3)], &conds)
    };
    [
        ("raise", one("raise", 2.0, Bound::AtLeast, Bound::AtMost(28.5_f64.to_radians() + 1e-4))),
        ("lower", one("lower", -2.0, Bound::AtMost, Bound::AtLeast(0.3))),
    ]
}

#[test]
fn plane_change_without_a_split_costs_openmdaos_delta_v() {
    let mut c = plane_change(false);
    let mut events = c.0.schedule.events().to_vec();
    for (event, shift) in events.iter_mut().zip([20.0, -15.0]) {
        let Event::Maneuver(_, m) = event else { unreachable!() };
        m.delta_v.y += shift;
    }
    c.0.schedule = Schedule::new(events);
    let s = go(&c);
    assert_eq!(s.status, Status::Converged);
    assert_abs_diff_eq!(s.delta_v, d("pc_dv_split0"), epsilon = 1e-6);
}

#[test]
fn least_delta_v_plane_change_reaches_openmdaos_optimum() {
    let s = go(&least(plane_change(true)));
    assert_eq!((s.status, s.violated.len()), (Status::Converged, 0), "{:?}", s.violated);
    assert_abs_diff_eq!(s.delta_v, d("pc_dv_opt"), epsilon = 1e-6);
    let split = (-s.x[2]).atan2(d("pc_v1") + s.x[1]).to_degrees();
    assert_abs_diff_eq!(split, d("pc_split_opt"), epsilon = 1e-4);
}

// Targeting ends on the raise's inclination bound; the least impulse, along the velocity, keeps OpenMDAO's 28.5 deg,
// strictly inside. delta-v to 1e-6 m/s leaves a normal part under sqrt(2 x 12 x 1e-6) = 5e-3 m/s, 7e-7 rad.
#[test]
fn an_active_bound_is_met_and_an_inactive_one_left_inside() {
    let inclination = 28.5_f64.to_radians();
    let [(_, mut raise), _] = semi_major_axis_cases();
    raise.1.delta_v = false;
    assert_abs_diff_eq!(go(&raise).values[1], inclination + 1e-4, epsilon = 1e-5);
    for (key, c) in semi_major_axis_cases() {
        let s = go(&c);
        assert!(s.violated.is_empty(), "{key}: {:?}", s.violated);
        assert_abs_diff_eq!(s.values[0], d(&format!("{key}_a")), epsilon = 1e-4);
        assert_abs_diff_eq!(s.values[1], inclination, epsilon = 1e-6);
        assert_abs_diff_eq!(s.delta_v, d(&format!("{key}_dv")).abs(), epsilon = 1e-6);
    }
}

#[test]
fn a_variable_ends_on_its_box_edge_when_the_optimum_lies_outside() {
    let max = d("box_t_max");
    let bound = (Element::SemiMajorAxis, Bound::AtLeast(d("box_a")), 1e-4);
    let s = go(&at_node([1600.0, 0.0, 0.0], &[(0, 5e3), (1, max)], &[bound]));
    assert!(s.violated.is_empty(), "{:?}", s.violated);
    assert_abs_diff_eq!(s.x[1], max, epsilon = 1e-9);
    assert_abs_diff_eq!(s.delta_v, d("box_dv"), epsilon = 1e-6);
}

// The rendezvous with two impulses has no freedom left; the other two do, and least norm is not least delta-v.
#[test]
fn least_delta_v_never_ends_above_the_targeting_solution() {
    for (c, free) in
        [(rendezvous(false), false), (rendezvous(true), true), (plane_change(true), true)]
    {
        let targeted = go(&c);
        let s = go(&least(c));
        assert!(s.violated.is_empty(), "{:?}", s.violated);
        let (a, b) = (s.delta_v, targeted.delta_v);
        assert!(a <= b && (!free || a < b), "{a} after {b}");
    }
}

// At the optimum a forward difference of h = 1e-3 m/s leaves the off-velocity components h dv / (2 V) = 8e-7 m/s,
// so 1e-5; a search stopped on a step far over 1e-6 ends further off.
#[test]
fn converged_is_at_the_optimum_within_the_budget() {
    for (key, c) in semi_major_axis_cases() {
        let s = go(&c);
        assert_eq!(s.status, Status::Converged, "{key}");
        assert!(s.evaluations <= c.1.max_evaluations, "{key}: {}", s.evaluations);
        let want = [0.0, d(&format!("{key}_dv")), 0.0];
        s.x.iter().zip(want).for_each(|(x, w)| assert_abs_diff_eq!(*x, w, epsilon = 1e-5));
    }
}

// The guess is feasible, so targeting ends there after its n + 1 runs: 0 and 3 more runs leave no room for a step
// and its derivative, 30 do for some steps but not for all.
#[test]
fn a_spent_budget_returns_the_best_feasible_plan_so_far() {
    let targeted = go(&plane_change(true));
    for more in [0, 3, 30] {
        let mut c = least(plane_change(true));
        c.1.max_evaluations = targeted.evaluations + more;
        let s = go(&c);
        assert_eq!(s.status, Status::Budget, "{more}");
        assert!(s.evaluations <= c.1.max_evaluations, "{more}: {}", s.evaluations);
        assert!(s.violated.is_empty(), "{more}: {:?}", s.violated);
        assert!(s.delta_v <= targeted.delta_v && (more < 30 || s.delta_v < targeted.delta_v));
        let norm = |k: usize| Vector3::from_column_slice(&s.x[k..k + 3]).norm();
        assert_abs_diff_eq!(s.delta_v, norm(0) + norm(3), epsilon = 1e-9);
    }
}

#[test]
fn a_cancel_flag_set_beforehand_gives_least_delta_v_cancelled_at_the_guess() {
    let s = solve(&least(plane_change(true)), 1, true).expect("a status");
    assert_eq!((s.status, s.x[1], s.x[2]), (Status::Cancelled, d("pc_split0_dv1t"), 0.0));
    assert_abs_diff_eq!(s.delta_v, d("pc_dv_split0"), epsilon = 1e-6);
}

#[test]
fn least_delta_v_gives_the_same_bits_on_one_thread_eight_and_a_repeat() {
    let c = least(plane_change(true));
    assert!(go(&c).delta_v < d("pc_dv_split0") - 1.0, "the search left the guess");
    let bits = |t| format!("{:?}", solve(&c, t, false));
    let one = bits(1);
    assert_eq!((bits(8), bits(1)), (one.clone(), one));
}

// The impulse, 600 s after the start as written, gets cheaper the earlier it is, down to a periapsis before the
// start: a trial at or before the start is refused (`Outside`). The search must end after it, near the cheapest
// time left, within 0.5 m/s of `edge_dv`; targeting ends 30 m/s above.
#[test]
fn a_refused_trial_is_rejected_and_the_least_delta_v_search_goes_on() {
    let free = [
        (Control::Epoch(0), -1000.0, 500.0),
        (Control::DeltaV(0, 0), -5e3, 5e3),
        (Control::DeltaV(0, 1), -5e3, 5e3),
    ];
    let axis = (0, Quantity::Element(Element::SemiMajorAxis), d("edge_a"), 1e-3);
    let events = vec![impulse(600.0, [100.0, 500.0, 0.0], Axes::Rtn)];
    let s = go(&least(case(&["edge_c0"], events, 1200.0, &free, &[axis])));
    assert!(s.violated.is_empty(), "{:?}", s.violated);
    assert!(s.x[0] > -600.0, "{}", s.x[0]);
    let want = d("edge_dv");
    assert!((want - 1e-6..want + 0.5).contains(&s.delta_v), "{} vs {want}", s.delta_v);
}

/// One RTN impulse `dv` on `pc_c0`'s circle at the node, under `vars` (axis, min, max) and `conds` on the velocity,
/// met to 1e-7 m/s. There R is +x and vy, vz are linear in the impulse.
fn node_velocity(dv: [f64; 3], vars: &[(usize, f64, f64)], conds: &[(usize, Bound)]) -> Case {
    let t = d("pc_et1");
    let vars: Vec<_> =
        vars.iter().map(|&(a, min, max)| (Control::DeltaV(0, a), min, max)).collect();
    let conds: Vec<_> = conds.iter().map(|&(k, b)| (Quantity::State(k), b, 1e-7)).collect();
    bounded(case(&["pc_c0"], vec![impulse(t, dv, Axes::Rtn)], t, &vars, &[]), &conds)
}

// The normal part's edge alone meets the conditions, so it is the least impulse; reaching it needs a condition that
// was held on the way released. The first case need not end `Converged`: |dv| has no curvature left there.
#[test]
fn a_held_bound_with_a_wrong_signed_multiplier_is_released() {
    let (vy, vz, wide) = (d("node_vy"), d("node_vz"), (1, -5e3, 5e3));
    let one = node_velocity(
        [0.0, 190.0, 200.0],
        &[wide, (2, 140.0, 5e3)],
        &[(5, Bound::AtLeast(vz + 80.0))],
    );
    let two = node_velocity(
        [0.0, 110.0, -130.0],
        &[wide, (2, -5e3, -60.0)],
        &[(5, Bound::AtLeast(vz - 200.0)), (4, Bound::AtLeast(vy))],
    );
    for (c, dv, status) in [(one, 140.0, None), (two, 60.0, Some(Status::Converged))] {
        let s = go(&c);
        assert!(s.violated.is_empty(), "{dv}: {:?}", s.violated);
        assert_abs_diff_eq!(s.delta_v, dv, epsilon = 1e-6);
        assert!(status.is_none_or(|want| s.status == want), "{dv}: {:?}", s.status);
    }
}

// The guess's transverse part is 1 ulp under its max of 20, where it stays. 1e-7 m/s is worth 1.1e-7 of delta-v.
#[test]
fn an_edge_missed_by_rounding_is_still_an_edge() {
    let s = go(&node_velocity(
        [30.0, 19.999_999_999_999_996, 102.930_204_124_964_29],
        &[(0, -5e3, 5e3), (1, -5e3, 20.0), (2, -5e3, 5e3)],
        &[(5, Bound::Equal(d("node_vz") + 100.0))],
    ));
    assert_eq!((s.status, s.violated.len()), (Status::Converged, 0));
    assert_abs_diff_eq!(s.delta_v, d("edge20_dv"), epsilon = 1e-6);
}

// The tolerances are worth 9e-6 m/s together (a 2.1e-6, i 4.1e-6, e 2.7e-6).
#[test]
fn two_impulses_and_a_free_epoch_reach_the_kepler_optimum() {
    let (t0, t1) = (8_646.135_140_447_31, 14_811.328_410_897_477);
    let events = vec![
        impulse(
            t0,
            [-33.820_223_024_076_235, -9.203_487_342_719_718, 5.522_507_184_638_251],
            Axes::Rtn,
        ),
        impulse(
            t1,
            [163.644_080_507_922_95, -211.263_934_026_675_94, -376.939_504_402_346],
            Axes::Rtn,
        ),
    ];
    let boxes = [
        (-177.464_072_159_116_26, 142.518_390_838_146),
        (-139.214_459_600_594_9, 69.003_149_273_866_82),
        (-14.006_938_676_802_584, 392.807_430_684_248_5),
        (95.657_624_400_675_57, 363.269_232_278_752_4),
        (-4e3, 4e3),
        (-4e3, 4e3),
    ];
    let mut vars: Vec<_> = boxes
        .iter()
        .enumerate()
        .map(|(k, &(min, max))| (Control::DeltaV(k / 3, k % 3), min, max))
        .collect();
    vars.push((Control::Epoch(0), -90.0, 500.0));
    let conds = [
        (Quantity::Element(Element::SemiMajorAxis), Bound::AtMost(d("c3_a")), 0.01),
        (Quantity::Element(Element::Inclination), Bound::AtLeast(d("c3_i")), 1e-9),
        (Quantity::Element(Element::Eccentricity), Bound::AtMost(d("c3_e")), 1e-9),
    ];
    let mut c = bounded(case(&["c3"], events, t1, &vars, &[]), &conds);
    c.1.max_evaluations = 2000;
    let s = go(&c);
    assert_eq!((s.status, s.violated.len()), (Status::Converged, 0));
    assert_abs_diff_eq!(s.delta_v, d("c3_dv"), epsilon = 2e-5);
}

// Pointing a ends on its min and the start on its max. The tolerances are worth 5.3e-6 m/s together.
#[test]
fn a_burn_reaches_its_optimum_on_two_box_edges() {
    let force = [-45.172_507_441_948_234, -37.756_007_040_078_63, -16.723_591_546_528_9];
    let burn = FiniteBurn {
        start: at(4_507.272_906_875_707),
        duration: Duration::from_seconds(292.816_157_422_887_2),
        thrust: Thrust { force: force.into(), isp: 250.0, axes: Axes::Rtn },
    };
    let vars = [
        (Control::Duration(0), 1.0, 556.350_699_103_485_7),
        (Control::Pointing(0, 0), -0.6, 0.6),
        (Control::Pointing(0, 1), -0.6, 0.6),
        (Control::Start(0), -90.0, 90.0),
    ];
    let conds = [
        (Quantity::Element(Element::SemiMajorAxis), Bound::AtMost(d("c4_a")), 0.01),
        (Quantity::Element(Element::Inclination), Bound::AtLeast(d("c4_i")), 1e-9),
    ];
    let t = 5_200.089_064_298_594;
    let mut c = bounded(case(&["c4"], vec![Event::Burn(SC0, burn)], t, &vars, &[]), &conds);
    c.1.max_evaluations = 2000;
    let s = go(&c);
    assert_eq!((s.status, s.violated.len()), (Status::Converged, 0));
    assert_abs_diff_eq!(s.delta_v, d("c4_dv"), epsilon = 2e-5);
}

#[test]
fn least_delta_v_with_nothing_free_returns_the_targeting_result() {
    let c = case(&["rv_c0"], vec![impulse(600.0, [1.0, 2.0, 3.0], I)], 1200.0, &[], &[]);
    let targeted = go(&c);
    assert_eq!(go(&least(c)), targeted);
}

/// `Converged` at `dv`: the conditions' 1e-7 m/s are worth under the 1e-6 m/s asked.
fn assert_optimum(c: &Case, dv: f64) {
    let s = go(c);
    assert_eq!((s.status, s.violated.len()), (Status::Converged, 0), "{:?}", s.x);
    assert_abs_diff_eq!(s.delta_v, dv, epsilon = 1e-6);
}

// The optima below are by hand, and exact enumeration of the active sets agrees. Here 10 m/s along +z raises vz by
// the 10 asked and leaves vy, so nothing shorter does. A KKT step that climbs must not end the search above it.
#[test]
fn three_variables_reach_the_shortest_impulse_along_z() {
    let c = node_velocity(
        [170.0, 10.0, -150.0],
        &[(0, -5e3, 5e3), (1, -50.0, 5e3), (2, -5e3, 5e3)],
        &[(4, Bound::AtLeast(d("node_vy") - 10.0)), (5, Bound::AtLeast(d("node_vz") + 10.0))],
    );
    assert_optimum(&c, 10.0);
}

// The transverse part must be -90 or less, and (-90, 0) meets both conditions.
#[test]
fn two_variables_reach_the_optimum_on_the_transverse_edge() {
    let c = node_velocity(
        [0.0, -100.0, -30.0],
        &[(1, -5e3, -90.0), (2, -70.0, 5e3)],
        &[(5, Bound::AtMost(d("node_vz") - 20.0)), (4, Bound::AtMost(d("node_vy") - 20.0))],
    );
    assert_optimum(&c, 90.0);
}

// The normal part must be 170 or more, and (0, 0, 170) meets both conditions. On the way three rows are held on two
// free variables, which no step satisfies.
#[test]
fn inconsistent_held_rows_do_not_end_the_search() {
    let c = node_velocity(
        [130.0, 10.0, 180.0],
        &[(0, -5e3, 5e3), (1, -90.0, 5e3), (2, 170.0, 5e3)],
        &[(4, Bound::AtMost(d("node_vy") + 120.0)), (5, Bound::AtLeast(d("node_vz") - 140.0))],
    );
    assert_optimum(&c, 170.0);
}

// As `an_edge_missed_by_rounding_is_still_an_edge`, with no min on the transverse part.
#[test]
fn an_edge_of_a_box_with_an_infinite_side_is_still_an_edge() {
    let c = node_velocity(
        [30.0, 19.999_999_999_999_996, 102.930_204_124_964_29],
        &[(0, -5e3, 5e3), (1, f64::NEG_INFINITY, 20.0), (2, -5e3, 5e3)],
        &[(5, Bound::Equal(d("node_vz") + 100.0))],
    );
    assert_optimum(&c, d("edge20_dv"));
}

// The normal part must be 180 or more, and (0, 180) meets the condition. |dv| has no curvature along itself, so B
// turns singular along the gradient.
#[test]
fn a_hessian_singular_along_the_delta_v_does_not_end_the_search() {
    let c = node_velocity(
        [0.0, 110.0, 200.0],
        &[(1, -20.0, 5e3), (2, 180.0, 5e3)],
        &[(4, Bound::AtMost(d("node_vy") + 130.0))],
    );
    assert_optimum(&c, 180.0);
}
