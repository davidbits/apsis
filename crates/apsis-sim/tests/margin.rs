//! Margins in the optimiser (ADR 0054) against `margin_reference.py`: delta-v to 1e-6 m/s (1e-3 m errs 1.7e-7).

use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, kepler, state::CartesianState as State, subsystem};
use apsis_sim::constraint::{Constraint, Level, Limit};
use apsis_sim::optimise::{Bound, Condition, Control, Element, OptimiseError, Problem, Quantity};
use apsis_sim::optimise::{Solution, Status, Variable, optimise};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{
    Phase, SpacecraftConfig as Cfg, SpacecraftId, SpacecraftState, World, WorldState,
};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use std::{f64::consts::PI, num::NonZeroUsize, sync::LazyLock};

const MOON: f64 = 4.902800066e12;
const R_MOON: f64 = 1.7374e6;
const A: f64 = 2.5e6;
const E: f64 = 0.2;
const INF: f64 = f64::INFINITY;
const ALT: Level = Level::Altitude(R_MOON);
const SHELL: [Constraint; 2] =
    [band(0, ALT, 2.02e6 - R_MOON, INF), band(0, ALT, -INF, 2.98e6 - R_MOON)];
const FLOOR_BAND: Constraint = band(0, ALT, 300e3, INF);
static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
    LazyLock::new(|| (0..2).map(|_| vec![Box::new(PointMass { mu: MOON }) as _]).collect());
fn d(key: &str) -> f64 {
    let rows = include_str!("data/margin_reference.csv").lines();
    let mut rows = rows.filter_map(|l| l.split_once(','));
    rows.find(|r| r.0 == key).and_then(|r| r.1.parse().ok()).expect("a row of the CSV")
}

/// `t` s after the start in ET, which a Moon-centred segment advances in (ADR 0043).
fn et(t: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + t * Unit::Second
}

fn period() -> f64 {
    2.0 * PI * (A.powi(3) / MOON).sqrt()
}

fn state(position: Vector3<f64>, velocity: Vector3<f64>) -> State {
    let frame = FrameId { centre: 301, orientation: 1 };
    State { epoch: et(0.0), frame, position, velocity }
}

/// The orbit of ADR 0054 at mean anomaly pi/2: apolune at (k + 1/4) T, perilune at (k + 3/4) T.
fn lunar() -> State {
    let (rp, v) = (A * (1.0 - E), (MOON * (1.0 + E) / (A * (1.0 - E))).sqrt());
    let perilune = state(Vector3::x() * rp, Vector3::y() * v);
    State { epoch: et(0.0), ..kepler::propagate(&perilune, MOON, period() / 4.0) }
}

/// A circular orbit of radius `r` m at angle `phi` from the node on +x, inclination `i` rad.
fn circ(r: f64, phi: f64, i: f64) -> State {
    let ((s, c), (si, ci), v) = (phi.sin_cos(), i.sin_cos(), (MOON / r).sqrt());
    state(Vector3::new(c, s * ci, s * si) * r, Vector3::new(-s, c * ci, c * si) * v)
}

fn plan(orbits: &[State], events: Vec<Event>, end: f64) -> Plan {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 };
    let (drag, radiation, mass_properties, subsystems) = (None, None, None, None);
    let (name, dry_mass) = ("s".into(), 800.0);
    let c = Cfg {
        name,
        dry_mass,
        drag,
        radiation,
        integrator,
        mass_properties,
        subsystems,
        control: None,
        vehicle: None,
    };
    let spacecraft = orbits.iter().map(|&orbit| {
        let (propellant_mass, covariance, attitude, subsystems) = (200.0, None, None, None);
        SpacecraftState {
            orbit,
            propellant_mass,
            covariance,
            attitude,
            subsystems,
            control: None,
            phase: Phase::Free,
        }
    });
    let state = WorldState { spacecraft: spacecraft.collect() };
    let world = World::new(vec![c; orbits.len()].into(), state).expect("lengths");
    Plan { world, end: et(end), output: 60.0 * Unit::Second, schedule: Schedule::new(events) }
}

fn impulse(t: f64, rtn: [f64; 3]) -> Event {
    let m = ImpulsiveManeuver { epoch: et(t), delta_v: rtn.into(), axes: Axes::Rtn };
    Event::Maneuver(SpacecraftId(0), m)
}

const fn band(spacecraft: u32, level: Level, min: f64, max: f64) -> Constraint {
    Constraint { spacecraft: SpacecraftId(spacecraft), limit: Limit::Band(level, min, max) }
}

/// Event 0's components `axes` free, the margins at the places of `conds` read `epoch` s after the start.
fn problem(epoch: f64, axes: &[usize], conds: &[(usize, Bound)], tolerance: f64) -> Problem {
    let free = |&a: &usize| Variable { control: Control::DeltaV(0, a), min: -100.0, max: 100.0 };
    let condition = |&(k, bound): &(usize, Bound)| Condition {
        spacecraft: SpacecraftId(0),
        quantity: Quantity::Margin(k),
        bound,
        tolerance,
    };
    Problem {
        epoch: et(epoch),
        variables: axes.iter().map(free).collect(),
        conditions: conds.iter().map(condition).collect(),
        delta_v: false,
        max_evaluations: 500,
    }
}

type Solved = Result<Solution, OptimiseError>;
fn run(plan: &Plan) -> Run<'static> {
    let forces = &FORCES[..plan.world.state().spacecraft.len()];
    Run::new(plan.clone(), forces, &[], &[]).expect("valid plan")
}

fn solve(plan: &Plan, cs: &[Constraint], p: &Problem, threads: usize) -> Solved {
    solve_after(1, plan, cs, p, threads)
}

/// Forked after `samples` samples with `cs` watched.
fn solve_after(
    samples: u32,
    plan: &Plan,
    cs: &[Constraint],
    p: &Problem,
    threads: usize,
) -> Solved {
    let mut run = run(plan);
    for _ in 0..samples {
        run.next_sample().expect("propagates");
    }
    let mut fork = run.fork().expect("after a sample");
    fork.constrain(cs);
    let threads = NonZeroUsize::new(threads).expect("one");
    optimise(p, Some(MOON), &plan.schedule, &fork, threads, &false.into())
}

/// ADR 0054's case: a zero impulse but `x0` m/s transverse at apolune, T/4, under the floor, read at T.
fn lift(x0: f64, axes: &[usize], bound: Bound, delta_v: bool) -> (Plan, Problem) {
    let kick = impulse(period() / 4.0, [0.0, x0, 0.0]);
    let p = Problem { delta_v, ..problem(period(), axes, &[(0, bound)], 1e-3) };
    (plan(&[lunar()], vec![kick], 1.5 * period()), p)
}

#[test]
fn margin_lifts_perilune() {
    let (reserve, t, rtn) = (d("reserve_m"), &[1][..], &[0, 1, 2][..]);
    let cases = [
        (t, Bound::Equal(0.0), "dv_floor"),
        (t, Bound::Equal(reserve), "dv_reserve"),
        (t, Bound::AtLeast(0.0), "dv_floor"),
        (t, Bound::AtLeast(reserve), "dv_reserve"),
        (rtn, Bound::AtLeast(0.0), "dv_floor"),
        (rtn, Bound::AtLeast(reserve), "dv_reserve"),
    ];
    for x0 in [0.0, 20.0] {
        for (axes, bound, want) in cases {
            let (plan, p) = lift(x0, axes, bound, matches!(bound, Bound::AtLeast(_)));
            let s = solve(&plan, &[FLOOR_BAND], &p, 1).expect("evaluates");
            let (got, want) = (s.delta_v, d(want));
            assert_eq!(s.status, Status::Converged, "{bound:?} from {x0} on {axes:?}");
            assert!(
                (got - want).abs() <= 1e-6,
                "{got} against {want}: {bound:?} from {x0} {axes:?}"
            );
        }
    }
}

/// An impulse T/8 after the start, R and T free, to hold |r| in [2020, 2980] km: least delta-v on `cs`.
fn tie(cs: &[Constraint], threads: usize) -> Solved {
    let conds: Vec<_> = (0..cs.len()).map(|k| (k, Bound::AtLeast(0.0))).collect();
    let p = Problem { delta_v: true, ..problem(period(), &[0, 1], &conds, 1e-4) };
    let kick = impulse(period() / 8.0, [0.0; 3]);
    solve(&plan(&[lunar()], vec![kick], 1.5 * period()), cs, &p, threads)
}

#[test]
fn a_tie_of_one_bands_sides_is_never_converged_above_the_optimum() {
    let both = band(0, ALT, 2.02e6 - R_MOON, 2.98e6 - R_MOON);
    let s = tie(&[both], 1).expect("evaluates");
    let off = (s.delta_v - d("tie_dv")).abs();
    assert!(s.status != Status::Converged || off <= 1e-6, "{:?} at {}", s.status, s.delta_v);
}

#[test]
fn a_bands_sides_as_two_constraints_converge_on_the_optimum() {
    let s = tie(&SHELL, 1).expect("evaluates");
    assert_eq!(s.status, Status::Converged, "{:?}", s.values);
    assert!((s.delta_v - d("tie_dv")).abs() <= 1e-6, "{} against {}", s.delta_v, d("tie_dv"));
}

/// Met, and `Converged` only at the optimum: where a search that cannot reach it stops is not asserted.
fn assert_no_false_optimum(s: &Solution, want: &str) {
    assert!(s.violated.is_empty(), "{:?}", s.values);
    let off = (s.delta_v - d(want)).abs();
    assert!(s.status != Status::Converged || off <= 1e-6, "{:?} at {}", s.status, s.delta_v);
}

#[test]
fn a_tie_on_two_free_axes_is_never_converged_above_the_optimum() {
    let conds = [(0, Bound::AtLeast(0.0))];
    let p = problem(period(), &[0, 1], &conds, 1e-4);
    let p = Problem { delta_v: true, max_evaluations: 800, ..p };
    let kick = impulse(period() / 8.0, [0.0; 3]);
    let plan = plan(&[lunar()], vec![kick], 1.5 * period());
    let cs = [band(0, ALT, 2.01e6 - R_MOON, 2.96e6 - R_MOON)];
    assert_no_false_optimum(&solve(&plan, &cs, &p, 1).expect("evaluates"), "wide_tie_dv");
}

#[test]
fn a_tie_on_a_skew_orbit_is_never_converged_above_the_optimum() {
    // The orbit's own perilune is under the floor, before the fork at the 6th sample, 4731 s. The box, the output
    // and the budget are part of the case: the path to a false `Converged` turns on them.
    let position = Vector3::new(-681_345.167_434_662, 544_063.338_732_552_8, 2_478_409.827_213_661);
    let velocity =
        Vector3::new(1_325.066_652_692_290_5, -215.018_500_685_099_78, 351.709_985_832_452_1);
    let end = 32_786.670_366_437_436;
    let kick = impulse(5_106.044_880_520_317, [0.0; 3]);
    let plan = plan(&[state(position, velocity)], vec![kick], end);
    let plan = Plan { output: 946.262 * Unit::Second, ..plan };
    let p = problem(end, &[0, 1, 2], &[(0, Bound::AtLeast(0.0))], 1e-3);
    let mut p = Problem { delta_v: true, max_evaluations: 800, ..p };
    p.variables.iter_mut().for_each(|v| (v.min, v.max) = (-1e4, 1e4));
    let cs = [band(0, ALT, 911_131.972_452_673_6, 1_095_298.264_803_378_8)];
    assert_no_false_optimum(&solve_after(6, &plan, &cs, &p, 1).expect("evaluates"), "skew_tie_dv");
}

#[test]
fn a_band_whose_ceiling_is_clear_converges_on_its_floor() {
    let (plan, p) = lift(0.0, &[0, 1, 2], Bound::AtLeast(0.0), true);
    let s = solve(&plan, &[band(0, ALT, 300e3, 1_263_600.0)], &p, 1).expect("evaluates");
    assert_eq!(s.status, Status::Converged, "{:?}", s.values);
    assert!((s.delta_v - d("dv_floor")).abs() <= 1e-6, "{} against {}", s.delta_v, d("dv_floor"));
}

#[test]
fn a_slack_floor_does_not_keep_an_optimum_from_converging() {
    // Raised to a = 2600 km by an impulse at perilune: the 200 km floor stays 62.6 km clear, and its least, on the
    // coast as on the orbit after, says nothing about the minimum (ADR 0054, item 8).
    let p = problem(2.0 * period(), &[0, 1, 2], &[(0, Bound::AtLeast(0.0))], 1e-3);
    let mut p = Problem { delta_v: true, ..p };
    let axis = Condition {
        spacecraft: SpacecraftId(0),
        quantity: Quantity::Element(Element::SemiMajorAxis),
        bound: Bound::AtLeast(2.6e6),
        tolerance: 1e-2,
    };
    p.conditions.insert(0, axis);
    let kick = impulse(0.75 * period(), [0.0; 3]);
    let plan = plan(&[lunar()], vec![kick], 2.5 * period());
    let s = solve(&plan, &[band(0, ALT, 200e3, INF)], &p, 1).expect("evaluates");
    assert_eq!(s.status, Status::Converged, "{:?} at {}", s.values, s.delta_v);
    assert!((s.delta_v - d("raise_dv")).abs() <= 1e-6, "{} against {}", s.delta_v, d("raise_dv"));
}

#[test]
fn a_false_minimum_on_a_box_edge_is_not_converged() {
    // At the node, on +y, 0.2 T on. z starts on its min, at the mirrored velocity: i is 20 deg before and after, so
    // coast and orbit tie on the floor. The margin's one large column is z's, on the edge (ADR 0054, item 8).
    let (a, i) = (2.5e6_f64, 20.0_f64.to_radians());
    let (v, t) = ((MOON / a).sqrt(), 2.0 * PI * (a.powi(3) / MOON).sqrt());
    let ((s, c), (si, ci), z) = ((-0.4 * PI).sin_cos(), i.sin_cos(), -2.0 * v * i.sin());
    let start = state(Vector3::new(-s * ci, c, s * si) * a, Vector3::new(-c * ci, -s, c * si) * v);
    let delta_v = [0.0, 0.0, z].into();
    let kick = ImpulsiveManeuver { epoch: et(0.2 * t), delta_v, axes: Axes::Inertial };
    let events = vec![Event::Maneuver(SpacecraftId(0), kick)];
    let plan = Plan { output: t * Unit::Second, ..plan(&[start], events, 0.9 * t) };
    let p = problem(0.9 * t, &[0, 2], &[(0, Bound::AtLeast(0.0))], 1e-9);
    let mut p = Problem { delta_v: true, max_evaluations: 800, ..p };
    (p.variables[0].min, p.variables[0].max) = (-0.05 * v, 3000.0);
    (p.variables[1].min, p.variables[1].max) = (z, -1.05 * v * si);
    let cs = [band(0, Level::Element(Element::Inclination, MOON), i, 3.0)];
    assert_no_false_optimum(&solve(&plan, &cs, &p, 1).expect("evaluates"), "mirror_dv");
}

#[test]
fn an_optimum_on_the_box_max_held_by_the_floor_converges() {
    // The impulse at apolune starts on the optimum, its transverse max: the floor's large column is that one.
    let position =
        Vector3::new(-1_175_788.017_193_823_4, -1_730_869.083_330_389_3, -955_772.939_393_173_3);
    let velocity =
        Vector3::new(110.461_607_199_148_79, 324.318_906_129_253_3, -1_450.969_457_608_717_4);
    let (t, end) = (10_573.714_317_915_154, 16_023.961_630_964_36);
    let max = d("held_dv");
    let kick = impulse(3_335.504_449_466_175_6, [0.0, max, 0.0]);
    let plan = plan(&[state(position, velocity)], vec![kick], end);
    let plan = Plan { output: t * Unit::Second, ..plan };
    let p = problem(end, &[0, 1, 2], &[(0, Bound::AtLeast(0.0))], 1e-3);
    let mut p = Problem { delta_v: true, max_evaluations: 800, ..p };
    p.variables[1].max = max;
    let cs = [band(0, ALT, 221_830.605_670_420_45, INF)];
    let s = solve(&plan, &cs, &p, 1).expect("evaluates");
    assert_eq!(s.status, Status::Converged, "{:?} at {}", s.values, s.delta_v);
    assert!((s.delta_v - max).abs() <= 1e-6, "{} against {max}", s.delta_v);
}

#[test]
fn a_place_with_no_band_of_its_spacecraft_is_no_margin() {
    // Past the end, a gap, another spacecraft's band. With no evaluation allowed, a later refusal would be `Budget`.
    let gap = Constraint { spacecraft: SpacecraftId(0), limit: Limit::LongestGap(vec![], 60.0) };
    let cs = [FLOOR_BAND, gap, band(1, ALT, 300e3, INF)];
    let plan = plan(&[lunar(); 2], vec![impulse(60.0, [0.0; 3])], 1.5 * period());
    for place in [3, 1, 2] {
        let conds = [(0, Bound::AtLeast(0.0)), (place, Bound::AtLeast(0.0))];
        let p = Problem { max_evaluations: 0, ..problem(period(), &[1], &conds, 1e-3) };
        assert_eq!(solve(&plan, &cs, &p, 1), Err(OptimiseError::NoMargin(1)), "place {place}");
    }
}

#[test]
fn a_band_the_run_refuses_is_an_invalid_plan() {
    let energy = band(0, Level::Subsystem(subsystem::Quantity::Energy), 0.0, INF);
    let (plan, p) = lift(0.0, &[1], Bound::AtLeast(0.0), false);
    assert_eq!(solve(&plan, &[energy], &p, 1), Err(OptimiseError::Run(RunError::InvalidPlan)));
}

#[test]
fn a_margin_that_is_nan_throughout_is_not_finite() {
    // From rest h = 0, so i = acos(0 / 0) until the fall reaches the centre, at about 2000 s.
    let fall = state(Vector3::x() * A, Vector3::zeros());
    let tilt = band(0, Level::Element(Element::Inclination, MOON), 0.0, 1.0);
    let p = problem(600.0, &[], &[(0, Bound::AtLeast(0.0))], 1e-3);
    let plan = plan(&[fall], vec![], 900.0);
    assert_eq!(solve(&plan, &[tilt], &p, 1), Err(OptimiseError::NotFinite(0)));
}

#[test]
fn only_the_bands_named_are_constrained() {
    // A gap of no station is refused by `Run::constrain`, so the search must leave it out.
    let (plan, at_0) = lift(0.0, &[0, 1, 2], Bound::AtLeast(0.0), true);
    let mut at_1 = at_0.clone();
    at_1.conditions[0].quantity = Quantity::Margin(1);
    let gap = Constraint { spacecraft: SpacecraftId(0), limit: Limit::LongestGap(vec![], 60.0) };
    let alone = solve(&plan, &[FLOOR_BAND], &at_0, 1);
    assert_eq!(alone.as_ref().map(|s| s.status), Ok(Status::Converged));
    assert_eq!(format!("{:?}", solve(&plan, &[gap, FLOOR_BAND], &at_1, 1)), format!("{alone:?}"));
}

/// Forked `after` s from a run watching `cs`: the value at `epoch`, `least()` of a hand-made branch, and `want`.
fn assert_value(plan: &Plan, cs: &[Constraint], after: f64, epoch: f64, want: f64, tol: f64) {
    let mut run = run(plan);
    run.constrain(cs).expect("valid constraints");
    while run.origin().fork.is_none_or(|t| t < et(after)) {
        run.next_sample().expect("propagates").expect("before the end");
    }
    let fork = run.fork().expect("after a sample");
    let p = problem(epoch, &[], &[(0, Bound::AtLeast(-1e12))], 1e-3);
    let s = optimise(&p, Some(MOON), &plan.schedule, &fork, NonZeroUsize::MIN, &false.into());
    let s = s.expect("evaluates");
    let mut hand = fork.clone();
    hand.constrain(cs);
    hand.set_end(et(epoch)).expect("after the events");
    let mut hand = hand.start().expect("starts");
    while hand.next_sample().expect("propagates").is_some() {}
    let (least, _) = hand.least()[0].expect("judged");
    assert_eq!(s.values[0].to_bits(), least.to_bits(), "{} against {least}", s.values[0]);
    assert!((least - want).abs() <= tol, "{least} against {want}");
}

#[test]
fn an_altitude_margin_is_the_least_at_perilune() {
    let plan = plan(&[lunar()], vec![], 1.5 * period());
    assert_value(&plan, &[FLOOR_BAND], 0.0, period(), d("perilune_margin"), 1e-5);
}

/// A 2000 km circle at 51.6 deg, impulse `rtn` at the node a revolution (s) on, its band from `lo` deg off that i.
fn tilted(rtn: [f64; 3], lo: f64, end: f64) -> (Plan, [Constraint; 1], f64) {
    let (r, i0, deg) = (2e6_f64, 51.6_f64.to_radians(), 1.0_f64.to_radians());
    let revolution = 2.0 * PI * (r.powi(3) / MOON).sqrt();
    let plan = plan(&[circ(r, 0.0, i0)], vec![impulse(revolution, rtn)], end * revolution);
    let level = Level::Element(Element::Inclination, MOON);
    (plan, [band(0, level, i0 + lo * deg, i0 + 10.0 * deg)], revolution)
}

#[test]
fn an_inclination_margin_counts_the_coast_before_the_maneuver() {
    // The normal impulse takes i from 0.1 deg over the floor to 1.2 deg over it.
    let (plan, cs, revolution) = tilted([0.0, 0.0, 30.0], -0.1, 2.0);
    assert_value(&plan, &cs, 0.0, 1.5 * revolution, 0.1_f64.to_radians(), 1e-12);
}

#[test]
fn a_range_margin_is_the_closest_approach() {
    // Coplanar circles of 2000 and 2100 km, the outer 1 rad ahead: closest, 100 km, after 18 100 s.
    let pair = plan(&[circ(2e6, 0.0, 0.0), circ(2.1e6, 1.0, 0.0)], vec![], 25_000.0);
    let cs = [band(0, Level::Range(SpacecraftId(1)), 0.0, INF)];
    assert_value(&pair, &cs, 0.0, 22_000.0, 2.1e6 - 2e6, 1e-5);
}

#[test]
fn a_margin_counts_from_the_fork() {
    // The run's tally holds the low perilune at 3T/4; forked after it, the impulse at 5T/4 lifts the next to reserve.
    let kick = impulse(1.25 * period(), [0.0, d("dv_reserve"), 0.0]);
    let plan = plan(&[lunar()], vec![kick], 2.5 * period());
    assert_value(&plan, &[FLOOR_BAND], 0.9 * period(), 2.0 * period(), d("reserve_m"), 1e-5);
}

#[test]
fn a_floor_broken_before_the_maneuver_stalls() {
    // The impulse at 5T/4 starts at 20 m/s, its perilune over the floor; the one at 3T/4, before it, is not.
    let kick = impulse(1.25 * period(), [0.0, 20.0, 0.0]);
    let plan = plan(&[lunar()], vec![kick], 2.5 * period());
    let p = problem(2.0 * period(), &[0, 1, 2], &[(0, Bound::AtLeast(0.0))], 1e-3);
    let s = solve(&plan, &[FLOOR_BAND], &p, 1).expect("evaluates");
    assert_eq!((s.status, s.x, s.violated), (Status::Stalled, vec![0.0, 20.0, 0.0], vec![0]));
    assert!((s.values[0] - d("perilune_margin")).abs() <= 1e-5, "{}", s.values[0]);
}

#[test]
fn an_impulse_at_the_epoch_cannot_mend_an_inclination_band() {
    // 0.5 deg under the band up to the node, where the impulse could turn the plane into it.
    let (plan, cs, revolution) = tilted([0.0; 3], 0.5, 1.5);
    let p = problem(revolution, &[2], &[(0, Bound::AtLeast(0.0))], 1e-6);
    let s = solve(&plan, &cs, &p, 1).expect("evaluates");
    assert_eq!((s.status, s.x, s.violated), (Status::Stalled, vec![0.0], vec![0]));
    assert!((s.values[0] + 0.5_f64.to_radians()).abs() <= 1e-12, "{}", s.values[0]);
}

#[test]
fn margin_searches_give_the_same_bits_on_any_threads() {
    let (plan, p) = lift(0.0, &[0, 1, 2], Bound::AtLeast(0.0), true);
    let searches: [&dyn Fn(usize) -> Solved; 2] =
        [&|t| solve(&plan, &[FLOOR_BAND], &p, t), &|t| tie(&SHELL, t)];
    for search in searches {
        let one = search(1);
        assert_eq!(one.as_ref().map(|s| s.status), Ok(Status::Converged));
        let one = format!("{one:?}");
        assert_eq!((format!("{:?}", search(8)), format!("{:?}", search(1))), (one.clone(), one));
    }
}
