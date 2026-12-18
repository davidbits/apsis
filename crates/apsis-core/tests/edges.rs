//! Steps that end on a force's edges (ADR 0028), against synthetic forces with closed-form motion.
//!
//! No gravity: a `Kick` adds the acceleration `Q sum s_j (d (t - t_j))_+` along one axis, continuous with a
//! kink where each term switches on at its edge `t_j`, in direction of propagation `d`. The motion is then a
//! piecewise cubic, which every method integrates exactly up to rounding between kinks (see `expected`), while
//! a step that straddles a kink without ending on it misses by far more than rounding. The force is
//! continuous because a step in it is ambiguous at the edge itself, where the last stage of one step and the
//! first of the next both sample it.

use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::propagator::{
    EventFunction, Integrator, Method, PropagationError, Propagator, propagate,
};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

/// Speed along x, m/s.
const V0: f64 = 37.0;
/// Acceleration slope of a kink, m/s^3.
const Q: f64 = 1e-5;
/// Segment length, s: x reaches 3.7e4 m, so one ulp of it is 7e-12 m.
const DT: f64 = 1000.0;
/// Largest miss of a final state from the closed form, m and m/s: 1e2 ulp of x for the rounding of some 200
/// steps. A missed edge is off by far more.
const BOUND: f64 = 1e-9;
/// A force that does not declare an edge must miss by at least this many `BOUND`s.
const MISS_FACTOR: f64 = 1000.0;
/// Time, s, within which a step must end on a state edge: 1e-12 m of rounding in x at 37 m/s is 3e-14 s.
const STATE_EDGE: f64 = 1e-10;
/// ADR 0028's `EDGE_MARGIN`, s.
const MARGIN: f64 = 1e-3;
const INF: f64 = f64::INFINITY;
/// Solar System barycentre, with the axes of `FrameId::EARTH_J2000`.
const FRAME: FrameId = FrameId { centre: 0, orientation: 1 };

type Forces = Vec<Box<dyn ForceModel>>;
type Value = dyn Fn(f64, &Vector6<f64>) -> f64 + Send + Sync;
/// Kinks `(t_j, s_j)`: the time, and the change of slope in units of `Q`.
type Kinks = Vec<(f64, f64)>;

/// `value(t, y)` as an event function, sampled at most `check` s apart.
#[derive(Clone)]
struct G {
    value: Arc<Value>,
    check: f64,
}

impl EventFunction for G {
    fn value(&self, _: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        (self.value)(t, y)
    }
    fn max_check(&self) -> f64 {
        self.check
    }
}

fn g(check: f64, value: impl Fn(f64, &Vector6<f64>) -> f64 + Send + Sync + 'static) -> G {
    G { value: Arc::new(value), check }
}

/// Adds `acc` along `axis`; its edges are what it declares.
struct Kick {
    axis: usize,
    acc: G,
    edges: Vec<Box<dyn EventFunction>>,
}

impl ForceModel for Kick {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        a[self.axis] += self.acc.value(s, t, y);
    }
    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}

fn kick(axis: usize, acc: &G, edges: Vec<G>) -> Box<dyn ForceModel> {
    let edges = edges.into_iter().map(|e| Box::new(e) as _).collect();
    Box::new(Kick { axis, acc: acc.clone(), edges })
}

/// `Q sum s_j (d (t - t_j))_+`.
fn ramps(d: f64, kinks: Kinks) -> G {
    g(INF, move |t, _| Q * kinks.iter().map(|(tj, s)| s * (d * (t - tj)).max(0.0)).sum::<f64>())
}

/// `Q max(edge, 0)`: a kink where `edge`, in seconds, changes sign.
fn ramp_of(edge: &G) -> G {
    let value = edge.value.clone();
    g(INF, move |t, y| Q * value(t, y).max(0.0))
}

/// `[Rk4 with step, Dopri5, Dop853]`, the adaptive ones at 1e-6.
fn methods(step: f64) -> [Method; 3] {
    let (rtol, atol) = (1e-6, 1e-6);
    [Method::Rk4 { step }, Method::Dopri5 { rtol, atol }, Method::Dop853 { rtol, atol }]
}

fn start() -> CartesianState {
    CartesianState {
        epoch: Epoch::from_et_seconds(0.0),
        frame: FRAME,
        position: Vector3::zeros(),
        velocity: Vector3::new(V0, 0.0, 0.0),
    }
}

fn integrator(method: Method) -> Integrator {
    Integrator { method, max_steps: 10_000 }
}

fn propagator(forces: &Forces, method: Method, dt: f64) -> Propagator<'_> {
    Propagator::new(&start(), 1.0, None, forces, &integrator(method), dt)
        .expect("valid configuration")
}

/// The end time of every accepted step from `p` on, and the final state.
fn finish(mut p: Propagator<'_>) -> (Vec<f64>, CartesianState) {
    let mut ends = Vec::new();
    loop {
        let done = p.step().expect("within max_steps");
        ends.push(p.checkpoint().t);
        if done {
            return (ends, p.state());
        }
    }
}

fn run(forces: &Forces, method: Method, dt: f64) -> (Vec<f64>, CartesianState) {
    finish(propagator(forces, method, dt))
}

fn run1(acc: &G, edges: Vec<G>, method: Method, dt: f64) -> (Vec<f64>, CartesianState) {
    run(&vec![kick(1, acc, edges)], method, dt)
}

/// The state after `dt`: x at `V0`, and on each axis the integral of its kinks. A kink at `t_j` gives
/// `s Q d (dt - t_j)^3 / 6` and `s Q d (dt - t_j)^2 / 2`, `d` the sign of `dt`, once `dt` is past `t_j`.
fn expected(dt: f64, kicks: &[(usize, Kinks)]) -> Vector6<f64> {
    let (d, mut y) = (dt.signum(), Vector6::new(V0 * dt, 0.0, 0.0, V0, 0.0, 0.0));
    for (axis, kinks) in kicks {
        for (tj, s) in kinks.iter().filter(|(tj, _)| d * (dt - tj) > 0.0) {
            y[*axis] += s * Q * d * (dt - tj).powi(3) / 6.0;
            y[3 + axis] += s * Q * d * (dt - tj).powi(2) / 2.0;
        }
    }
    y
}

fn miss(got: &CartesianState, want: &Vector6<f64>) -> f64 {
    (got.to_vector() - want).amax()
}

/// Accepted step ends within `tol` of `t`.
fn ends_at(ends: &[f64], t: f64, tol: f64) -> usize {
    ends.iter().filter(|e| (*e - t).abs() <= tol).count()
}

/// A few ulp of `t`: the first f64 on the far side of a root of `t - c` is within one.
fn ulps(t: f64) -> f64 {
    4.0 * f64::EPSILON * t.abs()
}

/// A time edge and a state edge, in direction `d`: the acceleration they switch on along y, the edge
/// function, the crossing time, and the time within which a step must end on it.
fn single_edges(d: f64) -> [(G, G, f64, f64); 2] {
    let (te, xe) = (123.456, 4567.8);
    let (time, state) = (g(INF, move |t, _| d * t - te), g(INF, move |_, y| (d * y[0] - xe) / V0));
    [(ramp_of(&time), time, d * te, ulps(te)), (ramp_of(&state), state, d * xe / V0, STATE_EDGE)]
}

#[test]
fn a_step_ends_on_a_time_or_state_edge_in_both_directions_and_the_final_state_is_exact() {
    for d in [1.0, -1.0] {
        for (acc, edge, te, tol) in single_edges(d) {
            let want = expected(d * DT, &[(1, vec![(te, 1.0)])]);
            for method in methods(70.0) {
                let case = format!("d = {d}, edge at {te}, {method:?}");
                let (ends, state) = run1(&acc, vec![edge.clone()], method, d * DT);
                assert_eq!(ends_at(&ends, te, tol), 1, "{case}: {ends:?}");
                let soon = |e: &f64| d * (e - te) > tol && d * (e - te) < MARGIN;
                assert!(!ends.iter().any(soon), "{case}: a step ends within the margin after it");
                assert!(miss(&state, &want) <= BOUND, "{case}: miss {}", miss(&state, &want));
                if let Method::Rk4 { step } = method {
                    // RK4 goes on from the edge with its configured step.
                    let at = ends.iter().position(|e| (e - te).abs() <= tol).unwrap();
                    assert!(
                        ((ends[at + 1] - ends[at]).abs() - step).abs() < 1e-9,
                        "{case}: {ends:?}"
                    );
                }
                // The same force without its edge: a step straddles the kink.
                let (_, state) = run1(&acc, vec![], method, d * DT);
                let undeclared = miss(&state, &want);
                assert!(undeclared >= MISS_FACTOR * BOUND, "{case}: undeclared miss {undeclared}");
            }
        }
    }
}

#[test]
fn an_adaptive_step_after_an_edge_is_not_shorter_than_the_margin_and_the_run_does_not_crawl() {
    // Cutting at the same edge again would leave a step under the margin; a restart that grows 10x a step
    // covers the 876 s that remain within 20 steps.
    for d in [1.0, -1.0] {
        for (acc, edge, te, tol) in single_edges(d) {
            for method in &methods(70.0)[1..] {
                let (ends, _) = run1(&acc, vec![edge.clone()], *method, d * DT);
                let at = ends.iter().position(|e| (e - te).abs() <= tol).unwrap();
                let case = format!("d = {d}, edge at {te}, {method:?}: {ends:?}");
                let long_enough = (ends[at + 1] - ends[at]).abs() >= MARGIN;
                assert!(long_enough && ends.len() - at <= 20, "{case}");
            }
        }
    }
}

#[test]
fn an_edge_within_the_margin_of_a_steps_start_is_not_cut_and_one_beyond_it_is() {
    for d in [1.0, -1.0] {
        // The first step starts at 0: an edge 0.5 ms on is inside the margin, so declaring it changes nothing.
        let near = g(INF, move |t, _| d * t - 0.5 * MARGIN);
        for method in methods(70.0) {
            let declared = run1(&ramp_of(&near), vec![near.clone()], method, d * DT);
            let undeclared = run1(&ramp_of(&near), vec![], method, d * DT);
            assert_eq!(declared, undeclared, "d = {d}, {method:?}");
        }
        // 2 ms on, with RK4 whose first step is 70 s, it ends a step.
        let far = g(INF, move |t, _| d * t - 2.0 * MARGIN);
        let (ends, _) = run1(&ramp_of(&far), vec![far.clone()], methods(70.0)[0], d * DT);
        assert_eq!(ends_at(&ends, d * 2.0 * MARGIN, ulps(2.0 * MARGIN)), 1, "d = {d}: {ends:?}");
    }
}

#[test]
fn nan_and_zero_at_the_start_cut_nothing() {
    for d in [1.0, -1.0] {
        // The force has its kink 30 s on; the declared edge is not that function.
        let acc = ramps(d, vec![(d * 30.0, 1.0)]);
        let late = move |t: f64| d * t - 30.0;
        // Each case with the methods it holds for: the others take a first step that may be shorter than 30 s,
        // and a later step may then legitimately cross the 30 s edge.
        let cases = [
            // NaN once any time has passed: the first step ends on NaN, whatever its length.
            (
                "NaN at the end",
                g(INF, move |t, _| if t.abs() > 1e-9 { f64::NAN } else { late(t) }),
                3,
            ),
            (
                "NaN at the start",
                g(INF, move |t, _| if t.abs() < 1e-9 { f64::NAN } else { late(t) }),
                1,
            ),
            // Zero at the start of the first step, crossing 30 s on inside it.
            ("zero at the start", g(INF, move |t, _| t * (t - 30.0 * d)), 1),
        ];
        for (name, edge, methods_used) in cases {
            for method in methods(70.0).into_iter().take(methods_used) {
                let declared = run1(&acc, vec![edge.clone()], method, d * DT);
                let undeclared = run1(&acc, vec![], method, d * DT);
                assert_eq!(declared, undeclared, "{name}, d = {d}, {method:?}");
            }
        }
    }
}

#[test]
fn a_slow_edge_crossing_twice_in_one_step_is_found_through_max_check() {
    let (a, b) = (100.3, 300.7);
    // Positive between a and b, so both ends of a step over [0, 400] are negative. The force has kinks at both.
    let value = move |t: f64, _: &Vector6<f64>| -(t - a) * (t - b);
    let (sampled, blind) = (g(50.0, value), g(INF, value));
    let kinks = vec![(a, 1.0), (b, -1.0)];
    let (acc, want) = (ramps(1.0, kinks.clone()), expected(DT, &[(1, kinks)]));
    for method in methods(400.0) {
        let (ends, state) = run1(&acc, vec![sampled.clone()], method, DT);
        assert_eq!([a, b].map(|t| ends_at(&ends, t, ulps(t))), [1, 1], "{method:?}: {ends:?}");
        assert!(miss(&state, &want) <= BOUND, "{method:?}: {}", miss(&state, &want));
    }
    // RK4's first step spans both crossings: it ends on the first, and without `max_check` neither is seen.
    let rk4 = methods(400.0)[0];
    let (ends, _) = run1(&acc, vec![sampled], rk4, DT);
    assert!((ends[0] - a).abs() <= ulps(a), "{ends:?}");
    let (ends, state) = run1(&acc, vec![blind], rk4, DT);
    assert_eq!([a, b].map(|t| ends_at(&ends, t, 1e-6)), [0, 0]);
    assert!(miss(&state, &want) >= MISS_FACTOR * BOUND);
}

const T0: f64 = 5.0;
const PERIOD: f64 = 20.0;
const WAVES: u32 = 60;

/// An acceleration that ramps up over every other `PERIOD` after `T0` and stays level over the rest, from
/// kinks at `WAVES` times, declared as edges. Returns the force and its kinks.
fn square_wave() -> (Forces, Kinks) {
    let kinks: Kinks = (1..=WAVES)
        .map(|j| (T0 + f64::from(j) * PERIOD, if j % 2 == 1 { 1.0 } else { -1.0 }))
        .collect();
    let edges = kinks.iter().map(|&(tj, _)| g(INF, move |t, _| t - tj)).collect();
    (vec![kick(1, &ramps(1.0, kinks.clone()), edges)], kinks)
}

#[test]
fn every_edge_of_a_square_wave_ends_one_step_in_order_within_the_step_bound() {
    let (forces, kinks) = square_wave();
    let dt = T0 + f64::from(WAVES + 1) * PERIOD;
    let want = expected(dt, &[(1, kinks.clone())]);
    // RK4 at 7 s: 4 steps to the first edge, 3 in each of the 59 spans after, 3 to the end. Adaptive: a
    // restart takes a handful of steps to grow back over an exactly cubic span; 10 each is the bound.
    let bounds = [4 + 3 * 59 + 3, 10 * 61, 10 * 61];
    for (method, bound) in methods(7.0).into_iter().zip(bounds) {
        let (ends, state) = run(&forces, method, dt);
        assert!(ends.windows(2).all(|w| w[0] < w[1]), "{method:?}: not increasing");
        for (tj, _) in &kinks {
            assert_eq!(ends_at(&ends, *tj, ulps(*tj)), 1, "{method:?}: edge at {tj}");
        }
        assert!(ends.len() <= bound, "{method:?}: {} steps, bound {bound}", ends.len());
        assert!(miss(&state, &want) <= BOUND, "{method:?}: {}", miss(&state, &want));
    }
}

#[test]
fn edges_of_two_functions_in_one_step_each_end_one_in_order() {
    let (early, late) = (100.3, 150.7);
    for (ta, tb) in [(early, late), (late, early)] {
        // A time edge kicks along y; a state edge, with its crossing at tb, kicks along z.
        let (time, state) = (g(INF, move |t, _| t - ta), g(INF, move |_, y| (y[0] - V0 * tb) / V0));
        let forces =
            vec![kick(1, &ramp_of(&time), vec![time]), kick(2, &ramp_of(&state), vec![state])];
        let want = expected(DT, &[(1, vec![(ta, 1.0)]), (2, vec![(tb, 1.0)])]);
        // RK4 at 400 s has both edges in its first step.
        for method in methods(400.0) {
            let (ends, got) = run(&forces, method, DT);
            assert_eq!(
                [ends_at(&ends, ta, ulps(ta)), ends_at(&ends, tb, STATE_EDGE)],
                [1, 1],
                "{method:?}: {ends:?}"
            );
            let index = |t: f64| ends.iter().position(|e| (e - t).abs() < 1e-6);
            assert_eq!(index(ta) < index(tb), ta < tb, "{method:?}: {ends:?}");
            assert!(miss(&got, &want) <= BOUND, "{method:?}: {}", miss(&got, &want));
        }
    }
}

#[test]
fn restoring_from_any_checkpoint_gives_the_remaining_steps_bit_for_bit() {
    let (forces, _) = square_wave();
    let dt = T0 + f64::from(WAVES + 1) * PERIOD;
    for method in methods(7.0) {
        assert_restores_bit_for_bit(&forces, method, dt, &format!("{method:?}"));
    }
}

#[test]
fn a_retaken_step_counts_once_against_max_steps() {
    let (acc, edge, ..) = single_edges(1.0).into_iter().next().unwrap();
    let forces = vec![kick(1, &acc, vec![edge])];
    for method in methods(70.0) {
        let steps = run(&forces, method, DT).0.len();
        let with = |max_steps| {
            propagate(&start(), 1.0, None, &forces, &Integrator { method, max_steps }, DT)
        };
        assert!(with(steps).is_ok(), "{method:?}: {steps} steps");
        assert_eq!(with(steps - 1), Err(PropagationError::MaxSteps), "{method:?}");
    }
}

/// Whether `x = V0 t0` crosses once, rising, at `t0` within 1e-9 s in `p`'s last step: bisection to f64 on x of
/// 1e-12 m rounding at 37 m/s.
fn crosses_at(p: &mut Propagator<'_>, t0: f64) -> bool {
    let found = p.locate(&g(INF, move |_, y| y[0] - V0 * t0)).expect("a step was taken");
    matches!(found[..], [(t, true)] if (t - t0).abs() <= 1e-9)
}

#[test]
fn locate_after_a_step_that_ended_on_an_edge_sees_that_step_only() {
    // The y kick leaves x at V0 t. Crossings at 100 s are inside the step from 70 s to the edge at 123.456 s,
    // those at 130 s after it.
    let te = 123.456;
    let edge = g(INF, move |t, _| t - te);
    for declared in [true, false] {
        let forces =
            vec![kick(1, &ramp_of(&edge), if declared { vec![edge.clone()] } else { vec![] })];
        let mut p = propagator(&forces, methods(70.0)[0], DT);
        assert!(!p.step().unwrap());
        assert!(!p.step().unwrap());
        let end = p.checkpoint().t;
        assert_eq!(ends_at(&[end], te, ulps(te)), usize::from(declared), "step ended at {end}");
        assert!(crosses_at(&mut p, 100.0), "declared = {declared}");
        assert_eq!(crosses_at(&mut p, 130.0), !declared, "declared = {declared}");
        if declared {
            assert_eq!(p.interpolate(te + 1.0), Err(PropagationError::OutsideStep));
            assert!(!p.step().unwrap());
            assert!(crosses_at(&mut p, 130.0));
        }
    }
}

#[test]
fn a_retaken_step_that_lands_an_ulp_past_its_edge_does_not_cut_it_again() {
    // From 0.7 s, 0.7 + (2.701 - 0.7) is 2.701 plus an ulp: the retaken step lands just past its edge, whose
    // root is then inside the step. The edge ends one step; it is not cut once more.
    let (first, second) = (0.7, 2.701);
    assert!(first + (second - first) > second);
    for d in [1.0, -1.0] {
        let edges = [first, second].map(|te| g(INF, move |t, _| d * t - te));
        let acc = ramps(d, vec![(d * first, 1.0), (d * second, 1.0)]);
        let (ends, state) = run1(&acc, edges.to_vec(), methods(7.0)[0], d * DT);
        let case = format!("d = {d}: {:?}", &ends[..4]);
        assert_eq!([first, second].map(|t| ends_at(&ends, d * t, ulps(t))), [1, 1], "{case}");
        assert!(ends.len() <= 3 + 1000 / 7, "{case}: {} steps", ends.len());
        let want = expected(d * DT, &[(1, vec![(d * first, 1.0), (d * second, 1.0)])]);
        assert!(miss(&state, &want) <= BOUND, "{case}: miss {}", miss(&state, &want));
    }
}

#[test]
fn an_edge_within_rounding_of_a_steps_natural_end_ends_one_step_on_it() {
    // RK4 at 70 s ends steps at 70 and 980 s, and the segment at 1000 s. An edge a few ulp either side of 70
    // or 980, or from the segment's end on, is cut or is the end itself: one step ends on it, the state is
    // exact and no step is retaken twice. Under the margin before the end it is not cut (the next test).
    for d in [1.0, -1.0] {
        for end in [70.0_f64, 980.0, DT] {
            let before = if end < DT { vec![-3.0, -1.0] } else { vec![] };
            for k in before.into_iter().chain([0.0, 1.0, 3.0]) {
                let te = end + k * end * f64::EPSILON;
                let edge = g(INF, move |t, _| d * t - te);
                let (ends, state) = run1(&ramp_of(&edge), vec![edge], methods(70.0)[0], d * DT);
                let case = format!("d = {d}, edge at {te} = {end} + {k} ulp: {ends:?}");
                if te < DT {
                    // The segment's own end, last, is within the window of an edge a few ulp before it.
                    let before_end = &ends[..ends.len() - 1];
                    assert_eq!(ends_at(before_end, d * te, ulps(te)), 1, "{case}");
                }
                assert!(ends.len() <= 16, "{case}");
                let want = expected(d * DT, &[(1, vec![(d * te, 1.0)])]);
                assert!(miss(&state, &want) <= BOUND, "{case}: miss {}", miss(&state, &want));
            }
        }
    }
}

/// Restoring from each accepted step's checkpoint finishes with the rest of `whole` and with `state`.
fn assert_restores_bit_for_bit(forces: &Forces, method: Method, dt: f64, case: &str) {
    let (whole, state) = run(forces, method, dt);
    let segment = Segment {
        epoch: start().epoch,
        frame: start().frame,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    let mut p = propagator(forces, method, dt);
    for taken in 1..whole.len() {
        assert!(!p.step().expect(case), "{case}");
        let restored =
            Propagator::restore(segment, forces, &integrator(method), dt, p.checkpoint());
        let (rest, got) = finish(restored.expect(case));
        assert_eq!((rest, got), (whole[taken..].to_vec(), state), "{case}: after {taken} steps");
    }
    // The last checkpoint is the segment's end: the restored propagator is finished, on the same state.
    assert!(p.step().expect(case), "{case}");
    let at = p.checkpoint();
    let mut last = Propagator::restore(segment, forces, &integrator(method), dt, at).expect(case);
    assert!(last.step().expect(case), "{case}");
    assert_eq!(last.state(), state, "{case}");
}

#[test]
fn an_edge_before_the_segments_end_cuts_from_the_margin_on_and_every_run_restores_bit_for_bit() {
    // An edge under the margin before the end cuts nothing: the run finishes and no step ends on it.
    let ulp = DT * f64::EPSILON;
    let cases = [(ulp, false), (3.0 * ulp, false), (10.0 * ulp, false), (1e-9, false)];
    for (before, cut) in cases.into_iter().chain([(0.5 * MARGIN, false), (2.0 * MARGIN, true)]) {
        for d in [1.0, -1.0] {
            let te = DT - before;
            let edge = g(INF, move |t, _| d * t - te);
            let forces = vec![kick(1, &ramp_of(&edge), vec![edge])];
            for method in methods(70.0) {
                let case = format!("d = {d}, edge {before} s before the end, {method:?}");
                let (ends, state) = run(&forces, method, d * DT);
                let before_end = &ends[..ends.len() - 1];
                assert_eq!(ends_at(before_end, d * te, 1e-4), usize::from(cut), "{case}: {ends:?}");
                let want = expected(d * DT, &[(1, vec![(d * te, 1.0)])]);
                // Uncut, the last step of length h runs across the kink, where the acceleration is at most
                // Q before: its quadrature of a misses by at most h Q before in velocity and h^2 Q before / 2
                // in position (RK4: h Q before / 6, only its fourth stage sees the ramp).
                let h = (ends[ends.len() - 1] - ends[ends.len() - 2]).abs();
                let bound = if cut { BOUND } else { BOUND + Q * before * h * (1.0 + h / 2.0) };
                assert!(miss(&state, &want) <= bound, "{case}: miss {}", miss(&state, &want));
                assert_restores_bit_for_bit(&forces, method, d * DT, &case);
            }
        }
    }
}

/// A step in a constant acceleration at `t0`, `near` before it and `far` from it; `calls` logs the times it is asked.
struct Jump {
    t0: f64,
    near: Vector3<f64>,
    far: Vector3<f64>,
    calls: Arc<Mutex<Vec<f64>>>,
    edges: Vec<Box<dyn EventFunction>>,
}

impl ForceModel for Jump {
    fn accelerate(&self, _: &Segment, t: f64, _: &Vector6<f64>, a: &mut Vector3<f64>) {
        self.calls.lock().expect("lock").push(t);
        *a += if t >= self.t0 { self.far } else { self.near };
    }
    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}

#[test]
fn a_step_across_a_jump_ends_before_it_and_the_method_restarts_after_it_as_two_segments_do() {
    const MU: f64 = 3.986004418e14;
    const T0: f64 = 2500.7;
    const SPAN: f64 = 12000.0;
    // Where the end states may differ, from the tolerance: rtol = atol = 1e-12 lets a step err by 1e-12 |y|, 7.5e-9 m/s,
    // over about 110 steps: 7.9e-8 m/s as a random walk, which over the 9500 s that remain is 7.3e-7 m at most.
    // 2e-7 m/s and 1e-3 m leave 2.5 and 1.3 times that. Unrestarted, |da| = 3e-7 m/s^2 costs b12 h |da| in velocity
    // (b12 = 4.47e-2, h 56 s) and more after the orbit turns it: measured on main, 2.4e-5 m/s (120 times the bound)
    // and 2.4e-2 m. At 1e-6 m/s^2 and above the estimate sees the jump and shrinks the steps instead.
    let direction = Vector3::new(0.6, 0.8, 0.0);
    let state = CartesianState {
        position: Vector3::x() * 7e6,
        velocity: Vector3::y() * (MU / 7e6).sqrt(),
        ..start()
    };
    let integrator = integrator(Method::Dop853 { rtol: 1e-12, atol: 1e-12 });
    let forces = |t0, near: f64, far: f64, edges: Vec<G>| -> (Forces, Arc<Mutex<Vec<f64>>>) {
        let calls = Arc::new(Mutex::new(Vec::new()));
        let edges = edges.into_iter().map(|e| Box::new(e) as _).collect();
        let jump =
            Jump { t0, near: direction * near, far: direction * far, calls: calls.clone(), edges };
        (vec![Box::new(PointMass { mu: MU }), Box::new(jump)], calls)
    };
    let (whole, calls) = forces(T0, 3e-7, 6e-7, vec![g(INF, |t, _| t - T0)]);
    let mut p = Propagator::new(&state, 1.0, None, &whole, &integrator, SPAN).expect("valid");
    calls.lock().expect("lock").clear();
    let (mut steps, mut ends, mut done) = (Vec::new(), Vec::new(), false);
    while !done {
        done = p.step().expect("within max_steps");
        steps.push(std::mem::take(&mut *calls.lock().expect("lock")));
        ends.push(p.checkpoint().t);
    }
    // The reference: the same run split at T0, each side with its own constant acceleration and no edge.
    let (before, _) = forces(INF, 3e-7, 0.0, vec![]);
    let (after, _) = forces(-INF, 0.0, 6e-7, vec![]);
    let first = propagate(&state, 1.0, None, &before, &integrator, T0).expect("first segment");
    let want =
        propagate(&first, 1.0, None, &after, &integrator, SPAN - T0).expect("second segment");
    let got = p.state();
    let miss = ((got.position - want.position).norm(), (got.velocity - want.velocity).norm());
    assert!(miss.0 <= 1e-3 && miss.1 <= 2e-7, "miss {miss:?} m, m/s");
    // A step that ends at or past T0 must be the restart, which asks the force only from T0 on: its first call is
    // the fresh derivative at T0, and none is earlier. A step whose last stage samples the far side ends at T0 and
    // has earlier stages, so it fails. The step before ends below T0, so every call of its accepted attempt is too;
    // the calls of a trial step the propagator discards, which may lie beyond T0, share its log and are not judged.
    let crossing = ends.iter().position(|t| *t >= T0).expect("a step reaches T0");
    crossing.checked_sub(1).expect("a step ends before T0");
    let restart = &steps[crossing];
    let from_t0 = restart.iter().all(|t| *t >= T0) && restart[0] - T0 < 1e-6;
    assert!(from_t0, "the step ending at {} asks {restart:?}", ends[crossing]);
}

#[test]
fn an_edge_that_is_zero_over_an_interval_does_not_stall_the_run() {
    // -1 before 300.5 s, exactly 0 until 420.5 s, +1 after: a step ending inside the zeros must not be retaken an
    // ulp at a time. Retakes count once against `max_steps`, so a stall is caught by a cap on the edge's reads
    // instead (a run reads it a few hundred times): the panic fails the test where a hang would block the gate.
    const READS: usize = 100_000;
    let acc = g(INF, |_, _| Q);
    for method in methods(70.0) {
        let reads = AtomicUsize::new(0);
        let edge = g(INF, move |t, _| {
            assert!(reads.fetch_add(1, Ordering::Relaxed) < READS, "{method:?}: stalled at {t} s");
            if t < 300.5 {
                -1.0
            } else if t <= 420.5 {
                0.0
            } else {
                1.0
            }
        });
        let (ends, got) = run(&vec![kick(1, &acc, vec![edge])], method, DT);
        // The acceleration ignores the edge: the motion is that of the run without it, a cubic exact up to rounding.
        let (_, want) = run(&vec![kick(1, &acc, vec![])], method, DT);
        let off = miss(&got, &want.to_vector());
        assert!(ends.len() < 1000 && off <= BOUND, "{method:?}: {} steps, miss {off}", ends.len());
    }
}

#[test]
fn a_step_ending_within_a_microsecond_before_an_edge_is_not_retaken_to_it() {
    // RK4 ends its first step at 70 s. An edge 0.1 us after is inside `CARRY`: the step stays, and the next
    // starts afresh on the edge's far side (ADR 0034), so no step ends on the edge. One further than that, 1 us
    // to 1 ms, is retaken to it (`a_step_ending_1_us_to_1_ms_before_an_edge_is_retaken_to_it`).
    for d in [1.0, -1.0] {
        let te = 70.0 + 1e-7;
        let edge = g(INF, move |t, _| d * t - te);
        let (ends, state) = run1(&ramp_of(&edge), vec![edge], methods(70.0)[0], d * DT);
        let case = format!("d = {d}: {:?}", &ends[..3]);
        assert!((ends[0] - d * 70.0).abs() <= ulps(70.0), "{case}");
        assert_eq!(ends_at(&ends, d * te, 1e-9), 0, "{case}");
        let want = expected(d * DT, &[(1, vec![(d * te, 1.0)])]);
        assert!(miss(&state, &want) <= BOUND, "{case}: miss {}", miss(&state, &want));
    }
}

#[test]
fn a_step_ending_1_us_to_1_ms_before_an_edge_is_retaken_to_it() {
    // The first steps end at 70 s (RK4) or elsewhere (adaptive); the edge is 10 us to 100 us past 70 s.
    for d in [1.0, -1.0] {
        for after in [1e-5, 1e-4] {
            let te = 70.0 + after;
            let edge = g(INF, move |t, _| d * t - te);
            let want = expected(d * DT, &[(1, vec![(d * te, 1.0)])]);
            for method in methods(70.0) {
                let (ends, state) = run1(&ramp_of(&edge), vec![edge.clone()], method, d * DT);
                let case = format!("d = {d}, edge at {te}, {method:?}: {:?}", &ends[..3]);
                assert_eq!(ends_at(&ends, d * te, ulps(te)), 1, "{case}");
                let inside = |e: &f64| d * (d * te - e) > ulps(te) && d * (d * te - e) < MARGIN;
                assert!(!ends.iter().any(inside), "{case}: a step ends inside the margin");
                assert!(miss(&state, &want) <= BOUND, "{case}: miss {}", miss(&state, &want));
            }
        }
    }
}

/// Counts its evaluations, and panics at `CAP`.
struct Counted(Arc<AtomicUsize>);

impl ForceModel for Counted {
    fn accelerate(&self, _: &Segment, _: f64, _: &Vector6<f64>, _: &mut Vector3<f64>) {
        assert!(self.0.fetch_add(1, Ordering::Relaxed) < CAP, "a step took over {CAP} evaluations");
    }
}

/// Most force evaluations one step may take: an attempt is at most 13 stages, and a step is attempted, retaken
/// once and rejected a few times each. The run below needs under 80; a retake loop never ends.
const CAP: usize = 200;

#[test]
fn a_step_retaken_to_an_edge_and_rejected_is_not_retaken_again() {
    // A fast force makes the adaptive steps about 1 ms, so one retaken up to 1 ms longer to an edge is often
    // rejected, and ends short of the edge. It is then not retaken once more; a retake loop never ends.
    let (a, w, dt) = (1e5, 1500.0_f64, 0.4);
    let tes: Vec<f64> = (1..30).map(|k| f64::from(k) * 0.0137).collect();
    let kinks: Kinks = tes.iter().map(|&te| (te, 1.0)).collect();
    let edges = tes.iter().map(|&te| g(INF, move |t, _| t - te)).collect();
    let fast = g(INF, move |t, _| a * (w * t).sin());
    let count = Arc::new(AtomicUsize::new(0));
    let counted = Box::new(Counted(count.clone()));
    let forces: Forces =
        vec![kick(1, &fast, vec![]), kick(1, &ramps(1.0, kinks.clone()), edges), counted];
    // The fast force's closed form: y = a (t / w - sin(w t) / w^2), v = a (1 - cos(w t)) / w.
    let mut want = expected(dt, &[(1, kinks)]);
    want[1] += a * (dt / w - (w * dt).sin() / (w * w));
    want[4] += a * (1.0 - (w * dt).cos()) / w;
    for method in &methods(0.0)[1..] {
        let mut p = propagator(&forces, *method, dt);
        let mut ends = Vec::new();
        loop {
            count.store(0, Ordering::Relaxed);
            let done = p.step().expect("within max_steps");
            ends.push(p.checkpoint().t);
            if done {
                break;
            }
        }
        let case = format!("{method:?}: {} steps", ends.len());
        let short = |e: &f64| tes.iter().any(|te| te - e > ulps(*te) && te - e < MARGIN);
        assert!(ends.iter().any(short), "{case}: no step ends short of an edge");
        // Some edge was retaken to: 1e-9 s is the rounding of a few ulp of t <= 0.4 s.
        let cut = tes.iter().filter(|&&te| ends_at(&ends, te, 1e-9) == 1).count();
        assert!(cut > 0, "{case}: no edge ended a step");
        // At most 1e3 steps each off by rtol = 1e-6 of the 27 m travelled: 3e-2 m; an uncut kink adds under 1e-9.
        let off = miss(&p.state(), &want);
        assert!(off <= 3e-2, "{case}: miss {off}");
    }
}
