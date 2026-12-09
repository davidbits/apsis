//! Steps that end on a force's edges (ADR 0028), against synthetic forces with closed-form motion.
//!
//! No gravity: a `Kick` adds the acceleration `Q sum s_j (d (t - t_j))_+` along one axis, continuous with a
//! kink where each term switches on at its edge `t_j`, in direction of propagation `d`. The motion is then a
//! piecewise cubic, which every method integrates exactly up to rounding between kinks (see `expected`), while
//! a step that straddles a kink without ending on it misses by far more than rounding. The force is
//! continuous because a step in it is ambiguous at the edge itself, where the last stage of one step and the
//! first of the next both sample it.

use apsis_core::force::{ForceModel, Segment};
use apsis_core::propagator::{EventFunction, Integrator, Method, Propagator};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::sync::Arc;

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
        frame: FrameId::EARTH_J2000,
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

/// `run` of one kick along y with the declared `edges`.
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
fn the_step_after_an_edge_leaves_it_and_the_run_finishes() {
    // The step that ends on an edge is followed by one that starts on its zero: no other step ends within the
    // margin after it, and the run is not stuck on the edge.
    for d in [1.0, -1.0] {
        for (acc, edge, te, tol) in single_edges(d) {
            for method in methods(70.0) {
                let (ends, _) = run1(&acc, vec![edge.clone()], method, d * DT);
                let near = ends.iter().filter(|e| d * (*e - te) >= -tol && d * (*e - te) < MARGIN);
                assert_eq!(near.count(), 1, "d = {d}, edge at {te}, {method:?}: {ends:?}");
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
        let edges = [
            // NaN once any time has passed: the first step ends on NaN, whatever its length.
            ("NaN at the end", g(INF, move |t, _| if t.abs() > 1e-9 { f64::NAN } else { late(t) })),
            // NaN at the start of the first step.
            (
                "NaN at the start",
                g(INF, move |t, _| if t.abs() < 1e-9 { f64::NAN } else { late(t) }),
            ),
            // Zero at the start of the first step, crossing 30 s on inside it.
            ("zero at the start", g(INF, move |t, _| t * (t - 30.0 * d))),
        ];
        for (name, edge) in edges {
            // The other two start the 70 s first step of RK4 on their edge.
            for method in
                methods(70.0).into_iter().take(if name == "NaN at the end" { 3 } else { 1 })
            {
                let declared = run1(&acc, vec![edge.clone()], method, d * DT);
                let undeclared = run1(&acc, vec![], method, d * DT);
                assert_eq!(declared, undeclared, "{name}, d = {d}, {method:?}");
            }
        }
    }
}
