//! Numerical propagation (ADR 0006) against the analytical two-body solution of `kepler::propagate`.

use approx::assert_abs_diff_eq;
use apsis_core::elements::{KeplerianElements, to_cartesian};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::propagator::{Integrator, Method, PropagationError, Propagator, propagate};
use apsis_core::{frame::FrameId, kepler, state::CartesianState};
use hifitime::{Epoch, Unit};
use std::f64::consts::TAU;

const MU: f64 = 3.986004418e14;
const A_LEO: f64 = 6.878e6;
const FRAME: FrameId = FrameId { centre: 10, orientation: 1 };
type Forces = Vec<Box<dyn ForceModel>>;

fn forces(mu: f64) -> Forces {
    vec![Box::new(PointMass { mu })]
}

fn integrator(method: Method) -> Integrator {
    Integrator { method, max_steps: 100000 }
}

/// Rk4 with the given step, then Dopri5 and Dop853 at rtol = atol = 1e-12.
fn methods(step: f64) -> [Method; 3] {
    let (rtol, atol) = (1e-12, 1e-12);
    [Method::Rk4 { step }, Method::Dopri5 { rtol, atol }, Method::Dop853 { rtol, atol }]
}

fn orbit(a: f64, e: f64, inclination: f64, true_anomaly: f64) -> CartesianState {
    let (raan, arg_periapsis) = (0.5, 1.0);
    let k = KeplerianElements {
        semi_major_axis: a,
        eccentricity: e,
        inclination,
        raan,
        arg_periapsis,
        true_anomaly,
    };
    to_cartesian(&k, MU, Epoch::from_et_seconds(1e8), FRAME)
}

/// The ADR 0006 orbit: a = 6878 km, e = 0.01, i = 51.6 deg.
fn leo() -> CartesianState {
    orbit(A_LEO, 0.01, 51.6_f64.to_radians(), 0.0)
}

fn period(a: f64) -> f64 {
    TAU * (a.powi(3) / MU).sqrt()
}

fn run(s: &CartesianState, method: Method, dt: f64) -> CartesianState {
    propagate(s, 1.0, None, &forces(MU), &integrator(method), dt).expect("valid configuration")
}

fn miss(got: &CartesianState, want: &CartesianState) -> f64 {
    (got.position - want.position).norm()
}

/// Position and velocity errors relative to the reference norms.
fn relative_miss(got: &CartesianState, want: &CartesianState) -> [f64; 2] {
    [
        (got.position - want.position).norm() / want.position.norm(),
        (got.velocity - want.velocity).norm() / want.velocity.norm(),
    ]
}

fn energy(s: &CartesianState) -> f64 {
    s.velocity.norm_squared() / 2.0 - MU / s.position.norm()
}

fn finish(mut p: Propagator<'_>) -> CartesianState {
    while !p.step().expect("within max_steps") {}
    p.state()
}

#[test]
fn rk4_position_error_has_observed_order_four() {
    let s = orbit(7e6, 0.1, 0.5, 0.0);
    let dt = period(7e6) / 4.0;
    let want = kepler::propagate(&s, MU, dt);
    let err = |n: f64| miss(&run(&s, Method::Rk4 { step: dt / n }, dt), &want);
    // ADR 0002 measured 4.11; the window is that value +-0.3.
    let [e1, e2, e3] = [err(40.0), err(80.0), err(160.0)];
    for order in [(e1 / e2).log2(), (e2 / e3).log2()] {
        assert!((3.7..4.3).contains(&order), "observed order {order}");
    }
}

#[test]
fn one_period_accuracy_matches_adr_0006() {
    let s = leo();
    let dt = period(A_LEO);
    let want = kepler::propagate(&s, MU, dt);
    let [_, dopri5, dop853] = methods(1.0);
    // Dop853 measured 1.88e-5 m (ADR 0006); the limit is ten times that, rounded up. Dopri5 limit 0.1 m.
    assert!(miss(&run(&s, dop853, dt), &want) < 2e-4);
    assert!(miss(&run(&s, dopri5, dt), &want) < 0.1);
}

#[test]
fn dop853_conserves_energy_over_ten_periods() {
    let s = leo();
    let after = run(&s, methods(1.0)[2], 10.0 * period(A_LEO));
    // ADR 0002 measured 2.7e-11 over 100 orbits; the limit is 1e-10 over ten.
    assert_abs_diff_eq!(energy(&after) / energy(&s), 1.0, epsilon = 1e-10);
}

#[test]
fn hyperbolic_flyby_matches_kepler() {
    let s = orbit(-2e7, 1.5, 0.5, -1.5);
    let got = run(&s, methods(1.0)[2], 1e4);
    // 1e-9 relative: the contract's bound, ADR 0006 measured 1e-12 at this tolerance.
    for m in relative_miss(&got, &kepler::propagate(&s, MU, 1e4)) {
        assert_abs_diff_eq!(m, 0.0, epsilon = 1e-9);
    }
}

#[test]
fn propagating_back_returns_the_start_and_zero_is_identity() {
    let s = leo();
    let f = forces(MU);
    for method in methods(5.0) {
        let back = run(&run(&s, method, 500.0), method, -500.0);
        // 1e-9 relative, the contract's bound: Rk4 h = 5 s (order 4, ~1e-11) and rtol = 1e-12 keep 1000 s well below.
        for m in relative_miss(&back, &s) {
            assert_abs_diff_eq!(m, 0.0, epsilon = 1e-9);
        }
        assert_eq!(run(&s, method, 0.0), s);
        assert!(
            Propagator::new(&s, 1.0, None, &f, &integrator(method), 0.0).unwrap().step().unwrap()
        );
    }
}

#[test]
fn last_step_lands_on_dt_for_every_method() {
    let s = leo();
    let f = forces(MU);
    for method in methods(30.0) {
        for dt in [1000.0, -1000.0, 1234.5] {
            assert_eq!(run(&s, method, dt).epoch, s.epoch + dt * Unit::Second);
            let mut p = Propagator::new(&s, 1.0, None, &f, &integrator(method), dt).unwrap();
            while !p.step().unwrap() {}
            assert_eq!(p.checkpoint().t, dt);
        }
    }
}

#[test]
fn restore_from_a_checkpoint_is_bit_identical() {
    let s = leo();
    let (f, dt) = (forces(MU), 3000.0);
    for method in methods(30.0) {
        let i = integrator(method);
        let mut p = Propagator::new(&s, 1.0, None, &f, &i, dt).unwrap();
        for _ in 0..5 {
            assert!(!p.step().unwrap());
        }
        let seg = Segment {
            epoch: s.epoch,
            frame: s.frame,
            mass: 1.0,
            thrust: None,
            drag: None,
            radiation: None,
            inertia: None,
            flight: None,
        };
        let restored = Propagator::restore(seg, &f, &i, dt, p.checkpoint()).unwrap();
        let whole = propagate(&s, 1.0, None, &f, &i, dt).unwrap();
        assert_eq!(finish(p), whole);
        assert_eq!(finish(restored), whole);
        assert_eq!(propagate(&s, 1.0, None, &f, &i, dt).unwrap(), whole);
    }
}

#[test]
fn dop853_dense_output_matches_kepler_and_rejects_outside_times() {
    let s = leo();
    let f = forces(MU);
    let mut p =
        Propagator::new(&s, 1.0, None, &f, &integrator(methods(1.0)[2]), period(A_LEO)).unwrap();
    assert_eq!(p.interpolate(0.0), Err(PropagationError::OutsideStep));
    assert_eq!(p.interpolate(50.0), Err(PropagationError::OutsideStep));
    loop {
        let t0 = p.checkpoint().t;
        let done = p.step().unwrap();
        let t1 = p.checkpoint().t;
        let mid = p.interpolate(f64::midpoint(t0, t1)).unwrap();
        let want = kepler::propagate(&s, MU, f64::midpoint(t0, t1)).to_vector();
        // 1e-3 m: the contract's bound for the 7th-order interpolant at 1e-12.
        assert!((mid - want).fixed_rows::<3>(0).norm() < 1e-3, "step ending at {t1}");
        assert_eq!(p.interpolate(t1 + 1.0), Err(PropagationError::OutsideStep));
        assert_eq!(p.interpolate(t0 - 1.0), Err(PropagationError::OutsideStep));
        if done {
            break;
        }
    }
}

#[test]
fn invalid_configurations_and_step_budget_are_errors() {
    let s = leo();
    let f = forces(MU);
    let (nan, ok) = (f64::NAN, 1e-12);
    let try_run =
        |method, max_steps, dt| propagate(&s, 1.0, None, &f, &Integrator { method, max_steps }, dt);
    let rk4 = |step| Method::Rk4 { step };
    let invalid = [
        try_run(rk4(0.0), 10, 100.0),
        try_run(rk4(-1.0), 10, 100.0),
        try_run(rk4(nan), 10, 100.0),
        try_run(Method::Dopri5 { rtol: 0.0, atol: ok }, 10, 100.0),
        try_run(Method::Dopri5 { rtol: ok, atol: 0.0 }, 10, 100.0),
        try_run(Method::Dop853 { rtol: 0.0, atol: ok }, 10, 100.0),
        try_run(Method::Dop853 { rtol: ok, atol: 0.0 }, 10, 100.0),
        try_run(rk4(30.0), 0, 100.0),
        try_run(rk4(30.0), 10, nan),
    ];
    for result in invalid {
        assert_eq!(result, Err(PropagationError::InvalidConfig));
    }
    for method in methods(30.0) {
        assert_eq!(try_run(method, 3, period(A_LEO)), Err(PropagationError::MaxSteps));
    }
}

#[test]
fn two_half_mass_point_masses_equal_one() {
    let s = leo();
    let halves: Forces =
        vec![Box::new(PointMass { mu: MU / 2.0 }), Box::new(PointMass { mu: MU / 2.0 })];
    for method in methods(30.0) {
        let i = integrator(method);
        let one = propagate(&s, 1.0, None, &forces(MU), &i, 3000.0).unwrap();
        let two = propagate(&s, 1.0, None, &halves, &i, 3000.0).unwrap();
        // Halving mu is exact in binary, so only summation order differs: 1e-12 is the contract's bound.
        for m in relative_miss(&two, &one) {
            assert_abs_diff_eq!(m, 0.0, epsilon = 1e-12);
        }
    }
}
