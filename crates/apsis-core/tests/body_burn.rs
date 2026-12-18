//! A finite burn in body axes (ADR 0049, `Axes::Body`) against the rocket equation, a quadrature and the split integration.

use apsis_core::attitude::MassProperties;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, G0, Thrust};
use apsis_core::propagator::{
    Checkpoint, Integrator, Method, PropagationError, Propagator, RawAttitude,
};
use hifitime::Epoch;
use nalgebra::{Matrix3, Matrix6, Quaternion, UnitQuaternion, Vector3, Vector6};

const MU: f64 = 3.986004418e14;
const ISP: f64 = 300.0;
type Forces = [Box<dyn ForceModel>];
type Res<T> = Result<T, PropagationError>;

/// Point-mass gravity without `PointMass`'s gradient torque: a torque-free body on a real orbit.
struct Orbit;

impl ForceModel for Orbit {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        PointMass { mu: MU }.accelerate(s, t, y, a);
    }
}

fn dop853() -> Method {
    Method::Dop853 { rtol: 1e-12, atol: 1e-12 }
}

fn thrust(force: [f64; 3], axes: Axes) -> Thrust {
    Thrust { force: force.into(), isp: ISP, axes }
}

fn segment(thrust: Option<Thrust>, inertia: bool) -> Segment {
    let tensor = Matrix3::from_diagonal(&Vector3::new(100.0, 150.0, 200.0));
    Segment {
        epoch: Epoch::from_et_seconds(1e8),
        frame: FrameId::EARTH_J2000,
        mass: 1000.0,
        thrust,
        drag: None,
        radiation: None,
        inertia: inertia
            .then(|| MassProperties::new(tensor, Matrix3::zeros()).expect("physical").at(0.0)),
        flight: None,
    }
}

fn start(y: Vector6<f64>, q: Quaternion<f64>, rate: Vector3<f64>) -> Checkpoint {
    let attitude = RawAttitude { q, rate, h: 0.0 };
    Checkpoint { t: 0.0, y, h: 0.0, phi: None, attitude: Some(attitude) }
}

fn restore<'a>(
    f: &'a Forces,
    m: Method,
    t: Option<Thrust>,
    dt: f64,
    at: &Checkpoint,
) -> Res<Propagator<'a>> {
    let integrator = Integrator { method: m, max_steps: 100_000 };
    Propagator::restore(segment(t, at.attitude.is_some()), f, &integrator, dt, *at)
}

/// The checkpoint at the end of `dt` and dTT/dET over it: the state advances in TT, the mass law in ET (ADR 0043).
fn fire(f: &Forces, m: Method, t: Option<Thrust>, dt: f64, at: &Checkpoint) -> (Checkpoint, f64) {
    let mut p = restore(f, m, t, dt, at).expect("valid burn");
    while !p.step().expect("within max_steps") {}
    let tt = |e: Epoch| e.to_tt_duration();
    let rate = (tt(p.state().epoch) - tt(segment(None, false).epoch)).to_seconds() / dt;
    (p.checkpoint(), rate)
}

// Twice the vector part of a to b, exact for small angles where `angle_to` is good to 1e-8 only.
fn angle(a: Quaternion<f64>, b: Quaternion<f64>) -> f64 {
    let unit = UnitQuaternion::from_quaternion;
    2.0 * (unit(a).inverse() * unit(b)).vector().norm()
}

// Romberg's last two diagonals (2^12 intervals) for the integral of `f` over [0, b]; they differ by its error.
fn romberg(f: impl Fn(f64) -> f64, b: f64) -> [f64; 2] {
    let (mut t, mut previous) = (vec![0.5 * b * (f(0.0) + f(b))], f64::NAN);
    for k in 1..=12 {
        let h = b / f64::from(1_u32 << k);
        let mid: f64 = (0..1_u32 << (k - 1)).map(|i| f(h * f64::from(2 * i + 1))).sum();
        previous = t[k - 1];
        t.insert(0, 0.5 * t[0] + h * mid);
        let mut power = 1.0;
        for j in 1..=k {
            power *= 4.0;
            t[j] = t[j - 1] + (t[j - 1] - t[j]) / (power - 1.0);
        }
    }
    [previous, t[12]]
}

const FORCE: f64 = 400.0 / 3.0;
const SPAN: f64 = 1000.0;
const SPIN: f64 = 0.05;
const MDOT: f64 = FORCE / (ISP * G0);

fn x_burn() -> Thrust {
    thrust([FORCE, 0.0, 0.0], Axes::Body)
}

fn x_start() -> Checkpoint {
    start(Vector6::zeros(), Quaternion::identity(), Vector3::new(0.0, 0.0, SPIN))
}

// ADR test (7), `burn.rs`'s rocket equation, factor dTT/dET and bounds (ten times its measured 4.2e-12 m/s, 2.7e-8 m):
// dv = ve ln(m0 / mf) and displacement ve (t - mf / mdot ln(m0 / mf)) along q0 z, which a spin about z leaves fixed.
#[test]
fn spinning_about_the_thrust_axis_meets_the_rocket_equation() {
    let q0 = UnitQuaternion::from_scaled_axis(Vector3::new(0.3, -0.5, 0.8));
    let at = start(Vector6::zeros(), *q0.quaternion(), Vector3::new(0.0, 0.0, 0.1));
    let t = Some(thrust([0.0, 0.0, FORCE], Axes::Body));
    let (end, rate) = fire(&[], dop853(), t, SPAN, &at);
    let (ve, m0) = (ISP * G0, 1000.0);
    let mf = m0 - MDOT * SPAN;
    let along = q0 * Vector3::z();
    let dv = ve * (m0 / mf).ln() * rate;
    let displacement = ve * (SPAN - mf / MDOT * (m0 / mf).ln()) * rate * rate;
    let (r, v) = (end.y.fixed_rows::<3>(0), end.y.fixed_rows::<3>(3));
    assert!((v - along * dv).norm() < 4.2e-11, "dv {}", v.norm());
    assert!((r - along * displacement).norm() < 2.7e-7);
}

// Thrust along body x, spin w about z, q0 = 1: the frame force is F (cos wt, sin wt, 0), the mass m0 - mdot t, so
// v = rate int_0^T F / (m0 - mdot s) (cos(w rate s), sin(w rate s), 0) ds, rate = dTT/dET. The integral is a Romberg
// quadrature, asserted converged to 1e-13. Bound 1e-9 m/s: a few steps of the local error the tolerance allows
// (rtol |v| + atol = 1.4e-10 m/s at 139 m/s; `burn.rs` measures 4.2e-12), under the rate factor's 4e-8.
#[test]
fn spinning_about_a_side_axis_turns_the_thrust_with_the_body() {
    let (end, rate) = fire(&[], dop853(), Some(x_burn()), SPAN, &x_start());
    let component = |g: fn(f64) -> f64| {
        let [coarse, fine] = romberg(|s| FORCE / (1000.0 - MDOT * s) * g(SPIN * rate * s), SPAN);
        assert!((fine - coarse).abs() < 1e-13 * fine.abs(), "quadrature {coarse} {fine}");
        fine * rate
    };
    let want = Vector3::new(component(f64::cos), component(f64::sin), 0.0);
    let v = end.y.fixed_rows::<3>(3);
    assert!((v - want).norm() < 1e-9, "{v}");
}

// The body turns by w rate T about z (TT). Bound 1e-10 rad: the tolerance 1e-12 a step, tens of steps.
#[test]
fn the_attitude_after_a_burn_is_the_spin_about_z() {
    let (end, rate) = fire(&[], dop853(), Some(x_burn()), SPAN, &x_start());
    let want = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), SPIN * rate * SPAN);
    assert!(angle(end.attitude.expect("attitude").q, *want.quaternion()) < 1e-10);
}

// 1e-9 N on 1000 kg moves the orbit 2e-7 m in 600 s, 3e-14 of its radius, so the gradient torque (2e-6 rad/s^2)
// changes by 3e-17 rad/s: far under the bounds, which are the split integration's own error.
#[test]
fn a_negligible_body_thrust_leaves_the_tumble_as_the_split_integration_has_it() {
    let y = Vector6::new(7e6, 0.0, 0.0, 0.0, 7.5e3, 0.0);
    let tumble = Vector3::new(1.0, 1.0, 1.0).normalize() * 1.0_f64.to_radians();
    let at = start(y, Quaternion::identity(), tumble);
    let forces = [Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>];
    let faint = Some(thrust([1e-9, 0.0, 0.0], Axes::Body));
    let end = |t| fire(&forces, dop853(), t, 600.0, &at).0.attitude.expect("attitude");
    let (with, without) = (end(faint), end(None));
    assert!(angle(with.q, without.q) < 1e-9);
    assert!((with.rate - without.rate).norm() < 1e-11);
    assert!((without.rate - tumble).norm() > 1e-9, "the torque acted");
}

// Bits as ADR 0049 test (6), at DOP853 and at RK4 (10 s steps).
#[test]
fn restoring_a_body_burn_at_every_step_is_bit_identical() {
    for method in [dop853(), Method::Rk4 { step: 10.0 }] {
        let mut p = restore(&[], method, Some(x_burn()), SPAN, &x_start()).expect("valid burn");
        let mut steps = vec![x_start()];
        while !p.step().expect("within max_steps") {
            steps.push(p.checkpoint());
        }
        let end = p.checkpoint();
        for (k, c) in steps.iter().enumerate() {
            let again = fire(&[], method, Some(x_burn()), SPAN, c).0;
            assert_eq!(again, end, "restored after {k} steps, {method:?}");
        }
    }
}

// A torque-free body at rest at q = 1 keeps its axes: the inertial burn. `burn.rs` bounds a LEO burn of 1200 s by
// 1.3e-5 m and 1.4e-8 m/s from the exact one, so the two differ by at most twice that.
#[test]
fn a_body_burn_without_rotation_is_the_inertial_burn() {
    let y = Vector6::new(7e6, 0.0, 0.0, 0.0, 7.5e3, 0.0);
    let forces = [Box::new(Orbit) as Box<dyn ForceModel>];
    let force = [10.0, 400.0, -50.0];
    let run = |axes| {
        let at = start(y, Quaternion::identity(), Vector3::zeros());
        fire(&forces, dop853(), Some(thrust(force, axes)), 1200.0, &at).0.y
    };
    let (body, inertial) = (run(Axes::Body), run(Axes::Inertial));
    assert!((body - inertial).fixed_rows::<3>(0).norm() < 2.6e-5);
    assert!((body - inertial).fixed_rows::<3>(3).norm() < 2.8e-8);
}

// A body thrust needs an attitude and cannot carry a covariance (Phi stays 6 x 6); the valid restore is the control.
#[test]
fn a_body_thrust_without_an_attitude_or_with_a_covariance_is_refused() {
    let ok = x_start();
    assert!(restore(&[], dop853(), Some(x_burn()), SPAN, &ok).is_ok());
    let bare = Checkpoint { attitude: None, ..ok };
    let covariant = Checkpoint { phi: Some(Matrix6::identity()), ..ok };
    for (at, fault) in [(bare, "no attitude"), (covariant, "a covariance")] {
        let refused = restore(&[], dop853(), Some(x_burn()), SPAN, &at).map(drop);
        assert_eq!(refused, Err(PropagationError::InvalidConfig), "{fault}");
    }
}
