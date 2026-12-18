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
type Burn = Option<Thrust>;
type Res<T> = Result<T, PropagationError>;

// `PointMass` without its gradient torque: a torque-free body.
struct Orbit;

impl ForceModel for Orbit {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        PointMass { mu: MU }.accelerate(s, t, y, a);
    }
}

const DOP853: Method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };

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

fn leo(rate: Vector3<f64>) -> Checkpoint {
    start(Vector6::new(7e6, 0.0, 0.0, 0.0, 7.5e3, 0.0), Quaternion::identity(), rate)
}

fn restore<'a>(f: &'a Forces, m: Method, t: Burn, dt: f64, c: &Checkpoint) -> Res<Propagator<'a>> {
    let integrator = Integrator { method: m, max_steps: 100_000 };
    Propagator::restore(segment(t, c.attitude.is_some()), f, &integrator, dt, *c)
}

fn fire(f: &Forces, m: Method, t: Burn, dt: f64, c: &Checkpoint) -> (Checkpoint, f64) {
    let mut p = restore(f, m, t, dt, c).expect("valid burn");
    while !p.step().expect("within max_steps") {}
    let tt = |e: Epoch| e.to_tt_duration();
    let rate = (tt(p.state().epoch) - tt(segment(None, false).epoch)).to_seconds() / dt;
    (p.checkpoint(), rate)
}

fn angle(a: Quaternion<f64>, b: Quaternion<f64>) -> f64 {
    let unit = UnitQuaternion::from_quaternion;
    2.0 * (unit(a).inverse() * unit(b)).vector().norm()
}

fn romberg(f: impl Fn(f64) -> f64, b: f64) -> [f64; 2] {
    let (mut t, mut previous) = (vec![0.5 * b * (f(0.0) + f(b))], f64::NAN);
    for k in 1..=12 {
        let h = b / f64::from(1_u32 << k);
        let mid = (0..1_u32 << (k - 1)).map(|i| f(h * f64::from(2 * i + 1))).sum::<f64>();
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
    let (end, rate) = fire(&[], DOP853, Some(thrust([0.0, 0.0, FORCE], Axes::Body)), SPAN, &at);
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
// quadrature, asserted converged to 1e-13. Bound 1e-10 m/s: a regression bound at ten times the 9.7e-12 DOP853 at 1e-12
// measures, under the ceiling of a few steps of rtol |v| + atol = 1.4e-10 m/s at 139 m/s and the rate factor's 4e-8.
#[test]
fn spinning_about_a_side_axis_turns_the_thrust_with_the_body() {
    let (end, rate) = fire(&[], DOP853, Some(x_burn()), SPAN, &x_start());
    let component = |g: fn(f64) -> f64| {
        let [coarse, fine] = romberg(|s| FORCE / (1000.0 - MDOT * s) * g(SPIN * rate * s), SPAN);
        assert!((fine - coarse).abs() < 1e-13 * fine.abs(), "quadrature {coarse} {fine}");
        fine * rate
    };
    let want = Vector3::new(component(f64::cos), component(f64::sin), 0.0);
    let v = end.y.fixed_rows::<3>(3);
    assert!((v - want).norm() < 1e-10, "{v}");
}

// The body turns by w rate T about z (TT). Bound 1e-11 rad: ten times the 8.4e-13 DOP853 at 1e-12 measures, under the ceiling of 1e-12 a step over tens of steps.
#[test]
fn the_attitude_after_a_burn_is_the_spin_about_z() {
    let (end, rate) = fire(&[], DOP853, Some(x_burn()), SPAN, &x_start());
    let want = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), SPIN * rate * SPAN);
    assert!(angle(end.attitude.expect("attitude").q, *want.quaternion()) < 1e-11);
}

// 1e-9 N on 1000 kg moves the orbit 2e-7 m in 600 s, 3e-14 of its radius, so the gradient torque (2e-6 rad/s^2)
// changes by 3e-17 rad/s: far under the bounds, ten times the measured 2.2e-12 rad and 7.7e-16 rad/s of DOP853 at 1e-12.
#[test]
fn a_negligible_body_thrust_leaves_the_tumble_as_the_split_integration_has_it() {
    let tumble = Vector3::new(1.0, 1.0, 1.0).normalize() * 1.0_f64.to_radians();
    let at = leo(tumble);
    let forces = [Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>];
    let end = |t| fire(&forces, DOP853, t, 600.0, &at).0.attitude.expect("attitude");
    let (with, without) = (end(Some(thrust([1e-9, 0.0, 0.0], Axes::Body))), end(None));
    assert!(angle(with.q, without.q) < 3e-11);
    assert!((with.rate - without.rate).norm() < 1e-14);
    assert!((without.rate - tumble).norm() > 1e-9, "the torque acted");
}

#[test]
fn restoring_a_body_burn_at_every_step_is_bit_identical() {
    for method in [DOP853, Method::Rk4 { step: 10.0 }] {
        let mut p = restore(&[], method, Some(x_burn()), SPAN, &x_start()).expect("valid burn");
        let mut steps = vec![x_start()];
        while !p.step().expect("within max_steps") {
            steps.push(p.checkpoint());
        }
        for (k, c) in steps.iter().enumerate() {
            let again = fire(&[], method, Some(x_burn()), SPAN, c).0;
            assert_eq!(again, p.checkpoint(), "restored after {k} steps, {method:?}");
        }
    }
}

// A torque-free body at rest at q = 1 keeps its axes: the inertial burn. Bounds are ten times the measured 6.3e-7 m and
// 4.5e-10 m/s of DOP853 at 1e-12, under the ceiling of two runs of steps each within 1e-12 (1 + 7e6 m), 1e-12 (1 + 7.5e3 m/s).
#[test]
fn a_body_burn_without_rotation_is_the_inertial_burn() {
    let at = leo(Vector3::zeros());
    let forces = [Box::new(Orbit) as Box<dyn ForceModel>];
    let run =
        |axes| fire(&forces, DOP853, Some(thrust([10.0, 400.0, -50.0], axes)), 1200.0, &at).0.y;
    let (body, inertial) = (run(Axes::Body), run(Axes::Inertial));
    assert!((body - inertial).fixed_rows::<3>(0).norm() < 1e-5);
    assert!((body - inertial).fixed_rows::<3>(3).norm() < 5e-9);
}

// A body thrust needs an attitude and cannot carry a covariance (Phi stays 6 x 6); the valid restore is the control; no inertia either, which `restore` refuses alone.
#[test]
fn a_body_thrust_without_an_attitude_or_with_a_covariance_is_refused() {
    let ok = x_start();
    assert!(restore(&[], DOP853, Some(x_burn()), SPAN, &ok).is_ok());
    let bare = Checkpoint { attitude: None, ..ok };
    let covariant = Checkpoint { phi: Some(Matrix6::identity()), ..ok };
    for (at, fault) in [(bare, "no attitude"), (covariant, "a covariance")] {
        let refused = restore(&[], DOP853, Some(x_burn()), SPAN, &at).map(drop);
        assert_eq!(refused, Err(PropagationError::InvalidConfig), "{fault}");
    }
}
