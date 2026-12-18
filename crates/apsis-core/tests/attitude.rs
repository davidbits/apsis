//! Rigid-body attitude in the propagator (ADR 0049) against Landau and Lifshitz, Basilisk and its own invariants.

use approx::assert_abs_diff_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{
    Checkpoint, Integrator, Method, PropagationError, Propagator, RawAttitude,
};
use hifitime::Epoch;
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3, Vector6};
use std::sync::LazyLock;

const MU: f64 = 3.986004418e14;
const DAY: f64 = 86400.0;
type Forces = Vec<Box<dyn ForceModel>>;
type Res<T> = Result<T, PropagationError>;

/// Point-mass gravity without `PointMass`'s gradient torque: a torque-free body on a real orbit.
struct Orbit;

impl ForceModel for Orbit {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        PointMass { mu: MU }.accelerate(s, t, y, a);
    }
}

fn earth() -> Forces {
    vec![Box::new(PointMass { mu: MU })]
}

fn tensor() -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(100.0, 150.0, 200.0))
}

/// The epoch of the generators (`EPOCH_ET`), a 750 kg coasting craft.
fn segment(inertia: bool) -> Segment {
    Segment {
        epoch: Epoch::from_et_seconds(1e8),
        frame: FrameId::EARTH_J2000,
        mass: 750.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: inertia
            .then(|| MassProperties::new(tensor(), Matrix3::zeros()).expect("physical").at(0.0)),
        flight: None,
    }
}

/// LEO of ADR 0049's prototype and `gravity_gradient_bsk.py`: 6878 km, 51.6 deg, 1.005 circular speed.
fn leo() -> Vector6<f64> {
    let (r, i) = (6878e3, 51.6_f64.to_radians());
    let v = (MU / r).sqrt() * 1.005;
    Vector6::new(r, 0.0, 0.0, 0.0, v * i.cos(), v * i.sin())
}

/// A tumble of `deg` deg/s about (1, 1, 1) in body axes.
fn tumble(deg: f64) -> Vector3<f64> {
    Vector3::new(1.0, 1.0, 1.0).normalize() * deg.to_radians()
}

/// `y` with body axes along the frame's and `rate` in body axes.
fn start(y: Vector6<f64>, rate: Vector3<f64>) -> Checkpoint {
    let attitude = RawAttitude { q: Quaternion::identity(), rate, h: 0.0 };
    Checkpoint { t: 0.0, y, h: 0.0, phi: None, attitude: Some(attitude) }
}

fn restore<'a>(
    forces: &'a [Box<dyn ForceModel>],
    tol: f64,
    dt: f64,
    at: &Checkpoint,
    inertia: bool,
) -> Res<Propagator<'a>> {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: tol, atol: tol }, max_steps: 100_000 };
    Propagator::restore(segment(inertia), forces, &integrator, dt, *at)
}

/// `at` and the checkpoint after every step to `dt`; an inertia iff `at` has an attitude.
fn walk(forces: &[Box<dyn ForceModel>], tol: f64, dt: f64, at: &Checkpoint) -> Vec<Checkpoint> {
    let mut p = restore(forces, tol, dt, at, at.attitude.is_some()).expect("valid segment");
    let mut all = vec![*at];
    while !p.step().expect("within max_steps") {
        all.push(p.checkpoint());
    }
    all.push(p.checkpoint());
    all
}

fn last(forces: &[Box<dyn ForceModel>], tol: f64, dt: f64, at: &Checkpoint) -> Checkpoint {
    walk(forces, tol, dt, at).pop().expect("a step")
}

/// The rows of `case` (any when empty) of a CSV, its first field dropped when it names the case.
fn rows(csv: &str, case: &str) -> Vec<Vec<f64>> {
    let field = |f: &str| f.parse().expect("number");
    let body = csv.lines().filter(|l| !l.starts_with('#')).skip(1).filter(|l| l.starts_with(case));
    body.map(|l| l.split(',').skip(usize::from(!case.is_empty())).map(field).collect()).collect()
}

/// The larger of two errors, a NaN (which `f64::max` drops) winning, so that a NaN fails every bound.
fn worst(a: f64, b: f64) -> f64 {
    if a >= b || a.is_nan() { a } else { b }
}

/// Over the hours of `case` in `torque_free.csv` (Landau and Lifshitz section 37), a torque-free body from (a, 0, c)
/// rad/s on a straight orbit: the worst rate error, rad/s, and the worst error, rad, of the angle the line of nodes
/// (h x `z_body`) has swept about h, mod 2 pi, against psi.
fn free_worst(case: &str, (a, c): (f64, f64), tol: f64) -> [f64; 2] {
    let w0 = Vector3::new(a, 0.0, c);
    let h = (tensor() * w0).normalize();
    let node = |q: &UnitQuaternion<f64>| h.cross(&(q * Vector3::z())).normalize();
    let n0 = node(&UnitQuaternion::identity());
    let at = start(leo(), w0);
    let hourly = rows(include_str!("data/torque_free.csv"), case);
    hourly.iter().skip(1).fold([0.0; 2], |w, row| {
        let got = last(&[], tol, row[0], &at).attitude.expect("attitude");
        let n = node(&UnitQuaternion::from_quaternion(got.q));
        let d = n0.cross(&n).dot(&h).atan2(n0.dot(&n)) - row[5];
        let rate = (got.rate - Vector3::new(row[2], row[3], row[4])).norm();
        [worst(w[0], rate), worst(w[1], d.sin().atan2(d.cos()).abs())]
    })
}

const DEG: f64 = std::f64::consts::PI / 180.0;
const TUMBLE: (f64, f64) = (0.8 * DEG, 0.6 * DEG);
const SEPARATRIX: (f64, f64) = (0.8 * DEG, 0.009873083068980677);

// ADR 0049 measured 9.0e-13 rad/s at DOP853 1e-13 and bounds it at 5e-12. The reference is exact to 40 digits.
#[test]
fn torque_free_rate_matches_landau_lifshitz() {
    assert!(free_worst("tumble", TUMBLE, 1e-13)[0] < 5e-12);
}

// ADR 0049 measured 4.5e-10 rad and bounds it at 2e-9 (`psi` is 40-digit `quad`).
#[test]
fn torque_free_precession_matches_landau_lifshitz() {
    assert!(free_worst("tumble", TUMBLE, 1e-13)[1] < 2e-9);
}

// 1 - m = 2e-6: the f64 noise of the inputs is amplified at the saddle. ADR 0049 measured 3.7e-10 to 4.4e-10 rad/s at
// 1e-12 to 1e-14 and bounds it at 2e-9.
#[test]
fn near_the_separatrix_the_rate_matches_landau_lifshitz() {
    assert!(free_worst("separatrix", SEPARATRIX, 1e-12)[0] < 2e-9);
}

/// Worst relative change over every step of `measure(q, rate)`, a body with (0.8, 0, 0.6) deg/s on a gravity-only
/// orbit (so there are as many steps as the orbit takes, not one).
fn drift(measure: fn(&UnitQuaternion<f64>, &Vector3<f64>) -> Vector3<f64>) -> f64 {
    let at = start(leo(), Vector3::new(TUMBLE.0, 0.0, TUMBLE.1));
    let forces: Forces = vec![Box::new(Orbit)];
    let m = |c: &Checkpoint| {
        let a = c.attitude.expect("attitude");
        measure(&UnitQuaternion::from_quaternion(a.q), &a.rate)
    };
    let m0 = m(&at);
    let steps = walk(&forces, 1e-13, DAY, &at);
    assert!(steps.len() > 500, "{} steps", steps.len());
    steps.iter().map(|c| (m(c) - m0).norm() / m0.norm()).fold(0.0, worst)
}

// ADR 0049 measured 1.9e-12 and 1.2e-12 over 24 h at DOP853 1e-13 and bounds both at 1e-11.
#[test]
fn inertial_angular_momentum_is_conserved_at_every_step() {
    assert!(drift(|q, w| q * (tensor() * w)) < 1e-11);
}

#[test]
fn rotational_energy_is_conserved_at_every_step() {
    assert!(drift(|_, w| Vector3::x() * w.dot(&(tensor() * w))) < 1e-11);
}

/// Worst over the hours of `gravity_gradient_bsk.csv` (Basilisk 2.12.2, RK4 0.05 s): [BN], rate and position errors. Its RK4
/// differs from its own RKF78 at 1e-12 by 4.3e-11, 2.1e-13 rad/s and 2.9e-5 m after 24 h, so the reference is
/// 40 to 460 times inside the bounds below.
static BASILISK: LazyLock<[f64; 3]> = LazyLock::new(|| {
    let forces = earth();
    let hourly = rows(include_str!("data/gravity_gradient_bsk.csv"), "");
    hourly.iter().skip(1).fold([0.0; 3], |w, row| {
        let c = last(&forces, 1e-12, row[1], &start(leo(), tumble(1.0)));
        let a = c.attitude.expect("attitude");
        let bn = UnitQuaternion::from_quaternion(a.q).to_rotation_matrix().into_inner().transpose();
        let errors = [
            (bn - Matrix3::from_row_slice(&row[8..17])).iter().map(|x| x.abs()).fold(0.0, worst),
            (a.rate - Vector3::from_row_slice(&row[5..8])).norm(),
            (c.y.fixed_rows::<3>(0) - Vector3::from_row_slice(&row[2..5])).norm(),
        ];
        std::array::from_fn(|k| worst(w[k], errors[k]))
    })
});

// ADR 0049, DOP853 1e-12 over 24 h: measured 7.0e-9, 1.3e-11 rad/s and 1.2e-4 m; bounds 2e-8, 3e-11 and 1e-3.
#[test]
fn gravity_gradient_attitude_matches_basilisk() {
    assert!(BASILISK[0] < 2e-8);
}

#[test]
fn gravity_gradient_rate_matches_basilisk() {
    assert!(BASILISK[1] < 3e-11);
}

#[test]
fn gravity_gradient_orbit_matches_basilisk() {
    assert!(BASILISK[2] < 1e-3);
}

#[test]
fn an_attitude_leaves_the_orbits_bits_unchanged() {
    let forces = earth();
    let with = walk(&forces, 1e-12, DAY, &start(leo(), tumble(6.4)));
    let bare = Checkpoint { attitude: None, ..start(leo(), Vector3::zeros()) };
    let without = walk(&forces, 1e-12, DAY, &bare);
    assert_eq!(with.len(), without.len());
    for (a, b) in with.iter().zip(&without) {
        assert_eq!((a.t, a.y, a.h), (b.t, b.y, b.h));
    }
}

// Two hours rather than 24: restoring at every one of the steps then costs about as much as a few days' run.
#[test]
fn restoring_at_every_step_is_bit_identical_with_the_attitude() {
    let forces = earth();
    let steps = walk(&forces, 1e-12, 7200.0, &start(leo(), tumble(6.4)));
    let (end, before) = steps.split_last().expect("steps");
    assert!(before.len() > 30, "{} steps", steps.len());
    for (k, c) in before.iter().enumerate() {
        assert_eq!(&last(&forces, 1e-12, 7200.0, c), end, "restored after {k} steps");
    }
}

fn assert_attitude(p: &mut Propagator<'_>, c: &Checkpoint) {
    let raw = c.attitude.expect("attitude");
    let got = p.attitude(c.t).expect("inside the step").expect("an attitude");
    // q / |q| rounds alike on both sides; 1e-15 is a few ulp of a unit quaternion and 1e-16 of 6.4 deg/s.
    assert_abs_diff_eq!(
        got.orientation.coords,
        UnitQuaternion::from_quaternion(raw.q).coords,
        epsilon = 1e-15
    );
    assert_abs_diff_eq!(got.rate, raw.rate, epsilon = 1e-16);
}

#[test]
fn attitude_at_a_steps_ends_is_the_checkpoints() {
    let forces = earth();
    let mut p = restore(&forces, 1e-12, 3600.0, &start(leo(), tumble(6.4)), true).unwrap();
    let mut before = p.checkpoint();
    for _ in 0..3 {
        p.step().unwrap();
        let after = p.checkpoint();
        assert_attitude(&mut p, &before);
        assert_attitude(&mut p, &after);
        before = after;
    }
}

#[test]
fn attitude_outside_the_last_step_is_refused() {
    let forces = earth();
    let mut p = restore(&forces, 1e-12, 3600.0, &start(leo(), tumble(6.4)), true).unwrap();
    assert_eq!(p.attitude(0.0), Err(PropagationError::OutsideStep), "before any step");
    p.step().unwrap();
    let first = p.checkpoint().t;
    p.step().unwrap();
    for t in [first / 2.0, p.checkpoint().t + 1.0] {
        assert_eq!(p.attitude(t), Err(PropagationError::OutsideStep), "t = {t}");
    }
}

#[test]
fn attitude_without_an_attitude_is_none() {
    let forces = earth();
    let bare = Checkpoint { attitude: None, ..start(leo(), Vector3::zeros()) };
    let mut p = restore(&forces, 1e-12, 3600.0, &bare, false).unwrap();
    p.step().unwrap();
    assert_eq!(p.attitude(p.checkpoint().t), Ok(None::<Attitude>));
}

#[test]
fn inertia_and_attitude_are_refused_one_without_the_other() {
    let bare = Checkpoint { attitude: None, ..start(leo(), Vector3::zeros()) };
    for (at, inertia) in [(bare, true), (start(leo(), tumble(1.0)), false)] {
        let refused = restore(&earth(), 1e-12, 100.0, &at, inertia).map(drop);
        assert_eq!(refused, Err(PropagationError::InvalidConfig), "inertia {inertia}");
    }
}

// Nothing renormalises q inside a segment (ADR 0049): ADR 0049 measured -3.5e-11 after 24 h of this tumble, so
// 1e-9 bounds it from above and 1e-12 (a thirtieth of it) from below, far over the 2e-16 a renormalised q holds.
#[test]
fn q_is_not_normalised_inside_a_segment() {
    let steps = walk(&earth(), 1e-12, DAY, &start(leo(), tumble(1.0)));
    let drift = |c: &Checkpoint| (c.attitude.expect("attitude").q.norm() - 1.0).abs();
    assert!(steps.iter().all(|c| drift(c) < 1e-9));
    assert!(drift(steps.last().expect("steps")) > 1e-12);
}
