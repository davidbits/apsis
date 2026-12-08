//! Keplerian element conversions against Vallado 4e examples 2-5 and 2-6, plus invariants.

use approx::assert_abs_diff_eq;
use apsis_core::elements::{KeplerianElements, to_cartesian, to_keplerian};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::Vector3;
use proptest::prelude::*;
use std::f64::consts::{PI, TAU};

const MU_VALLADO: f64 = 398600.4418e9;
const MU: f64 = 3.986e14;
const FRAME: FrameId = FrameId::EARTH_J2000;

fn epoch() -> Epoch {
    Epoch::from_et_seconds(0.0)
}

fn km(x: f64, y: f64, z: f64) -> Vector3<f64> {
    Vector3::new(x, y, z) * 1e3
}

fn state(position: Vector3<f64>, velocity: Vector3<f64>) -> CartesianState {
    CartesianState { epoch: epoch(), frame: FRAME, position, velocity }
}

fn kep(a: f64, e: f64, i: f64, raan: f64, w: f64, nu: f64) -> KeplerianElements {
    KeplerianElements {
        semi_major_axis: a,
        eccentricity: e,
        inclination: i,
        raan,
        arg_periapsis: w,
        true_anomaly: nu,
    }
}

fn assert_vec_close(got: Vector3<f64>, want: Vector3<f64>, rel: f64) {
    assert_abs_diff_eq!((got - want).norm() / want.norm(), 0.0, epsilon = rel);
}

#[test]
fn rv2coe_matches_vallado_2_5() {
    let s = state(km(6524.834, 6862.875, 6448.296), km(4.901327, 5.533756, -1.976341));
    let k = to_keplerian(&s, MU_VALLADO);
    // Tolerances: the book prints angles to 0.001 deg (2e-3 covers its 7-digit input rounding)
    // but arg_periapsis to 0.01 deg (half-unit 5e-3), and e to 6 decimals; a is reproducible
    // from the printed inputs only to 5e-7 relative.
    assert_abs_diff_eq!(k.semi_major_axis / 36127.343e3, 1.0, epsilon = 5e-7);
    assert_abs_diff_eq!(k.eccentricity, 0.832853, epsilon = 1e-6);
    let angles = [k.inclination, k.raan, k.arg_periapsis, k.true_anomaly];
    let printed = [(87.870, 2e-3), (227.898, 2e-3), (53.38, 5e-3), (92.335, 2e-3)];
    for (got, (deg, tol)) in angles.into_iter().zip(printed) {
        assert_abs_diff_eq!(got.to_degrees(), deg, epsilon = tol);
    }
}

#[test]
fn coe2rv_matches_vallado_2_6() {
    let e = 0.83285;
    let [i, raan, w, nu] = [87.87_f64, 227.89, 53.38, 92.335].map(f64::to_radians);
    let k = kep(11067.790e3 / (1.0 - e * e), e, i, raan, w, nu);
    let s = to_cartesian(&k, MU_VALLADO, epoch(), FRAME);
    // Tolerance: the book's angles are rounded to 0.01 deg and e to 5 digits, moving the
    // printed vectors by up to ~4e-6 relative; allow 1e-5 of the vector norm.
    assert_vec_close(s.position, km(6525.344, 6861.535, 6449.125), 1e-5);
    assert_vec_close(s.velocity, km(4.902276, 5.533124, -1.975709), 1e-5);
}

/// Conic with periapsis at angle `w` from `n`, in the plane of orthonormal `n` and `q`.
fn in_plane(n: Vector3<f64>, q: Vector3<f64>, a: f64, e: f64, w: f64, nu: f64) -> CartesianState {
    let p = a * (1.0 - e * e);
    let (peri, perp) = (w.cos() * n + w.sin() * q, -w.sin() * n + w.cos() * q);
    state(
        p / (1.0 + e * nu.cos()) * (nu.cos() * peri + nu.sin() * perp),
        (MU / p).sqrt() * (-nu.sin() * peri + (e + nu.cos()) * perp),
    )
}

#[test]
fn singular_cases_follow_vallado_conventions() {
    let basis = |i: f64, raan: f64| {
        let node = Vector3::new(raan.cos(), raan.sin(), 0.0);
        (node, Vector3::new(-raan.sin() * i.cos(), raan.cos() * i.cos(), i.sin()))
    };
    let (inc, raan, tiny) = (0.5, 1.0, 1e-13); // tiny: below the 1e-11 rad equatorial threshold
    let ((n, q), (nt, qt), (x, y)) =
        (basis(inc, raan), basis(tiny, raan), (Vector3::x(), Vector3::y()));
    let cases = [
        (in_plane(n, q, 7e6, 0.0, 0.0, 0.7), 0.0, inc, raan, 0.0, 0.7),
        (in_plane(x, y, 1e7, 0.3, 1.2, 0.5), 0.3, 0.0, 0.0, 1.2, 0.5),
        (in_plane(x, y, 7e6, 0.0, 0.0, 2.0), 0.0, 0.0, 0.0, 0.0, 2.0),
        (in_plane(nt, qt, 2.4e7, 0.3, 0.4, 0.5), 0.3, tiny, 0.0, raan + 0.4, 0.5),
        // Retrograde: periapsis at 135 deg counterclockwise from x is 225 deg about h = -z.
        (in_plane(x, -y, 2.4e7, 0.3, 1.25 * PI, 0.5), 0.3, PI, 0.0, 1.25 * PI, 0.5),
    ];
    for (s, e, i, raan, w, nu) in cases {
        let k = to_keplerian(&s, MU);
        // 1e-9 rad: double rounding amplified near the singular geometry.
        let got = [k.eccentricity, k.inclination, k.raan, k.arg_periapsis, k.true_anomaly];
        for (got, want) in got.into_iter().zip([e, i, raan, w, nu]) {
            assert_abs_diff_eq!(got, want, epsilon = 1e-9);
        }
        // The conventions define these as exact zeros.
        assert!(i > 1e-11 || k.raan == 0.0, "equatorial raan");
        assert!(e != 0.0 || k.arg_periapsis == 0.0, "circular arg_periapsis");
        let back = to_cartesian(&k, MU, epoch(), FRAME);
        assert_vec_close(back.position, s.position, 1e-9);
        assert_vec_close(back.velocity, s.velocity, 1e-9);
    }
}

fn elements() -> impl Strategy<Value = KeplerianElements> {
    let ellipse = (7e6..5e7, 0.01..0.9, 0.0..TAU);
    // Hyperbola: a < 0, true anomaly strictly inside the asymptotes |nu| < acos(-1/e).
    let hyperbola = (-5e7..-7e6, 1.1..3.0, -0.95..0.95)
        .prop_map(|(a, e, f): (f64, f64, f64)| (a, e, (f * (-1.0 / e).acos()).rem_euclid(TAU)));
    (prop_oneof![ellipse, hyperbola], 0.1..3.0, 0.0..TAU, 0.0..TAU)
        .prop_map(|((a, e, nu), i, raan, w)| kep(a, e, i, raan, w, nu))
}

proptest! {
    #[test]
    fn cartesian_keplerian_round_trip(k in elements()) {
        let s = to_cartesian(&k, MU, epoch(), FRAME);
        let back = to_cartesian(&to_keplerian(&s, MU), MU, epoch(), FRAME);
        assert_vec_close(back.position, s.position, 1e-9);
        assert_vec_close(back.velocity, s.velocity, 1e-9);
    }

    #[test]
    fn energy_and_angular_momentum_follow_elements(k in elements()) {
        let s = to_cartesian(&k, MU, epoch(), FRAME);
        let (a, e) = (k.semi_major_axis, k.eccentricity);
        let energy = s.velocity.norm_squared() / 2.0 - MU / s.position.norm();
        let h = s.position.cross(&s.velocity).norm();
        assert_abs_diff_eq!(energy / (-MU / (2.0 * a)), 1.0, epsilon = 1e-12);
        assert_abs_diff_eq!(h / (MU * a * (1.0 - e * e)).sqrt(), 1.0, epsilon = 1e-12);
    }
}
