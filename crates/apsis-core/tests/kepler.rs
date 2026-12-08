//! Analytical two-body propagation against Vallado 4e example 2-4, plus conservation and round-trip invariants.

use approx::assert_abs_diff_eq;
use apsis_core::elements::{KeplerianElements, to_cartesian, to_keplerian};
use apsis_core::{frame::FrameId, kepler::propagate, state::CartesianState};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use proptest::prelude::*;
use std::f64::consts::{PI, TAU};

const MU: f64 = 3.986e14;
const FRAME: FrameId = FrameId { centre: 10, orientation: 1 };

fn epoch() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn km(x: f64, y: f64, z: f64) -> Vector3<f64> {
    Vector3::new(x, y, z) * 1e3
}

fn rel(got: Vector3<f64>, want: Vector3<f64>) -> f64 {
    (got - want).norm() / want.norm()
}

#[test]
fn kepler_matches_vallado_2_4() {
    let (position, velocity) = (km(1131.340, -2282.343, 6672.423), km(-5.64305, 4.30333, 2.42879));
    let s = CartesianState { position, velocity, ..orbit(7e6, 0.1, 0.0, [0.5; 3]) };
    let after = propagate(&s, 398600.4418e9, 40.0 * 60.0);
    // Printed km and km/s; tolerance half a unit of the last digit: 5e-5 km, 5e-7 km/s.
    let printed = [-4219.7527, 4363.0292, -3958.7666, 3.689866, -1.916735, -6.112511];
    for (i, (got, want)) in after.to_vector().iter().zip(printed).enumerate() {
        assert_abs_diff_eq!(got / 1e3, want, epsilon = if i < 3 { 5e-5 } else { 5e-7 });
    }
}

#[test]
fn epoch_advances_by_dt_and_frame_is_kept() {
    let s = orbit(7e6, 0.1, 1.0, [0.5; 3]);
    for dt in [1234.5, -1234.5] {
        let after = propagate(&s, MU, dt);
        assert_eq!(after.epoch, s.epoch + dt * Unit::Second);
        assert_eq!(after.frame, s.frame);
    }
}

fn orbit(
    semi_major_axis: f64,
    eccentricity: f64,
    true_anomaly: f64,
    [inclination, raan, arg_periapsis]: [f64; 3],
) -> CartesianState {
    let k = KeplerianElements {
        semi_major_axis,
        eccentricity,
        inclination,
        raan,
        arg_periapsis,
        true_anomaly,
    };
    to_cartesian(&k, MU, epoch(), FRAME)
}

fn period(a: f64) -> f64 {
    TAU * (a.powi(3) / MU).sqrt()
}

fn ellipses(e_min: f64) -> impl Strategy<Value = (CartesianState, f64)> {
    (7e6..5e7, e_min..0.9, 0.0..TAU, [0.1..3.0, 0.0..TAU, 0.0..TAU], -2.0..2.0)
        .prop_map(|(a, e, nu, angles, f)| (orbit(a, e, nu, angles), f * period(a)))
}

fn hyperbolas() -> impl Strategy<Value = (CartesianState, f64)> {
    (-5e7..-7e6, 1.1..3.0, -0.95..0.95, [0.1..3.0, 0.0..TAU, 0.0..TAU], -1e5..1e5)
        .prop_map(|(a, e, f, angles, dt)| (orbit(a, e, f * (-1.0_f64 / e).acos(), angles), dt))
}

fn assert_conserved(s: &CartesianState, dt: f64) {
    let after = propagate(s, MU, dt);
    let energy = |s: &CartesianState| s.velocity.norm_squared() / 2.0 - MU / s.position.norm();
    let h = |s: &CartesianState| s.position.cross(&s.velocity);
    assert_abs_diff_eq!(energy(&after) / energy(s), 1.0, epsilon = 1e-11);
    assert_abs_diff_eq!(rel(h(&after), h(s)), 0.0, epsilon = 1e-11);
}

/// Error of the mean anomaly advance over `dt` against `n dt`, `n = sqrt(mu/|a|^3)`, from `to_keplerian`
/// of both states. Ellipse: `M = E - e sin E`, wrapped to +-pi. Hyperbola: `M = e sinh F - F`, relative to
/// `1 + |n dt|` because rounding in `nu` grows with `F`.
fn anomaly_miss(s: &CartesianState, dt: f64) -> f64 {
    let anomaly = |s: &CartesianState| {
        let k = to_keplerian(s, MU);
        let (e, nu) = (k.eccentricity, k.true_anomaly);
        let half = (if nu > PI { nu - TAU } else { nu }) / 2.0;
        let m = if e < 1.0 {
            let ecc = 2.0 * ((1.0 - e).sqrt() * half.sin()).atan2((1.0 + e).sqrt() * half.cos());
            ecc - e * ecc.sin()
        } else {
            let f = 2.0 * (((e - 1.0) / (e + 1.0)).sqrt() * half.tan()).atanh();
            e * f.sinh() - f
        };
        (m, k.semi_major_axis)
    };
    let ((m0, a), (m1, _)) = (anomaly(s), anomaly(&propagate(s, MU, dt)));
    let ndt = (MU / a.abs().powi(3)).sqrt() * dt;
    let miss = m1 - m0 - ndt;
    if a > 0.0 { miss.sin().atan2(miss.cos()) } else { miss / (1.0 + ndt.abs()) }
}

#[test]
fn hard_cases_conserve_and_advance_the_anomaly() {
    let angles = [0.5, 1.0, 2.0];
    let mut cases = vec![
        (orbit(-3.376279895489961e7, 1.234, 2.216, angles), -1.2965410340300508e4),
        (orbit(-7.290053720083912e6, 1.744, 0.633, angles), -9.275605693595848e4),
    ];
    for e in [0.9, 0.874] {
        for f in [0.98, 1.0, 1.02, 1.98, 2.0, 2.02] {
            for nu in [0.5, 3.0] {
                cases.extend([f, -f].map(|f| (orbit(2e7, e, nu, angles), f * period(2e7))));
            }
        }
    }
    // e = 0.874 rows that a defective solve near two periods failed on energy at 1e-11.
    for (nu, f) in [(0.6981, -2.005), (0.6981, -2.01), (0.3491, -2.01), (5.5851, 2.005)] {
        cases.push((orbit(2e7, 0.874, nu, angles), f * period(2e7)));
    }
    for (s, dt) in cases {
        assert_conserved(&s, dt);
        assert_abs_diff_eq!(anomaly_miss(&s, dt), 0.0, epsilon = 1e-9);
    }
}

proptest! {
    #[test]
    fn energy_and_angular_momentum_are_conserved(
        (s, dt) in prop_oneof![ellipses(0.0), hyperbolas()],
    ) {
        assert_conserved(&s, dt);
    }

    #[test]
    fn propagating_back_returns_the_start((s, dt) in prop_oneof![ellipses(0.0), hyperbolas()]) {
        let back = propagate(&propagate(&s, MU, dt), MU, -dt);
        assert_abs_diff_eq!(rel(back.position, s.position), 0.0, epsilon = 1e-9);
        assert_abs_diff_eq!(rel(back.velocity, s.velocity), 0.0, epsilon = 1e-9);
    }

    #[test]
    fn one_period_returns_the_start((s, _) in ellipses(0.0)) {
        let a = -MU / (s.velocity.norm_squared() - 2.0 * MU / s.position.norm());
        let after = propagate(&s, MU, period(a));
        assert_abs_diff_eq!(rel(after.position, s.position), 0.0, epsilon = 1e-9);
        assert_abs_diff_eq!(rel(after.velocity, s.velocity), 0.0, epsilon = 1e-9);
    }

    #[test]
    fn ellipse_mean_anomaly_advances_at_the_mean_motion((s, dt) in ellipses(0.01)) {
        assert_abs_diff_eq!(anomaly_miss(&s, dt), 0.0, epsilon = 1e-9);
    }

    #[test]
    fn hyperbola_mean_anomaly_advances_at_the_mean_motion((s, dt) in hyperbolas()) {
        assert_abs_diff_eq!(anomaly_miss(&s, dt), 0.0, epsilon = 1e-9);
    }
}
