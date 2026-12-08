//! Impulsive maneuver against Vallado 4e example 6-1 (Hohmann transfer), plus RTN-frame and energy invariants.

use approx::{assert_abs_diff_eq, assert_relative_eq};
use apsis_core::elements::{KeplerianElements, to_cartesian, to_keplerian};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver, ManeuverError, rtn_to_inertial};
use apsis_core::{frame::FrameId, kepler::propagate, state::CartesianState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix3, Vector3};
use proptest::prelude::*;
use std::f64::consts::{PI, TAU};

const MU: f64 = 398600.4418e9;
const FRAME: FrameId = FrameId { centre: 10, orientation: 1 };

fn epoch() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn orbit(a: f64, e: f64, nu: f64, [inclination, raan, arg_periapsis]: [f64; 3]) -> CartesianState {
    let k = KeplerianElements {
        semi_major_axis: a,
        eccentricity: e,
        inclination,
        raan,
        arg_periapsis,
        true_anomaly: nu,
    };
    to_cartesian(&k, MU, epoch(), FRAME)
}

fn burn(state: &CartesianState, delta_v: Vector3<f64>, axes: Axes) -> CartesianState {
    ImpulsiveManeuver { epoch: state.epoch, delta_v, axes }.apply(state).expect("burn applies")
}

#[test]
fn hohmann_matches_vallado_6_1() {
    // Printed km and km/s, converted to m and m/s.
    let r1 = (6378.137 + 191.34411) * 1e3;
    let r2 = (6378.137 + 35781.34857) * 1e3;
    let (dv1, dv2) = (2.457038e3, 1.478187e3);
    let start = orbit(r1, 0.0, 0.7, [0.5, 1.0, 2.0]);
    let transfer = burn(&start, Vector3::new(0.0, dv1, 0.0), Axes::Rtn);
    // Coast half the period of the burned orbit, not of the ideal transfer: the rounded dv1 puts a 13 m above
    // the midpoint, and a half period of the ideal orbit would miss apoapsis by 0.016 s (2.6e-3 m/s radial).
    let a = to_keplerian(&transfer, MU).semi_major_axis;
    let apoapsis = propagate(&transfer, MU, PI * (a.powi(3) / MU).sqrt());
    // Each dv is printed to 1e-6 km/s, so it is off by at most 5e-4 m/s. Energy gives da = 2 a_t^2 v dv / mu,
    // about 3.05e4 m per m/s at the departure speed, so dr_a = 2 da <= 31 m: 7.3e-7 of r2.
    assert_relative_eq!(apoapsis.position.norm(), r2, max_relative = 7.3e-7);
    let end = burn(&apoapsis, Vector3::new(0.0, dv2, 0.0), Axes::Rtn);
    let k = to_keplerian(&end, MU);
    // The coast ends at apoapsis, so there is no radial term. The apoapsis speed moves 1.1e-3 m/s with the 31 m
    // error above, so the arrival speed error is at most 1.6e-3 m/s: da = 2 r2^2 v dv / mu = 2.74e4 m per m/s
    // gives 44 m (1.05e-6 of r2), and e = dv / v is 5.2e-7.
    assert_relative_eq!(k.semi_major_axis, r2, max_relative = 1.1e-6);
    assert_abs_diff_eq!(k.eccentricity, 0.0, epsilon = 5.2e-7);
}

#[test]
fn transfer_time_matches_vallado_6_1() {
    let a_t: f64 = (6378.137 * 2.0 + 191.34411 + 35781.34857) / 2.0;
    let minutes = PI * (a_t.powi(3) / 398600.4418).sqrt() / 60.0;
    // One unit of the last printed digit; the book prints 315.4027 where the formula gives 315.40280.
    assert_abs_diff_eq!(minutes, 315.4027, epsilon = 1e-4);
}

#[test]
fn rtn_is_identity_for_r_along_x_and_v_along_y() {
    let s = CartesianState {
        position: Vector3::new(7e6, 0.0, 0.0),
        velocity: Vector3::new(0.0, 7.5e3, 0.0),
        ..orbit(7e6, 0.0, 0.0, [0.0; 3])
    };
    let m = rtn_to_inertial(&s).expect("rtn");
    assert_abs_diff_eq!(m, Matrix3::identity(), epsilon = 1e-15);
}

fn ellipses() -> impl Strategy<Value = CartesianState> {
    (7e6..5e7, 0.0..0.9, 0.0..TAU, [0.1..3.0, 0.0..TAU, 0.0..TAU])
        .prop_map(|(a, e, nu, angles)| orbit(a, e, nu, angles))
}

proptest! {
    #[test]
    fn rtn_columns_are_a_right_handed_frame_of_r_and_h(s in ellipses()) {
        let m = rtn_to_inertial(&s).expect("rtn");
        let (r, h) = (s.position, s.position.cross(&s.velocity));
        prop_assert!((m.transpose() * m - Matrix3::identity()).abs().max() < 1e-12);
        prop_assert!((m.determinant() - 1.0).abs() < 1e-12);
        prop_assert!((m.column(0) - r / r.norm()).norm() < 1e-12);
        prop_assert!((m.column(2) - h / h.norm()).norm() < 1e-12);
    }

    #[test]
    fn prograde_burn_changes_energy_by_v_dv_plus_half_dv_squared(
        s in ellipses(),
        dv in 10.0_f64..1000.0,
    ) {
        let energy = |s: &CartesianState| s.velocity.norm_squared() / 2.0 - MU / s.position.norm();
        let v = s.velocity.norm();
        let after = burn(&s, s.velocity * (dv / v), Axes::Inertial);
        let want = v * dv + dv * dv / 2.0;
        prop_assert!((energy(&after) - energy(&s) - want).abs() <= 1e-12 * want);
    }
}

#[test]
fn inertial_burn_adds_delta_v_and_keeps_everything_else() {
    let s = orbit(8e6, 0.2, 1.0, [0.4, 0.5, 0.6]);
    let dv = Vector3::new(1.5, -2.5, 3.5);
    let after = burn(&s, dv, Axes::Inertial);
    assert_eq!(after, CartesianState { velocity: s.velocity + dv, ..s });
}

#[test]
fn normal_burn_at_the_node_tilts_the_orbit_by_atan_dv_over_v() {
    for (inclination, dv) in [(0.5, 300.0), (1.2, 1000.0), (2.5, 50.0)] {
        let s = orbit(7e6, 0.0, 0.0, [inclination, 0.8, 0.0]);
        let v = s.velocity.norm();
        let after = burn(&s, Vector3::new(0.0, 0.0, dv), Axes::Rtn);
        assert_relative_eq!(after.velocity.norm(), v.hypot(dv), max_relative = 1e-12);
        let tilt = to_keplerian(&after, MU).inclination - inclination;
        assert_relative_eq!(tilt, (dv / v).atan(), max_relative = 1e-12);
    }
}

#[test]
fn burn_off_the_maneuver_epoch_is_an_epoch_mismatch() {
    let s = orbit(7e6, 0.1, 1.0, [0.5; 3]);
    let late = CartesianState { epoch: s.epoch + 1.0 * Unit::Nanosecond, ..s };
    for axes in [Axes::Inertial, Axes::Rtn] {
        let m = ImpulsiveManeuver { epoch: s.epoch, delta_v: Vector3::x(), axes };
        assert_eq!(m.apply(&late), Err(ManeuverError::EpochMismatch));
    }
}

#[test]
fn rectilinear_state_is_degenerate_for_rtn_only() {
    let s = CartesianState {
        position: Vector3::new(7e6, 0.0, 0.0),
        velocity: Vector3::new(100.0, 0.0, 0.0),
        ..orbit(7e6, 0.0, 0.0, [0.0; 3])
    };
    let m = |axes| ImpulsiveManeuver { epoch: s.epoch, delta_v: Vector3::y(), axes };
    assert_eq!(m(Axes::Rtn).apply(&s), Err(ManeuverError::DegenerateOrbit));
    assert!(m(Axes::Inertial).apply(&s).is_ok());
}
