//! Earth-fixed axes and geodetic coordinates (ADR 0023) against CSPICE; data from `data/earth_reference.py`.

use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::frame::{FrameId, WGS84_INVERSE_FLATTENING, WGS84_RADIUS, geodetic};
use apsis_core::{kepler, state::CartesianState};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Vector3};
use std::{env, f64::consts::PI, path::Path};

const J2000: FrameId = FrameId::EARTH_J2000;
const ITRF93: FrameId = FrameId::EARTH_ITRF93;
/// Coverage of the pinned BPC, s past J2000 ET (CSPICE `pckcov`; ADR 0023: 1962-01-20 and 2126-11-03).
const VALID_FROM: f64 = -1197547158.8155186;
const VALID_TO: f64 = 4002609669.1825094;
const TRACK_START: f64 = 802051200.0; // 2025-06-01T12:00:00 TDB
/// ADR 0023 prototype against CSPICE: 3.9e-14 relative on positions (1.6e-6 m at GEO, 4.2e7 m; LEO 2.6e-7 m) and
/// 1.6e-10 m/s on GEO velocities: the matrix error times the ~3 km/s of cancelling terms (w x r), which does not
/// shrink with the 0.02 m/s ITRF93 speed. Velocities are scaled by max(speed, [`OMEGA`] r): 3.1 km/s at GEO,
/// 7 km/s in LEO, 28 km/s at the Moon. 1e-12 allows 6.9e-6 m (LEO) and 4.2e-5 m (GEO), 26 times the position
/// error in each (GEO measured, LEO derived), and 3e-9 m/s at GEO, 19 times the velocity error. Far below the 1 m
/// the milestone needs, far above round-off. A 0.9 s UT1 - UTC error is 1e-5 relative, a wrong sign of w x r 1e-1.
const REL: f64 = 1e-12;
/// Earth's rotation rate, rad/s (IERS 2010).
const OMEGA: f64 = 7.292115e-5;
/// Back and forth through an orthonormal matrix and its transpose: a few ulps; 1e-13 leaves ten times the
/// 1e-14 orthonormality bound.
const ROUND_TRIP: f64 = 1e-13;

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

fn load(earth: bool) -> Ephemeris {
    let [spk, gm, pck] = ["DE440S", "GM_DE440", "PCK00011"].map(var);
    let mut kernels = vec![spk];
    kernels.extend(earth.then(|| var("EARTH_BPC")));
    let kernels: Vec<&Path> = kernels.iter().map(Path::new).collect();
    Ephemeris::load(&kernels, Path::new(&gm), Path::new(&pck)).expect("kernels load")
}
/// ET to a nanosecond: `Epoch::from_et_seconds` can land 60 ns off in 1980, 8.7e-12 rad of rotation.
/// ET exactly (to a nanosecond, round-tripping to `et`): `Epoch::from_et_seconds` can land 60 ns off in 1980, 8.7e-12 rad of rotation.
fn epoch(et: f64) -> Epoch {
    Epoch::from_et_duration(Duration::from_seconds(et.trunc()) + Duration::from_seconds(et.fract()))
}

/// Numbers of the data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().expect("number")).collect();
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(line).collect()
}

fn v3(x: &[f64]) -> Vector3<f64> {
    Vector3::from_row_slice(x)
}

fn state(frame: FrameId, et: f64, y: &[f64]) -> CartesianState {
    CartesianState { epoch: epoch(et), frame, position: v3(&y[..3]), velocity: v3(&y[3..]) }
}

/// Differences are within `rel` of the position norm and of the velocity scale (see [`REL`]).
fn assert_state_close(got: &CartesianState, want: &CartesianState, rel: f64) {
    let (dp, dv) = (got.position - want.position, got.velocity - want.velocity);
    assert!(dp.norm() <= rel * want.position.norm(), "position {dp:?} at {}", want.epoch);
    let scale = want.velocity.norm().max(OMEGA * want.position.norm());
    assert!(dv.norm() <= rel * scale, "velocity {dv:?} at {}", want.epoch);
}

/// (J2000 state, CSPICE ITRF93 state) of each fixture row.
fn state_pairs() -> Vec<(CartesianState, CartesianState)> {
    let data = rows(include_str!("data/earth_states.csv"));
    assert!(data.len() >= 40);
    data.iter().map(|r| (state(J2000, r[1], &r[2..8]), state(ITRF93, r[1], &r[8..14]))).collect()
}

/// (epoch, CSPICE rotation, CSPICE angular velocity in J2000 axes) of each fixture row.
fn rotations() -> Vec<(f64, Matrix3<f64>, Vector3<f64>)> {
    let data = rows(include_str!("data/earth_rotation.csv"));
    assert!(data.len() >= 20);
    data.iter().map(|r| (r[0], Matrix3::from_row_slice(&r[1..10]), v3(&r[10..13]))).collect()
}

#[test]
fn fixture_epochs_round_trip_to_their_et_bit_for_bit() {
    let states = rows(include_str!("data/earth_states.csv")).into_iter().map(|r| r[1]);
    for et in states.chain(rotations().into_iter().map(|r| r.0)).chain([
        TRACK_START,
        VALID_FROM,
        VALID_TO,
    ]) {
        assert_eq!(epoch(et).to_et_seconds().to_bits(), et.to_bits());
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn transform_into_itrf93_matches_sxform_for_leo_and_geo() {
    let e = load(true);
    for (from, want) in state_pairs() {
        assert_state_close(&e.transform(&from, ITRF93).expect("covered"), &want, REL);
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn transform_there_and_back_returns_the_input() {
    let e = load(true);
    for (from, _) in state_pairs() {
        let back =
            e.transform(&e.transform(&from, ITRF93).expect("covered"), J2000).expect("covered");
        assert_state_close(&back, &from, ROUND_TRIP);
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn rotation_matches_pxform_element_wise() {
    let e = load(true);
    for (et, want, _) in rotations() {
        let (got, _) = e.rotation(3000, epoch(et)).expect("covered");
        // Prototype 3.8e-14 against sxform; 1e-12 is 26 times that, on elements of order 1.
        assert!((got - want).abs().max() <= 1e-12, "{} at {et}", got - want);
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn angular_velocity_matches_xf2rav_in_j2000_axes() {
    let e = load(true);
    for (et, _, want) in rotations() {
        let (_, got) = e.rotation(3000, epoch(et)).expect("covered");
        // Prototype 7.7e-19 rad/s; 1e-17 is 13 times that, 1e-13 of the 7.29e-5 rad/s rate. A sign flip is 1.5e-4.
        assert!((got - want).abs().max() <= 1e-17, "{got:?} against {want:?} at {et}");
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn rotation_is_orthonormal() {
    let e = load(true);
    for (et, _, _) in rotations() {
        let (r, _) = e.rotation(3000, epoch(et)).expect("covered");
        // The reference rotation is orthonormal to 1e-16; 1e-14 is the contract's bound.
        assert!((r * r.transpose() - Matrix3::identity()).abs().max() <= 1e-14, "at {et}");
        assert!((r.determinant() - 1.0).abs() <= 1e-14, "improper rotation at {et}");
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn rotation_with_its_derivative_reproduces_the_transform_velocity() {
    let e = load(true);
    for (from, _) in state_pairs() {
        let (r, w) = e.rotation(3000, from.epoch).expect("covered");
        // sxform's block is dR/dt = -R [w]x, so R v + dR/dt r = R (v - w x r), the ADR's v_rel.
        let (p, v) = (&from.position, &from.velocity);
        let want = CartesianState {
            frame: ITRF93,
            position: r * p,
            velocity: r * (v - w.cross(p)),
            ..from
        };
        assert_state_close(&e.transform(&from, ITRF93).expect("covered"), &want, REL);
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn state_of_the_moon_in_itrf93_equals_the_transformed_j2000_state() {
    let e = load(true);
    for (et, ..) in rotations() {
        let j2000 = e.state(301, J2000, epoch(et)).expect("covered");
        let want = e.transform(&j2000, ITRF93).expect("covered");
        assert_state_close(&e.state(301, ITRF93, epoch(et)).expect("covered"), &want, REL);
    }
}

/// `rotation`, `state` and `transform` into ITRF93 at `et` all fail with `Lookup`.
fn assert_itrf93_lookup_fails(e: &Ephemeris, et: f64) {
    let from = state(J2000, et, &[7e6, 0.0, 0.0, 0.0, 7.5e3, 0.0]);
    let lookup = |r: Result<_, _>| matches!(r, Err(EphemerisError::Lookup(_)));
    assert!(lookup(e.rotation(3000, epoch(et)).map(drop)), "rotation at {et}");
    assert!(lookup(e.state(301, ITRF93, epoch(et)).map(drop)), "state at {et}");
    assert!(lookup(e.transform(&from, ITRF93).map(drop)), "transform at {et}");
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn outside_the_coverage_rotation_state_and_transform_fail_with_lookup() {
    let e = load(true);
    for et in [VALID_FROM - 86400.0, VALID_TO + 86400.0] {
        assert_itrf93_lookup_fails(&e, et);
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn without_the_earth_kernel_itrf93_is_a_lookup_error_and_j2000_still_works() {
    let e = load(false);
    assert_itrf93_lookup_fails(&e, TRACK_START);
    assert!(e.state(301, J2000, epoch(TRACK_START)).is_ok());
}

#[test]
fn wgs84_constants_are_the_nga_values() {
    assert_eq!(WGS84_RADIUS, 6378137.0);
    assert_eq!(WGS84_INVERSE_FLATTENING, 298.257223563);
}

#[test]
fn geodetic_matches_recgeo_with_longitude_in_minus_pi_to_pi() {
    let data = rows(include_str!("data/earth_geodetic.csv"));
    assert!(data.len() >= 30);
    for r in &data {
        let got = geodetic(&v3(&r[..3]));
        // Prototype 9.9e-16 rad and 1.9e-9 m. 1e-13 rad is 100 times that (6e-7 m on the surface) and a
        // spherical Earth is 3e-3 rad off; 1e-7 m is 50 times the height, 14 ulp at GEO.
        // The longitude is arbitrary on the polar axis.
        assert!((got.latitude - r[3]).abs() <= 1e-13, "latitude {got:?} for {r:?}");
        assert!((got.height - r[5]).abs() <= 1e-7, "height {got:?} for {r:?}");
        if r[0].hypot(r[1]) > 0.0 {
            assert!((got.longitude - r[4]).abs() <= 1e-13, "longitude {got:?} for {r:?}");
        }
        assert!(got.longitude > -PI && got.longitude <= PI, "longitude {got:?}");
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn ground_track_of_the_leo_matches_prop2b_pxform_and_recgeo() {
    let e = load(true);
    let mu = e.gm(399).expect("GM");
    let start = CartesianState { epoch: epoch(TRACK_START), ..state_pairs()[0].0 };
    let track = rows(include_str!("data/earth_track.csv"));
    assert_eq!(track.len(), 20);
    for r in &track {
        let leo = kepler::propagate(&start, mu, r[0]);
        let got = geodetic(&e.transform(&leo, ITRF93).expect("covered").position);
        // 1 mm: the two Kepler solvers and the 1.6e-6 m rotation agree to far better, and the milestone is 1 m.
        // Angles 5e-10 rad is 3 mm at the surface, over cos(51.6 deg) in longitude.
        assert!((got.height - r[3]).abs() <= 1e-3, "height {got:?} at {}", r[0]);
        assert!((got.latitude - r[1]).abs() <= 5e-10, "latitude {got:?} at {}", r[0]);
        assert!((got.longitude - r[2]).abs() <= 5e-10, "longitude {got:?} at {}", r[0]);
    }
}
