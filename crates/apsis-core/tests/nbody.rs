//! Third-body gravity (ADR 0008) and N-body propagation against references independent of Apsis and anise.
//!
//! Data come from `data/nbody_reference.py`: the force from CSPICE positions and `gm_de440.tpc` GM in 50-digit
//! arithmetic; the trajectories from an 8th-order Gauss-Legendre integration in 80-bit extended precision.

use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::force::{ForceModel, PointMass, Segment, ThirdBody};
use apsis_core::propagator::{Integrator, Method, PropagationError, propagate};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::{env, path::Path, sync::Arc};

const EPOCH: f64 = 802051200.0;
type Forces = Vec<Box<dyn ForceModel>>;

fn ephemeris() -> Arc<Ephemeris> {
    let var =
        |name| env::var(name).unwrap_or_else(|_| panic!("{name} is unset: run through the gate"));
    let spk = var("APSIS_DATASET_DE440S");
    Arc::new(
        Ephemeris::load(
            &[Path::new(&spk)],
            Path::new(&var("APSIS_DATASET_GM_DE440")),
            Path::new(&var("APSIS_DATASET_PCK00011")),
        )
        .expect("kernels load"),
    )
}

fn et(seconds: f64) -> Epoch {
    Epoch::from_et_seconds(seconds)
}

/// Data rows of a reference CSV: comment and column-header lines dropped, fields as numbers or labels.
fn rows(csv: &str) -> Vec<Vec<&str>> {
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(|l| l.split(',').collect()).collect()
}

fn numbers(fields: &[&str]) -> Vec<f64> {
    fields.iter().map(|f| f.parse().expect("number")).collect()
}

/// Runs every `nbody_force.csv` case from `start` in the accumulator: the epoch is set 3600 s before the
/// case's, so the offset `t` is exercised. Tolerance 16 eps scale, where scale = GM / `|s|^2` is the size of the
/// two terms that cancel: each term carries a few roundings (s - r, the norm, the cube, the division), about 6 eps
/// of its size, so 12 eps with margin; plus eps of the result for adding into `start`.
fn assert_force_cases(start: Vector3<f64>) {
    let ephemeris = ephemeris();
    for row in rows(include_str!("data/nbody_force.csv")) {
        let [centre, body] = [row[1], row[2]].map(|f| f.parse::<i32>().expect("NAIF id"));
        let [seconds, rx, ry, rz, ax, ay, az, scale] = numbers(&row[3..])[..] else {
            panic!("columns")
        };
        let third = ThirdBody::new(ephemeris.clone(), body).expect("GM known");
        let segment = Segment {
            epoch: et(seconds - 3600.0),
            frame: FrameId { centre, orientation: 1 },
            mass: 1.0,
            thrust: None,
            drag: None,
            radiation: None,
            inertia: None,
            flight: None,
        };
        let y = Vector6::new(rx, ry, rz, 1.0e3, -2.0e3, 3.0e3);
        let mut a = start;
        third.accelerate(&segment, 3600.0, &y, &mut a);
        let want = start + Vector3::new(ax, ay, az);
        let tolerance = 16.0 * f64::EPSILON * scale + f64::EPSILON * want.norm();
        assert!((a - want).norm() <= tolerance, "{}: {a:?} against {want:?}", row[0]);
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn third_body_matches_extended_precision_reference() {
    assert_force_cases(Vector3::zeros());
}

#[test]
#[ignore = "dataset: de440s"]
fn third_body_adds_to_a_non_zero_accumulator() {
    assert_force_cases(Vector3::new(1.0, 2.0, 3.0));
}

#[test]
#[ignore = "dataset: de440s"]
fn third_body_for_a_body_without_gm_is_no_gm() {
    assert!(matches!(ThirdBody::new(ephemeris(), 12345), Err(EphemerisError::NoGm(12345))));
}

fn forces(ephemeris: &Arc<Ephemeris>, centre: i32, bodies: &[i32]) -> Forces {
    let mu = ephemeris.gm(centre).expect("GM known");
    let mut forces: Forces = vec![Box::new(PointMass { mu })];
    for &body in bodies {
        forces.push(Box::new(ThirdBody::new(ephemeris.clone(), body).expect("GM known")));
    }
    forces
}

fn dop853() -> Integrator {
    Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 }
}

fn state(frame: FrameId, row: &[f64]) -> CartesianState {
    CartesianState {
        epoch: et(EPOCH),
        frame,
        position: Vector3::from_row_slice(&row[1..4]),
        velocity: Vector3::from_row_slice(&row[4..7]),
    }
}

/// Propagates the reference's first row to each later row's time under `forces` and under the central body
/// alone. The third-body result must be within `rtol` of the row's position and velocity norms, and the
/// two-body result more than 100 times that away, so the test is blind to neither a missing nor a wrong force.
///
/// `rtol` bounds the global error of DOP853 at rtol = atol = 1e-13: N steps each with local error at most
/// 1e-13 of the state grow along track to N^2 / 2 times that, for N about 20 to 250 steps; the references
/// agree between two step sizes to 4e-7 m and 8e-5 m (see their headers), a million times below the tolerances.
fn assert_matches_reference(csv: &str, frame: FrameId, bodies: &[i32], rtol: f64) {
    let ephemeris = ephemeris();
    let reference: Vec<Vec<f64>> = rows(csv).iter().map(|r| numbers(r)).collect();
    let start = state(frame, &reference[0]);
    let (n_body, two_body) =
        (forces(&ephemeris, frame.centre, bodies), forces(&ephemeris, frame.centre, &[]));
    for row in &reference[1..] {
        let want = state(frame, row);
        let [p, v] = [want.position.norm(), want.velocity.norm()];
        let run =
            |f: &Forces| propagate(&start, 1.0, None, f, &dop853(), row[0]).expect("propagates");
        let (got, plain) = (run(&n_body), run(&two_body));
        let at = format!("t = {} s", row[0]);
        assert!((got.position - want.position).norm() <= rtol * p, "{at}");
        assert!((got.velocity - want.velocity).norm() <= rtol * v, "{at}");
        assert!((plain.position - want.position).norm() > 100.0 * rtol * p, "{at}");
        assert!((plain.velocity - want.velocity).norm() > 100.0 * rtol * v, "{at}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_orbit_under_sun_and_moon_matches_the_reference_for_7_days() {
    // N is about 250 steps at most for a 7-day GEO arc: N^2 / 2 x 1e-13 = 3e-9, so 1e-8 holds.
    assert_matches_reference(
        include_str!("data/nbody_earth.csv"),
        FrameId::EARTH_J2000,
        &[10, 301],
        1e-8,
    );
}

#[test]
#[ignore = "dataset: de440s"]
fn heliocentric_orbit_under_three_barycentres_matches_the_reference_for_200_days() {
    // N is about 50 steps at most: N^2 / 2 x 1e-13 = 1e-10, so 1e-9 holds.
    let sun = FrameId { centre: 10, orientation: 1 };
    assert_matches_reference(include_str!("data/nbody_sun.csv"), sun, &[3, 4, 5], 1e-9);
}

#[test]
#[ignore = "dataset: de440s"]
fn the_same_n_body_propagation_twice_is_bit_identical() {
    let ephemeris = ephemeris();
    let reference = numbers(&rows(include_str!("data/nbody_earth.csv"))[0]);
    let start = state(FrameId::EARTH_J2000, &reference);
    let run = || {
        propagate(&start, 1.0, None, &forces(&ephemeris, 399, &[10, 301]), &dop853(), 7.0 * 86400.0)
    };
    assert_eq!(run().expect("propagates"), run().expect("propagates"));
}

fn year_1700() -> Epoch {
    Epoch::from_gregorian_utc_at_midnight(1700, 1, 1)
}

#[test]
#[ignore = "dataset: de440s"]
fn third_body_outside_the_kernel_makes_the_acceleration_nan() {
    let third = ThirdBody::new(ephemeris(), 301).expect("GM known");
    let segment = Segment {
        epoch: year_1700(),
        frame: FrameId::EARTH_J2000,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    let mut a = Vector3::new(1.0, 2.0, 3.0);
    third.accelerate(&segment, 0.0, &Vector6::new(7e6, 0.0, 0.0, 0.0, 7.5e3, 0.0), &mut a);
    assert!(a.iter().all(|x| x.is_nan()), "{a:?}");
}

#[test]
#[ignore = "dataset: de440s"]
fn propagation_outside_the_kernel_is_step_size_underflow() {
    let start = CartesianState {
        epoch: year_1700(),
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(7e6, 0.0, 0.0),
        velocity: Vector3::new(0.0, 7.5e3, 0.0),
    };
    // Fixed step: an adaptive method turns the NaN into a NaN step and panics in `Duration::from_seconds`.
    let rk4 = Integrator { method: Method::Rk4 { step: 60.0 }, max_steps: 1_000 };
    let got = propagate(&start, 1.0, None, &forces(&ephemeris(), 399, &[301]), &rk4, 600.0);
    assert_eq!(got, Err(PropagationError::StepSizeUnderflow));
}

#[test]
#[ignore = "dataset: de440s"]
fn adaptive_propagation_outside_the_kernel_is_step_size_underflow() {
    let start = CartesianState {
        epoch: year_1700(),
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(7e6, 0.0, 0.0),
        velocity: Vector3::new(0.0, 7.5e3, 0.0),
    };
    let forces = forces(&ephemeris(), 399, &[301]);
    for method in
        [Method::Dopri5 { rtol: 1e-9, atol: 1e-9 }, Method::Dop853 { rtol: 1e-9, atol: 1e-9 }]
    {
        let got =
            propagate(&start, 1.0, None, &forces, &Integrator { method, max_steps: 1_000 }, 600.0);
        assert_eq!(got, Err(PropagationError::StepSizeUnderflow), "{method:?}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn third_body_at_a_non_finite_offset_makes_the_acceleration_nan() {
    let third = ThirdBody::new(ephemeris(), 301).expect("GM known");
    let segment = Segment {
        epoch: et(EPOCH),
        frame: FrameId::EARTH_J2000,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    for t in [f64::NAN, f64::INFINITY] {
        let mut a = Vector3::new(1.0, 2.0, 3.0);
        third.accelerate(&segment, t, &Vector6::new(7e6, 0.0, 0.0, 0.0, 7.5e3, 0.0), &mut a);
        assert!(a.iter().all(|x| x.is_nan()), "t = {t}: {a:?}");
    }
}
