//! Finite burns (ADR 0016) against the rocket equation and an extended-precision LEO reference.

use approx::assert_relative_eq;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, G0, Thrust, rtn_to_inertial};
use apsis_core::propagator::{Integrator, Method, PropagationError, Propagator, propagate};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch, Unit};
use nalgebra::Vector3;

const MU: f64 = 3.986004418e14;
type Forces = Vec<Box<dyn ForceModel>>;

fn epoch() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn dop853() -> Integrator {
    Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 100000 }
}

fn thrust(force: [f64; 3], isp: f64, axes: Axes) -> Thrust {
    Thrust { force: force.into(), isp, axes }
}

fn adr_thrust() -> Thrust {
    thrust([400.0, 0.0, 0.0], 300.0, Axes::Inertial)
}

fn state(p: [f64; 3], v: [f64; 3]) -> CartesianState {
    CartesianState {
        epoch: epoch(),
        frame: FrameId::EARTH_J2000,
        position: p.into(),
        velocity: v.into(),
    }
}

fn leo_rows() -> Vec<CartesianState> {
    include_str!("data/burn_leo.csv")
        .lines()
        .filter(|l| !l.starts_with('#'))
        .skip(1)
        .map(|l| {
            let n: Vec<f64> = l.split(',').map(|f| f.parse().expect("number")).collect();
            let mut s = state([n[1], n[2], n[3]], [n[4], n[5], n[6]]);
            s.epoch = epoch() + n[0] * Unit::Second;
            s
        })
        .collect()
}

fn leo_thrust() -> Thrust {
    thrust([10.0, 400.0, -50.0], 300.0, Axes::Rtn)
}

fn earth() -> Forces {
    vec![Box::new(PointMass { mu: MU })]
}

fn burn(
    s: &CartesianState,
    t: Thrust,
    mass: f64,
    forces: &[Box<dyn ForceModel>],
    dt: f64,
) -> CartesianState {
    propagate(s, mass, Some(t), forces, &dop853(), dt).expect("valid burn")
}

#[test]
fn mass_flow_and_mass_at_follow_the_mass_law() {
    assert_eq!(G0, 9.80665);
    let t = adr_thrust();
    assert_relative_eq!(t.mass_flow(), 400.0 / (300.0 * 9.80665), max_relative = 1e-15);
    let (epoch, frame) = (epoch(), FrameId::EARTH_J2000);
    let firing = Segment {
        epoch,
        frame,
        mass: 1000.0,
        thrust: Some(t),
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    let coasting = Segment { thrust: None, ..firing };
    for time in [0.0, 100.0, 1000.0] {
        assert_relative_eq!(
            firing.mass_at(time),
            1000.0 - 400.0 / (300.0 * 9.80665) * time,
            max_relative = 1e-15
        );
        assert_eq!(coasting.mass_at(time), 1000.0);
    }
}

#[test]
fn field_free_burn_matches_the_rocket_equation() {
    let (force, isp, m0, span) = (400.0 / 3.0, 300.0, 1000.0, 1000.0);
    let direction = Vector3::new(1.0, -2.0, 2.0);
    let t = thrust((direction * force).into(), isp, Axes::Inertial);
    let start = state([1e3, 2e3, -3e3], [0.0; 3]);
    let end = burn(&start, t, m0, &[], span);
    let (ve, mdot) = (isp * G0, 400.0 / (isp * G0));
    let mf = m0 - mdot * span;
    let dv = ve * (m0 / mf).ln();
    let displacement = ve * (span - mf / mdot * (m0 / mf).ln());
    let unit = direction / 3.0;
    // ADR 0043: the state advances in TT while the mass law runs in ET, so over the burn the constant TT per ET second
    // `rate` multiplies the velocity once and the displacement twice.
    let rate = (end.epoch.to_tt_duration() - start.epoch.to_tt_duration()).to_seconds() / span;
    // ADR 0016 measured 4.2e-12 m/s and 2.7e-8 m with this tolerance; the limits are ten times those.
    assert!((end.velocity - unit * dv * rate).norm() < 4.2e-11, "dv {}", end.velocity.norm());
    let moved = end.position - start.position;
    assert!(
        (moved - unit * displacement * rate * rate).norm() < 2.7e-7,
        "displacement {}",
        moved.norm()
    );
}

#[test]
fn leo_rtn_burn_matches_the_extended_precision_reference() {
    let rows = leo_rows();
    let forces = earth();
    // ADR 0016 measured 1.3e-6 m and 1.4e-9 m/s at 1200 s; the limits are ten times those.
    let (position, velocity) = (1.3e-5, 1.4e-8);
    for (row, dt) in rows.iter().skip(1).zip([300.0, 600.0, 900.0, 1200.0]) {
        let got = burn(&rows[0], leo_thrust(), 1000.0, &forces, dt);
        assert_eq!(got.epoch, row.epoch);
        assert!((got.position - row.position).norm() < position, "position at {dt} s");
        assert!((got.velocity - row.velocity).norm() < velocity, "velocity at {dt} s");
    }
    let coast = propagate(&rows[0], 1000.0, None, &forces, &dop853(), 1200.0).unwrap();
    assert!((coast.position - rows[4].position).norm() > 1e6 * position);
}

#[test]
fn rtn_force_follows_the_orbit_and_inertial_force_does_not() {
    let start = leo_rows()[0];
    let along_track = thrust([0.0, 400.0, 0.0], 300.0, Axes::Rtn);
    let fixed = rtn_to_inertial(&start).unwrap() * along_track.force;
    let inertial = Thrust { force: fixed, axes: Axes::Inertial, ..along_track };
    let (a, b) = (
        burn(&start, along_track, 1000.0, &earth(), 1200.0),
        burn(&start, inertial, 1000.0, &earth(), 1200.0),
    );
    // Over 1200 s the orbit turns 1.3 rad, so a force fixed in space ends of order 1e5 m away; 1e4 m is the floor.
    assert!((a.position - b.position).norm() > 1e4);
}

#[test]
fn rtn_burn_on_a_rectilinear_state_is_step_size_underflow() {
    let start = state([7e6, 0.0, 0.0], [100.0, 0.0, 0.0]);
    let result = propagate(&start, 1000.0, Some(leo_thrust()), &earth(), &dop853(), 100.0);
    assert_eq!(result, Err(PropagationError::StepSizeUnderflow));
}

#[test]
fn stop_is_duration_limited_depletion_limited_or_never() {
    let start = epoch();
    let stop = |force: f64, propellant: f64, seconds: f64| {
        let thrust = thrust([force, 0.0, 0.0], 300.0, Axes::Inertial);
        FiniteBurn { start, duration: seconds * Unit::Second, thrust }.stop(propellant)
    };
    assert_eq!(stop(400.0, 1e6, 2000.0), start + 2000 * Unit::Second);
    assert_eq!(stop(400.0, 0.0, 2000.0), start);
    assert_eq!(stop(0.0, 200.0, 2000.0), start + 2000 * Unit::Second);
    // ADR 0016: 200 kg at 400 N and 300 s of isp lasts 200 * 300 * 9.80665 / 400 = 1470.9975 s.
    let adr = stop(400.0, 200.0, 2000.0) - start;
    let exact = Duration::from_seconds(200.0 * 300.0 * 9.80665 / 400.0);
    assert!((adr.to_seconds() - 1470.9975).abs() < 1e-4);
    assert!(adr <= exact && adr >= exact - 1 * Unit::Nanosecond);
    // 1 kg at 17 N lasts 300 * 9.80665 / 17 = 173.0585294117647... s: truncated, not rounded (...412).
    let truncated = 173 * Unit::Second + 58529 * Unit::Microsecond + 411 * Unit::Nanosecond;
    assert_eq!(stop(17.0, 1.0, 1000.0), start + truncated);
}

#[test]
fn invalid_thrust_or_mass_is_invalid_config() {
    let start = state([7e6, 0.0, 0.0], [0.0, 7.5e3, 0.0]);
    let fire =
        |t: Thrust, mass: f64, dt: f64| propagate(&start, mass, Some(t), &earth(), &dop853(), dt);
    let one = |force, isp| thrust([force, 0.0, 0.0], isp, Axes::Inertial);
    // A mass that the burn uses up exactly: mass_at(dt) = 0.
    let used_up = adr_thrust().mass_flow() * 100.0;
    for (result, name) in [
        (fire(one(0.0, 300.0), 1000.0, 100.0), "zero force"),
        (fire(one(400.0, 0.0), 1000.0, 100.0), "isp 0"),
        (fire(one(400.0, -300.0), 1000.0, 100.0), "negative isp"),
        (fire(adr_thrust(), 10.0, 100.0), "burn past zero mass"),
        (fire(adr_thrust(), used_up, 100.0), "burn to exactly zero mass"),
    ] {
        assert_eq!(result, Err(PropagationError::InvalidConfig), "{name}");
    }
    assert!(fire(adr_thrust(), 1000.0, 100.0).is_ok());
}

#[test]
fn burn_restored_from_a_checkpoint_is_bit_identical() {
    let start = leo_rows()[0];
    let (forces, i) = (earth(), dop853());
    let mut p = Propagator::new(&start, 1000.0, Some(leo_thrust()), &forces, &i, 1200.0).unwrap();
    for _ in 0..5 {
        assert!(!p.step().unwrap());
    }
    let segment = Segment {
        epoch: start.epoch,
        frame: start.frame,
        mass: 1000.0,
        thrust: Some(leo_thrust()),
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    let mut restored = Propagator::restore(segment, &forces, &i, 1200.0, p.checkpoint()).unwrap();
    while !p.step().unwrap() {}
    while !restored.step().unwrap() {}
    assert_eq!(restored.state(), p.state());
    assert_eq!(p.state(), burn(&start, leo_thrust(), 1000.0, &forces, 1200.0));
}
