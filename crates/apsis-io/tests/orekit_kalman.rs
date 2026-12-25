//! The twin's EKF against Orekit 13.1.9's `KalmanEstimator` (ADR 0045 test c): the benchmark orbit, point mass, zero
//! process noise, a prior 100 m and 0.1 m/s per axis offset from the truth, and Orekit's noise-free two-way ranges
//! (sigma 5 m) from Turin over a day (`tests/data/orekit_kalman.csv`, made by `tests/data/orekit_kalman.py`).

use apsis_core::estimate::Covariance;
use apsis_core::filter::{Measurement, Observation};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_sim::run::Plan;
use apsis_sim::schedule::Schedule;
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix6, Vector3, Vector6};
use std::sync::LazyLock;

const MU: f64 = 3.986004418e14;
const ID: SpacecraftId = SpacecraftId(0);
// ADR 0045: H's 2.2e-5 on 1.4 km first corrections, and the propagation's 0.01 m (ADR 0043).
const POSITION_M: f64 = 0.1;
const VELOCITY_MS: f64 = 1e-4;
const SIGMA: f64 = 1e-3;

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(8.07e8) + s * Unit::Second
}

static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
    LazyLock::new(|| vec![vec![Box::new(PointMass { mu: MU })]]);

/// A twin of one point-mass spacecraft at the prior `x` (the CSV's first row), with no process noise, until `end`.
fn twin(x: &[f64], end: f64) -> Twin<'static> {
    let orbit = CartesianState {
        epoch: at(0.0),
        frame: FrameId::EARTH_J2000,
        position: Vector3::from_column_slice(&x[..3]),
        velocity: Vector3::from_column_slice(&x[3..6]),
    };
    let covariance = Matrix6::from_diagonal(&Vector6::new(1e4, 1e4, 1e4, 1e-2, 1e-2, 1e-2));
    let prior = SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance: Covariance::new(&covariance).ok(),
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let name = "s".into();
    let config = SpacecraftConfig {
        name,
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let world = World::new(vec![config].into(), WorldState { spacecraft: vec![prior] });
    let (end, output) = (at(end), 3600 * Unit::Second);
    let plan = Plan { world: world.expect("one"), end, output, schedule: Schedule::new(vec![]) };
    Twin::new(plan, &FORCES, &[], &[], &[])
}

#[test]
fn posteriors_and_sigmas_match_orekits_kalman_estimator_after_every_range() {
    let csv = include_str!("data/orekit_kalman.csv");
    let rows: Vec<Vec<f64>> = csv
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(|l| l.split(',').skip(1).map(|f| f.parse().expect("a float")).collect())
        .collect();
    let mut twin = twin(&rows[0][8..14], rows[rows.len() - 1][0] + 60.0);
    // Largest (difference, seconds) of position, velocity and sigma.
    let (mut worst, mut count) = ([(0.0_f64, 0.0); 3], 0);
    for row in &rows[1..] {
        let station = Vector6::from_column_slice(&row[1..7]);
        let measurement = Measurement::Range { station, range: row[7], sigma: 5.0 };
        let o = Observation { epoch: at(row[0]), frame: FrameId::EARTH_J2000, measurement };
        // A refusal, an outlier included, is an error: no range is rejected on this side.
        twin.apply(&Input::Observe(ID, o)).expect("accepted");
        count += 1;
        let s = &twin.plan().world.state().spacecraft[0];
        let p = s.covariance.expect("covariance").matrix();
        let dp = (s.orbit.position - Vector3::from_column_slice(&row[8..11])).norm();
        let dv = (s.orbit.velocity - Vector3::from_column_slice(&row[11..14])).norm();
        let ds = (0..6).map(|i| (p[(i, i)].sqrt() / row[14 + i] - 1.0).abs()).fold(0.0, f64::max);
        for (w, d) in worst.iter_mut().zip([dp, dv, ds]) {
            if d > w.0 {
                *w = (d, row[0]);
            }
        }
    }
    println!(
        "{count} ranges, largest (difference, s): position {:?}, velocity {:?}, sigma {:?}",
        worst[0], worst[1], worst[2]
    );
    assert!(count > 50);
    assert!(worst[0].0 < POSITION_M, "position {:?}", worst[0]);
    assert!(worst[1].0 < VELOCITY_MS, "velocity {:?}", worst[1]);
    assert!(worst[2].0 < SIGMA, "sigma {:?}", worst[2]);
}
