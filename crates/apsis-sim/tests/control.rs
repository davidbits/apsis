//! The control loop in the run (ADR 0053, "Amendment: the loop", item 3; "item 3" below) against Basilisk
//! (`data/control_bsk.py`), against the run without the control, without the change or before the resume, and the
//! run's refusals. The controller's law is tested by `control_law.rs`, `Propagator::drive` by `control_loop.rs`.
//!
//! Common input (item 4): ET 1e8 s, the Sun-centred J2000 frame (no time scale, no shadow), a point mass of Earth's mu,
//! r 6878 km, v 1.005 circular at 51.6 deg, 750 kg, DOP853 1e-12, the full inertia `I_f`, `Regulator` 0.05, 0.7.

use approx::assert_abs_diff_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Control, ControlState, Law, Sensors, Target, Wheel};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::rtn_to_inertial;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{Environment, Sunlight};
use apsis_sim::run::{Held, Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use std::{env, iter::from_fn, path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
const ID: SpacecraftId = SpacecraftId(0);
const BSK: &str = include_str!("data/control_bsk.csv");
/// The wheels' momenta the Basilisk row starts from, N m s: 100, -50 and 50 rad/s at rest.
const H0: [f64; 6] = [5.0, -2.5, 2.5, 0.0, 0.0, 0.0];

type Craft = (SpacecraftConfig, SpacecraftState);
type Forces = Vec<Vec<Box<dyn ForceModel>>>;

fn ephemeris() -> Arc<Ephemeris> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let (gm, pck) = (var("GM_DE440"), var("PCK00011"));
    Arc::new(Ephemeris::load(&[], Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

fn environments(n: usize) -> Vec<Environment> {
    let e = ephemeris();
    let sun = || Sunlight::new(e.clone(), 10).expect("radius");
    (0..n).map(|_| Environment { sunlight: sun(), stations: vec![] }).collect()
}

fn forces(n: usize) -> Forces {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

/// `s` seconds after the start.
fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + Duration::from_seconds(s)
}

fn orbit() -> CartesianState {
    let (r, i) = (6878e3, 51.6_f64.to_radians());
    let velocity = 1.005 * (MU / r).sqrt() * Vector3::new(0.0, i.cos(), i.sin());
    let frame = FrameId { centre: 10, orientation: 1 };
    CartesianState { epoch: at(0.0), frame, position: Vector3::x() * r, velocity }
}

fn inertia() -> Matrix3<f64> {
    Matrix3::new(100.0, 3.0, -2.0, 3.0, 150.0, 4.0, -2.0, 4.0, 200.0)
}

/// W3: wheels on x, y and z.
fn wheels(torque: f64) -> Vec<Wheel> {
    let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
    axes.map(|axis| Wheel { axis, inertia: 0.05, torque, speed: 628.0 }).to_vec()
}

/// The regulator on `target` every `period_ms`, without noise or actuators.
fn control(period_ms: i64, target: Target) -> Control {
    Control {
        period: Unit::Millisecond * period_ms,
        law: Law::Regulator { bandwidth: 0.05, damping: 0.7 },
        target,
        sensors: Sensors { attitude: 0.0, rate: 0.0, bias: Vector3::zeros(), seed: 7, stream: 0 },
        wheels: vec![],
        couples: vec![],
        dump: None,
    }
}

fn wheeled(torque: f64) -> Control {
    Control { wheels: wheels(torque), ..control(500, Target::Rtn(UnitQuaternion::identity())) }
}

/// 30 deg about (1, 1, 1) from the RTN axes.
fn off_rtn() -> UnitQuaternion<f64> {
    let rtn = rtn_to_inertial(&orbit()).expect("a plane");
    let rtn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(rtn));
    let e = nalgebra::Unit::new_normalize(Vector3::repeat(1.0));
    rtn * UnitQuaternion::from_axis_angle(&e, 30.0_f64.to_radians())
}

/// A craft at rest at `orientation`, its wheels at `momentum` and 1 kg in the couples' tank; 50 of its 750 kg is the
/// main engine's propellant, which the inertia does not follow.
fn craft(control: Control, orientation: UnitQuaternion<f64>, momentum: [f64; 6]) -> Craft {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 1_000_000 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 700.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: Some(MassProperties::new(inertia(), Matrix3::zeros()).expect("physical")),
        subsystems: None,
        control: Some(control),
    };
    let state = SpacecraftState {
        orbit: orbit(),
        propellant_mass: 50.0,
        covariance: None,
        attitude: Some(Attitude { orientation, rate: Vector3::zeros() }),
        subsystems: None,
        control: Some(ControlState { momentum, propellant: 1.0, dumping: false }),
    };
    (config, state)
}

fn plan(crafts: Vec<Craft>, end: f64, output: Duration, events: Vec<Event>) -> Plan {
    let (config, spacecraft): (Vec<_>, Vec<_>) = crafts.into_iter().unzip();
    let world = World::new(config.into(), WorldState { spacecraft }).expect("parts match");
    Plan { world, end: at(end), output, schedule: Schedule::new(events) }
}

fn start<'a>(p: &Plan, f: &'a Forces, e: &'a [Environment]) -> Run<'a> {
    Run::with_subsystems(p.clone(), f, &[], &[], e, None).expect("valid plan")
}

/// Each sample of `p`'s one craft, with the hold in force at it.
fn holds(p: &Plan) -> Vec<(SpacecraftState, Held)> {
    let (f, e) = (forces(1), environments(1));
    let mut run = start(p, &f, &e);
    from_fn(|| {
        let s = run.next_sample().expect("propagates")?.spacecraft[0];
        Some((s, *run.held(ID).expect("a controlled craft holds")))
    })
    .collect()
}

fn momentum(s: &SpacecraftState) -> [f64; 6] {
    s.control.expect("controlled").momentum
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn regulated_wheels_match_basilisk() {
    // Basilisk 2.12.2 (`data/control_bsk.py`), its frame-to-body matrix, body rate and wheel speeds every 50 s. The
    // bounds are item 4's, measured on the prototype (9.9e-13, 8.6e-15 rad/s, 1.1e-10 rad/s); Basilisk's own step of
    // 0.02, 0.01 or 0.005 s changes none of them. Seven of the samples are at the torque limit.
    let craft = craft(wheeled(0.1), off_rtn(), H0);
    let p = plan(vec![craft], 3000.0, Unit::Second * 50, vec![]);
    let rows: Vec<Vec<f64>> = (BSK.lines().filter(|l| !l.starts_with(['#', 't'])))
        .map(|l| l.split(',').map(|x| x.parse().expect("number")).collect())
        .collect();
    let got = holds(&p);
    assert_eq!((got.len(), rows.len()), (61, 61));
    for ((s, _), row) in got.iter().zip(&rows) {
        assert_abs_diff_eq!((s.orbit.epoch - at(0.0)).to_seconds(), row[0], epsilon = 1e-9);
        let a = s.attitude.expect("attitude");
        let bn = a.orientation.to_rotation_matrix().matrix().transpose();
        assert_abs_diff_eq!(bn, Matrix3::from_row_slice(&row[7..16]), epsilon = 1e-11);
        assert_abs_diff_eq!(a.rate, Vector3::from_column_slice(&row[1..4]), epsilon = 1e-12);
        let speed = Vector3::from_column_slice(&momentum(s)[..3]) / 0.05 - a.rate;
        assert_abs_diff_eq!(speed, Vector3::from_column_slice(&row[4..7]), epsilon = 1e-9);
    }
}
