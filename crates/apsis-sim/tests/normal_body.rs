//! A solar array fixed to the body of a controlled craft, `Array::normal_body` (ADR 0053, "Amendment: the loop",
//! item 3, its bullet on the field; "the bullet" below), against closed forms: P = f eta A S nu max(0, q n . s / |s|)
//! with q the attitude the craft has (ADR 0050), and the battery its integral.
//!
//! The closed-form scene: the Sun-centred J2000 frame, a craft 1 AU from the Sun on x with no force on it, so the Sun
//! is along -x, lit 1, and nothing turns the craft but its control. An array of 2 m^2 and eta 0.3 then gives
//! P = `P` cos, `P` = 0.6 x 1361.1664654085753 W/m^2 (3.828e26 W, IAU 2015 B3, over 4 pi AU^2) = 816.699879245145 W.
//! The control samples every 1 s, so a piece, and a substep of the subsystems, is 1 s at most.
//!
//! Assumed where the ADR does not decide:
//! - a `normal_body` with no control, not finite or off unit by 1e-6 is `RunError::InvalidPlan` from the run, as
//!   the refusals of ADR 0050 item 8 and ADR 0053 item 3 are; the tolerance on the norm is not tested below 1e-6;
//! - the mode's `pointing` does not enter a body array's power, `None` included;
//! - `Target::Mode` carries its own body vector, so the run does not ask it to equal `normal_body`, and `mode`
//!   without `normal_body` is the scenario's refusal alone (`tests/control.rs` runs such a craft);
//! - a constraint on the stored energy reads the same energy as the samples;
//! - `subsystem::power` reads the attitude of the row; a row without one is not tested.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Control, ControlState, Couple, Law, Sensors, Target};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::ForceModel;
use apsis_core::frame::FrameId;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{
    Array, Battery, Environment, Mode, Rule, SubsystemState, Subsystems, Sunlight,
};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use std::{env, path::Path, sync::Arc};

/// IAU 2012 Resolution B2, m.
const AU: f64 = 149_597_870_700.0;
/// The start of every run, ET s.
const T0: f64 = 802_048_000.0;
const E0: f64 = 5e5;

type Craft = (SpacecraftConfig, SpacecraftState);
type Forces = Vec<Vec<Box<dyn ForceModel>>>;

fn at(t: f64) -> Epoch {
    Epoch::from_et_seconds(T0) + Duration::from_seconds(t)
}

fn ephemeris(spk: bool) -> Arc<Ephemeris> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let spk = if spk { vec![var("DE440S")] } else { vec![] };
    let spk: Vec<&Path> = spk.iter().map(Path::new).collect();
    let (gm, pck) = (var("GM_DE440"), var("PCK00011"));
    Arc::new(Ephemeris::load(&spk, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

fn environments(e: &Arc<Ephemeris>, centre: i32, n: usize) -> Vec<Environment> {
    let sun = || Sunlight::new(e.clone(), centre).expect("radii");
    (0..n).map(|_| Environment { sunlight: sun(), stations: vec![] }).collect()
}

/// At rest 1 AU from the Sun on x, or drifting along y at `speed` m/s, which gives it RTN axes: R = x, T = y.
fn heliocentric(speed: f64) -> CartesianState {
    let frame = FrameId { centre: 10, orientation: 1 };
    let (position, velocity) = (Vector3::x() * AU, Vector3::y() * speed);
    CartesianState { epoch: at(0.0), frame, position, velocity }
}

/// A normal off every body axis, and the body axis perpendicular to it.
fn skew() -> [Vector3<f64>; 2] {
    [Vector3::new(0.6, 0.0, 0.8), Vector3::y()]
}

fn control(target: Target) -> Control {
    Control {
        period: Unit::Second * 1,
        law: Law::Regulator { bandwidth: 0.05, damping: 0.7 },
        target,
        sensors: Sensors { attitude: 0.0, rate: 0.0, bias: Vector3::zeros(), seed: 7, stream: 0 },
        wheels: vec![],
        couples: vec![],
        dump: None,
    }
}

/// A control that never acts: couples about all three axes whose shortest pulse outlasts any hold.
fn inert() -> Control {
    let (x, y, z) = (Vector3::x(), Vector3::y(), Vector3::z());
    let couples = [(y, z), (z, x), (x, y)]
        .map(|(position, force)| Couple { position, force, isp: 200.0, min_on: 1e9 })
        .to_vec();
    Control { couples, ..control(Target::Inertial(UnitQuaternion::identity())) }
}

fn mode(load: f64, pointing: Option<Vector3<f64>>) -> Mode {
    Mode { name: "m".into(), load, data: 0.0, pointing, thrust: true, transmit: true }
}

/// The array on `normal_body` and a 2 MJ battery with the efficiencies `charge` and `discharge`.
fn parts(
    normal_body: Option<Vector3<f64>>,
    [charge, discharge]: [f64; 2],
    modes: Vec<Mode>,
    rules: Vec<Rule>,
) -> Subsystems {
    Subsystems {
        array: Some(Array { area: 2.0, efficiency: 0.3, normal_body }),
        battery: Some(Battery { capacity: 2e6, charge, discharge }),
        storage: None,
        thermal: None,
        modes,
        rules,
    }
}

/// Principal inertia diag(100, 150, 200) kg m^2, so a turn about body z alone stays at its rate; the battery at [`E0`],
/// in mode 0.
fn craft(
    orbit: CartesianState,
    control: Option<Control>,
    (orientation, rate): (UnitQuaternion<f64>, Vector3<f64>),
    subsystems: Subsystems,
) -> Craft {
    let inertia = Matrix3::from_diagonal(&Vector3::new(100.0, 150.0, 200.0));
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 1_000_000 };
    let temperature = subsystems.thermal.map(|_| 290.0);
    let z = SubsystemState { mode: 0, energy: Some(E0), data: None, temperature };
    let held = ControlState { momentum: [0.0; 6], propellant: 1.0, dumping: false };
    let state = SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance: None,
        attitude: Some(Attitude { orientation, rate }),
        subsystems: Some(z),
        control: control.as_ref().map(|_| held),
    };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 750.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: Some(MassProperties::new(inertia, Matrix3::zeros()).expect("physical")),
        subsystems: Some(subsystems),
        control,
    };
    (config, state)
}

fn plan(crafts: Vec<Craft>, end: f64, output: f64, events: Vec<Event>) -> Plan {
    let (config, spacecraft): (Vec<_>, Vec<_>) = crafts.into_iter().unzip();
    let config: Vec<_> =
        (0..).zip(config).map(|(i, c)| SpacecraftConfig { name: format!("s{i}"), ..c }).collect();
    let world = World::new(config.into(), WorldState { spacecraft }).expect("parts match");
    let output = Duration::from_seconds(output);
    Plan { world, end: at(end), output, schedule: Schedule::new(events) }
}

fn scene() -> Vec<Environment> {
    environments(&ephemeris(false), 10, 1)
}

/// What a run of the closed-form craft with `normal_body`, controlled or not, answers.
fn answer(normal_body: Option<Vector3<f64>>, control: Option<Control>) -> Result<(), RunError> {
    let subs = parts(normal_body, [1.0, 1.0], vec![mode(100.0, None)], vec![]);
    let q = (UnitQuaternion::identity(), Vector3::zeros());
    let p = plan(vec![craft(heliocentric(0.0), control, q, subs)], 60.0, 10.0, vec![]);
    let (forces, env): (Forces, _) = (vec![vec![]], scene());
    Run::with_subsystems(p, &forces, &[], &[], &env, None).map(drop)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_body_normal_without_a_control_is_an_invalid_plan() {
    assert_eq!(answer(Some(skew()[0]), Some(inert())), Ok(()), "with a control");
    assert_eq!(answer(None, None), Ok(()), "without a body normal");
    assert_eq!(answer(Some(skew()[0]), None), Err(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_body_normal_that_is_not_a_finite_unit_vector_is_an_invalid_plan() {
    let unit = skew()[0];
    let cases = [
        ("long", unit * (1.0 + 1e-6)),
        ("short", unit * (1.0 - 1e-6)),
        ("zero", Vector3::zeros()),
        ("NaN", Vector3::new(f64::NAN, 0.0, 1.0)),
        ("infinite", Vector3::new(f64::INFINITY, 0.0, 0.0)),
    ];
    for (case, normal) in cases {
        assert_eq!(answer(Some(normal), Some(inert())), Err(RunError::InvalidPlan), "{case}");
    }
}
