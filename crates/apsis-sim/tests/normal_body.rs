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
//! - `subsystem::power` reads the attitude of the row, and of a row without one gives neither a power of the array
//!   nor a rate of the battery.

use approx::{assert_abs_diff_eq, assert_relative_eq};
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{
    Axis, Control, ControlState, Couple, Direction, Law, Sensors, Target, Wheel,
};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Quantity, Rule, SubsystemState, Subsystems,
    Sunlight, Thermal,
};
use apsis_sim::constraint::{Constraint, Level, Limit};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{read, write};
use apsis_sim::subsystem::{Change, Crossing, power};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use std::{env, f64::consts::PI, iter::from_fn, path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
/// IAU 2012 Resolution B2, m.
const AU: f64 = 149_597_870_700.0;
/// The array's power facing the Sun at 1 AU, W.
const P: f64 = 0.6 * 1_361.166_465_408_575_3;
/// The start of every run, ET s.
const T0: f64 = 802_048_000.0;
const ID: SpacecraftId = SpacecraftId(0);
const E0: f64 = 5e5;

type Craft = (SpacecraftConfig, SpacecraftState);
type Forces = Vec<Vec<Box<dyn ForceModel>>>;

fn at(t: f64) -> Epoch {
    Epoch::from_et_seconds(T0) + Duration::from_seconds(t)
}

/// Seconds from the start to `epoch`.
fn since(epoch: Epoch) -> f64 {
    (epoch - at(0.0)).to_seconds()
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

/// The rotation taking the perpendicular unit vectors `b` onto `d`.
fn aim(b: [Vector3<f64>; 2], d: [Vector3<f64>; 2]) -> UnitQuaternion<f64> {
    let basis = |[p, q]: [Vector3<f64>; 2]| Matrix3::from_columns(&[p, q, p.cross(&q)]);
    let turn = basis(d) * basis(b).transpose();
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(turn))
}

fn about_z(angle: f64) -> UnitQuaternion<f64> {
    UnitQuaternion::from_scaled_axis(Vector3::z() * angle)
}

/// A normal off every body axis, and the body axis perpendicular to it.
fn skew() -> [Vector3<f64>; 2] {
    [Vector3::new(0.6, 0.0, 0.8), Vector3::y()]
}

/// The attitude with [`skew`]'s normal `off` rad from the Sun, turned from -x toward +y, its second axis on z.
fn off_sun(off: f64) -> UnitQuaternion<f64> {
    about_z(-off) * aim(skew(), [-Vector3::x(), Vector3::z()])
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

/// Wheels on x, y and z, 0.2 N m, `speed` rad/s at most, holding `target`.
fn wheeled(target: Target, speed: f64) -> Control {
    let wheels = [Vector3::x(), Vector3::y(), Vector3::z()]
        .map(|axis| Wheel { axis, inertia: 0.05, torque: 0.2, speed })
        .to_vec();
    Control { wheels, ..control(target) }
}

/// [`skew`]'s normal on the mode's pointing.
fn on_mode() -> Control {
    let [normal, second] = skew();
    let second = Axis { body: second, to: Direction::Frame(Vector3::z()) };
    wheeled(Target::Mode(normal, second), 628.0)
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

fn rising(level: f64, mode: Option<u16>) -> Rule {
    let name = "level".into();
    Rule { name, quantity: Quantity::Energy, level, rising: true, mode }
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
        phase: Phase::Free,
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
        vehicle: None,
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

/// What a run of a one-craft plan shows: each sample, the pointing error there and every change.
struct Trace {
    rows: Vec<SpacecraftState>,
    errors: Vec<f64>,
    changes: Vec<Change>,
}

/// A run of `p`'s one craft in the closed-form scene.
fn trace(p: &Plan, env: &[Environment]) -> Trace {
    let forces: Forces = vec![vec![]];
    let mut run =
        Run::with_subsystems(p.clone(), &forces, &[], &[], env, None).expect("valid plan");
    let mut got = Trace { rows: vec![], errors: vec![], changes: vec![] };
    while let Some(w) = run.next_sample().expect("propagates") {
        got.rows.push(w.spacecraft[0]);
        got.errors.push(run.held(ID).and_then(|h| h.error).expect("a target"));
        got.changes.extend_from_slice(run.changes());
    }
    got
}

fn energy(s: &SpacecraftState) -> f64 {
    s.subsystems.and_then(|z| z.energy).expect("a battery")
}

/// The array's power `subsystem::power` reads from the row `s`, W.
fn array_power(p: &Plan, env: &Environment, s: &SpacecraftState) -> f64 {
    power(p, ID, env, s).and_then(|x| x.array).expect("a row with an attitude has a power")
}

fn scene() -> Vec<Environment> {
    environments(&ephemeris(false), 10, 1)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_held_body_array_gives_the_cosine_of_its_attitude_to_the_sun_and_never_less_than_zero() {
    // The mode tracks the Sun, which gives a body array nothing. Load 300 W, eta_c 0.9, eta_d 0.8, so E' is
    //   0 deg: 0.9 (816.699879245145 - 300)     =  465.029891320631 W
    //  60 deg: 0.9 (408.349939622573 - 300)     =   97.514945660315 W
    //  90, 120, 180 deg: -300 / 0.8             = -375 W   (a P of `P` cos 120 = -408 W would give -885 W)
    // E(600 s) = 5e5 + 600 E'. `skew`'s normal tells q n from q^-1 n: the latter has cos 0.36 and 0.60 at 0 and 60.
    // E: 1e-6 J (ADR 0050, "Tests"); P is constant, so Simpson is exact and 600 sums of eps/2 x 8e5 J leave 6e-8 J.
    // P at a row: 1e-9 W, the rounding of q and of P (1e-12 relative); behind the array it is 0 exactly.
    let env = scene();
    let cases = [
        (0.0, P, 465.029_891_320_631),
        (60.0, P / 2.0, 97.514_945_660_315),
        (90.0, 0.0, -375.0),
        (120.0, 0.0, -375.0),
        (180.0, 0.0, -375.0),
    ];
    for (degrees, watts, rate) in cases {
        let q = off_sun(f64::to_radians(degrees));
        let subs = parts(Some(skew()[0]), [0.9, 0.8], vec![mode(300.0, None)], vec![]);
        let c = craft(heliocentric(0.0), Some(inert()), (q, Vector3::zeros()), subs);
        let p = plan(vec![c], 600.0, 60.0, vec![]);
        let got = trace(&p, &env);
        assert_eq!(got.rows.len(), 11);
        for s in &got.rows {
            let expected = E0 + rate * since(s.orbit.epoch);
            assert_abs_diff_eq!(energy(s), expected, epsilon = 1e-6);
            let read = array_power(&p, &env[0], s);
            assert_abs_diff_eq!(read, watts, epsilon = 1e-9);
            assert!(read >= 0.0 && (degrees <= 90.0 || read == 0.0), "{degrees}: {read}");
        }
    }
}

/// The normal body x, `from` rad off the Sun at the start and turning at a constant rate to `to` rad off it in 600 s,
/// about z, normal to the Sun line; the control is inert and its target the start's attitude.
fn turning([from, to]: [f64; 2], load: f64, rules: Vec<Rule>) -> (Plan, f64) {
    // Rz(pi - off) x = (-cos off, sin off, 0).
    let q = about_z(PI - from);
    let rate = (from - to) / 600.0;
    let control = Control { target: Target::Inertial(q), ..inert() };
    let subs = parts(Some(Vector3::x()), [1.0, 1.0], vec![mode(load, None)], rules);
    let c = craft(heliocentric(0.0), Some(control), (q, Vector3::z() * rate), subs);
    (plan(vec![c], 600.0, 10.0, vec![]), rate.abs())
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn the_energy_over_a_slew_is_the_integral_of_the_cosine_of_the_actual_attitude() {
    // Off = w t from 0 to 60 deg, w = pi / 1800 rad/s: E(t) = 5e5 + `P` sin(w t) / w - 100 t, so E(600) =
    // 5e5 + 816.699879245145 x 0.866025403784 x 1800 / pi - 6e4. At the target's attitude, 0 deg, P t would give
    // 84 700 J more. The report-only level is E(100.5 s), crossed there alone.
    // E: 1e-6 J; Simpson over substeps of at most 1 s errs by P w^4 h^4 t / 2880 = 2e-9 J. Epoch: 1e-6 s (ADR 0050).
    let env = scene();
    let w = PI / 1800.0;
    let stored = |t: f64| E0 + P * (w * t).sin() / w - 100.0 * t;
    let (p, _) = turning([0.0, PI / 3.0], 100.0, vec![rising(stored(100.5), None)]);
    let got = trace(&p, &env);
    assert_eq!(got.rows.len(), 61);
    for s in &got.rows {
        assert_abs_diff_eq!(energy(s), stored(since(s.orbit.epoch)), epsilon = 1e-6);
    }
    let [change] = got.changes[..] else { panic!("one change: {:?}", got.changes) };
    assert_eq!((change.crossing, change.mode), (Crossing::Rule(0), 0));
    assert_abs_diff_eq!(since(change.epoch), 100.5, epsilon = 1e-6);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn an_array_turned_past_edge_on_during_a_slew_stops_charging() {
    // Off from 0 to 140 deg, no load: E stops at 5e5 + `P` / w at w t = pi / 2, 385.714 s, inside a piece, and stays.
    // 1e-6 J: the kink is cut (ADR 0050, "Notes after the cut"); uncut, its 1 s substep would err by 0.5 J.
    let env = scene();
    let (p, w) = turning([0.0, f64::to_radians(140.0)], 0.0, vec![]);
    for s in &trace(&p, &env).rows {
        let angle = w * since(s.orbit.epoch);
        let expected = E0 + P * angle.min(PI / 2.0).sin() / w;
        assert_abs_diff_eq!(energy(s), expected, epsilon = 1e-6);
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn power_of_a_recorded_row_is_that_of_the_rows_attitude() {
    // The run's own rows of a slew from 0 to 140 deg under 100 W: P = `P` max(0, cos w t), and into the battery, eta 1,
    // P - 100. 1e-6 W: the attitude's integration at 1e-12 a step over 600 steps is within 1e-9 rad, 1e-6 W.
    let env = scene();
    let (p, w) = turning([0.0, f64::to_radians(140.0)], 100.0, vec![]);
    for s in &trace(&p, &env).rows {
        let expected = P * (w * since(s.orbit.epoch)).cos().max(0.0);
        let got = power(&p, ID, &env[0], s).expect("subsystems");
        assert_abs_diff_eq!(got.array.expect("an array"), expected, epsilon = 1e-6);
        assert_abs_diff_eq!(got.battery.expect("a battery"), expected - 100.0, epsilon = 1e-6);
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_recorded_row_without_an_attitude_has_no_power_of_a_body_array() {
    // The first row of a slew, the normal on the Sun: with its attitude `P`; without, neither power can be read, and
    // the Sun-tracking normal's `P` would be a guess.
    let env = scene();
    let (p, _) = turning([0.0, PI / 3.0], 100.0, vec![]);
    let row = trace(&p, &env).rows[0];
    assert_relative_eq!(array_power(&p, &env[0], &row), P, max_relative = 1e-9);
    let got = power(&p, ID, &env[0], &SpacecraftState { attitude: None, ..row });
    assert_eq!(got.and_then(|x| x.array), None);
    assert_eq!(got.and_then(|x| x.battery), None);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn the_least_margin_of_the_energy_is_that_of_the_actual_attitude() {
    // Off from 120 to 0 deg at w = pi / 900 rad/s, load `P` / 2: nothing until 90 deg at 150 s, and E is least where
    // P cos = load, at 60 deg, 300 s: E = 5e5 + `P` (1 - sin 60) / w - 300 `P` / 2. The margin over 1e5 J is that
    // less 1e5, 1e-6 J; E'' = 1.2 W/s there, so its epoch is within 0.1 s by a wide margin.
    let env = scene();
    let (p, w) = turning([2.0 * PI / 3.0, 0.0], P / 2.0, vec![]);
    let forces: Forces = vec![vec![]];
    let level = Level::Subsystem(Quantity::Energy);
    let constraints = [Constraint { spacecraft: ID, limit: Limit::Band(level, 1e5, 3e6) }];
    let mut run = Run::with_subsystems(p, &forces, &[], &[], &env, None).expect("valid plan");
    run.constrain(&constraints).expect("valid constraint");
    while run.next_sample().expect("propagates").is_some() {}
    let (margin, epoch) = run.least()[0].expect("a margin");
    let least = E0 + P * (1.0 - (PI / 3.0).sin()) / w - 150.0 * P;
    assert_abs_diff_eq!(margin, least - 1e5, epsilon = 1e-6);
    assert_abs_diff_eq!(since(epoch), 300.0, epsilon = 0.1);
}

/// A craft at rest whose normal is 60 deg off the Sun and whose control holds it on the Sun, a turn about body y, with
/// its wheel y at `momentum` N m s, limit 200 rad/s, or lost from the start.
fn short_of_target(momentum: f64, lost: bool) -> Plan {
    let target = Target::Inertial(off_sun(0.0));
    let subs = parts(Some(skew()[0]), [1.0, 1.0], vec![mode(100.0, None)], vec![]);
    let q = (off_sun(PI / 3.0), Vector3::zeros());
    let mut c = craft(heliocentric(0.0), Some(wheeled(target, 200.0)), q, subs);
    c.1.control =
        c.1.control.map(|z| ControlState { momentum: [0.0, momentum, 0.0, 0.0, 0.0, 0.0], ..z });
    let failure = Event::Failure(ID, at(0.0), Failure::Wheel(1));
    plan(vec![c], 900.0, 60.0, if lost { vec![failure] } else { vec![] })
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_wheel_that_keeps_the_craft_short_of_its_target_keeps_the_power_short_too() {
    // The error is about frame z, body y, alone: the turn wants +y torque, wheel y slowing from 0 toward negative.
    // Wheel y lost, or already at -200 rad/s (-10 N m s / 0.05 kg m^2),
    // leaves the craft at 60 deg: P = `P` / 2, E = 5e5 + (408.349939622573 - 100) t, 1e-6 J. The target's attitude
    // would give `P`. The same craft with wheel y at rest reaches it: 800 s after a turn of wn 0.05 rad/s, zeta 0.7,
    // the error is under 1e-9 rad and P is `P` to 1e-9 relative.
    let env = scene();
    for (case, momentum, lost) in [("lost", 0.0, true), ("saturated", -10.0, false)] {
        let p = short_of_target(momentum, lost);
        let got = trace(&p, &env);
        for s in &got.rows {
            let expected = E0 + (P / 2.0 - 100.0) * since(s.orbit.epoch);
            assert_abs_diff_eq!(energy(s), expected, epsilon = 1e-6);
            let read = array_power(&p, &env[0], s);
            assert!((read / (P / 2.0) - 1.0).abs() <= 1e-9, "{case}: {read}");
        }
        assert_abs_diff_eq!(got.errors[got.errors.len() - 1], PI / 3.0, epsilon = 1e-9);
    }
    let p = short_of_target(0.0, false);
    let rows = trace(&p, &env).rows;
    assert_relative_eq!(array_power(&p, &env[0], &rows[rows.len() - 1]), P, max_relative = 1e-9);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn the_mode_target_turns_the_body_array_onto_the_sun_where_it_gives_full_power() {
    // The mode's pointing is the Sun (`None`); the normal starts 60 deg off it: P = `P` / 2 = 408.349939622573 W. 800 s
    // and more after a turn of wn 0.05 rad/s, zeta 0.7, the error is under 1e-9 rad: P = `P` to 1e-9 relative, and
    // under 100 W, eta 1, E(900) - E(840) = 60 (816.699879245145 - 100) = 43 001.992 754 709 J, 1e-6 J.
    let env = scene();
    let subs = parts(Some(skew()[0]), [1.0, 1.0], vec![mode(100.0, None)], vec![]);
    let q = (off_sun(PI / 3.0), Vector3::zeros());
    let p = plan(vec![craft(heliocentric(0.0), Some(on_mode()), q, subs)], 900.0, 60.0, vec![]);
    let rows = trace(&p, &env).rows;
    let [first, before, last] = [0, 14, 15].map(|k| rows[k]);
    assert_relative_eq!(array_power(&p, &env[0], &first), P / 2.0, max_relative = 1e-9);
    assert_relative_eq!(array_power(&p, &env[0], &last), P, max_relative = 1e-9);
    assert_abs_diff_eq!(energy(&last) - energy(&before), 43_001.992_754_709, epsilon = 1e-6);
}

/// The crossing time of [`pointed`]'s rule, s, between samples 100 and 101.
const CROSS: f64 = 100.5;

/// A craft settled on the Sun in mode 0 whose level, `P` - 100 W for [`CROSS`] s above [`E0`], puts it in mode 1,
/// whose pointing is 60 deg off the Sun.
fn pointed(events: Vec<Event>) -> Plan {
    // In RTN, with the Sun along -R.
    let away = Vector3::new(-0.5, 0.75_f64.sqrt(), 0.0);
    let modes = vec![mode(100.0, None), mode(100.0, Some(away))];
    let level = rising(E0 + (P - 100.0) * CROSS, Some(1));
    let subs = parts(Some(skew()[0]), [1.0, 1.0], modes, vec![level]);
    // 1 mm/s turns the Sun line 6e-12 rad in 900 s.
    let c = craft(heliocentric(1e-3), Some(on_mode()), (off_sun(0.0), Vector3::zeros()), subs);
    plan(vec![c], 900.0, 1.0, events)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn the_mode_target_turns_the_body_array_and_its_power_follows_the_turn() {
    // Settled on the Sun, P = `P` until the craft turns: E = 5e5 + 716.699879245145 t up to sample 101, which takes
    // mode 1 with the error still 60 deg and no turn made. A power taken at the mode's pointing would halve from
    // 100.5 s. Settled again, P = `P` / 2: E(900) - E(840) = 60 (408.349939622573 - 100) J, 1e-6 J.
    let env = scene();
    let p = pointed(vec![]);
    let got = trace(&p, &env);
    let [change] = got.changes[..] else { panic!("one change: {:?}", got.changes) };
    assert_eq!((change.crossing, change.mode), (Crossing::Rule(0), 1));
    assert_abs_diff_eq!(since(change.epoch), CROSS, epsilon = 1e-6);
    for (k, s) in got.rows.iter().enumerate().take(102) {
        assert_abs_diff_eq!(energy(s), E0 + (P - 100.0) * since(s.orbit.epoch), epsilon = 1e-6);
        assert_relative_eq!(array_power(&p, &env[0], s), P, max_relative = 1e-9);
        let off = if k < 101 { 0.0 } else { PI / 3.0 };
        assert_abs_diff_eq!(got.errors[k], off, epsilon = 1e-9);
    }
    let [before, last] = [840, 900].map(|k| got.rows[k]);
    assert_relative_eq!(array_power(&p, &env[0], &last), P / 2.0, max_relative = 1e-9);
    assert_abs_diff_eq!(energy(&last) - energy(&before), 60.0 * (P / 2.0 - 100.0), epsilon = 1e-6);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_mode_change_does_not_depend_on_the_attitude_after_it() {
    // All three wheels lost at 101 s, the sample that turns, or at 150 s, in the turn: the change at 100.5 s and every
    // sample up to the loss keep their bits.
    let env = scene();
    let base = trace(&pointed(vec![]), &env);
    for (seconds, lost) in [(101.0, 101), (150.0, 150)] {
        let failure = |i| Event::Failure(ID, at(seconds), Failure::Wheel(i));
        let got = trace(&pointed((0..3).map(failure).collect()), &env);
        assert_eq!(format!("{:?}", got.changes), format!("{:?}", base.changes), "{lost}");
        assert_eq!(base.changes.len(), 1);
        let upto = |t: &Trace| format!("{:?}", &t.rows[..=lost]);
        assert_eq!(upto(&got), upto(&base), "{lost}");
        let [turned, other] = [&got, &base].map(|t| energy(&t.rows[900]).to_bits());
        assert_ne!(turned, other, "{lost}: the turns differ");
    }
}

/// A 6878 km circular orbit that starts under the Sun, so it passes through the shadow half a turn on.
fn leo(e: &Ephemeris) -> CartesianState {
    let frame = FrameId::EARTH_J2000;
    let sun = e.state(10, frame, at(0.0)).expect("Sun").position.normalize();
    let side = sun.cross(&Vector3::z()).normalize();
    let r = 6878e3;
    let (position, velocity) = (sun * r, side * (MU / r).sqrt());
    CartesianState { epoch: at(0.0), frame, position, velocity }
}

fn point_mass(n: usize) -> Forces {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

/// Sun-tracking in mode 0 and radial in mode 1, with a thermal node, which feels where the substeps fall.
fn leo_parts(normal_body: Option<Vector3<f64>>, modes: Vec<Mode>, rules: Vec<Rule>) -> Subsystems {
    let thermal =
        Thermal { capacity: 1e4, absorptance: 0.3, emissivity: 0.8, sun_area: 1.0, area: 1.0 };
    Subsystems { thermal: Some(thermal), ..parts(normal_body, [0.9, 0.8], modes, rules) }
}

/// Energy and temperature of each sample of [`tracking_and_rtn_arrays_keep_the_bits_they_had`], as bits.
const PINNED: [[u64; 2]; 11] = [
    [0x411e_8480_0000_0000, 0x4072_2000_0000_0000],
    [0x4124_73f3_4253_80c9, 0x4073_c72c_d4ca_8b79],
    [0x4122_90f5_d1d3_882f, 0x4075_29c4_fe21_fad8],
    [0x4121_0338_b138_7c5f, 0x4075_a699_6f4d_7c07],
    [0x4114_4ad1_6270_f8be, 0x4074_92dd_b7a3_c48a],
    [0x40fa_3cc5_89c3_e2f5, 0x4073_d88c_0d98_65ef],
    [0, 0x4073_5554_a44c_a94c],
    [0x40ff_4bad_aacd_fea0, 0x4073_a0ed_b8e9_dab3],
    [0x4118_1d32_6a23_342b, 0x4074_6feb_f57e_4dc0],
    [0x4123_36e8_0f97_c3e2, 0x4075_2839_c41d_1bec],
    [0x4127_d211_2843_f3da, 0x4076_121c_fb65_b800],
];
/// Its changes: ns after the start, and the mode after each.
const PINNED_CHANGES: [(i128, u16); 4] =
    [(224_776_032_976, 1), (1_495_371_045_711, 0), (3_286_582_256_357, 0), (5_260_629_123_719, 1)];

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn tracking_and_rtn_arrays_keep_the_bits_they_had() {
    // Not a reference value: the run without `normal_body`, pinned from the code before the field
    // existed (main at "open T-0421 to T-0424"), by this scene with the field left out of the `Array`. 6000 s of LEO with both edges of the shadow; the
    // array tracks the Sun until 6e5 J, then lies radial until 4.5e5 J. A controlled craft and one without control
    // read the same: only a body array's subsystems follow the attitude's pieces.
    let e = ephemeris(true);
    let env = environments(&e, 399, 2);
    let modes = vec![mode(300.0, None), mode(500.0, Some(Vector3::x()))];
    let below = Rule { rising: false, ..rising(4.5e5, Some(0)) };
    let subs = leo_parts(None, modes, vec![rising(6e5, Some(1)), below]);
    let start = (about_z(0.5), Vector3::zeros());
    let turned = wheeled(Target::Rtn(UnitQuaternion::identity()), 628.0);
    let crafts =
        vec![craft(leo(&e), Some(turned), start, subs.clone()), craft(leo(&e), None, start, subs)];
    let forces = point_mass(2);
    let p = plan(crafts, 6000.0, 600.0, vec![]);
    let mut run = Run::with_subsystems(p, &forces, &[], &[], &env, None).expect("valid plan");
    let (mut rows, mut changes) = (vec![], [vec![], vec![]]);
    while let Some(w) = run.next_sample().expect("propagates") {
        let read = [0, 1].map(|i| {
            let z = w.spacecraft[i].subsystems.expect("subsystems");
            [z.energy, z.temperature].map(|x| x.expect("a part").to_bits())
        });
        assert_eq!(read[0], read[1], "sample {}", rows.len());
        rows.push(read[0]);
        for c in run.changes() {
            let ns = (c.epoch - at(0.0)).total_nanoseconds();
            changes[c.spacecraft.0 as usize].push((ns, c.mode));
        }
    }
    assert_eq!(rows, PINNED);
    assert_eq!(changes[0], PINNED_CHANGES);
    assert_eq!(changes[1], PINNED_CHANGES);
}

/// A body array in LEO under a noisy control that follows the mode: toward the Sun, then, from 2e4 J of charge on,
/// along the track.
fn noisy(e: &Ephemeris, normal_body: Option<Vector3<f64>>) -> Plan {
    let modes = vec![mode(300.0, None), mode(300.0, Some(Vector3::y()))];
    let subs = leo_parts(normal_body, modes, vec![rising(E0 + 2e4, Some(1))]);
    let mut control = on_mode();
    (control.sensors.attitude, control.sensors.rate) = (1e-5, 1e-6);
    let q = (off_sun(PI / 3.0), Vector3::zeros());
    plan(vec![craft(leo(e), Some(control), q, subs)], 300.0, 7.3, vec![])
}

/// Every sample still to come with the changes delivered beside it, then the final world.
fn drain(mut run: Run) -> Vec<String> {
    let mut all: Vec<_> = from_fn(|| {
        let w = run.next_sample().expect("propagates").map(|w| format!("{w:?}"))?;
        Some(format!("{w} {:?}", run.changes()))
    })
    .collect();
    all.push(format!("{:?}", run.finish().expect("propagates").state()));
    all
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn resume_at_each_sample_and_a_fork_keep_the_bits_of_a_body_array() {
    let e = ephemeris(true);
    let (env, forces, mus) = (environments(&e, 399, 1), point_mass(1), vec![MU]);
    let p = noisy(&e, Some(skew()[0]));
    let start = |p: &Plan, cut| {
        Run::with_subsystems(p.clone(), &forces, &[], &[], &env, cut).expect("valid")
    };
    let mut run = start(&p, None);
    let (mut all, mut cuts) = (vec![], vec![run.checkpoint()]);
    let (mut branch, mut changes) = (None, 0);
    while let Some(w) = run.next_sample().expect("propagates") {
        let w = format!("{w:?}");
        changes += run.changes().len();
        all.push(format!("{w} {:?}", run.changes()));
        cuts.push(run.checkpoint());
        if all.len() == 10 {
            branch = run.fork();
        }
    }
    all.push(format!("{:?}", run.finish().expect("propagates").state()));
    // The change, the turn after it and the array's attitude are all in what is compared.
    assert_eq!(changes, 1);
    assert_ne!(drain(start(&noisy(&e, None), None)), all);
    for (k, cut) in cuts.iter().enumerate() {
        let mut file = vec![];
        write(&mut file, &p, &mus, cut).expect("writes");
        let cut = read(&file[..], &p, &mus).expect("own snapshot reads");
        assert_eq!(drain(start(&p, Some(cut))), all[k..], "resumed at {k}");
    }
    let branch = branch.expect("ten samples delivered");
    assert_eq!(drain(branch.start().expect("starts")), all[10..]);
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
