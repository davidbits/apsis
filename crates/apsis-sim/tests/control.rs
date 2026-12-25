//! The control loop in the run (ADR 0053, "Amendment: the loop", item 3; "item 3" below) against Basilisk
//! (`data/control_bsk.py`), against the run without the control, without the change or before the resume, and the
//! run's refusals. The controller's law is tested by `control_law.rs`, `Propagator::drive` by `control_loop.rs`.
//!
//! Common input (item 4): ET 1e8 s, the Sun-centred J2000 frame (no time scale, no shadow), a point mass of Earth's mu,
//! r 6878 km, v 1.005 circular at 51.6 deg, 750 kg, DOP853 1e-12, the full inertia `I_f`, `Regulator` 0.05, 0.7.

use approx::assert_abs_diff_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{
    Axis, Command, Control, ControlState, Couple, Direction, Dump, Law, Sensors, Target, Wheel,
};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, G0, ImpulsiveManeuver, Thrust, rtn_to_inertial};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{
    Battery, Environment, Failure, Mode, Quantity, Rule, SubsystemState, Subsystems, Sunlight,
};
use apsis_sim::branch::{Branch, predict};
use apsis_sim::random::Draws;
use apsis_sim::run::{Held, Plan, Run, RunCheckpoint, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{read, write};
use apsis_sim::world::{
    Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldError, WorldState,
};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3, Vector6};
use std::num::NonZeroUsize;
use std::{env, iter::from_fn, path::Path, sync::Arc, sync::atomic::AtomicBool};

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

/// C6: couples of 1 N m about x, -x, y, -y, z and -z.
fn couples() -> Vec<Couple> {
    let (x, y, z) = (Vector3::x(), Vector3::y(), Vector3::z());
    let pairs = [(y, z), (z, y), (z, x), (x, z), (x, y), (y, x)];
    pairs
        .map(|(position, f)| Couple { position, force: f / 2.0, isp: 200.0, min_on: 0.02 })
        .to_vec()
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

fn thrusters() -> Control {
    let target = Target::Inertial(UnitQuaternion::identity());
    Control { couples: couples(), ..control(1000, target) }
}

/// 30 deg about (1, 1, 1) from the RTN axes.
fn off_rtn() -> UnitQuaternion<f64> {
    let rtn = rtn_to_inertial(&orbit()).expect("a plane");
    let rtn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(rtn));
    let e = nalgebra::Unit::new_normalize(Vector3::repeat(1.0));
    rtn * UnitQuaternion::from_axis_angle(&e, 30.0_f64.to_radians())
}

fn about_z() -> UnitQuaternion<f64> {
    UnitQuaternion::from_scaled_axis(Vector3::z() * 0.1)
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
        vehicle: None,
    };
    let state = SpacecraftState {
        orbit: orbit(),
        propellant_mass: 50.0,
        covariance: None,
        attitude: Some(Attitude { orientation, rate: Vector3::zeros() }),
        subsystems: None,
        control: Some(ControlState { momentum, propellant: 1.0, dumping: false }),
        phase: Phase::Free,
    };
    (config, state)
}

/// `craft` with its control and that control's state removed.
fn uncontrolled((config, state): Craft) -> Craft {
    let config = SpacecraftConfig { control: None, ..config };
    (config, SpacecraftState { control: None, ..state })
}

/// Every actuator, noisy sensors and momentum dumping.
fn noisy() -> Craft {
    let mut c = Control { couples: couples(), ..wheeled(0.2) };
    (c.sensors.attitude, c.sensors.rate) = (1e-5, 1e-6);
    c.dump = Some(Dump { above: 0.12, below: 0.05, gain: 0.05 });
    let off = UnitQuaternion::from_scaled_axis(Vector3::new(0.3, -0.2, 0.4));
    craft(c, off, H0)
}

fn plan(crafts: Vec<Craft>, end: f64, output: Duration, events: Vec<Event>) -> Plan {
    let (config, spacecraft): (Vec<_>, Vec<_>) = crafts.into_iter().unzip();
    let world = World::new(config.into(), WorldState { spacecraft }).expect("parts match");
    Plan { world, end: at(end), output, schedule: Schedule::new(events) }
}

fn start<'a>(p: &Plan, f: &'a Forces, e: &'a [Environment]) -> Run<'a> {
    Run::with_subsystems(p.clone(), f, &[], &[], e, None).expect("valid plan")
}

fn advance(run: &mut Run, n: usize) {
    (0..n).for_each(|_| {
        run.next_sample().expect("propagates");
    });
}

/// Every sample still to come, then the final world.
fn drain(mut run: Run) -> Vec<String> {
    let samples = from_fn(|| run.next_sample().expect("propagates").cloned());
    let mut all: Vec<_> = samples.map(|w| format!("{w:?}")).collect();
    all.push(format!("{:?}", run.finish().expect("propagates").state()));
    all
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

/// A body-axes or orbit-axes burn and an impulse, off the 0.5 s grid, and a wheel lost between them.
fn events(axes: Axes) -> Vec<Event> {
    let thrust = Thrust { force: [1.0, 2.0, 30.0].into(), isp: 300.0, axes };
    let burn = FiniteBurn { start: at(17.3), duration: Duration::from_seconds(11.1), thrust };
    vec![Event::Burn(ID, burn), Event::Failure(ID, at(22.2), Failure::Wheel(0)), impulse(38.7)]
}

fn impulse(s: f64) -> Event {
    let delta_v = Vector3::x();
    Event::Maneuver(ID, ImpulsiveManeuver { epoch: at(s), delta_v, axes: Axes::Inertial })
}

/// [`noisy`] for 60 s, sampled every 1.7 s, so mostly between its samples.
fn noisy_plan(craft: Craft, events: Vec<Event>) -> Plan {
    plan(vec![craft], 60.0, Unit::Millisecond * 1700, events)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn orbit_is_untouched() {
    // No body axes, so the segments are split: the control changes the attitude and no bit of the orbit.
    let events = vec![events(Axes::Rtn)[0], impulse(38.7)];
    let orbits = |craft: Craft| {
        let p = plan(vec![craft], 300.0, Unit::Millisecond * 1700, events.clone());
        let (f, e) = (forces(1), environments(1));
        let mut run = start(&p, &f, &e);
        let mut all: Vec<_> =
            from_fn(|| run.next_sample().expect("propagates").map(|w| w.spacecraft[0])).collect();
        all.push(run.finish().expect("propagates").state().spacecraft[0]);
        let orbits: Vec<_> =
            all.iter().map(|s| format!("{:?}", (s.orbit, s.propellant_mass))).collect();
        (orbits, all.last().expect("final").attitude)
    };
    let (with, turned) = orbits(noisy());
    let (without, free) = orbits(uncontrolled(noisy()));
    assert_eq!(with, without);
    assert_ne!(turned, free);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn samples_run_on_across_segments() {
    // Item 3: t_k is k periods from the plan's start whatever the segments, and a sample on the output epoch is taken
    // before the output (samples 0, 5, 10 ... fall on the grid). Between samples a wheel holds h_i + u_i (t - t_k), and
    // the tank and dumping are the sample's; 1e-12 N m s is rounding.
    let got = holds(&noisy_plan(noisy(), events(Axes::Body)));
    assert_eq!(got.len(), 36);
    for (n, (s, held)) in (0_u64..).zip(&got) {
        assert_eq!(held.next, n * 1_700_000_000 / 500_000_000 + 1, "output {n}");
        let since = (s.orbit.epoch - at(0.0)).to_seconds() - (held.next - 1) as f64 * 0.5;
        let h = Vector6::from(held.state.momentum) + Vector6::from(held.command.torque) * since;
        let z = s.control.expect("controlled");
        assert_abs_diff_eq!(Vector6::from(z.momentum), h, epsilon = 1e-12);
        assert_eq!((z.propellant, z.dumping), (held.state.propellant, held.state.dumping));
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn resume_at_each_sample() {
    let p = noisy_plan(noisy(), events(Axes::Body));
    let (f, e, mus) = (forces(1), environments(1), vec![MU]);
    let mut run = start(&p, &f, &e);
    let (mut all, mut cuts) = (vec![], vec![run.checkpoint()]);
    while let Some(w) = run.next_sample().expect("propagates") {
        all.push(format!("{w:?}"));
        cuts.push(run.checkpoint());
    }
    all.push(format!("{:?}", run.finish().expect("propagates").state()));
    for (k, cut) in cuts.iter().enumerate() {
        let mut file = vec![];
        write(&mut file, &p, &mus, cut).expect("writes");
        let cut = read(&file[..], &p, &mus).expect("own snapshot reads");
        let resumed = Run::with_subsystems(p.clone(), &f, &[], &[], &e, Some(cut));
        assert_eq!(drain(resumed.expect("valid checkpoint")), all[k..], "resumed at {k}");
    }
    // The noise reaches the run, so equality above is of the same draws.
    let mut quiet = noisy();
    let sensors = &mut quiet.0.control.as_mut().expect("controlled").sensors;
    (sensors.attitude, sensors.rate) = (0.0, 0.0);
    assert_ne!(drain(start(&noisy_plan(quiet, events(Axes::Body)), &f, &e)), all);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn the_noise_is_the_craft_and_samples_draws() {
    // A damper on a noisy rate alone, wheels within their limits: u = g J' w_m = 0.1 (I_f - S) (w + sigma z_4..6), the
    // true w read at the sample and z of (seed 7, stream 3, the craft's id, k).
    let mut c = Control { law: Law::Damper { gain: 0.1 }, ..wheeled(0.2) };
    (c.sensors.rate, c.sensors.stream) = (1e-3, 3);
    let crafts = vec![craft(c.clone(), about_z(), [0.0; 6]), craft(c, about_z(), [0.0; 6])];
    let (f, e) = (forces(2), environments(2));
    let mut run = start(&plan(crafts, 5.0, Unit::Millisecond * 500, vec![]), &f, &e);
    let spun = inertia() - Matrix3::identity() * 0.05;
    for k in 0..=10 {
        let w = run.next_sample().expect("propagates").expect("sample").clone();
        for (i, s) in (0..).zip(&w.spacecraft) {
            let z = Draws::sensor(7, 3, SpacecraftId(i), k);
            let w_m =
                s.attitude.expect("attitude").rate + 1e-3 * Vector3::from_column_slice(&z[3..]);
            let torque = run.held(SpacecraftId(i)).expect("holds").command.torque;
            let got = Vector3::from_column_slice(&torque[..3]);
            assert_abs_diff_eq!(got, 0.1 * spun * w_m, epsilon = 1e-12);
        }
    }
}

/// The fork after ten samples (15.3 s) of `run`.
fn forked<'a>(run: &mut Run<'a>) -> Branch<'a> {
    advance(run, 10);
    run.fork().expect("a sample was delivered")
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn fork() {
    let (f, e) = (forces(1), environments(1));
    let mut run = start(&noisy_plan(noisy(), events(Axes::Body)), &f, &e);
    let branch = forked(&mut run);
    let mut changed = branch.clone();
    let failure = Event::Failure(ID, at(40.2), Failure::Wheel(1));
    changed.schedule(failure).expect("after the fork");
    let rest = drain(run);
    assert_eq!(drain(branch.start().expect("starts")), rest);
    // Samples 10 to 23, up to 39.1 s, are before the failure and cannot see it.
    let changed = drain(changed.start().expect("starts"));
    assert_eq!(changed[..14], rest[..14]);
    assert_ne!(changed.last(), rest.last());
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn one_or_eight_threads() {
    let (f, e) = (forces(1), environments(1));
    let mut run = start(&noisy_plan(noisy(), events(Axes::Body)), &f, &e);
    let base = forked(&mut run);
    let cancel = AtomicBool::new(false);
    let outcomes = |threads| {
        let branch = |k: usize| {
            let mut b = base.clone();
            b.schedule(impulse(20.15 + k as f64))?;
            Ok(b)
        };
        let threads = NonZeroUsize::new(threads).expect("positive");
        let done = predict(threads, 8, &cancel, branch, |_, run| Ok(drain(run)));
        done.into_iter().collect::<Result<Vec<_>, RunError>>().expect("every branch runs")
    };
    let one = outcomes(1);
    assert_eq!(outcomes(8), one);
    assert_ne!(one[0], one[1]);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn failed_wheel() {
    // Sample 7 is at 3.5 s. A failure then is out from sample 7: h_0 stays what it was there. One 1 ns later is out from
    // sample 8, after a whole hold at sample 7's torque.
    let holds = |events| {
        let craft = craft(wheeled(0.2), off_rtn(), H0);
        holds(&plan(vec![craft], 6.0, Unit::Millisecond * 500, events))
    };
    let base = holds(vec![]);
    for (late, out) in [(0, 7), (1, 8)] {
        let epoch = at(3.5) + Unit::Nanosecond * late;
        let got = holds(vec![Event::Failure(ID, epoch, Failure::Wheel(0))]);
        let states = |h: &[(SpacecraftState, Held)]| {
            h[..=out].iter().map(|s| format!("{:?}", s.0)).collect::<Vec<_>>()
        };
        assert_eq!(states(&got), states(&base), "{late} ns");
        let h = |s: &(SpacecraftState, Held), i: usize| momentum(&s.0)[i].to_bits();
        assert!(got[out..].iter().all(|s| h(s, 0) == h(&base[out], 0)), "{late} ns");
        assert_ne!(h(&base[out + 1], 0), h(&base[out], 0), "the wheel was turning up or down");
        assert_ne!(h(&got[12], 1), h(&got[out], 1), "the others still work");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn failed_couple() {
    // Couple 5 (-z) alone turns back 0.1 rad about z. Sample 3 is at 3 s; bit 8 + j of `out` is couple j.
    let pulses = |events| {
        let craft = craft(thrusters(), about_z(), [0.0; 6]);
        let held = holds(&plan(vec![craft], 8.0, Unit::Second * 1, events));
        held.iter().map(|h| h.1.command.on[5]).collect::<Vec<_>>()
    };
    let base = pulses(vec![]);
    assert!(base[3] > 0.0 && base[4] > 0.0);
    for (late, out) in [(0, 3), (1, 4)] {
        let epoch = at(3.0) + Unit::Nanosecond * late;
        let got = pulses(vec![Event::Failure(ID, epoch, Failure::Couple(5))]);
        assert_eq!(got[..out], base[..out], "{late} ns");
        assert_eq!(got[out..], vec![0.0; 9 - out], "{late} ns");
    }
}

/// The pointing errors at the samples, every 0.5 s for 6 s, of `p`'s one craft.
fn errors(craft: Craft, events: Vec<Event>) -> Vec<f64> {
    let p = plan(vec![craft], 6.0, Unit::Millisecond * 500, events);
    holds(&p).iter().map(|h| h.1.error.expect("a target")).collect()
}

/// Wheels holding the array normal, body z, on the mode's pointing: radial in mode 0, transverse in mode 1. The load
/// takes the 1000 J battery to 680 J at 3.2 s.
fn moded(rules: Vec<Rule>) -> Craft {
    let secondary = Axis { body: Vector3::x(), to: Direction::Frame(Vector3::z()) };
    let target = Target::Mode(Vector3::z(), secondary);
    let (mut config, mut state) = craft(Control { target, ..wheeled(0.2) }, about_z(), [0.0; 6]);
    let mode = |pointing| Mode {
        name: "m".into(),
        load: 100.0,
        data: 0.0,
        pointing: Some(pointing),
        thrust: true,
        transmit: true,
    };
    config.subsystems = Some(Subsystems {
        array: None,
        battery: Some(Battery { capacity: 2000.0, charge: 1.0, discharge: 1.0 }),
        storage: None,
        thermal: None,
        modes: vec![mode(Vector3::x()), mode(Vector3::y())],
        rules,
    });
    state.subsystems =
        Some(SubsystemState { mode: 0, energy: Some(1000.0), data: None, temperature: None });
    (config, state)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn mode_at_a_sample() {
    // Sample 7 is at 3.5 s and takes the mode set at or before it: by a command there, not by one 1 ns later, and by a
    // rule crossed at 3.2 s, inside the first orbit step, whose later samples must already know it.
    let rule = Rule {
        name: "low".into(),
        quantity: Quantity::Energy,
        level: 680.0,
        rising: false,
        mode: Some(1),
    };
    let base = errors(moded(vec![]), vec![]);
    let command = |late: i64| vec![Event::Command(ID, at(3.5) + Unit::Nanosecond * late, 1)];
    let cases = [
        ("command on the sample", vec![], command(0), 7),
        ("command 1 ns later", vec![], command(1), 8),
        ("rule", vec![rule], vec![], 7),
    ];
    for (case, rules, events, first) in cases {
        let got = errors(moded(rules), events);
        assert_eq!(got[..first], base[..first], "{case}");
        assert!((got[first] - base[first]).abs() > 1e-3, "{case}: {got:?} {base:?}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_sample_sees_the_impulse_at_its_epoch() {
    // Item 3's order at one epoch: 1000 m/s out of the plane at 3.5 s turns the RTN axes 0.13 rad about the radius, and
    // sample 7 sees them turned; 1 ns later it does not. 1e-9 rad is the rounding of an orbit step cut at the impulse.
    let i = 51.6_f64.to_radians();
    let delta_v = 1000.0 * Vector3::new(0.0, -i.sin(), i.cos());
    let craft = || craft(wheeled(0.2), off_rtn(), H0);
    let base = errors(craft(), vec![]);
    for (late, first) in [(0, 7), (1, 8)] {
        let epoch = at(3.5) + Unit::Nanosecond * late;
        let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
        let got = errors(craft(), vec![Event::Maneuver(ID, m)]);
        assert_abs_diff_eq!(got[..first], base[..first], epsilon = 1e-9);
        assert!((got[first] - base[first]).abs() > 1e-3, "{late} ns: {got:?} {base:?}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn pulse_across_a_segment() {
    // At rest, 0.1 rad about z: tau = -2 wn^2 I_f (0, 0, sin 0.05), so only couple 5 (-z) reaches `min_on`, for
    // 2 x 0.05^2 x 200 sin 0.05 = 0.049979169 s. An impulse in the middle of that pulse ends the segment; the pulse goes on.
    let pulse = Unit::Nanosecond * 49_979_169;
    let end = |events| {
        let craft = craft(thrusters(), about_z(), [0.0; 6]);
        let got = holds(&plan(vec![craft], 0.1, pulse, events));
        let mut on = [0.0; 12];
        on[5] = 0.049_979_169;
        assert_eq!(got[0].1.command.on, on);
        let s = got[1].0;
        (s.attitude.expect("attitude").rate, s.orbit.velocity)
    };
    let (w, v) = end(vec![]);
    let (w_cut, v_cut) = end(vec![impulse(0.025)]);
    assert_abs_diff_eq!((v_cut - v).norm(), 1.0, epsilon = 0.1);
    assert_abs_diff_eq!(w_cut, w, epsilon = 1e-14);
    // The couple's 1 N m about -z for the whole pulse; the gravity gradient's 1.9e-4 N m adds at most 1e-7 rad/s.
    let kick = inertia().try_inverse().expect("invertible") * -Vector3::z() * 0.049_979_169;
    assert_abs_diff_eq!(w, kick, epsilon = 2e-7);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn propellant() {
    // Each couple burns 2 |F| / (Isp g0) = 1 N / (200 s x 9.80665 m/s^2) kg/s while on; the sample at k has paid for its
    // own pulses. 1e-12 kg is item 4's bound.
    let craft = craft(thrusters(), about_z(), [0.0; 6]);
    let got = holds(&plan(vec![craft], 100.0, Unit::Second * 1, vec![]));
    let mut used = 0.0;
    for (s, held) in &got {
        used += held.command.on.iter().sum::<f64>() / (200.0 * G0);
        assert_abs_diff_eq!(s.control.expect("controlled").propellant, 1.0 - used, epsilon = 1e-12);
    }
    assert!(got.len() == 101 && used > 5e-5, "{used}");
}

/// The craft the refusals change: W3 and C6.
fn accepted() -> Craft {
    craft(Control { couples: couples(), ..wheeled(0.2) }, off_rtn(), H0)
}

/// What a run of `crafts` with `events`, each with an environment, answers.
fn answer(crafts: Vec<Craft>, events: Vec<Event>) -> Result<(), RunError> {
    let n = crafts.len();
    let (f, e) = (forces(n), environments(n));
    let p = plan(crafts, 60.0, Unit::Second * 1, events);
    Run::with_subsystems(p, &f, &[], &[], &e, None).map(drop)
}

/// What resuming `p`, a 1-craft plan, from the start with `world` as its control state and `held` answers. The
/// checkpoint is otherwise the uncontrolled run's.
fn resumed(p: &Plan, world: Option<ControlState>, held: Option<Held>) -> Result<(), RunError> {
    let (f, e) = (forces(1), environments(1));
    let (config, state) = (p.world.config()[0].clone(), p.world.state().spacecraft[0]);
    let bare = plan(vec![uncontrolled((config, state))], 60.0, p.output, vec![]);
    let mut cut: RunCheckpoint = start(&bare, &f, &e).checkpoint();
    cut.world.spacecraft[0].control = world;
    cut.spacecraft[0].control = held;
    Run::with_subsystems(p.clone(), &f, &[], &[], &e, Some(cut)).map(drop)
}

/// The hold before sample `next`, with no command yet.
fn held(next: u64) -> Held {
    let command = Command { torque: [0.0; 6], on: [0.0; 12] };
    let state = accepted().1.control.expect("controlled");
    Held { next, command, state, error: None }
}

fn accepted_plan(period: Duration, end: f64) -> Plan {
    let mut craft = accepted();
    craft.0.control.as_mut().expect("controlled").period = period;
    plan(vec![craft], end, Unit::Second * 1, vec![])
}

fn failure(f: Failure) -> Vec<Event> {
    vec![Event::Failure(ID, at(10.0), f)]
}

/// `n` craft, the last one controlled.
fn fleet(n: usize) -> Vec<Craft> {
    let mut crafts = vec![uncontrolled(accepted()); n - 1];
    crafts.push(accepted());
    crafts
}

/// Each refusal below changes one of these, so without this row they would hold of a run that refused everything.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn the_plans_the_refusals_change_are_accepted() {
    assert_eq!(answer(vec![accepted()], vec![]), Ok(()));
    for f in [Failure::Wheel(2), Failure::Couple(5)] {
        assert_eq!(answer(vec![accepted()], failure(f)), Ok(()), "{f:?}");
    }
    assert_eq!(answer(vec![moded(vec![])], failure(Failure::Wheel(0))), Ok(()), "with subsystems");
    assert_eq!(answer(fleet(4095), vec![]), Ok(()), "id 4094");
    for period in [Unit::Millisecond * 500, Unit::Nanosecond * 1] {
        let p = accepted_plan(period, 60.0);
        assert_eq!(resumed(&p, accepted().1.control, Some(held(0))), Ok(()), "{period}");
    }
}

#[test]
fn a_control_needs_mass_properties_and_its_state() {
    let (config, state) = accepted();
    let bare = SpacecraftState { attitude: None, ..state };
    let cases = [
        ("no mass properties", SpacecraftConfig { mass_properties: None, ..config.clone() }, bare),
        ("no state", config.clone(), SpacecraftState { control: None, ..state }),
        ("no control", SpacecraftConfig { control: None, ..config }, state),
    ];
    for (case, config, state) in cases {
        let world = World::new([config].into(), WorldState { spacecraft: vec![state] });
        assert_eq!(world.err(), Some(WorldError::Control), "{case}");
    }
}

type Change = fn(&mut Control, &mut ControlState);

/// Each change to the accepted craft makes its run an invalid plan.
fn refuses(cases: &[(&str, Change)]) {
    for (case, change) in cases {
        let (mut config, mut state) = accepted();
        let control = config.control.as_mut().expect("controlled");
        change(control, state.control.as_mut().expect("controlled"));
        assert_eq!(answer(vec![(config, state)], vec![]), Err(RunError::InvalidPlan), "{case}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_control_the_controller_refuses_is_an_invalid_plan() {
    refuses(&[
        ("Value", |c, _| c.period = Duration::ZERO),
        ("Axis", |c, _| c.wheels[0].axis *= 1.0 + 2e-9),
        ("Span", |c, _| {
            c.wheels.truncate(2);
            c.couples.clear();
        }),
        ("Gains", |c, _| c.law = Law::Regulator { bandwidth: 1.5, damping: 0.7 }),
    ]);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_control_state_out_of_range_is_refused() {
    refuses(&[
        ("momentum NaN", |_, s| s.momentum[0] = f64::NAN),
        ("momentum infinite", |_, s| s.momentum[2] = f64::INFINITY),
        ("momentum past the wheels", |_, s| s.momentum[3] = 1e-9),
        ("propellant negative", |_, s| s.propellant = -1e-9),
        ("propellant NaN", |_, s| s.propellant = f64::NAN),
        ("propellant infinite", |_, s| s.propellant = f64::INFINITY),
    ]);
}

type Spoil = fn(&mut ControlState);

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_resumed_control_state_out_of_range_is_refused() {
    let cases: [(&str, Spoil); 3] = [
        ("momentum NaN", |s| s.momentum[0] = f64::NAN),
        ("momentum past the wheels", |s| s.momentum[3] = 1e-9),
        ("propellant negative", |s| s.propellant = -1e-9),
    ];
    let p = accepted_plan(Unit::Millisecond * 500, 60.0);
    for (case, change) in cases {
        let (good, mut bad) = (held(0), held(0));
        change(&mut bad.state);
        let got = resumed(&p, Some(good.state), Some(bad));
        assert_eq!(got, Err(RunError::InvalidPlan), "{case} in the hold");
        let got = resumed(&p, Some(bad.state), Some(good));
        assert_eq!(got, Err(RunError::InvalidPlan), "{case} in the world");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_controlled_craft_without_an_environment_is_refused() {
    let (p, f) = (accepted_plan(Unit::Millisecond * 500, 60.0), forces(1));
    assert_eq!(Run::new(p, &f, &[], &[]).err(), Some(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_failure_of_an_actuator_the_craft_lacks_is_refused() {
    let mut no_couples = accepted();
    no_couples.0.control.as_mut().expect("controlled").couples.clear();
    let both = moded(vec![]);
    let cases = [
        ("wheel 3 of 3", accepted(), Failure::Wheel(3)),
        ("couple 6 of 6", accepted(), Failure::Couple(6)),
        ("couple 0 of none", no_couples, Failure::Couple(0)),
        ("wheel, no control", uncontrolled(accepted()), Failure::Wheel(0)),
        ("couple, no control", uncontrolled(accepted()), Failure::Couple(0)),
        ("wheel, subsystems alone", uncontrolled(both.clone()), Failure::Wheel(0)),
        ("wheel 3 of 3, subsystems", both.clone(), Failure::Wheel(3)),
        ("couple 0 of none, subsystems", both, Failure::Couple(0)),
    ];
    for (case, craft, f) in cases {
        assert_eq!(answer(vec![craft], failure(f)), Err(RunError::InvalidPlan), "{case}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_controlled_craft_without_subsystems_takes_no_other_act() {
    let command = vec![Event::Command(ID, at(10.0), 0)];
    for events in [command, failure(Failure::Thruster), failure(Failure::Transmitter)] {
        let got = answer(vec![accepted()], events.clone());
        assert_eq!(got, Err(RunError::InvalidPlan), "{events:?}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_resumed_hold_without_a_control_is_refused() {
    let (config, state) = uncontrolled(accepted());
    let p = plan(vec![(config, state)], 60.0, Unit::Second * 1, vec![]);
    assert_eq!(resumed(&p, None, Some(held(0))), Err(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_resumed_control_without_its_hold_is_refused() {
    let p = accepted_plan(Unit::Millisecond * 500, 60.0);
    assert_eq!(resumed(&p, accepted().1.control, None), Err(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_controlled_craft_past_id_4094_is_refused() {
    // `Draws::sensor` shares words from id 4095 on.
    assert_eq!(answer(fleet(4096), vec![]), Err(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_sample_index_past_2_51_is_refused() {
    // `Draws::sensor` shares words from k = 2^51 on. At T 1 ns, 30 days hold 2.6e15 samples, more than 2^51 = 2.25e15,
    // and the resumed hold's next draw is index 2^51.
    let p = accepted_plan(Unit::Nanosecond * 1, 30.0 * 86_400.0);
    let got = resumed(&p, accepted().1.control, Some(held(1 << 51)));
    assert_eq!(got, Err(RunError::InvalidPlan));
}
