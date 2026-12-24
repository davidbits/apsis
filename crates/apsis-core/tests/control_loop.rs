//! The control loop in the propagator (ADR 0053, "Amendment: the loop", item 4). Reference numbers:
//! `data/control_loop.py`. Bounds are the amendment's: D derived there, M measured on its prototype.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::*;
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, Thrust};
use apsis_core::propagator::{
    Checkpoint, EventFunction, Integrator, Method, PropagationError as E, Propagator, RawAttitude,
};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3, Vector6};
use std::{env, path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
/// The segment epoch, ET s.
const T0: f64 = 1e8;
/// Sun-centred J2000 axes: dTT/dET = 1, so the reference needs no time scale.
const SUN: FrameId = FrameId { centre: 10, orientation: 1 };
type Forces = Vec<Box<dyn ForceModel>>;

/// Point-mass gravity without its gradient torque.
struct Orbit;

impl ForceModel for Orbit {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        PointMass { mu: MU }.accelerate(s, t, y, a);
    }
}

fn orbit() -> Forces {
    vec![Box::new(Orbit)]
}

fn diag(x: f64, y: f64, z: f64) -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(x, y, z))
}

/// `I_f`, kg m^2.
fn full() -> Matrix3<f64> {
    Matrix3::new(100.0, 3.0, -2.0, 3.0, 150.0, 4.0, -2.0, 4.0, 200.0)
}

fn mass(inertia: Matrix3<f64>) -> MassProperties {
    MassProperties::new(inertia, Matrix3::zeros()).expect("physical")
}

fn segment(frame: FrameId, inertia: Matrix3<f64>, thrust: Option<Thrust>) -> Segment {
    Segment {
        epoch: Epoch::from_et_seconds(T0),
        frame,
        mass: 750.0,
        thrust,
        drag: None,
        radiation: None,
        inertia: Some(mass(inertia).at(0.0)),
        flight: None,
    }
}

/// Without thrust, and joint under a thrust of `force` N in body axes.
fn both(force: [f64; 3], isp: f64) -> [Option<Thrust>; 2] {
    [None, Some(Thrust { force: force.into(), isp, axes: Axes::Body })]
}

fn dop(tol: f64) -> Integrator {
    Integrator { method: Method::Dop853 { rtol: tol, atol: tol }, max_steps: 100_000 }
}

/// r = 6878e3 m on x, v = 1.005 circular at 51.6 deg, with attitude `q` and body rate `w`, rad/s.
fn start(q: UnitQuaternion<f64>, w: Vector3<f64>) -> Checkpoint {
    let (r, i) = (6878e3, 51.6_f64.to_radians());
    let v = (MU / r).sqrt() * 1.005;
    let y = Vector6::new(r, 0.0, 0.0, 0.0, v * i.cos(), v * i.sin());
    let attitude = RawAttitude { q: q.into_inner(), rate: w, h: 0.0 };
    Checkpoint { t: 0.0, y, h: 0.0, phi: None, attitude: Some(attitude) }
}

fn restore<'a>(
    forces: &'a [Box<dyn ForceModel>],
    segment: &Segment,
    integrator: Integrator,
    end: f64,
    at: &Checkpoint,
) -> Propagator<'a> {
    Propagator::restore(*segment, forces, &integrator, end, *at).expect("valid")
}

fn now(p: &Propagator) -> (f64, Attitude) {
    p.heading().expect("an attitude")
}

fn about_z(angle: f64) -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), angle)
}

/// The rows of `case` as [k, t, values..].
fn reference(case: &str) -> Vec<Vec<f64>> {
    let rows = include_str!("data/control_loop.csv").lines();
    let rows = rows.filter_map(|l| l.strip_prefix(case)?.strip_prefix(','));
    let parse = |l: &str| l.split(',').map(|x| x.parse().expect("number")).collect();
    let rows: Vec<Vec<f64>> = rows.map(parse).collect();
    assert!(!rows.is_empty(), "no rows of {case}");
    rows
}

fn controller(inertia: Matrix3<f64>, control: Control) -> Controller {
    let var = |n: &str| env::var(format!("APSIS_DATASET_{n}")).expect("run through the gate");
    let (gm, pck) = (var("GM_DE440"), var("PCK00011"));
    let ephemeris = Ephemeris::load(&[], Path::new(&gm), Path::new(&pck)).expect("kernels");
    Controller::new(Arc::new(ephemeris), control, &mass(inertia)).expect("valid")
}

/// `Regulator` 0.05, 0.7, noiseless, without actuators; the sample period in ms.
fn control(period: i64, target: Target) -> Control {
    Control {
        period: Duration::from_seconds(period as f64 / 1e3),
        law: Law::Regulator { bandwidth: 0.05, damping: 0.7 },
        target,
        sensors: Sensors { attitude: 0.0, rate: 0.0, bias: Vector3::zeros(), seed: 0, stream: 0 },
        wheels: vec![],
        couples: vec![],
        dump: None,
    }
}

/// W3.
fn wheels() -> Vec<Wheel> {
    let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
    axes.map(|axis| Wheel { axis, inertia: 0.05, torque: 0.2, speed: 628.0 }).to_vec()
}

/// C6, d = +x, -x, +y, -y, +z, -z, 1 N m each.
fn couples() -> Vec<Couple> {
    let [x, y, z] = [Vector3::x(), Vector3::y(), Vector3::z()];
    [(y, z), (z, y), (z, x), (x, z), (x, y), (y, x)]
        .map(|(position, f)| Couple { position, force: f / 2.0, isp: 200.0, min_on: 0.02 })
        .to_vec()
}

/// What the caller carries: the next sample's k, the command in force and the state at its sample.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Hold {
    next: u32,
    command: Command,
    state: ControlState,
}

/// Wheels at `h` N m s and 1 kg of couple propellant, before the first sample.
fn hold(h: [f64; 3]) -> Hold {
    let momentum = [h[0], h[1], h[2], 0.0, 0.0, 0.0];
    let state = ControlState { momentum, propellant: 1.0, dumping: false };
    Hold { next: 0, command: Command { torque: [0.0; 6], on: [0.0; 12] }, state }
}

/// The amendment's caller (item 1) over one segment.
struct Flight<'a> {
    controller: &'a Controller,
    segment: Segment,
    /// Sample period, ms.
    period: i64,
    noisy: bool,
    p: Propagator<'a>,
    hold: Hold,
    /// Whether the attitude is at the orbit's time.
    level: bool,
}

impl Flight<'_> {
    fn at(&self, k: u32) -> f64 {
        f64::from(k) * self.period as f64 / 1e3
    }

    fn sample(&mut self) {
        let (t, truth) = now(&self.p);
        if self.at(self.hold.next) > t {
            return;
        }
        let y = if self.level { self.p.checkpoint().y } else { self.p.interpolate(t).expect("y") };
        let k = f64::from(self.hold.next);
        let z = std::array::from_fn(|i| {
            let n = if self.noisy { 2f64.sqrt() } else { 0.0 };
            n * (12.9898 * (6.0 * k + i as f64)).sin()
        });
        let at = Sample {
            segment: &self.segment,
            t,
            y: &y,
            truth: &truth,
            mode: None,
            z: &z,
            out: 0,
            held: self.hold.command,
        };
        self.hold.command = self.controller.command(&at, &mut self.hold.state).0;
        self.hold.next += 1;
    }

    /// One `drive`, after the sample if one is due; the attitude's new time.
    fn piece(&mut self) -> f64 {
        self.sample();
        let (from, k) = (now(&self.p).0, self.hold.next);
        let (t_k, next) = (self.at(k - 1), self.at(k));
        let d = self.controller.drive(t_k, &self.hold.command, &self.hold.state, from, next);
        let [t, o] = self.p.drive(d).expect("piece");
        assert!(t > from && t <= next, "piece from {from} to {t}, sample at {next}");
        self.level = t.to_bits() == o.to_bits();
        t
    }

    /// Flies to `t`, a sample time, and takes its sample; the truth there.
    fn sample_at(&mut self, t: f64) -> Attitude {
        while now(&self.p).0 < t {
            self.piece();
        }
        assert_eq!(now(&self.p).0.to_bits(), t.to_bits(), "a piece ends on the sample");
        self.sample();
        now(&self.p).1
    }

    /// The wheels' momenta, N m s, at the attitude's time.
    fn momentum(&self) -> Vector3<f64> {
        let dt = now(&self.p).0 - self.at(self.hold.next - 1);
        Vector3::from_fn(|i, _| self.hold.state.momentum[i] + self.hold.command.torque[i] * dt)
    }
}

fn flight<'a>(
    controller: &'a Controller,
    segment: &Segment,
    period: i64,
    p: Propagator<'a>,
    hold: Hold,
) -> Flight<'a> {
    Flight { controller, segment: *segment, period, noisy: false, p, hold, level: true }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn single_axis_slew_is_the_recurrence() {
    let (i, forces) = (diag(100.0, 150.0, 200.0), orbit());
    let start_of_slew = Epoch::from_et_seconds(T0 + 10.0);
    let q = [UnitQuaternion::identity(), about_z(std::f64::consts::FRAC_PI_2)];
    let target = Target::Slew(q, start_of_slew, Duration::from_seconds(90.0));
    let c = controller(i, Control { wheels: wheels(), ..control(500, target) });
    for thrust in both([1.0, 2.0, 3.0], 3e5) {
        let s = segment(SUN, i, thrust);
        let at = start(UnitQuaternion::identity(), Vector3::zeros());
        let p = restore(&forces, &s, dop(1e-12), 210.0, &at);
        let mut f = flight(&c, &s, 500, p, hold([0.0; 3]));
        let mut worst = [0.0_f64; 3];
        let rows = reference("slew");
        assert_eq!(rows.len(), 401);
        for r in rows {
            let [t, theta, w, omega] = [r[1], r[2], r[3], r[4]];
            let truth = f.sample_at(t);
            let h = Vector3::from_column_slice(&f.hold.state.momentum[..3]);
            let speed = h / 0.05 - truth.rate - Vector3::z() * omega;
            let errors = [
                truth.orientation.angle_to(&about_z(theta)),
                (truth.rate - Vector3::z() * w).norm(),
                speed.amax(),
            ];
            worst = std::array::from_fn(|n| worst[n].max(errors[n]));
        }
        // D: 401 sums, each rounded to eps / 2 of its largest value.
        let within = worst[0] <= 1e-13 && worst[1] <= 1e-14 && worst[2] <= 1e-11;
        assert!(within, "joint {}: rad, rad/s, wheel rad/s {worst:?}", thrust.is_some());
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn pulses_are_the_recurrence() {
    let (i, forces) = (diag(100.0, 150.0, 200.0), orbit());
    let target = Target::Inertial(UnitQuaternion::identity());
    let c = controller(i, Control { couples: couples(), ..control(1000, target) });
    for thrust in both([1.0, 2.0, 3.0], 3e5) {
        let s = segment(SUN, i, thrust);
        let p = restore(&forces, &s, dop(1e-12), 410.0, &start(about_z(0.1), Vector3::zeros()));
        let mut f = flight(&c, &s, 1000, p, hold([0.0; 3]));
        let mut worst = [0.0_f64; 3];
        let rows = reference("pulses");
        assert_eq!(rows.len(), 401);
        for r in rows {
            let [t, theta, w, pulse, propellant] = [r[1], r[2], r[3], r[4], r[5]];
            let truth = f.sample_at(t);
            let mut on = [0.0; 12];
            on[if pulse > 0.0 { 4 } else { 5 }] = pulse.abs();
            let on_error = f.hold.command.on.iter().zip(on).map(|(a, b)| (a - b).abs());
            let errors = [
                truth.orientation.angle_to(&about_z(theta)),
                (truth.rate - Vector3::z() * w).norm(),
                on_error.fold((f.hold.state.propellant - propellant).abs(), f64::max),
            ];
            worst = std::array::from_fn(|n| worst[n].max(errors[n]));
        }
        // M: 3.4e-14 rad, 1.1e-16 rad/s, s and kg.
        let within = worst[0] <= 1e-12 && worst[1] <= 1e-14 && worst[2] <= 1e-14;
        assert!(within, "joint {}: rad, rad/s, s or kg {worst:?}", thrust.is_some());
    }
}

/// The gyrostat's loads over [`from`, `until`]: `H_w` = (20 + 0.02 t) z, U = 0.02 z, `L_c` = `couple` z.
fn gyro(from: f64, until: f64, couple: f64) -> Drive {
    Drive {
        start: from,
        until,
        momentum: Vector3::z() * (20.0 + 0.02 * from),
        torque: Vector3::z() * 0.02,
        couples: Vector3::z() * couple,
        spin: diag(0.0, 0.0, 5.0),
    }
}

fn gyro_inertia() -> Matrix3<f64> {
    diag(150.0, 150.0, 200.0)
}

fn gyro_start() -> Checkpoint {
    start(UnitQuaternion::identity(), Vector3::new(0.02, 0.0, 0.03))
}

/// Worst rate error, rad/s, and with a quaternion in the rows the worst angle, rad, over `attitude(50 j)`.
fn gyro_errors(case: &str, couple: f64, thrust: Option<Thrust>, tol: f64) -> [f64; 2] {
    let forces = orbit();
    let s = segment(SUN, gyro_inertia(), thrust);
    let mut p = restore(&forces, &s, dop(tol), 700.0, &gyro_start());
    let rows = reference(case);
    assert_eq!(rows.len(), 12);
    let (mut rows, mut t, mut worst) = (rows.iter().peekable(), 0.0_f64, [0.0_f64; 2]);
    while t < 600.0 {
        let until = 7.0 * ((t / 7.0).floor() + 1.0);
        [t, _] = p.drive(gyro(t, until, couple)).expect("piece");
        while let Some(r) = rows.next_if(|r| r[1] <= t) {
            let a = p.attitude(r[1]).expect("inside").expect("an attitude");
            worst[0] = worst[0].max((a.rate - Vector3::new(r[2], r[3], r[4])).norm());
            if let [x, y, z, w] = r[5..] {
                let q = UnitQuaternion::from_quaternion(Quaternion::new(w, x, y, z));
                worst[1] = worst[1].max(a.orientation.angle_to(&q));
            }
        }
    }
    assert!(rows.next().is_none(), "a row was not reached");
    worst
}

#[test]
fn gyrostat_is_the_closed_form() {
    for thrust in both([1.0, 2.0, 3.0], 3e5) {
        // M: 7.3e-12 rad/s and 6.6e-11 rad at 1e-12; 7.6e-13 and 6.3e-12 at 1e-13.
        for (tol, rate, angle) in [(1e-12, 5e-11, 5e-10), (1e-13, 5e-12, 5e-11)] {
            let worst = gyro_errors("gyrostat", 0.0, thrust, tol);
            let within = worst[0] <= rate && worst[1] <= angle;
            assert!(within, "joint {}, tol {tol}: rad/s, rad {worst:?}", thrust.is_some());
        }
    }
}

#[test]
fn torqued_gyrostat_is_the_closed_form() {
    for thrust in both([1.0, 2.0, 3.0], 3e5) {
        // M: 7.9e-12 rad/s. The rows have no quaternion.
        let worst = gyro_errors("torqued", 0.1, thrust, 1e-12)[0];
        assert!(worst <= 5e-11, "joint {}: {worst:e} rad/s", thrust.is_some());
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn small_angle_settles() {
    let (forces, n) = (orbit(), Vector3::new(1.0, 1.0, 1.0).normalize());
    let target = Target::Inertial(UnitQuaternion::identity());
    let c = controller(full(), Control { wheels: wheels(), ..control(1000, target) });
    let s = segment(SUN, full(), None);
    let at = start(UnitQuaternion::from_scaled_axis(n * 1e-4), Vector3::zeros());
    let p = restore(&forces, &s, dop(1e-12), 410.0, &at);
    let mut f = flight(&c, &s, 1000, p, hold([0.0; 3]));
    let (mut worst, mut settled) = (0.0_f64, [0; 2]);
    let rows = reference("small");
    assert_eq!(rows.len(), 401);
    for (k, r) in rows.iter().enumerate() {
        let angle = f.sample_at(r[1]).orientation.scaled_axis() / 1e-4;
        worst = worst.max((angle - n * r[2]).norm());
        for (last, size) in settled.iter_mut().zip([angle.norm(), r[2].abs()]) {
            if size > 0.02 {
                *last = k;
            }
        }
    }
    // D: the terms the linear recurrence leaves out are of order theta_0^2 = 1e-8.
    assert!(worst <= 1e-8, "{worst:e} theta_0");
    assert_eq!(settled, [117; 2], "last sample over 2 %: flown, reference");
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn wheels_conserve_momentum() {
    let forces = orbit();
    let q1 = UnitQuaternion::from_scaled_axis(Vector3::new(0.6, -0.8, 1.2));
    let slew = Epoch::from_et_seconds(T0 + 300.0);
    let q = [UnitQuaternion::identity(), q1];
    let target = Target::Slew(q, slew, Duration::from_seconds(1800.0));
    let mut c = Control { wheels: wheels(), ..control(500, target) };
    c.sensors = Sensors { attitude: 1e-5, rate: 1e-6, ..c.sensors };
    let c = controller(full(), c);
    let j = full() - Matrix3::identity() * 0.05;
    let initial = Vector3::new(3.0, -2.0, 4.0);
    // D: eps / 2 in each of 7200 holds; in TT, ADR 0043's 3.4e-10 of what is exchanged.
    for (frame, bound) in [(SUN, 1e-12), (FrameId::EARTH_J2000, 1e-9)] {
        let s = segment(frame, full(), None);
        let at = start(UnitQuaternion::identity(), Vector3::zeros());
        let p = restore(&forces, &s, dop(1e-12), 3600.0, &at);
        let mut f = flight(&c, &s, 500, p, hold(initial.into()));
        f.noisy = true;
        let (mut t, mut worst) = (0.0, 0.0_f64);
        while t < 3600.0 {
            t = f.piece();
            let truth = now(&f.p).1;
            let total = truth.orientation * (j * truth.rate + f.momentum());
            worst = worst.max((total - initial).norm() / initial.norm());
        }
        assert!(worst <= bound, "{frame:?}: {worst:e}");
        // A guard that the slew flew, not the amendment's bound: the T-0385 prototype ends 3.7e-9 rad from q1, and
        // a craft that never turned is 1.56 rad off it.
        let turned = now(&f.p).1.orientation.angle_to(&q1);
        assert!(turned < 0.01, "{frame:?}: {turned} rad from the slew's end");
    }
}

/// `drive` with no load and no wheels.
fn idle(from: f64, until: f64) -> Drive {
    let zero = Vector3::zeros();
    let spin = Matrix3::zeros();
    Drive { start: from, until, momentum: zero, torque: zero, couples: zero, spin }
}

/// `call`'s result, after checking that it left the checkpoint and the heading as they were.
fn unchanged<'a, T: std::fmt::Debug>(
    p: &mut Propagator<'a>,
    call: impl FnOnce(&mut Propagator<'a>) -> T,
) -> T {
    let before = (p.checkpoint(), p.heading());
    let result = call(p);
    assert_eq!((p.checkpoint(), p.heading()), before, "after {result:?}");
    result
}

fn refused(p: &mut Propagator, d: Drive, want: E) {
    assert_eq!(unchanged(p, |p| p.drive(d)), Err(want), "start {}, until {}", d.start, d.until);
}

struct Past(f64);

impl EventFunction for Past {
    fn value(&self, _: &Segment, t: f64, _: &Vector6<f64>) -> f64 {
        t - self.0
    }
}

/// The segment of `zero_drive_is_step`: `EARTH_J2000`, `I_f`, 1 deg/s about (1, 1, 1).
fn tumbling(thrust: Option<Thrust>) -> (Segment, Checkpoint) {
    let w = Vector3::new(1.0, 1.0, 1.0).normalize() * 1f64.to_radians();
    (segment(FrameId::EARTH_J2000, full(), thrust), start(UnitQuaternion::identity(), w))
}

fn earth() -> Forces {
    vec![Box::new(PointMass { mu: MU })]
}

#[test]
fn refusals() {
    let forces = earth();
    let (s, at) = tumbling(None);

    let bare = Segment { inertia: None, ..s };
    let mut p = restore(&forces, &bare, dop(1e-12), 7200.0, &Checkpoint { attitude: None, ..at });
    refused(&mut p, idle(0.0, 1.0), E::InvalidConfig);
    assert_eq!(p.heading(), None);
    let mut p = restore(&forces, &s, dop(1e-12), -1000.0, &at);
    refused(&mut p, idle(0.0, 1.0), E::InvalidConfig);
    refused(&mut p, idle(5.0, 6.0), E::InvalidConfig);

    let mut p = restore(&forces, &s, dop(1e-12), 7200.0, &at);
    for (from, until) in [(0.0, 0.0), (1.0, 0.0), (f64::NAN, 1.0), (0.0, f64::NAN), (5.0, 5.0)] {
        refused(&mut p, idle(from, until), E::InvalidConfig);
    }
    refused(&mut p, idle(1.0, 2.0), E::OutsideStep);
    refused(&mut p, idle(-1.0, 1.0), E::OutsideStep);

    refused_while_behind(&mut p);

    let mut p = restore(&forces, &s, dop(1e-12), 100.0, &at);
    let mut t = 0.0;
    while t < 100.0 {
        [t, _] = p.drive(idle(t, 1e9)).expect("piece");
    }
    assert_eq!(unchanged(&mut p, |p| p.drive(idle(100.0, 101.0))), Ok([100.0; 2]));
    refused(&mut p, idle(99.0, 101.0), E::OutsideStep);
    refused(&mut p, idle(100.0, 100.0), E::InvalidConfig);
}

/// From level at 0 s: the calls refused, and those allowed, while the attitude is behind the orbit.
fn refused_while_behind(p: &mut Propagator) {
    // Behind: whole orbit steps past 60 s, then 0.01 s of the next.
    let mut t0 = 0.0;
    while t0 <= 60.0 {
        let [t, o] = p.drive(idle(t0, 1e9)).expect("a whole step");
        assert_eq!(t.to_bits(), o.to_bits());
        t0 = t;
    }
    let level = p.checkpoint();
    let [t1, o] = p.drive(idle(t0, t0 + 0.01)).expect("behind");
    assert_eq!(t1.to_bits(), (t0 + 0.01).to_bits());
    assert!(o > t1, "the orbit's step is whole: {o}");
    assert_eq!(p.checkpoint(), level, "the step's start");
    assert_eq!(now(p).0.to_bits(), t1.to_bits());
    p.interpolate(o).expect("the orbit's step");
    let roots = p.locate(&Past(f64::midpoint(t1, o))).expect("the orbit's step");
    assert_eq!(roots.len(), 1);
    for t in [t0, t1] {
        p.attitude(t).expect("inside");
    }
    for t in [t0.next_down(), t1.next_up(), o] {
        assert_eq!(p.attitude(t), Err(E::OutsideStep), "attitude({t})");
    }
    assert_eq!(unchanged(p, Propagator::step), Err(E::OutsideStep));
    for from in [t1 + 0.005, t0, t0 + 0.005, t1.next_up(), t1.next_down()] {
        refused(p, idle(from, 1e9), E::OutsideStep);
    }
    refused(p, idle(t1, t1), E::InvalidConfig);
    let crossed = p.drive(idle(t1, f64::INFINITY)).expect("to the step's end");
    assert_eq!(crossed.map(f64::to_bits), [o.to_bits(); 2]);
    assert_eq!(p.step(), Ok(false), "level again");
}

// Item 1, "While behind": a sub-step is retaken under the drive that made it, not under a later one of its step.
#[test]
fn a_sub_step_is_retaken_under_the_drive_that_made_it() {
    let forces = earth();
    let (s, at) = tumbling(None);
    let loaded = |from: f64, momentum, torque, couples| Drive {
        momentum,
        torque,
        couples,
        spin: Matrix3::identity() * 0.05,
        ..idle(from, from + 5.0)
    };
    // Past 60 s the orbit's steps are long enough for two pieces of 5 s.
    let fly = || {
        let mut p = restore(&forces, &s, dop(1e-12), 7200.0, &at);
        let mut t0 = 0.0;
        while t0 <= 60.0 {
            [t0, _] = p.drive(idle(t0, 1e9)).expect("a whole step");
        }
        let torque = Vector3::new(0.1, -0.05, 0.02);
        let first = loaded(t0, Vector3::new(1.0, 2.0, 3.0), torque, Vector3::new(0.5, 0.0, -0.3));
        let [t1, o] = p.drive(first).expect("the first piece");
        assert!(t1 < o, "behind: {t1}, {o}");
        (p, t0, o)
    };
    let bits = |p: &mut Propagator, t| {
        let a = p.attitude(t).expect("inside").expect("an attitude");
        a.orientation.coords.iter().chain(a.rate.iter()).map(|x| x.to_bits()).collect::<Vec<_>>()
    };
    let (mut alone, t0, _) = fly();
    let (mut followed, _, o) = fly();
    let torque = Vector3::new(-0.2, 0.1, 0.15);
    let momentum = Vector3::new(1.5, 1.75, 3.1);
    let second = loaded(t0 + 5.0, momentum, torque, Vector3::new(-1.0, 0.7, 0.2));
    let [t2, same] = followed.drive(second).expect("the second piece");
    assert!(same.to_bits() == o.to_bits() && t2 < o, "one orbit step: {t2}, {same}, {o}");
    let t = t0 + 2.5;
    assert_eq!(bits(&mut followed, t), bits(&mut alone, t));
}

// Item 1's two errors that spend the propagator, and its budget.
#[test]
fn a_bad_load_or_a_spent_budget_is_an_error() {
    let forces = earth();
    let (s, at) = tumbling(None);
    let nan = Drive { couples: Vector3::repeat(f64::NAN), ..idle(0.0, 1.0) };
    let singular = Drive { spin: full(), ..idle(0.0, 1.0) };
    for d in [nan, singular] {
        let mut p = restore(&forces, &s, dop(1e-12), 7200.0, &at);
        assert_eq!(p.drive(d), Err(E::StepSizeUnderflow), "{d:?}");
    }
    let mut p = restore(&forces, &s, Integrator { max_steps: 1, ..dop(1e-12) }, 7200.0, &at);
    let [t, _] = p.drive(idle(0.0, 1e9)).expect("the one step");
    assert_eq!(p.drive(idle(t, 1e9)), Err(E::MaxSteps));
}

#[test]
fn zero_drive_is_step() {
    let forces = earth();
    for thrust in both([1.0, 2.0, 3.0], 300.0) {
        let (s, at) = tumbling(thrust);
        let mut stepped = restore(&forces, &s, dop(1e-12), 7200.0, &at);
        let mut driven = restore(&forces, &s, dop(1e-12), 7200.0, &at);
        let mut done = false;
        while !done {
            done = stepped.step().expect("step");
            let [t, o] = driven.drive(idle(now(&driven).0, 1e9)).expect("piece");
            assert_eq!(t.to_bits(), o.to_bits());
            assert_eq!(driven.checkpoint(), stepped.checkpoint(), "joint {}", thrust.is_some());
        }
    }
}

/// Flies to `end`; the end's checkpoint and hold, and each checkpoint seen with the hold in force there.
fn fly(f: &mut Flight, end: f64) -> ((Checkpoint, Hold), Vec<(Checkpoint, Hold)>) {
    let mut level = f.hold;
    let mut saves = vec![(f.p.checkpoint(), level)];
    let mut t = now(&f.p).0;
    while t < end {
        t = f.piece();
        if f.level {
            level = f.hold;
        }
        let at = f.p.checkpoint();
        // Behind, the checkpoint is the step's start again: the same input to a restore.
        if saves.last().is_some_and(|s| s.0 != at) {
            saves.push((at, level));
        }
    }
    ((f.p.checkpoint(), f.hold), saves)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn restore_between_samples() {
    let forces = earth();
    let q = UnitQuaternion::from_scaled_axis(Vector3::new(0.3, -0.2, 0.4));
    let at = start(q, Vector3::repeat(1e-3));
    let rk4 = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 100_000 };
    let (dop, joint) = (dop(1e-12), both([1.0, 2.0, 30.0], 300.0)[1]);
    let dump = Some(Dump { above: 0.02, below: 0.005, gain: 0.05 });
    for (case, period, couples_dumping, thrust, integrator) in [
        ("wheels", 1000, false, None, dop),
        ("couples dumping", 1000, true, None, dop),
        ("couples dumping, T 0.3 s", 300, true, None, dop),
        ("joint", 1000, true, joint, dop),
        ("RK4", 1000, true, None, rk4),
        ("joint RK4", 1000, true, joint, rk4),
    ] {
        let mut c = control(period, Target::Rtn(UnitQuaternion::identity()));
        c.sensors = Sensors { attitude: 1e-5, rate: 1e-6, ..c.sensors };
        c.wheels = wheels();
        if couples_dumping {
            (c.couples, c.dump) = (couples(), dump);
        }
        let c = controller(full(), c);
        let s = segment(FrameId::EARTH_J2000, full(), thrust);
        let fly_from = |at, hold| {
            let p = restore(&forces, &s, integrator, 600.0, &at);
            let mut f = flight(&c, &s, period, p, hold);
            f.noisy = true;
            fly(&mut f, 600.0)
        };
        let (end, saves) = fly_from(at, hold([0.5, 0.2, -0.3]));
        assert_eq!(end.1.state.propellant < 1.0, couples_dumping, "{case}: couples fired");
        let off_grid = |t: f64| (t * 1e3 / period as f64).fract() != 0.0;
        // A split segment's RK4 10 s steps end on samples; every other case has a checkpoint inside a hold.
        let between = saves.iter().any(|s| off_grid(s.0.t));
        assert_eq!(between, integrator == dop || thrust.is_some(), "{case}: inside a hold");
        for (from, held) in saves.into_iter().filter(|s| s.0.t < 600.0) {
            assert_eq!(fly_from(from, held).0, end, "{case}: restored at {}", from.t);
        }
    }
}

// Item 1, "Checkpoint": a restore flies the same pieces when the fixed step is shorter than the hold, so a cut
// leaves it as configured, in the orbit's `h` and in the attitude's.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn restores_keep_a_fixed_step_shorter_than_the_hold() {
    let forces = earth();
    let q = UnitQuaternion::from_scaled_axis(Vector3::new(0.3, -0.2, 0.4));
    let at = start(q, Vector3::repeat(1e-3));
    let mut c = control(1000, Target::Rtn(UnitQuaternion::identity()));
    c.sensors = Sensors { attitude: 1e-5, rate: 1e-6, ..c.sensors };
    c.couples = couples();
    let c = controller(full(), c);
    let integrator = Integrator { method: Method::Rk4 { step: 0.1 }, max_steps: 100_000 };
    let s = segment(FrameId::EARTH_J2000, full(), both([1.0, 2.0, 30.0], 300.0)[1]);
    let fly_from = |at, hold| {
        let p = restore(&forces, &s, integrator, 600.0, &at);
        let mut f = flight(&c, &s, 1000, p, hold);
        f.noisy = true;
        fly(&mut f, 600.0)
    };
    let (end, saves) = fly_from(at, hold([0.0; 3]));
    assert!(end.1.state.propellant < 1.0, "couples fired");
    for (i, &(from, held)) in saves.iter().enumerate().filter(|(_, s)| s.0.t < 600.0) {
        let (again, seen) = fly_from(from, held);
        assert_eq!(again, end, "restored at {}", from.t);
        assert!(seen[1..] == saves[i + 1..], "a checkpoint differs, restored at {}", from.t);
    }
}

/// 1 m/s^2 along x from `from` s on.
struct Push {
    from: f64,
    edges: Vec<Box<dyn EventFunction>>,
}

impl ForceModel for Push {
    fn accelerate(&self, _: &Segment, t: f64, _: &Vector6<f64>, a: &mut Vector3<f64>) {
        if t >= self.from {
            a.x += 1.0;
        }
    }

    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}

/// Flies `loads(t)` from `at` to 60 s; `at` and the checkpoint after every piece, repeats dropped.
fn across(
    forces: &[Box<dyn ForceModel>],
    s: &Segment,
    at: &Checkpoint,
    integrator: Integrator,
    loads: impl Fn(f64) -> Drive,
) -> Vec<Checkpoint> {
    let mut p = restore(forces, s, integrator, 60.0, at);
    let (mut t, mut saves) = (at.t, vec![p.checkpoint()]);
    while t < 60.0 {
        let d = loads(t);
        let [new, _] = p.drive(d).expect("piece");
        assert!(new > t && new <= d.until, "piece from {t} to {new}");
        t = new;
        saves.push(p.checkpoint());
        assert!(saves.len() < 1000, "no end in sight at {t}");
    }
    saves.dedup();
    saves
}

/// Restores from every checkpoint of `saves` before the end: each later checkpoint is the same, bit for bit. Not
/// the restored one, whose `h` `restore` may cut to what is left of the segment.
fn same_after(saves: &[Checkpoint], again: impl Fn(&Checkpoint) -> Vec<Checkpoint>, case: &str) {
    let end = saves.last().expect("saves").t;
    for (i, from) in saves.iter().enumerate().filter(|(_, c)| c.t < end) {
        assert!(again(from)[1..] == saves[i + 1..], "{case}: restored at {}", from.t);
    }
}

/// The gyrostat from `at` to `end` s at 1e-13, under forces without an edge.
fn arc(forces: &[Box<dyn ForceModel>], s: &Segment, at: &Checkpoint, end: f64) -> Checkpoint {
    let mut p = restore(forces, s, dop(1e-13), end, at);
    let mut t = at.t;
    while t < end {
        [t, _] = p.drive(gyro(t, 1e9, 0.0)).expect("piece");
    }
    p.checkpoint()
}

/// `Orbit` and `Push` from `from`, with an edge at `edge`.
fn pushed(from: f64, edge: Option<f64>) -> Forces {
    let edges = edge.map(|t| Box::new(Past(t)) as _).into_iter().collect();
    vec![Box::new(Orbit), Box::new(Push { from, edges })]
}

#[test]
fn edge_inside_a_hold() {
    let loads: fn(f64) -> Drive = |t| gyro(t, t.floor() + 1.0, 0.0);
    for thrust in both([1.0, 2.0, 3.0], 3e5) {
        for te in [10.0005, 20.3, 30.000_000_5, 40.0, 49.999_5] {
            let case = format!("joint {}, edge at {te}", thrust.is_some());
            let (s, forces) = (segment(SUN, gyro_inertia(), thrust), pushed(te, Some(te)));
            let fly = |from: &Checkpoint| across(&forces, &s, from, dop(1e-12), loads);
            let saves = fly(&gyro_start());
            let end = *saves.last().expect("saves");
            same_after(&saves, fly, &case);
            let before = arc(&orbit(), &s, &gyro_start(), te);
            let want = arc(&pushed(f64::NEG_INFINITY, None), &s, &before, 60.0);
            let d = end.y - want.y;
            let off = [d.fixed_rows::<3>(0).norm(), d.fixed_rows::<3>(3).norm()];
            // M: 2.8e-9 m and 3.3e-12 m/s.
            assert!(off[0] <= 1e-7 && off[1] <= 1e-10, "{case}: m, m/s {off:?}");
        }
    }
}

// A last step of up to 1.01 steps, cut to end a piece or rounded so from a start off the grid, is not the length of
// the steps after it: a restore takes them as configured. Holds of 2 s, one couple pulse of 1.008 s in the first.
#[test]
fn a_cut_does_not_change_a_fixed_step() {
    let loads: fn(f64) -> Drive = |t| {
        let lit = t < 1.008;
        let until = if lit { 1.008 } else { 2.0 * ((t / 2.0).floor() + 1.0) };
        Drive {
            momentum: Vector3::new(1.0, 2.0, 3.0),
            couples: if lit { Vector3::z() } else { Vector3::zeros() },
            spin: Matrix3::identity() * 0.05,
            ..idle(t, until)
        }
    };
    let forces = earth();
    let check = |step, thrust: Option<Thrust>, from, loads: fn(f64) -> Drive| {
        let integrator = Integrator { method: Method::Rk4 { step }, max_steps: 100_000 };
        let s = segment(FrameId::EARTH_J2000, full(), thrust);
        let fly = |at: &Checkpoint| across(&forces, &s, at, integrator, loads);
        let case = format!("RK4 {step} s, joint {}", thrust.is_some());
        same_after(&fly(&Checkpoint { t: from, ..gyro_start() }), fly, &case);
    };
    for thrust in both([1.0, 2.0, 30.0], 300.0) {
        check(1.0, thrust, 0.0, loads);
    }
    // Split, orbit steps whole: from 0.2 s, 31.7 to 32.2 is a step of 0.5000000000000036 s.
    check(0.5, None, 0.2, |t| idle(t, 1e9));
}

// Item 1, "Joint segment": a piece that starts with a force's edge just ahead does not step across it. `step` cuts
// such an edge (ADR 0028); the validator of T-0388 found it within 1e-10 m/s of arcs cut at the edge.
#[test]
fn a_fixed_step_piece_does_not_cross_an_edge_just_ahead() {
    let joint = both([1.0, 2.0, 3.0], 3e5)[1];
    let loads: fn(f64) -> Drive = |t| idle(t, t.floor() + 1.0);
    for step in [1.0, 0.1] {
        for te in [10.0005, 10.000_002] {
            let case = format!("RK4 {step} s, edge at {te}");
            let integrator = Integrator { method: Method::Rk4 { step }, max_steps: 100_000 };
            let (s, forces) = (segment(SUN, gyro_inertia(), joint), pushed(te, Some(te)));
            let mut stepped = restore(&forces, &s, integrator, 60.0, &gyro_start());
            while !stepped.step().expect("step") {}
            let fly = |from: &Checkpoint| across(&forces, &s, from, integrator, loads);
            let saves = fly(&gyro_start());
            let d = saves.last().expect("saves").y - stepped.checkpoint().y;
            let off = d.fixed_rows::<3>(3).norm();
            assert!(off <= 1e-9, "{case}: {off:e} m/s from `step`");
            same_after(&saves, fly, &case);
        }
    }
}

/// z - z0, m: an edge of the state.
#[derive(Clone, Copy)]
struct Above(f64);

impl EventFunction for Above {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y.z - self.0
    }
}

/// 1 m/s^2 along x from z = z0 up, z0 its one edge.
struct Lift(Above, Vec<Box<dyn EventFunction>>);

impl ForceModel for Lift {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        if self.0.value(s, t, y) >= 0.0 {
            a.x += 1.0;
        }
    }

    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.1
    }
}

// Item 1, "Joint segment", at an edge of the state: a hold boundary d before the crossing, d from 2 ns to 2 us about
// CARRY (1 us). The bound is from the T-0388 validator: against `step`, DOP853 is about 3e-12 m/s right, 4e-9 wrong.
#[test]
fn a_drive_that_starts_just_before_a_state_edge_moves_on() {
    let edge = Above(121_234.5);
    let forces: Forces = vec![Box::new(Orbit), Box::new(Lift(edge, vec![Box::new(edge)]))];
    let s = segment(SUN, gyro_inertia(), both([1.0, 2.0, 3.0], 3e5)[1]);
    let gravity = orbit();
    let mut p = restore(&gravity, &s, dop(1e-13), 60.0, &gyro_start());
    let crossing = loop {
        assert!(!p.step().expect("step"), "no crossing");
        if let Some(root) = p.locate(&edge).expect("inside the step").first() {
            break root.0;
        }
    };
    for method in [
        Method::Rk4 { step: 1.0 },
        Method::Rk4 { step: 0.1 },
        Method::Dopri5 { rtol: 1e-11, atol: 1e-11 },
        Method::Dop853 { rtol: 1e-12, atol: 1e-12 },
    ] {
        let integrator = Integrator { method, max_steps: 100_000 };
        let mut stepped = restore(&forces, &s, integrator, 60.0, &gyro_start());
        while !stepped.step().expect("step") {}
        for d in [2e-9, 1e-8, 1e-7, 9e-7, 2e-6] {
            let case = format!("{method:?}, {d:e} s before the edge");
            let phase = (crossing - d).fract();
            let loads = |t: f64| {
                let next = phase + (t - phase).floor() + 1.0;
                idle(t, if next > t { next } else { next + 1.0 })
            };
            let fly = |from: &Checkpoint| across(&forces, &s, from, integrator, loads);
            let saves = fly(&gyro_start());
            let off = saves.last().expect("saves").y - stepped.checkpoint().y;
            let off = off.fixed_rows::<3>(3).norm();
            assert!(off <= 1e-9, "{case}: {off:e} m/s from `step`");
            same_after(&saves, fly, &case);
        }
    }
}

// The bits main gave at e64d3d8, before `drive` existed: r, v, q (x, y, z, w) and w after 24 h.
#[test]
fn undriven_bits() {
    let forces = earth();
    let (s, at) = tumbling(None);
    let mut p = restore(&forces, &s, dop(1e-12), 86_400.0, &at);
    while !p.step().expect("step") {}
    let end = p.checkpoint();
    let a = end.attitude.expect("an attitude");
    let got: Vec<u64> =
        end.y.iter().chain(a.q.coords.iter()).chain(a.rate.iter()).map(|x| x.to_bits()).collect();
    assert_eq!(got, UNDRIVEN);
}

const UNDRIVEN: [u64; 13] = [
    0x415a_32fc_9b44_9324,
    0xc10c_5127_e840_f5f4,
    0xc111_dd14_4932_9926,
    0x4079_b49a_4baa_e698,
    0x40b2_894d_d5bb_6631,
    0x40b7_6315_6b50_14a6,
    0xbfe5_48eb_4bb8_30fe,
    0x3fce_6f3f_655f_338d,
    0x3fa5_d73e_05ab_7aea,
    0x3fe6_9c18_9751_e883,
    0xbf55_ddbf_9d45_4194,
    0xbf8c_fe5f_b0f7_3400,
    0x3f83_10b7_afa0_687a,
];
