//! The control loop in the propagator (ADR 0053, "Amendment: the loop", item 4). Reference numbers:
//! `data/control_loop.py`. Bounds are the amendment's: D derived there, M measured on its prototype.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::Drive;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, Thrust};
use apsis_core::propagator::{
    Checkpoint, EventFunction, Integrator, Method, PropagationError as E, Propagator, RawAttitude,
};
use hifitime::Epoch;
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3, Vector6};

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

/// The rows of `case` as [k, t, values..].
fn reference(case: &str) -> Vec<Vec<f64>> {
    let rows = include_str!("data/control_loop.csv").lines();
    let rows = rows.filter_map(|l| l.strip_prefix(case)?.strip_prefix(','));
    let parse = |l: &str| l.split(',').map(|x| x.parse().expect("number")).collect();
    let rows: Vec<Vec<f64>> = rows.map(parse).collect();
    assert!(!rows.is_empty(), "no rows of {case}");
    rows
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

/// `drive` with no load and no wheels.
fn idle(from: f64, until: f64) -> Drive {
    let zero = Vector3::zeros();
    let spin = Matrix3::zeros();
    Drive { start: from, until, momentum: zero, torque: zero, couples: zero, spin }
}

/// Every refusal leaves the checkpoint and the heading as they were.
fn refused(p: &mut Propagator, d: Drive, want: E) {
    let before = (p.checkpoint(), p.heading());
    assert_eq!(p.drive(d), Err(want), "start {}, until {}", d.start, d.until);
    assert_eq!((p.checkpoint(), p.heading()), before, "start {}, until {}", d.start, d.until);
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
    let done = p.checkpoint();
    assert_eq!(p.drive(idle(100.0, 101.0)), Ok([100.0; 2]));
    assert_eq!(p.checkpoint(), done);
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
    assert_eq!(p.step(), Err(E::OutsideStep));
    for from in [t1 + 0.005, t0, t0 + 0.005, t1.next_up(), t1.next_down()] {
        refused(p, idle(from, 1e9), E::OutsideStep);
    }
    refused(p, idle(t1, t1), E::InvalidConfig);
    let crossed = p.drive(idle(t1, f64::INFINITY)).expect("to the step's end");
    assert_eq!(crossed.map(f64::to_bits), [o.to_bits(); 2]);
    assert_eq!(p.step(), Ok(false), "level again");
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

/// The gyrostat to 60 s, `until` each whole second; its end and every checkpoint seen.
fn across(forces: &[Box<dyn ForceModel>], s: &Segment, at: &Checkpoint) -> Vec<Checkpoint> {
    let mut p = restore(forces, s, dop(1e-12), 60.0, at);
    let (mut t, mut saves) = (at.t, vec![*at]);
    while t < 60.0 {
        let until = t.floor() + 1.0;
        let [new, _] = p.drive(gyro(t, until, 0.0)).expect("piece");
        assert!(new > t && new <= until, "piece from {t} to {new}");
        t = new;
        saves.push(p.checkpoint());
    }
    saves.dedup();
    saves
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

#[test]
fn edge_inside_a_hold() {
    let pushed = |from, edge: Option<f64>| -> Forces {
        let edges = edge.map(|t| Box::new(Past(t)) as _).into_iter().collect();
        vec![Box::new(Orbit), Box::new(Push { from, edges })]
    };
    for thrust in both([1.0, 2.0, 3.0], 3e5) {
        for te in [10.0005, 20.3, 30.000_000_5, 40.0, 49.999_5] {
            let case = format!("joint {}, edge at {te}", thrust.is_some());
            let (s, forces) = (segment(SUN, gyro_inertia(), thrust), pushed(te, Some(te)));
            let saves = across(&forces, &s, &gyro_start());
            let end = *saves.last().expect("saves");
            for from in saves.iter().filter(|c| c.t < 60.0) {
                let again = across(&forces, &s, from);
                assert_eq!(again.last(), Some(&end), "{case}: restored at {}", from.t);
            }
            let before = arc(&orbit(), &s, &gyro_start(), te);
            let want = arc(&pushed(f64::NEG_INFINITY, None), &s, &before, 60.0);
            let d = end.y - want.y;
            let off = [d.fixed_rows::<3>(0).norm(), d.fixed_rows::<3>(3).norm()];
            // M: 2.8e-9 m and 3.3e-12 m/s.
            assert!(off[0] <= 1e-7 && off[1] <= 1e-10, "{case}: m, m/s {off:?}");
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
