//! The control loop in the propagator (ADR 0053, "Amendment: the loop", item 4). Reference numbers:
//! `data/control_loop.py`. Bounds are the amendment's: D derived there, M measured on its prototype.

use apsis_core::attitude::MassProperties;
use apsis_core::control::Drive;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, Thrust};
use apsis_core::propagator::{
    Checkpoint, EventFunction, Integrator, Method, Propagator, RawAttitude,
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

struct Past(f64);

impl EventFunction for Past {
    fn value(&self, _: &Segment, t: f64, _: &Vector6<f64>) -> f64 {
        t - self.0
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
