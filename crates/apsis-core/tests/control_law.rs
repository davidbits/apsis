//! The attitude control law (ADR 0053, amendment "the controller", item 4); every expected value is worked
//! by hand. `Ephemeris` loads only from kernels, so every test is a data test.

use approx::abs_diff_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Direction::*, *};
use apsis_core::frame::FrameId;
use apsis_core::{ephemeris::Ephemeris, force::Segment, subsystem::Mode};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Quaternion, Unit as Dir, UnitQuaternion, Vector3, Vector6};
use std::f64::consts::{FRAC_1_SQRT_2 as H, FRAC_PI_2 as Q};
use std::{env, path::Path, sync::Arc};

// The ADR's bound: a few dozen f64 operations near 1 and a 3x3 SVD, about 4500 ulp at 1.
const TOL: f64 = 1e-12;
const EARTH: FrameId = FrameId::EARTH_J2000;

fn axes() -> [Vector3<f64>; 3] {
    [Vector3::x(), Vector3::y(), Vector3::z()]
}

fn pad<const N: usize>(head: &[f64]) -> [f64; N] {
    let mut a = [0.0; N];
    a[..head.len()].copy_from_slice(head);
    a
}

fn about(axis: Vector3<f64>, angle: f64) -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Dir::new_normalize(axis), angle)
}

fn wheel(axis: Vector3<f64>) -> Wheel {
    Wheel { axis, inertia: 1.0, torque: 10.0, speed: 1e3 }
}

fn axis(body: Vector3<f64>, to: Direction) -> Axis {
    Axis { body, to }
}

// T 1 s, `Regulator` 0.1, 0.5, `Inertial`(1), wheels x, y, z (J_s 1, u_max 10, Omega_max 1e3).
fn base() -> Control {
    Control {
        period: Duration::from_seconds(1.0),
        law: Law::Regulator { bandwidth: 0.1, damping: 0.5 },
        target: Target::Inertial(UnitQuaternion::identity()),
        sensors: Sensors { attitude: 0.0, rate: 0.0, bias: Vector3::zeros(), seed: 0, stream: 0 },
        wheels: axes().map(wheel).to_vec(),
        couples: vec![],
        dump: None,
    }
}

// Dry inertia diag(100, 200, 300) + S, so J' = diag(100, 200, 300); the base's I is diag(101, 201, 301).
fn mass(wheels: &[Wheel]) -> MassProperties {
    let spin: Matrix3<f64> = wheels.iter().map(|w| w.inertia * w.axis * w.axis.transpose()).sum();
    let dry = Matrix3::from_diagonal(&Vector3::new(100.0, 200.0, 300.0)) + spin;
    MassProperties::new(dry, Matrix3::zeros()).expect("physical")
}

// Thrusters of d = 2 r x F = +x, -x, +y, -y, +z, -z: 0.5 N at 1 m is 1 N m; Isp 200 s, min_on 20 ms.
fn pairs() -> Vec<Couple> {
    let [x, y, z] = axes();
    [(y, z), (z, y), (z, x), (x, z), (x, y), (y, x)]
        .map(|(position, f)| Couple { position, force: f / 2.0, isp: 200.0, min_on: 0.02 })
        .to_vec()
}

// One sample: the truth, wheel momenta before the held torque, failed bits, t, z, mode, [r; v] (J2000).
#[derive(Default)]
struct In {
    q: UnitQuaternion<f64>,
    w: Vector3<f64>,
    h: [f64; 6],
    held: [f64; 6],
    out: u32,
    t: f64,
    z: [f64; 6],
    propellant: f64,
    dumping: bool,
    mode: Option<Mode>,
    y: Vector6<f64>,
}

type Out = (Command, f64, ControlState);

// One sample of `c` with the datasets `kernels` loaded.
fn run(kernels: &[&str], c: &Control, i: In) -> Out {
    let m = mass(&c.wheels);
    let controller = Controller::new(ephemeris(kernels), c.clone(), &m).expect("valid");
    let inertia = Some(m.at(0.0));
    let segment = Segment {
        epoch: epoch(),
        frame: EARTH,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia,
        flight: None,
    };
    let In { q, w, h, held, out, t, z, propellant, dumping, mode, y } = i;
    let held = Command { torque: held, on: [0.0; 12] };
    let truth = Attitude { orientation: q, rate: w };
    let at = Sample {
        segment: &segment,
        t,
        y: &y,
        truth: &truth,
        mode: mode.as_ref(),
        z: &z,
        out,
        held,
    };
    let mut state = ControlState { momentum: h, propellant, dumping };
    let (command, error) = controller.command(&at, &mut state);
    (command, error, state)
}

fn ephemeris(kernels: &[&str]) -> Arc<Ephemeris> {
    let var = |n: &str| env::var(format!("APSIS_DATASET_{n}")).expect("run through the gate");
    let spk: Vec<String> = kernels.iter().map(|n| var(n)).collect();
    let paths: Vec<&Path> = spk.iter().map(Path::new).collect();
    let loaded = Ephemeris::load(&paths, Path::new(&var("GM_DE440")), Path::new(&var("PCK00011")));
    Arc::new(loaded.expect("kernels"))
}

fn epoch() -> Epoch {
    Epoch::from_et_seconds(802051269.1848934)
}

// The base's sample: q 1, w 0, r 7e6 x, v 7e3 y, 1 kg propellant.
fn input() -> In {
    In { propellant: 1.0, y: Vector6::new(7e6, 0.0, 0.0, 0.0, 7e3, 0.0), ..In::default() }
}

// The pointing error then the first `n` wheel torques.
fn eu((command, error, _): &Out, n: usize) -> Vec<f64> {
    [&[*error][..], &command.torque[..n]].concat()
}

// Every row of a test is checked; the test fails at its end, listing the rows that differ from `want` by more
// than `tol` or in length.
#[derive(Default)]
struct Rows(Vec<String>);

impl Rows {
    fn row(&mut self, tol: f64, case: &str, got: &[f64], want: &[f64]) {
        let same = got.len() == want.len()
            && got.iter().zip(want).all(|(g, w)| abs_diff_eq!(g, w, epsilon = tol));
        if !same {
            self.0.push(format!("{case}: got {got:?}, want {want:?}"));
        }
    }
}

impl Drop for Rows {
    fn drop(&mut self) {
        assert!(self.0.is_empty() || std::thread::panicking(), "{:#?}", self.0);
    }
}

// Checks run in the order Value, Axis, Span, Gains; a NaN J_s breaks Value and Span: the first is reported.
// The base is accepted, so each other row fails for its change alone.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn refusals() {
    let [x, y, z] = axes();
    let w0 = |axis, inertia| vec![Wheel { inertia, ..wheel(axis) }, wheel(y), wheel(z)];
    let dump = |above, below| Some(Dump { above, below, gain: 1.0 });
    let big = UnitQuaternion::new_unchecked(Quaternion::identity() * 1.000002);
    let tilted = Target::Align(axis(x, Sun), axis(Vector3::new(1.0, 1e-7, 0.0), Sun));
    let parallel = Couple { force: x, position: x, ..pairs()[0] };
    let rows = [
        ("base", base(), "None"),
        ("7 wheels", Control { wheels: vec![wheel(x); 7], ..base() }, "Some(Value)"),
        ("13 couples", Control { couples: vec![pairs()[0]; 13], ..base() }, "Some(Value)"),
        ("dump no couple", Control { dump: dump(0.8, 0.2), ..base() }, "Some(Value)"),
        ("NaN J_s", Control { wheels: w0(x, f64::NAN), ..base() }, "Some(Value)"),
        ("|g| 1 + 2e-9", Control { wheels: w0(x * 1.000000002, 1.0), ..base() }, "Some(Axis)"),
        ("|q| 1 + 2e-6", Control { target: Target::Inertial(big), ..base() }, "Some(Axis)"),
        ("align x, n(1, 1e-7, 0)", Control { target: tilted, ..base() }, "Some(Axis)"),
        ("wheels x, y", Control { wheels: vec![wheel(x), wheel(y)], ..base() }, "Some(Span)"),
        ("r || F", Control { couples: vec![parallel], ..base() }, "Some(Span)"),
        ("J_s,x 101", Control { wheels: w0(x, 101.0), ..base() }, "Some(Span)"),
        (
            "wn 0.6",
            Control { law: Law::Regulator { bandwidth: 0.6, damping: 0.5 }, ..base() },
            "Some(Gains)",
        ),
        (
            "below = above",
            Control { couples: pairs(), dump: dump(0.5, 0.5), ..base() },
            "Some(Gains)",
        ),
    ];
    let mut t = Vec::new();
    for (case, c, want) in rows {
        let got = format!("{:?}", Controller::new(ephemeris(&[]), c, &mass(&base().wheels)).err());
        t.extend((got != want).then(|| format!("{case}: got {got}, want {want}")));
    }
    assert!(t.is_empty(), "{t:#?}");
}

// K = 2 wn^2 J' = diag(2, 4, 6), C = 2 zeta wn J' = diag(10, 20, 30); dq_1..3 = (sin 0.1, 0, 0), dw = w.
// H_w = h = (1, 2, 3) + (0.1, -0.2, 0.3) = (1.1, 1.8, 3.3); J' w = (1, 4, 0); w x (J' w + H_w) = (0.01, 0.02, 0)
// x (2.1, 5.8, 3.3) = (0.066, -0.033, 0.016). tau = (-2 sin 0.1 - 0.1 + 0.066, -0.4 - 0.033, 0.016); u = -tau.
// Error 2 atan2(sin 0.1, cos 0.1) = 0.2. Wrong K sign: u_x -0.1657; wrong gyro sign: u_y 0.367.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn regulator() {
    let (q, w) = (about(Vector3::x(), 0.2), Vector3::new(0.01, 0.02, 0.0));
    let (h, held) = (pad(&[1.0, 2.0, 3.0]), pad(&[0.1, -0.2, 0.3]));
    let o = run(&[], &base(), In { q, w, h, held, ..In::default() });
    let want = [0.2, 2.0 * 0.1f64.sin() + 0.034, 0.433, -0.016, 1.1, 1.8, 3.3];
    Rows::default().row(TOL, "", &[eu(&o, 3), o.2.momentum[..3].to_vec()].concat(), &want);
}

// q = target = Rz(90). z_1..3 sigma_a / 2 = (0.01, 0, 0): dq = n(0.01, 0, 0; 1), N = sqrt(1.0001), error 2 atan
// 0.01. w_m = (0, 0, 5e-4) + 1e-3 (2, 0, 0); K dq_v = (0.02 / N, 0, 0); C dw = (0.02, 0, 0.015); J' w_m =
// (0.2, 0, 0.15), w_m x J' w_m = (0, 5e-4 0.2 - 2e-3 0.15, 0) = (0, -2e-4, 0); tau = (-0.02 / N - 0.02, -2e-4,
// -0.015), u = -tau. Product order reversed: u_y -0.0398.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn measurement() {
    let q = about(Vector3::z(), Q);
    let mut c = Control { target: Target::Inertial(q), ..base() };
    c.sensors = Sensors { attitude: 0.002, rate: 1e-3, bias: Vector3::z() * 5e-4, ..c.sensors };
    let o = run(&[], &c, In { q, z: [10.0, 0.0, 0.0, 2.0, 0.0, 0.0], ..In::default() });
    let want = [2.0 * 0.01f64.atan(), 0.02 + 0.02 / 1.0001f64.sqrt(), 2e-4, 0.015];
    Rows::default().row(TOL, "", &eu(&o, 3), &want);
}

// r x v = (0, 0, 4.9e10), w_o = (0, 0, 1e-3), r.v = 4.9e8, a_r = -2 (r.v) w_o / r^2 = (0, 0, -2e-8). C = [R, N x R, N]
// = [y, -x, z] = Rz(90), q_r = Rz(90) (x) Rx(90) = (0.5, 0.5, 0.5, 0.5) = q: error 0. q maps x to y to z to x, so
// q^-1 w_o = (0, 1e-3, 0) = w: dw = 0, w x w_rB = 0, w x J' w = 0; q^-1 a_r = (0, -2e-8, 0), tau = J' that =
// (0, -4e-6, 0). Product order reversed: error 2 pi / 3; a_r sign: u_y -4e-6.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn rtn() {
    let q = UnitQuaternion::new_normalize(Quaternion::new(1.0, 1.0, 1.0, 1.0));
    let c = Control { target: Target::Rtn(about(Vector3::x(), Q)), ..base() };
    let y = Vector6::new(0.0, 7e6, 0.0, -7e3, 70.0, 0.0);
    let o = run(&[], &c, In { q, w: Vector3::y() * 1e-3, y, ..In::default() });
    Rows::default().row(TOL, "", &eu(&o, 3), &[0.0, 0.0, 4e-6, 0.0]);
}

// TRIAD: B = [b1, n(b1 x b2), B_1 x B_2], F alike, q_r = quat(F B^T); K_z 6, K_y 4, C_z 30; w = 0, q = 1.
// x to y, y to -x: B = [x, z, -y], F = [y, z, x], F B^T = Rz(90): error pi/2, dq_v = (0, 0, -H), u_z = -6 H (B F^T: +).
// x, y to x: d2 = e_m, m the first least |d1_m| = y: F B^T = 1, 0. x, z to Rtn x, z (C = 1, w_o = 1e-3 z): d1' =
// w_o x x = 1e-3 y, w_r = d1 x d1' = 1e-3 z, a_r = 0, F B^T = 1: error 0, dw = (0, 0, -1e-3), u_z = C_z dw_z = -0.03.
// Mode(z, x to z), pointing -x: z to Rtn -x, d1 = -x, d1' = (0, -1e-3, 0), w_r = 1e-3 z; B = [z, y, -x], F = [-x, y,
// -z], F B^T = Ry(-90): error pi/2, dq_v = (0, H, 0), tau = (0, -4 H, 0.03), u = (0, 4 H, -0.03).
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn align() {
    let [x, y, z] = axes();
    let pointing = Some(-x);
    let mode = Mode {
        name: String::new(),
        load: 0.0,
        data: 0.0,
        pointing,
        thrust: false,
        transmit: false,
    };
    let mut t = Rows::default();
    let mut go = |case, target, mode, want: [f64; 4]| {
        let o = run(&[], &Control { target, ..base() }, In { mode, ..input() });
        t.row(TOL, case, &eu(&o, 3), &want);
    };
    go(
        "x to y, y to -x",
        Target::Align(axis(x, Frame(y)), axis(y, Frame(-x))),
        None,
        [Q, 0.0, 0.0, -6.0 * H],
    );
    go("x, y to x", Target::Align(axis(x, Frame(x)), axis(y, Frame(x))), None, [0.0; 4]);
    go(
        "x, z to Rtn x, z",
        Target::Align(axis(x, Rtn(x)), axis(z, Rtn(z))),
        None,
        [0.0, 0.0, 0.0, -0.03],
    );
    go("Mode z, x to z", Target::Mode(z, axis(x, Frame(z))), Some(mode), [Q, 0.0, 4.0 * H, -0.03]);
}
