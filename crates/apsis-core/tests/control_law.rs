//! The attitude control law (ADR 0053, amendment "the controller", item 4); every expected value is worked
//! by hand. `Ephemeris` loads only from kernels, so every test is a data test.

use approx::abs_diff_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Direction::*, *};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::{access::Station, ephemeris::Ephemeris, force::Segment, subsystem::Mode};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, Quaternion, Unit as Dir, UnitQuaternion, Vector3, Vector6};
use std::f64::consts::{FRAC_1_SQRT_2 as H, FRAC_PI_2 as Q, PI};
use std::{
    collections::BTreeMap,
    env,
    path::Path,
    sync::{Arc, Mutex},
};

// The ADR's bound: a few dozen f64 operations near 1 and a 3x3 eigen solver, about 4500 ulp at 1. Pulses are cut to
// whole nanoseconds; where the exact value is a whole one, rounding in the allocation may drop one: TICK, 1 ns + TOL.
const TOL: f64 = 1e-12;
const TICK: f64 = 1.1e-9;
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

// TRIAD of the unit vector pairs `b` (body) and `f` (frame): the rotation of body into frame axes.
fn triad(b: [Vector3<f64>; 2], f: [Vector3<f64>; 2]) -> UnitQuaternion<f64> {
    let basis = |[p, q]: [Vector3<f64>; 2]| {
        let n = p.cross(&q).normalize();
        Matrix3::from_columns(&[p, n, p.cross(&n)])
    };
    UnitQuaternion::from_matrix(&(basis(f) * basis(b).transpose()))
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
    frame: Option<FrameId>,
    y: Vector6<f64>,
}

type Out = (Command, f64, ControlState);

fn run(kernels: &[&str], c: &Control, i: In) -> Out {
    let In { q, w, h, held, out, t, z, propellant, dumping, mode, frame, y } = i;
    let m = mass(&c.wheels);
    let controller = Controller::new(ephemeris(kernels), c.clone(), &m).expect("valid");
    let segment = Segment {
        epoch: epoch(),
        frame: frame.unwrap_or(EARTH),
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: Some(m.at(0.0)),
        flight: None,
    };
    let truth = Attitude { orientation: q, rate: w };
    let at = Sample {
        segment: &segment,
        t,
        y: &y,
        truth: &truth,
        mode: mode.as_ref(),
        z: &z,
        out,
        held: Command { torque: held, on: [0.0; 12] },
    };
    let mut state = ControlState { momentum: h, propellant, dumping };
    let (command, error) = controller.command(&at, &mut state);
    (command, error, state)
}

fn ephemeris(kernels: &[&str]) -> Arc<Ephemeris> {
    static LOADED: Mutex<BTreeMap<String, Arc<Ephemeris>>> = Mutex::new(BTreeMap::new());
    let var = |n: &str| env::var(format!("APSIS_DATASET_{n}")).expect("run through the gate");
    let load = || {
        let spk: Vec<String> = kernels.iter().map(|n| var(n)).collect();
        let paths: Vec<&Path> = spk.iter().map(Path::new).collect();
        let (gm, pck) = (var("GM_DE440"), var("PCK00011"));
        Arc::new(Ephemeris::load(&paths, Path::new(&gm), Path::new(&pck)).expect("kernels"))
    };
    LOADED.lock().expect("lock").entry(kernels.join(",")).or_insert_with(load).clone()
}

fn epoch() -> Epoch {
    let et: f64 = 802051269.1848934;
    Epoch::from_et_duration(Duration::from_seconds(et.trunc()) + Duration::from_seconds(et.fract()))
}

// The base's sample: q 1, w 0, r 7e6 x, v 7e3 y, 1 kg propellant.
fn input() -> In {
    In { propellant: 1.0, y: Vector6::new(7e6, 0.0, 0.0, 0.0, 7e3, 0.0), ..In::default() }
}

fn eu((command, error, _): &Out, n: usize) -> Vec<f64> {
    [&[*error][..], &command.torque[..n]].concat()
}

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

type Row = (&'static str, Control, Option<ControlError>);

fn refusal_rows() -> Vec<Row> {
    let [x, y, z] = axes();
    let w0 = |axis, inertia| vec![Wheel { inertia, ..wheel(axis) }, wheel(y), wheel(z)];
    let dump = |above, below| Some(Dump { above, below, gain: 1.0 });
    let big = UnitQuaternion::new_unchecked(Quaternion::identity() * 1.000002);
    let tilted = Target::Align(axis(x, Sun), axis(Vector3::new(1.0, 1e-7, 0.0), Sun));
    let parallel = Couple { force: x, position: x, ..pairs()[0] };
    let (v, a, sp, g) = (
        || Some(ControlError::Value),
        || Some(ControlError::Axis),
        || Some(ControlError::Span),
        || Some(ControlError::Gains),
    );
    let law = |bandwidth, damping| Law::Regulator { bandwidth, damping };
    let nan = f64::NAN;
    let nan_q =
        Target::Inertial(UnitQuaternion::new_unchecked(Quaternion::new(nan, 0.0, 0.0, 0.0)));
    let sensors = |attitude, bias| Sensors { attitude, bias, ..base().sensors };
    let couple = |c: Couple| Control { couples: vec![c], ..base() };
    vec![
        ("base", base(), None),
        ("7 wheels", Control { wheels: vec![wheel(x); 7], ..base() }, v()),
        ("6 wheels", Control { wheels: [x, y, z, x, y, z].map(wheel).to_vec(), ..base() }, None),
        ("13 couples", Control { couples: vec![pairs()[0]; 13], ..base() }, v()),
        ("12 couples", Control { couples: [pairs(), pairs()].concat(), ..base() }, None),
        ("dump no couple", Control { dump: dump(0.8, 0.2), ..base() }, v()),
        ("NaN J_s", Control { wheels: w0(x, nan), ..base() }, v()),
        ("J_s 0", Control { wheels: w0(x, 0.0), ..base() }, v()),
        (
            "u_max -1",
            Control {
                wheels: vec![Wheel { torque: -1.0, ..wheel(x) }, wheel(y), wheel(z)],
                ..base()
            },
            v(),
        ),
        ("period 0", Control { period: Duration::ZERO, ..base() }, v()),
        ("zeta -0.5", Control { law: law(0.1, -0.5), ..base() }, v()),
        ("isp 0", couple(Couple { isp: 0.0, ..pairs()[0] }), v()),
        ("min_on -0.01", couple(Couple { min_on: -0.01, ..pairs()[0] }), v()),
        ("min_on 0", couple(Couple { min_on: 0.0, ..pairs()[0] }), None),
        ("sigma_a -1e-3", Control { sensors: sensors(-1e-3, Vector3::zeros()), ..base() }, v()),
        ("NaN bias", Control { sensors: sensors(0.0, Vector3::new(nan, 0.0, 0.0)), ..base() }, v()),
        ("NaN station", towards(Geodetic { latitude: nan, ..turin() }), v()),
        ("NaN q", Control { target: nan_q, ..base() }, v()),
        ("|g| 1 + 9e-10", Control { wheels: w0(x * 1.0000000009, 1.0), ..base() }, None),
        ("|g| 1 + 2e-9", Control { wheels: w0(x * 1.000000002, 1.0), ..base() }, a()),
        ("|q| 1 + 2e-6", Control { target: Target::Inertial(big), ..base() }, a()),
        ("align x, n(1, 1e-7, 0)", Control { target: tilted, ..base() }, a()),
        ("wheels x, y", Control { wheels: vec![wheel(x), wheel(y)], ..base() }, sp()),
        ("r || F", couple(parallel), sp()),
        ("J_s,x 101", Control { wheels: w0(x, 101.0), ..base() }, sp()),
        ("wn 0.6", Control { law: law(0.6, 0.5), ..base() }, g()),
        ("below = above", Control { couples: pairs(), dump: dump(0.5, 0.5), ..base() }, g()),
    ]
}

// More rows, each one change of the base, in the group step 1 of the amendment gives it.
fn more_refusal_rows() -> Vec<Row> {
    let [x, y, z] = axes();
    let still = vec![Wheel { speed: 0.0, ..wheel(x) }, wheel(y), wheel(z)];
    let long_body = Target::Align(axis(x * 1.000000002, Frame(x)), axis(y, Frame(y)));
    let nan = Vector3::new(f64::NAN, 0.0, 0.0);
    let (v, a) = (|| Some(ControlError::Value), || Some(ControlError::Axis));
    let dump = |above, below, gain| Some(Dump { above, below, gain });
    let with_dump = |dump| Control { couples: pairs(), dump, ..base() };
    let big = UnitQuaternion::new_unchecked(Quaternion::identity() * 1.000002);
    let slew = |q0, d| Target::Slew([q0, UnitQuaternion::identity()], epoch(), d);
    let (q, d) = (UnitQuaternion::identity(), Duration::from_seconds(40.0));
    let long = |direction| Target::Align(axis(x, direction), axis(y, Frame(y)));
    vec![
        ("no actuator", Control { wheels: vec![], ..base() }, v()),
        ("Frame 1 + 2e-9", Control { target: long(Frame(x * 1.000000002)), ..base() }, a()),
        ("Rtn 1 + 2e-9", Control { target: long(Rtn(x * 1.000000002)), ..base() }, a()),
        ("slew q 1 + 2e-6", Control { target: slew(big, d), ..base() }, a()),
        ("slew D 0", Control { target: slew(q, Duration::ZERO), ..base() }, v()),
        ("slew D -1 s", Control { target: slew(q, Duration::from_seconds(-1.0)), ..base() }, v()),
        ("Damper 0", Control { law: Law::Damper { gain: 0.0 }, ..base() }, v()),
        ("dump gain 0", with_dump(dump(0.8, 0.2, 0.0)), v()),
        ("Omega_max 0", Control { wheels: still, ..base() }, v()),
        ("wn 0", Control { law: Law::Regulator { bandwidth: 0.0, damping: 0.5 }, ..base() }, v()),
        ("body axis 1 + 2e-9", Control { target: long_body, ..base() }, a()),
        ("NaN above", with_dump(dump(f64::NAN, 0.2, 1.0)), v()),
        ("NaN Frame", Control { target: long(Frame(nan)), ..base() }, v()),
    ]
}

// Infinities, and two groups broken at once: the earlier one of Value, Axis, Span, Gains is reported.
fn last_refusal_rows() -> Vec<Row> {
    let [x, y, z] = axes();
    let (v, a, sp, g) = (
        || Some(ControlError::Value),
        || Some(ControlError::Axis),
        || Some(ControlError::Span),
        || Some(ControlError::Gains),
    );
    let dump = |above, below| Some(Dump { above, below, gain: 1.0 });
    let with_dump = |dump| Control { couples: pairs(), dump, ..base() };
    let inf = vec![Wheel { torque: f64::INFINITY, ..wheel(x) }, wheel(y), wheel(z)];
    let sensors = Sensors { attitude: f64::INFINITY, ..base().sensors };
    let bad_dump = Some(Dump { above: 0.8, below: f64::NAN, gain: 1.0 });
    let law = Law::Regulator { bandwidth: 0.6, damping: 0.5 };
    let slow = Law::Regulator { bandwidth: 0.3, damping: 0.5 };
    let negative = Law::Regulator { bandwidth: 0.1, damping: -0.5 };
    let parallel = Target::Mode(x, axis(x, Frame(z)));
    let off_unit = vec![wheel(x * 1.000000002), wheel(y), wheel(z)];
    let rate = Sensors { rate: -1e-3, ..base().sensors };
    let nan = Vector3::new(f64::NAN, 0.0, 0.0);
    let at_nan = Couple { position: nan, ..pairs()[0] };
    let pushed_nan = Couple { force: nan, ..pairs()[0] };
    vec![
        (
            "T 2 s, wn 0.3",
            Control { period: Duration::from_seconds(2.0), law: slow, ..base() },
            g(),
        ),
        ("Mode axes parallel", Control { target: parallel, ..base() }, a()),
        ("Value and Axis", Control { wheels: off_unit, law: negative, ..base() }, v()),
        ("u_max inf", Control { wheels: inf, ..base() }, v()),
        ("sigma_a inf", Control { sensors, ..base() }, v()),
        ("sigma_w -1e-3", Control { sensors: rate, ..base() }, v()),
        ("NaN position", Control { couples: vec![at_nan], ..base() }, v()),
        ("NaN force", Control { couples: vec![pushed_nan], ..base() }, v()),
        ("above 1.1", with_dump(dump(1.1, 0.2)), g()),
        ("below 0", with_dump(dump(0.8, 0.0)), g()),
        ("dump no wheels", Control { wheels: vec![], ..with_dump(dump(0.8, 0.2)) }, v()),
        ("NaN below", Control { couples: pairs(), dump: bad_dump, ..base() }, v()),
        (
            "Axis and Span",
            Control { wheels: vec![wheel(x * 1.000000002), wheel(y)], ..base() },
            a(),
        ),
        ("Span and Gains", Control { wheels: vec![wheel(x), wheel(y)], law, ..base() }, sp()),
    ]
}

// Gaps found by removing each operand of `new`: rows that pin a tolerance or an operator from the accepted
// side (`None`) and checks that no other row reaches.
fn gap_refusal_rows() -> Vec<Row> {
    let [x, y, z] = axes();
    let (v, a, sp) =
        (|| Some(ControlError::Value), || Some(ControlError::Axis), || Some(ControlError::Span));
    let big = |n: f64| UnitQuaternion::new_unchecked(Quaternion::identity() * n);
    let (q0, e, d) = (UnitQuaternion::identity(), epoch(), Duration::from_seconds(40.0));
    let off = 1.000000002;
    let target = |t| Control { target: t, ..base() };
    let wheels = |w: Vec<Wheel>| Control { wheels: w, ..base() };
    let frames = |t: Axis, u: Axis| target(Target::Align(t, u));
    let law = Law::Regulator { bandwidth: 0.5, damping: 0.5 };
    let dump = Some(Dump { above: 1.0, below: 0.2, gain: 1.0 });
    // |x cross b2| is exactly 1e-6 in f64 (b2 is unit to 1e-16).
    let b2 = Vector3::new((1.0 - 1e-12f64).sqrt(), 1e-6, 0.0);
    assert_eq!(x.cross(&b2).norm(), 1e-6);
    // x, y and g = (0, cos 6e-5, sin 6e-5): the (y, z) block of the sum of g g^T is [1 + c^2, cs; cs, s^2], trace
    // 2, determinant s^2, so l_min = 1 - sqrt(1 - s^2) = 1.8e-9, against 1e-9 tr = 3e-9 (without tr: accepted).
    let tilted = Vector3::new(0.0, 6e-5f64.cos(), 6e-5f64.sin());
    // Six wheels of 1e308: S = diag(2e308, ...) overflows to infinity.
    let huge = [x, y, z, x, y, z].map(|axis| Wheel { inertia: 1e308, ..wheel(axis) });
    let align = |b: Vector3<f64>| Target::Align(axis(x, Sun), axis(b, Sun));
    vec![
        ("Rtn |q| 1 + 2e-6", target(Target::Rtn(big(1.000002))), a()),
        ("slew q1 1 + 2e-6", target(Target::Slew([q0, big(1.000002)], e, d)), a()),
        ("Align d2 1 + 2e-9", frames(axis(x, Frame(x)), axis(y, Frame(y * off))), a()),
        ("Mode d 1 + 2e-9", target(Target::Mode(z, axis(x, Frame(z * off)))), a()),
        ("Align b2 1 + 2e-9", frames(axis(x, Frame(x)), axis(y * off, Frame(y))), a()),
        ("couples only", Control { couples: pairs(), ..wheels(vec![]) }, None),
        ("|q| 1 + 5e-7", target(Target::Inertial(big(1.0000005))), None),
        ("align x, n(1, 2e-6, 0)", target(align(Vector3::new(1.0, 2e-6, 0.0).normalize())), None),
        ("|b1 x b2| = 1e-6", target(align(b2)), None),
        ("l_min 1.8e-9", wheels(vec![wheel(x), wheel(y), wheel(tilted)]), sp()),
        ("S overflows", wheels(huge.to_vec()), sp()),
        ("wn 0.5", Control { law, ..base() }, None),
        ("above 1", Control { couples: pairs(), dump, ..base() }, None),
        ("NaN longitude", towards(Geodetic { longitude: f64::NAN, ..turin() }), v()),
        ("NaN height", towards(Geodetic { height: f64::NAN, ..turin() }), v()),
        ("wheel x 1 - 2e-9", wheels(vec![wheel(x * 0.999999998), wheel(y), wheel(z)]), a()),
        ("|q| 1 - 2e-6", target(Target::Inertial(big(0.999998))), a()),
    ]
}

// Checks run in the order Value, Axis, Span, Gains; a NaN J_s breaks Value and Span: the first is reported.
// The base is accepted, so each other row fails for its change alone.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn refusals() {
    let (e, m) = (ephemeris(&[]), mass(&base().wheels));
    let mut t = Vec::new();
    for (case, c, want) in refusal_rows()
        .into_iter()
        .chain(more_refusal_rows())
        .chain(last_refusal_rows())
        .chain(gap_refusal_rows())
    {
        let got = Controller::new(e.clone(), c, &m).err();
        t.extend((got != want).then(|| format!("{case}: got {got:?}, want {want:?}")));
    }
    // Beside the table, which has one mass: I_dry = diag(101, 201, 301), per kg of propellant 10 1 (diag(10, 0, 0)
    // breaks the triangle inequality, so the whole diagonal), wheel x with J_s 101: I_dry - S has a zero in x, so
    // `Span`; with any propellant aboard the x entry would be 101 + 10 m - 101 > 0 and the control accepted.
    let dry = Matrix3::from_diagonal(&Vector3::new(101.0, 201.0, 301.0));
    let heavy = MassProperties::new(dry, Matrix3::identity() * 10.0).expect("physical");
    let c = Control {
        wheels: vec![
            Wheel { inertia: 101.0, ..wheel(Vector3::x()) },
            wheel(Vector3::y()),
            wheel(Vector3::z()),
        ],
        ..base()
    };
    let got = Controller::new(e, c, &heavy).err();
    t.extend((got != Some(ControlError::Span)).then(|| format!("dry inertia: got {got:?}")));
    assert!(t.is_empty(), "{t:#?}");
}

// K = 2 wn^2 J' = diag(2, 4, 6), C = 2 zeta wn J' = diag(10, 20, 30); dq_1..3 = (sin 0.1, 0, 0), dw = w.
// H_w = h = (1, 2, 3) + (0.1, -0.2, 0.3) = (1.1, 1.8, 3.3); J' w = (1, 4, 0); w x (J' w + H_w) = (0.01, 0.02, 0)
// x (2.1, 5.8, 3.3) = (0.066, -0.033, 0.016). tau = (-2 sin 0.1 - 0.1 + 0.066, -0.4 - 0.033, 0.016); u = -tau.
// Error 2 atan2(sin 0.1, cos 0.1) = 0.2. Wrong K sign: u_x -0.1657; wrong gyro sign: u_y 0.367.
// T 0.5 s with J_s 2 (J' is still diag(100, 200, 300): the dry inertia gains S): held (0.2, -0.4, 0.6) T is the same
// (0.1, -0.2, 0.3), so the same h and u; with T 1 the h would be (1.2, 1.6, 3.6). -q: dq = q_r^-1 q_m has a negative
// scalar part, and the sign that makes it >= 0 gives the same dq_v and error.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn regulator() {
    let (q, w) = (about(Vector3::x(), 0.2), Vector3::new(0.01, 0.02, 0.0));
    let slow = Control {
        period: Duration::from_seconds(0.5),
        wheels: axes().map(|a| Wheel { inertia: 2.0, ..wheel(a) }).to_vec(),
        ..base()
    };
    let go = |c: &Control, q, held: [f64; 3]| {
        let o = run(&[], c, In { q, w, h: pad(&[1.0, 2.0, 3.0]), held: pad(&held), ..input() });
        [eu(&o, 3), o.2.momentum[..3].to_vec()].concat()
    };
    let want = [0.2, 2.0 * 0.1f64.sin() + 0.034, 0.433, -0.016, 1.1, 1.8, 3.3];
    let negative = UnitQuaternion::new_unchecked(-q.into_inner());
    let mut t = Rows::default();
    t.row(TOL, "T 1", &go(&base(), q, [0.1, -0.2, 0.3]), &want);
    t.row(TOL, "T 0.5, J_s 2", &go(&slow, q, [0.2, -0.4, 0.6]), &want);
    t.row(TOL, "-q", &go(&base(), negative, [0.1, -0.2, 0.3]), &want);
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
    let o = run(&[], &c, In { q, z: [10.0, 0.0, 0.0, 2.0, 0.0, 0.0], ..input() });
    let want = [2.0 * 0.01f64.atan(), 0.02 + 0.02 / 1.0001f64.sqrt(), 2e-4, 0.015];
    Rows::default().row(TOL, "", &eu(&o, 3), &want);
}

// r x v = (0, 0, 4.9e10), w_o = (0, 0, 1e-3), r.v = 4.9e8, a_r = -2 (r.v) w_o / r^2 = (0, 0, -2e-8). C = [R, N x R, N]
// = [y, -x, z] = Rz(90), q_r = Rz(90) (x) Rx(90) = (0.5, 0.5, 0.5, 0.5) = q: error 0. q maps x to y to z to x, so
// q^-1 w_o = w_rB = (0, 1e-3, 0): with w = w_rB, dw = 0, w x w_rB = 0, w x J' w = 0; q^-1 a_r = (0, -2e-8, 0), tau =
// J' that = (0, -4e-6, 0). Product order reversed: error 2 pi / 3; a_r sign: u_y -4e-6.
// w = (2e-3, 1e-3, 0): dw = (2e-3, 0, 0), -C dw = (-0.02, 0, 0); J' w = (0.2, 0.2, 0), w x J' w = (0, 0, 2e-4);
// w x w_rB = (0, 0, 2e-6), J' (q^-1 a_r - that) = (0, -4e-6, -6e-4); tau = (-0.02, -4e-6, -4e-4), u = -tau.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn rtn() {
    let q = UnitQuaternion::new_normalize(Quaternion::new(1.0, 1.0, 1.0, 1.0));
    let c = Control { target: Target::Rtn(about(Vector3::x(), Q)), ..base() };
    let y = Vector6::new(0.0, 7e6, 0.0, -7e3, 70.0, 0.0);
    let go = |w| eu(&run(&[], &c, In { q, w, y, ..In::default() }), 3);
    let mut t = Rows::default();
    t.row(TOL, "w on the axis", &go(Vector3::y() * 1e-3), &[0.0, 0.0, 4e-6, 0.0]);
    t.row(TOL, "w off the axis", &go(Vector3::new(2e-3, 1e-3, 0.0)), &[0.0, 0.02, 4e-6, 4e-4]);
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
    let mode = Mode {
        name: String::new(),
        load: 0.0,
        data: 0.0,
        pointing: Some(-x),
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
    let near = |e: f64| {
        Target::Align(axis(x, Frame(x)), axis(y, Frame(Vector3::new(1.0, 0.0, e).normalize())))
    };
    go("|d1 x d2| 1.1e-6", near(1.1e-6), None, [Q, -2.0 * H, 0.0, 0.0]);
    go("|d1 x d2| 0.9e-6", near(0.9e-6), None, [0.0; 4]);
}

// q0 = 1, q1 = Rz(90): P = pi/2, ax = z, K_z 6, J'_zz 300. t = 0: s = 10 / 40 = 0.25, theta = P (s - sin(2 pi s) / 2 pi)
// = pi/8 - 1/4 = q's; w_r = P (1 - cos 2 pi s) / D = pi/80 = w; a_r = 2 pi P sin(2 pi s) / D^2 = pi^2 / 1600, tau_z =
// J'_zz a_r = 3 pi^2 / 16. t = -20: s = -0.25, held at q0 = q, 0. t = 40: s = 1.25, held at q1: error pi/2, dq_v =
// (0, 0, -H), tau_z = 6 H. t = -5: s = 1/8, sin = cos = H: theta = P (1/8 - H / 2 pi) = pi/16 - H/4, w_r = P (1 - H) / D
// = pi (1 - H) / 80, a_r = 2 pi P H / D^2 = pi^2 H / 1600, tau_z = 300 a_r = 3 pi^2 H / 16, error 0.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn slew() {
    let (z, q0, d) = (Vector3::z(), UnitQuaternion::identity(), Duration::from_seconds(40.0));
    let target = Target::Slew([q0, about(z, Q)], epoch() - 10.0 * Unit::Second, d);
    let c = Control { target, ..base() };
    let at = |t, q, w| eu(&run(&[], &c, In { t, q, w: z * w, ..input() }), 3);
    let mut r = Rows::default();
    r.row(
        TOL,
        "t 0",
        &at(0.0, about(z, PI / 8.0 - 0.25), PI / 80.0),
        &[0.0, 0.0, 0.0, -3.0 * PI * PI / 16.0],
    );
    let (theta, w_r) = (PI / 16.0 - H / 4.0, PI * (1.0 - H) / 80.0);
    r.row(
        TOL,
        "t -5",
        &at(-5.0, about(z, theta), w_r),
        &[0.0, 0.0, 0.0, -3.0 * PI * PI * H / 16.0],
    );
    r.row(TOL, "t -20", &at(-20.0, q0, 0.0), &[0.0; 4]);
    r.row(TOL, "t 40", &at(40.0, q0, 0.0), &[Q, 0.0, 0.0, -6.0 * H]);
}

// `INIT` and `ET_MASK` of tests/access.rs, the epoch to the nanosecond.
fn orbit() -> Vector6<f64> {
    let r = Vector3::new(5896957.499957076, 3404609.9999999995, 0.0);
    let v = Vector3::new(-2388.063276978523, 4136.246927416231, 6025.971999802136);
    Vector6::from_iterator(r.iter().chain(&v).copied())
}

// The truth is the TRIAD of x to the apparent Sun (ADR 0018: the direction one light time back, the distance now;
// a geometric Sun is 1e-4 rad off) less r, and z to z: error 0; w_r = 0, hence u = 0. Both forms of target. At t =
// 3600 s the lookups are at epoch + t (the Sun moves 2.5e-3 rad). Sun-centred, the apparent Sun is the centre: -r.
#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn sun() {
    let ([x, _, z], e) = (axes(), ephemeris(&["DE440S"]));
    let from_earth = |t: f64| {
        let at = |back: f64| {
            let epoch = epoch() + Duration::from_seconds(t - back);
            e.state(10, EARTH, epoch).expect("DE440s").position
        };
        let distance = at(0.0).norm();
        let sun = at(distance / 299_792_458.0).normalize() * distance;
        (sun - orbit().fixed_rows::<3>(0)).normalize()
    };
    let (align, mode) =
        (Target::Align(axis(x, Sun), axis(z, Frame(z))), Target::Mode(x, axis(z, Frame(z))));
    let (r, sun_centred) =
        (Vector6::new(1e11, 5e10, 2e10, 0.0, 3e4, 0.0), FrameId { centre: 10, orientation: 1 });
    let rows = [
        ("align x to Sun", align.clone(), None, 0.0, from_earth(0.0), orbit()),
        ("Mode x, z to z", mode, None, 0.0, from_earth(0.0), orbit()),
        ("t 3600", align.clone(), None, 3600.0, from_earth(3600.0), orbit()),
        ("Sun-centred", align, Some(sun_centred), 0.0, -r.fixed_rows::<3>(0).normalize(), r),
    ];
    let mut t = Rows::default();
    for (case, target, frame, dt, d1, y) in rows {
        let (q, c) = (triad([x, z], [d1, z]), Control { target, ..base() });
        let o = run(&["DE440S"], &c, In { q, t: dt, frame, y, ..In::default() });
        t.row(TOL, case, &eu(&o, 3), &[0.0; 4]);
    }
}

fn turin() -> Geodetic {
    Geodetic { latitude: 45f64.to_radians(), longitude: 7.5f64.to_radians(), height: 300.0 }
}

fn towards(location: Geodetic) -> Control {
    let station = Station { location, mask: vec![(0.0, 0.0)], availability: None };
    let [x, _, z] = axes();
    Control {
        target: Target::Align(axis(x, Direction::Station(station)), axis(z, Frame(z))),
        ..base()
    }
}

// d = n(p - r), d' = (I - d d^T)(p' - v) / |p - r| with [p; p'] the station in J2000 axes; q = TRIAD(x to d, z to z) =
// q_r, w_r = d x d', w = 0: dw = -q^-1 w_r, tau = -C dw, u = -C q^-1 w_r with C = diag(10, 20, 30). Without the Earth
// orientation kernel the lookup fails: error NaN, tau 0 although the truth is off target and turning.
#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn station() {
    let ([x, _, z], y, kernels) = (axes(), orbit(), ["DE440S", "EARTH_BPC"]);
    let Target::Align(Axis { to: Direction::Station(s), .. }, _) = towards(turin()).target else {
        panic!()
    };
    let p = s.inertial(&ephemeris(&kernels), EARTH, epoch()).expect("orientation");
    let (rho, dv) =
        (p.fixed_rows::<3>(0) - y.fixed_rows::<3>(0), p.fixed_rows::<3>(3) - y.fixed_rows::<3>(3));
    let d = rho.normalize();
    let q = triad([x, z], [d, z]);
    let w_r = d.cross(&((dv - d * d.dot(&dv)) / rho.norm()));
    let u = -(q.inverse() * w_r).component_mul(&Vector3::new(10.0, 20.0, 30.0));
    let o = run(&kernels, &towards(turin()), In { q, y, ..In::default() });
    Rows::default().row(TOL, "", &eu(&o, 3), &[0.0, u.x, u.y, u.z]);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn no_coverage() {
    let (q, w) = (about(Vector3::x(), 0.2), Vector3::new(0.01, 0.02, 0.0));
    let o = run(&["DE440S"], &towards(turin()), In { q, w, y: orbit(), ..In::default() });
    assert!(o.1.is_nan());
    Rows::default().row(TOL, "", &o.0.torque[..3], &[0.0; 3]);
}

// J' = diag(100, 200, 300), tau = -0.1 J' w_m = (-1, 0, 0) (w_m = b = 0.1 x; the true w is 0). G G^T = S has the xy
// block [1.36 .48; .48 1.64], det 1.36 1.64 - 0.48^2 = 2, so S^-1 x = (1.64, -0.48, 0) / 2 = (0.82, -0.24, 0) and
// u = G^T S^-1 x = (0.82, -0.24, 0, 0.6 0.82 - 0.8 0.24 = 0.3). Limits, Omega = (0, -100.5, 0, 99.9), Omega_max 100:
// wheel 1 only slows, u_1 in [0, 200.5] gives 0; wheel 3 u_3 <= (100 - 99.9) / 1 = 0.1; wheel 0 |u| <= 0.5.
// (w_m in Omega: u_3 0.16.) Wheel 3 out: G = 1, u = x.
// T 0.5, J_s 2, w = (-0.5, 0.1, 0), J_s / T = 4: w_m = (-0.4, 0.1, 0), tau = -0.1 (-40, 20, 0) = (4, -2, 0); the Gram
// inverse of the xy block is [.82 -.24; -.24 .68], (-4, 2) gives (-3.76, 2.32), u = (-3.76, 2.32, 0, 0.6 (-3.76) +
// 0.8 2.32 = -0.4). Omega_0 = -200/2 + 0.5 = -99.5: u_0 >= (-100 + 99.5) 4 = -2; Omega_1 = 199.7/2 - 0.1 = 99.75:
// u_1 <= (100 - 99.75) 4 = 1; wheel 3 is inside its bounds. (Without w: u_0 0, u_1 0.6.)
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn wheels() {
    let mut c = Control { law: Law::Damper { gain: 0.1 }, ..base() };
    c.wheels.push(wheel(Vector3::new(0.6, 0.8, 0.0)));
    c.sensors.bias = Vector3::x() * 0.1;
    let mut limited = c.clone();
    limited.wheels.iter_mut().for_each(|w| w.speed = 100.0);
    limited.wheels[0].torque = 0.5;
    let mut slow = c.clone();
    slow.period = Duration::from_seconds(0.5);
    slow.wheels.iter_mut().for_each(|w| (w.speed, w.inertia) = (100.0, 2.0));
    let u = |c: &Control, i: In| run(&[], c, i).0.torque[..4].to_vec();
    let (h, w) = (pad(&[-200.0, 199.7]), Vector3::new(-0.5, 0.1, 0.0));
    let mut t = Rows::default();
    t.row(TOL, "free", &u(&c, input()), &[0.82, -0.24, 0.0, 0.3]);
    let h_limits = pad(&[0.0, -100.5, 0.0, 99.9]);
    t.row(TOL, "limits", &u(&limited, In { h: h_limits, ..input() }), &[0.5, 0.0, 0.0, 0.1]);
    t.row(TOL, "wheel 3 out", &u(&c, In { out: 8, ..input() }), &[1.0, 0.0, 0.0, 0.0]);
    t.row(TOL, "T 0.5, J_s 2, w", &u(&slow, In { w, h, ..input() }), &[-2.0, 1.0, 0.0, -0.4]);
}

// Wheels out, so tau_c = tau = -J' w = (1/3, -1/7, 0.01); D = [x -x y -y z -z], D D^T = 2, f = D^T tau / 2 = (1/6,
// -1/6, -1/14, 1/14, 0.005, -0.005); dropping f < 0 leaves A = {0, 3, 4}, D_A D_A^T = 1, f = (1/3, 1/7, 0.01); t =
// floor(f 1e9) ns = 0.333333333, 0.142857142 (rounded: ..143), 0.01 s < min_on: 0. mdot = 2 0.5 / (200 9.80665) =
// 5.098581064889641e-4 kg/s, M = mdot (0.333333333 + 0.142857142), 1 - M = 0.99975721042609. w = (-0.02, 0.005, 0):
// tau = (2, -1, 0), f = (1, -1, -0.5, 0.5, 0, 0), drop couples 1, 2: D_A D_A^T = diag(1, 1, 2), f = (2, 1, 0, 0) / 2
// = (1, 0.5) (0.5 s is a whole ns: TICK), 1 - 1.5 mdot = 0.99923521284027. Couple 0 out: A = {3, 4} after the drops,
// f_3 = 1/7, 1 - 0.142857142 mdot = 0.99992716312808. 1e-4 kg: M = 2.4279e-4 > 1e-4, t = floor_ns(t 1e-4 / M) =
// 0.1372931 (137293100.2 ns), 0.058839899 (58839899.8 ns); left 1e-4 - mdot (0.1372931 + 0.058839899) = 5.1e-13: TOL.
// Couple 3 (-y) out: D_A = [x, -x, y, z, -z], D_A D_A^T = diag(2, 1, 2), f = (1/6, -1/6, -1/7, 0.005, -0.005); A = {0, 4}
// gives f = (1/3, 0.01): on_0 = 0.333333333, on_4 below min_on, 1 - 0.333333333 mdot = 0.99983004729801. tau_x only
// (w = -tau_x / 100): f_0 = tau_x, 0.0200000004 s floors to 20000000 ns = min_on, which fires (1 - 0.02 mdot =
// 0.99998980283787); 0.0199999996 floors to 19999999 ns, below it: 0. Wheels live, no dump, w = (0, 1e-3, 0): tau =
// -J' w = (0, -0.2, 0), tau_c = 0 (step d): every on_j = 0, propellant 1, u = -tau = (0, 0.2, 0).
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn couples() {
    let c = Control { law: Law::Damper { gain: 1.0 }, couples: pairs(), ..base() };
    let go = |w: [f64; 3], out, propellant| {
        let (command, _, state) = run(&[], &c, In { w: w.into(), out, propellant, ..input() });
        [command.on[..6].to_vec(), vec![state.propellant]].concat()
    };
    let w1 = [-1.0 / 300.0, 1.0 / 1400.0, -1.0 / 30000.0];
    let mut t = Rows::default();
    t.row(
        TOL,
        "w1",
        &go(w1, 7, 1.0),
        &[0.333333333, 0.0, 0.0, 0.142857142, 0.0, 0.0, 0.99975721042609],
    );
    t.row(
        TOL,
        "couple 0 out",
        &go(w1, 263, 1.0),
        &[0.0, 0.0, 0.0, 0.142857142, 0.0, 0.0, 0.99992716312808],
    );
    t.row(
        TOL,
        "couple 3 out",
        &go(w1, 7 + (1 << 11), 1.0),
        &[0.333333333, 0.0, 0.0, 0.0, 0.0, 0.0, 0.99983004729801],
    );
    t.row(TOL, "1e-4 kg", &go(w1, 7, 1e-4), &[0.1372931, 0.0, 0.0, 0.058839899, 0.0, 0.0, 0.0]);
    t.row(
        TICK,
        "w2",
        &go([-0.02, 0.005, 0.0], 7, 1.0),
        &[1.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.99923521284027],
    );
    let o = run(&[], &c, In { w: Vector3::y() * 1e-3, ..input() });
    let want = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.2, 0.0];
    let got = [o.0.on[..6].to_vec(), vec![o.2.propellant], o.0.torque[..3].to_vec()].concat();
    t.row(TOL, "live wheels, no dumping", &got, &want);
    let on = |tau_x: f64| go([-tau_x / 100.0, 0.0, 0.0], 7, 1.0);
    t.row(
        TOL,
        "pulse = min_on",
        &on(0.0200000004),
        &[0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.99998980283787],
    );
    t.row(TOL, "pulse 1 ns below", &on(0.0199999996), &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
}

// Omega_0 = h_0 (w = 0), rho = h_0 / 1000: 0.9 > 0.8 starts, 0.5 keeps either state, 0.15 < 0.2 stops; wheel 0 out:
// rho = 0 (wheels y, z at 0), off. tau_c = -0.001 (h_0, 0, 0); f = D^T tau_c / 2 drops +x (-h_0/2000 < 0), then
// D_A D_A^T = diag(1, 2, 2) and f_1 (-x) = h_0 / 1000, the rest 0: on_1 = 0.9 s or 0.5 s (whole ns: TICK).
// u_0 = (sum d t / T - tau)_x = -on_1 (tau = 0 with w = 0, q = 1). rho 0.8 while off and 0.2 while on keep their state.
// T 0.5, w = (0, 1e-3, 0), h = (912.3456789, 0, -123.4567891): tau = -J' w = (0, -0.2, 0), rho 0.9123 starts dumping,
// tau_c = (-0.9123456789, 0, 0.1234567891), f_1 (-x) = 0.9123456789, f_4 (+z) = 0.1234567891; t = floor(f 5e8) ns =
// 0.456172839, 0.061728394 s; u = sum d t / T - tau = (-0.912345678, 0.2, 0.123456788).
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn dumping() {
    let dump = Some(Dump { above: 0.8, below: 0.2, gain: 0.001 });
    let c = Control { law: Law::Damper { gain: 1.0 }, couples: pairs(), dump, ..base() };
    let go = |h0, out, dumping| {
        let (command, _, state) = run(&[], &c, In { h: pad(&[h0]), out, dumping, ..input() });
        vec![f64::from(state.dumping), command.on[1], command.torque[0]]
    };
    let mut t = Rows::default();
    t.row(TICK, "900 starts", &go(900.0, 0, false), &[1.0, 0.9, -0.9]);
    t.row(TICK, "500 stays off", &go(500.0, 0, false), &[0.0; 3]);
    t.row(TICK, "500 stays on", &go(500.0, 0, true), &[1.0, 0.5, -0.5]);
    t.row(TICK, "150 stops", &go(150.0, 0, true), &[0.0; 3]);
    t.row(TICK, "wheel 0 out", &go(900.0, 1, false), &[0.0; 3]);
    t.row(TICK, "rho = above, off", &go(800.0, 0, false), &[0.0; 3]);
    t.row(TICK, "rho = below, on", &go(200.0, 0, true), &[1.0, 0.2, -0.2]);
    let fast = Control { period: Duration::from_seconds(0.5), ..c.clone() };
    let i = In { h: pad(&[912.3456789, 0.0, -123.4567891]), w: Vector3::y() * 1e-3, ..input() };
    let u = run(&[], &fast, i).0.torque;
    t.row(TOL, "sum of pulses, T 0.5", &u[..3], &[-0.912345678, 0.2, 0.123456788]);
}

// S = x x^T + 2 g g^T, g = (0, 0.6, 0.8): [1 0 0; 0 0.72 0.96; 0 0.96 1.28]; U = 0.1 x - 0.2 g = (0.1, -0.12, -0.16).
// Pulses end at 100.5 and 100.75, which cut the pieces from 100.25. H_w = x (2 + 0.1 dt) + g (-1 - 0.2 dt), dt =
// from - 100: dt = 0.25: (2.025, -0.63, -0.84), then + U 0.25 = (0.025, -0.03, -0.04) a piece. L_c = sum d_j for
// on_j > dt: x + y, then y (0.5 > 0.5 fails), then none.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn drive() {
    let [x, y, z] = axes();
    let wheels = vec![wheel(x), Wheel { inertia: 2.0, ..wheel(Vector3::new(0.0, 0.6, 0.8)) }];
    let couple = |position, force| Couple { position, force, isp: 200.0, min_on: 0.0 };
    let c = Control { wheels, couples: vec![couple(y / 2.0, z), couple(z / 2.0, x)], ..base() };
    let k = Controller::new(ephemeris(&[]), c.clone(), &mass(&c.wheels)).expect("valid");
    let command = Command { torque: pad(&[0.1, -0.2]), on: pad(&[0.5, 0.75]) };
    let state = ControlState { momentum: pad(&[2.0, -1.0]), propellant: 1.0, dumping: false };
    let spin = [1.0, 0.0, 0.0, 0.0, 0.72, 0.96, 0.0, 0.96, 1.28];
    let mut t = Rows::default();
    let mut from = 100.25;
    for (until, h, l) in [
        (100.5, [2.025, -0.63, -0.84], [1.0, 1.0, 0.0]),
        (100.75, [2.05, -0.66, -0.88], [0.0, 1.0, 0.0]),
        (101.0, [2.075, -0.69, -0.92], [0.0; 3]),
    ] {
        let d = k.drive(100.0, &command, &state, from, 101.0);
        let (m, c, u, i) = (d.momentum, d.torque, d.couples, d.spin);
        let got = [&[d.start, d.until][..], m.as_slice(), c.as_slice(), u.as_slice(), i.as_slice()]
            .concat();
        t.row(
            TOL,
            "piece",
            &got,
            &[&[from, until][..], &h, &[0.1, -0.12, -0.16], &l, &spin].concat(),
        );
        from = until;
    }
}

// d = 2 r x F = x, 1 N m, on from 18 to 18.025831106 s. In f64 that cut less 18 rounds below 0.025831106, so the piece
// after it is dark only if t_k + on_j decides. 1 ns before the cut the couple is still lit: no tolerance.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_pulse_ends_at_its_cut() {
    let c = Control { couples: pairs(), ..base() };
    let k = Controller::new(ephemeris(&[]), c.clone(), &mass(&c.wheels)).expect("valid");
    let command = Command { torque: [0.0; 6], on: pad(&[0.025831106]) };
    let state = ControlState { momentum: [0.0; 6], propellant: 1.0, dumping: false };
    let piece = |from| k.drive(18.0, &command, &state, from, 19.0);
    let first = piece(18.0);
    let mut t = Rows::default();
    for (case, d, until, l) in [
        ("pulse", first, 18.025831106, 1.0),
        ("1 ns left", piece(18.025831105), 18.025831106, 1.0),
        ("after the cut", piece(first.until), 19.0, 0.0),
    ] {
        t.row(TOL, case, &[&[d.until][..], d.couples.as_slice()].concat(), &[until, l, 0.0, 0.0]);
    }
}

// r x v = 0 (y = 0) leaves no target only where the RTN axes are needed: `Rtn`(1) gives error NaN and tau 0; `Inertial`
// keeps its target. With q = Rx(0.2), w = (0.01, 0.02, 0), h = 0: dq_1..3 = (sin 0.1, 0, 0), dw = w, J' w = (1, 4, 0),
// w x J' w = (0, 0, 0.02), tau = (-2 sin 0.1 - 0.1, -0.4, 0.02), u = -tau, error 0.2.
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn degenerate_orbit() {
    let (q, w) = (about(Vector3::x(), 0.2), Vector3::new(0.01, 0.02, 0.0));
    let go = |target| run(&[], &Control { target, ..base() }, In { q, w, ..In::default() });
    let rtn = go(Target::Rtn(UnitQuaternion::identity()));
    assert!(rtn.1.is_nan());
    Rows::default().row(TOL, "Rtn", &rtn.0.torque[..3], &[0.0; 3]);
    let inertial = eu(&go(Target::Inertial(UnitQuaternion::identity())), 3);
    Rows::default().row(TOL, "Inertial", &inertial, &[0.2, 2.0 * 0.1f64.sin() + 0.1, 0.4, -0.02]);
}

// a = (1, 2, 2) / 3, b = (2, 1, -2) / 3, c = (2, -2, 1) / 3 are orthonormal, a = c x b, b = a x c, c = b x a, so the
// thrusters give d = 2 r x F = a, 1e-4 b, 2e-4 c N m. D D^T = a a^T + 1e-8 b b^T + 4e-8 c c^T, its inverse has the
// reciprocals, so f_j = d_j . tau / |d_j|^2 and tau = 0.5 d_0 + 0.4 d_1 + 0.3 d_2 gives f = (0.5, 0.4, 0.3), T 1 s. No
// wheels: J' = diag(100, 200, 300), tau = -J' w. A rounding E of X = D D^T moves f by D^T X^-1 E X^-1 tau, at most 1e4
// |E| |0.5 a + 4e3 b + 1.5e3 c| = 4.3e7 |E|: 1e-7 for |E| = 10 eps, in the sum and the solver. (nalgebra's 3x3 SVD,
// which squares X: f_1 0.397, f_2 0.239.)
#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn couples_of_unequal_moments() {
    let [a, b, c] =
        [[1.0, 2.0, 2.0], [2.0, 1.0, -2.0], [2.0, -2.0, 1.0]].map(|v| Vector3::from(v) / 3.0);
    let couple = |position, force| Couple { position, force, isp: 200.0, min_on: 0.0 };
    let control = Control {
        law: Law::Damper { gain: 1.0 },
        wheels: vec![],
        couples: vec![couple(c, b / 2.0), couple(a, c * 0.5e-4), couple(b, a * 1e-4)],
        ..base()
    };
    let tau = 0.5 * a + 0.4e-4 * b + 0.6e-4 * c;
    let w = -tau.component_div(&Vector3::new(100.0, 200.0, 300.0));
    let on = run(&[], &control, In { w, ..input() }).0.on;
    Rows::default().row(1e-7, "", &on[..3], &[0.5, 0.4, 0.3]);
}
