//! A restore of a split segment's attitude (ADR 0049) continues the run bit for bit across a force's edge
//! (ADR 0028). RK4 takes its configured step again after a cut (ADR 0053, "As built").

use apsis_core::attitude::MassProperties;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{
    Checkpoint, EventFunction, Integrator, Method, Propagator, RawAttitude,
};
use hifitime::Epoch;
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3, Vector6};

const MU: f64 = 3.986004418e14;
/// The segment's end, s.
const END: f64 = 100.0;
/// The body rate at t = 0, rad/s.
const RATE: [f64; 3] = [0.01, 0.02, 0.005];

type Forces = Vec<Box<dyn ForceModel>>;

/// Where the push starts.
#[derive(Clone, Copy, Debug)]
enum Edge {
    /// At this time, s.
    Time(f64),
    /// Where z passes this, m.
    Height(f64),
}

impl EventFunction for Edge {
    fn value(&self, _: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        match *self {
            Self::Time(e) => t - e,
            Self::Height(z) => y[2] - z,
        }
    }
}

/// 1 m/s^2 along x from `from` on, with `edges` to say where that is.
struct Push {
    from: Edge,
    edges: Vec<Box<dyn EventFunction>>,
}

impl ForceModel for Push {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        if self.from.value(s, t, y) >= 0.0 {
            a.x += 1.0;
        }
    }
    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}

/// Point-mass gravity, its gradient torque included.
fn coast() -> Forces {
    vec![Box::new(PointMass { mu: MU })]
}

fn pushed(from: Edge, edges: Vec<Box<dyn EventFunction>>) -> Forces {
    let mut forces = coast();
    forces.push(Box::new(Push { from, edges }));
    forces
}

fn edged(from: Edge) -> Forces {
    pushed(from, vec![Box::new(from)])
}

/// Undriven, no thrust: the attitude is integrated apart from the orbit.
fn segment() -> Segment {
    let inertia = Matrix3::new(100.0, 3.0, -2.0, 3.0, 150.0, 4.0, -2.0, 4.0, 200.0);
    let mass = MassProperties::new(inertia, Matrix3::zeros()).expect("physical");
    Segment {
        epoch: Epoch::from_et_seconds(1e8),
        frame: FrameId { centre: 10, orientation: 1 },
        mass: 750.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: Some(mass.at(0.0)),
        flight: None,
    }
}

/// r = 6878e3 m on x, 1.005 circular speed at 51.6 deg, tumbling at [`RATE`].
fn start() -> Checkpoint {
    let (r, i) = (6878e3, 51.6_f64.to_radians());
    let v = (MU / r).sqrt() * 1.005;
    let y = Vector6::new(r, 0.0, 0.0, 0.0, v * i.cos(), v * i.sin());
    let attitude = RawAttitude { q: Quaternion::identity(), rate: RATE.into(), h: 0.0 };
    Checkpoint { t: 0.0, y, h: 0.0, phi: None, attitude: Some(attitude) }
}

/// The checkpoint after each step from `at` to `end`.
fn fly(forces: &Forces, method: Method, end: f64, at: &Checkpoint) -> Vec<Checkpoint> {
    let integrator = Integrator { method, max_steps: 100_000 };
    let mut p = Propagator::restore(segment(), forces, &integrator, end, *at).expect("valid");
    let mut saves = Vec::new();
    loop {
        let done = p.step().expect("step");
        saves.push(p.checkpoint());
        if done {
            return saves;
        }
    }
}

fn last(saves: &[Checkpoint]) -> (Checkpoint, RawAttitude) {
    let end = *saves.last().expect("a step");
    (end, end.attitude.expect("an attitude"))
}

/// How the restores from every checkpoint of the run from `from` to `end` differ from it, `None` if each later
/// checkpoint is equal.
fn restores(
    forces: &Forces,
    label: &str,
    method: Method,
    end: f64,
    from: &Checkpoint,
) -> Option<String> {
    let saves = fly(forces, method, end, from);
    let want = last(&saves).1.q;
    let (mut differ, mut worst) = (0, 0.0_f64);
    for (i, at) in saves[..saves.len() - 1].iter().enumerate() {
        let again = fly(forces, method, end, at);
        if again != saves[i + 1..] {
            differ += 1;
            worst = worst.max((last(&again).1.q - want).norm());
        }
    }
    let of = saves.len() - 1;
    (differ > 0).then(|| {
        format!("{label}, {method:?}: {differ} of {of} restores differ, end q by up to {worst:e}")
    })
}

fn assert_restores(cases: impl IntoIterator<Item = (Edge, Method)>) {
    let differs = |(e, m)| restores(&edged(e), &format!("{e:?}"), m, END, &start());
    let failed: Vec<String> = cases.into_iter().filter_map(differs).collect();
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

fn rk4(step: f64) -> Method {
    Method::Rk4 { step }
}

#[test]
fn rk4_restores_across_a_time_edge_inside_a_step() {
    assert_restores([(Edge::Time(23.0), rk4(10.0)), (Edge::Time(23.4), rk4(1.0))]);
}

/// A cut that leaves 99 % or more of a step is made good by the next whole step.
#[test]
fn rk4_restores_across_a_time_edge_on_a_steps_start() {
    assert_restores([10.0, 1.0].map(|h| (Edge::Time(20.0), rk4(h))));
}

/// 2 ms in: an edge under 1 ms after a step's start is not cut (ADR 0028).
#[test]
fn rk4_restores_across_a_time_edge_just_after_a_steps_start() {
    assert_restores([10.0, 1.0].map(|h| (Edge::Time(20.002), rk4(h))));
}

/// A cut that leaves 99 % or more of a step is made good by the next whole step.
#[test]
fn rk4_restores_across_a_time_edge_1_ms_before_a_steps_end() {
    assert_restores([10.0, 1.0].map(|h| (Edge::Time(29.999), rk4(h))));
}

/// z = 150 km, passed 25 s in.
#[test]
fn rk4_restores_across_a_state_edge() {
    assert_restores([10.0, 1.0].map(|h| (Edge::Height(150e3), rk4(h))));
}

#[test]
fn adaptive_methods_restore_across_edges() {
    let (rtol, atol) = (1e-10, 1e-10);
    let methods = [Method::Dopri5 { rtol, atol }, Method::Dop853 { rtol, atol }];
    let edges = [23.0, 20.0, 20.002, 29.999].map(Edge::Time).into_iter();
    let edges = edges.chain([Edge::Height(150e3)]);
    assert_restores(edges.flat_map(|e| methods.map(|m| (e, m))));
}

/// The end's y, q and w bits without an edge, recorded on `main` at db0772f1: a pin against the fix moving
/// them, not a reference for their values.
const COAST: [(f64, [u64; 13]); 2] = [
    (
        10.0,
        [
            0x415a_13b2_c3ba_082e,
            0x411c_f23b_5cf9_3ee6,
            0x4122_42b1_6276_cdaa,
            0xc08a_4682_6659_0810,
            0x40b2_732b_2b80_adda,
            0x40b7_4727_de0a_f71c,
            0x3fd1_020a_43fe_477c,
            0x3feb_39be_d3c9_78a1,
            0x3fc4_9f76_7c3a_bf6e,
            0x3fdb_1ea3_1a55_8432,
            0x3f75_cfe5_dbc5_11cd,
            0x3f96_7d5e_dcc4_1368,
            0x3f58_398a_a6af_3712,
        ],
    ),
    (
        1.0,
        [
            0x415a_13b2_c3ba_0948,
            0x411c_f23b_5d09_09a6,
            0x4122_42b1_6280_c404,
            0xc08a_4682_664c_30bd,
            0x40b2_732b_2b80_af11,
            0x40b7_4727_de0a_f8a3,
            0x3fd1_0209_18f6_1512,
            0x3feb_39bf_e9e8_d081,
            0x3fc4_9f7d_3e65_9f11,
            0x3fdb_1e9e_1311_92d9,
            0x3f75_cfe5_a67f_976e,
            0x3f96_7d5e_df06_5102,
            0x3f58_398a_3158_a4c1,
        ],
    ),
];

#[test]
fn rk4_without_an_edge_keeps_its_bits() {
    for (step, want) in COAST {
        let (end, a) = last(&fly(&coast(), rk4(step), END, &start()));
        let got: Vec<u64> =
            end.y.iter().chain(a.q.coords.iter()).chain(&a.rate).map(|x| x.to_bits()).collect();
        assert_eq!(got, want, "step {step}: {got:#018x?}");
    }
}

#[test]
fn rk4_without_an_edge_restores() {
    for step in [10.0, 1.0] {
        assert_eq!(restores(&coast(), "no edge", rk4(step), END, &start()), None);
    }
}

/// The step, the start's t and the segment's end, s: the end is 1.01 steps after a checkpoint, to within ulps,
/// where the steps before it, summed, have left a step's length a few ulps under the configured one. Found by
/// sweeping the ulps about such ends. From t = 0 every t of a 10 s run is exact, hence the start at 2.3 s.
const AIMED: [(f64, f64, f64); 6] = [
    (10.0, 2.3, 42.39999999999999),
    (9.7, 0.0, 329.89699999999976),
    (9.7, 0.0, -329.89699999999976),
    (1.1, 0.0, 8.810999999999998),
    (1.1, 0.0, -8.810999999999998),
    (0.7, 0.0, 9.107),
];

#[test]
fn rk4_without_an_edge_restores_a_last_step_of_1_01_steps() {
    let differs = |(step, t, end): (f64, f64, f64)| {
        let from = Checkpoint { t, ..start() };
        let saves = fly(&coast(), rk4(step), end, &from);
        // The case aimed at: the last step is 1.01 steps to 2 ulps of the end, each at most 2 eps |end|.
        let taken = (end - saves[saves.len() - 2].t).abs();
        assert!((taken - 1.01 * step).abs() <= 4.0 * f64::EPSILON * end.abs(), "{end}: {taken}");
        restores(&coast(), &format!("step {step} to {end}"), rk4(step), end, &from)
    };
    let failed: Vec<String> = AIMED.into_iter().filter_map(differs).collect();
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

/// Each run, forward and backward, at 10 s and 1 s to an end that cuts the last step (95 s) or lengthens it
/// (100.05 s): every checkpoint's stored attitude step is the configured one, signed as the run travels.
fn assert_stores_the_configured_step(forces: impl Fn(f64) -> Forces) {
    let mut failed = Vec::new();
    for sign in [1.0, -1.0] {
        for (step, end) in [(10.0, 95.0), (10.0, 100.05), (1.0, 95.5), (1.0, 100.005)] {
            let saves = fly(&forces(sign), rk4(step), sign * end, &start());
            let stored = saves.iter().map(|c| (c.t, c.attitude.expect("an attitude").h));
            let want = sign * step;
            let other: Vec<_> = stored.filter(|x| x.1.to_bits() != want.to_bits()).collect();
            if let Some((t, h)) = other.first() {
                let (n, of) = (other.len(), saves.len());
                failed.push(format!("{want} s to {}: {h} at t {t}, {n} of {of}", sign * end));
            }
        }
    }
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

#[test]
fn rk4_without_an_edge_stores_its_configured_step_after_every_step() {
    assert_stores_the_configured_step(|_| coast());
}

/// The edge 23 s into the run, either way.
#[test]
fn rk4_with_an_edge_stores_its_configured_step_after_every_step() {
    assert_stores_the_configured_step(|sign| edged(Edge::Time(sign * 23.0)));
}

/// The attitude at the end of the run with the edge at `e` against two segments cut there by hand, the first
/// without the push and the second with it throughout: the angle between them, rad, and the rate's, rad/s.
fn apart_from_two_segments(e: f64, step: f64) -> [f64; 2] {
    let whole = last(&fly(&edged(Edge::Time(e)), rk4(step), END, &start())).1;
    let (cut, _) = last(&fly(&coast(), rk4(step), e, &start()));
    let after = pushed(Edge::Time(f64::NEG_INFINITY), Vec::new());
    let two = last(&fly(&after, rk4(step), END, &cut)).1;
    let [a, b] = [whole, two].map(|x| UnitQuaternion::from_quaternion(x.q));
    [a.angle_to(&b), (whole.rate - two.rate).norm()]
}

#[test]
fn rk4_attitude_across_an_edge_is_that_of_two_segments_cut_there() {
    let w = Vector3::from(RATE);
    let inertia = segment().inertia.expect("inertia").start;
    // The largest |w| a free body of this energy reaches: w.Iw over the least moment, under 100 kg m^2 here.
    let least = inertia.symmetric_eigenvalues().min();
    let fastest = (w.dot(&(inertia * w)) / least).sqrt();
    for (e, step) in [(23.0, 10.0), (23.4, 1.0)] {
        // RK4 on q' = q w / 2 at a constant rate errs in the half angle x = |w| h / 2 by x^5 / 120 a step, so
        // by x^5 / 60 in the rotation's angle. Over END / h steps, plus one for the cut, and for each of the two
        // solutions: 1.9e-5 rad at 10 s, 1.7e-9 rad at 1 s. The gradient torque, 4e-6 rad/s^2, and Euler's
        // equation, slower than q's turning, add far less. The rate's bound is |w| times the angle's.
        let bound = 2.0 * (END / step + 1.0) * (fastest * step / 2.0).powi(5) / 60.0;
        let [angle, rate] = apart_from_two_segments(e, step);
        assert!(angle <= bound, "step {step}: {angle:e} rad, bound {bound:e}");
        assert!(
            rate <= bound * fastest,
            "step {step}: {rate:e} rad/s, bound {:e}",
            bound * fastest
        );
    }
}
