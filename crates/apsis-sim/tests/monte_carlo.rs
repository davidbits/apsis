//! A Monte Carlo campaign's end states against C = Phi P Phi^T of the nominal run (ADR 0039, Tests): the Wishart
//! bound on the sample covariance, the mean, and the chi-square test of the Mahalanobis distances, on the
//! outputs and on the drawn inputs; then the same bits on any thread count.
//!
//! The seed is fixed (2026), so a pass or fail is reproducible. For a correct implementation each of the 27
//! bounds of test 1 (21 covariance entries, 6 means) fails with the probability of a 5 sigma normal tail, 5.7e-7
//! (about 1.5e-5 for the 27 together, the Wishart entries being normal only to O(1/n)); a KS test at alpha 0.001
//! fails with 1e-3. Tests 1 to 3 together fail with about 2e-3 on a new seed.
//! The linear C is the end states' covariance to the bounds: the sigmas are 3e-5 of the radius and the speed.
use approx::assert_relative_eq;
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::branch::{Branch, predict};
use apsis_sim::campaign::{Campaign, Outcome, Variation, record, summarize};
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::Schedule;
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Cholesky, Matrix6, Vector3, Vector6};
use std::sync::atomic::AtomicBool;
use std::sync::{LazyLock, OnceLock};
use std::{iter::from_fn, num::NonZeroUsize};

const MU: f64 = 3.986004418e14;
const R: f64 = 6.878e6;
const N: usize = 10_000;
const SC0: SpacecraftId = SpacecraftId(0);

/// ADR 0037's covariance: sigma (100, 200, 50 m, 0.1, 0.05, 0.2 m/s), correlation 0.3 (-1)^(i+j) / (1 + |i - j|).
fn p() -> Matrix6<f64> {
    let sigma = Vector6::new(100.0, 200.0, 50.0, 0.1, 0.05, 0.2);
    let corr = Matrix6::from_fn(|i, j| {
        if i == j { 1.0 } else { 0.3 * [1.0, -1.0][(i + j) % 2] / (1 + i.abs_diff(j)) as f64 }
    });
    corr.component_mul(&(sigma * sigma.transpose()))
}

/// The case; `with_p` gives the spacecraft P (the branches carry none: ADR 0039).
fn plan(with_p: bool) -> Plan {
    let start = Epoch::from_et_seconds(1e8);
    let v = (MU / R).sqrt();
    let orbit = State {
        epoch: start,
        frame: FrameId::EARTH_J2000,
        position: Vector3::x() * R,
        velocity: Vector3::y() * v,
    };
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 1.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let covariance = with_p.then(|| Covariance::new(&p()).expect("positive definite"));
    let spacecraft = vec![SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    }];
    let world = World::new(vec![config].into(), WorldState { spacecraft }).expect("lengths");
    let period = std::f64::consts::TAU * (R.powi(3) / MU).sqrt() * Unit::Second;
    Plan { world, end: start + period, output: period, schedule: Schedule::new(vec![]) }
}

fn forces() -> &'static [Vec<Box<dyn ForceModel>>] {
    static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
        LazyLock::new(|| vec![vec![Box::new(PointMass { mu: MU }) as _]]);
    &FORCES
}

/// A branch at the plan's start (sample 0).
fn fork() -> Branch<'static> {
    let mut run = Run::new(plan(false), forces(), &[], &[]).expect("valid plan");
    run.next_sample().expect("propagates");
    run.fork().expect("after a sample")
}

/// The last sample's spacecraft of the nominal run of `plan`.
fn last(plan: Plan) -> SpacecraftState {
    let mut run = Run::new(plan, forces(), &[], &[]).expect("valid plan");
    from_fn(|| run.next_sample().expect("propagates").cloned()).last().expect("samples").spacecraft
        [0]
}

/// The nominal end state y and its covariance C, from the last sample of the run carrying P; y is
/// bit-identical to that of the run without (the covariance never changes the orbit).
fn nominal() -> (Vector6<f64>, Matrix6<f64>) {
    let (with, without) = (last(plan(true)), last(plan(false)));
    let bits = |s: &SpacecraftState| s.orbit.to_vector().map(f64::to_bits);
    assert_eq!(bits(&with), bits(&without));
    (with.orbit.to_vector(), with.covariance.expect("propagated").matrix())
}

fn campaign() -> Campaign {
    let state = Variation::State(SC0, Covariance::new(&p()).expect("positive definite"));
    Campaign { seed: 2026, variations: vec![state] }
}

/// The campaign's n branches on `threads` threads, in branch order.
fn run(threads: usize) -> Vec<Outcome> {
    let (c, plan) = (campaign(), plan(false));
    let inputs: Vec<OnceLock<Vec<f64>>> = (0..N).map(|_| OnceLock::new()).collect();
    let cancel = AtomicBool::new(false);
    let branch = |k: usize| {
        let mut b = fork();
        let drawn = c.apply(k as u64, &plan.schedule, &plan.world, &mut b)?;
        inputs[k].set(drawn).expect("one branch k once");
        Ok(b)
    };
    let drain = |k: usize, r| {
        let outputs = record(r, &[])?;
        Ok(Outcome { inputs: inputs[k].get().expect("applied first").clone(), outputs })
    };
    let threads = NonZeroUsize::new(threads).expect("positive");
    predict(threads, N, &cancel, branch, drain)
        .into_iter()
        .map(|r| r.expect("branch runs"))
        .collect()
}

/// The 8-thread campaign, run once.
fn shared() -> &'static Vec<Outcome> {
    static OUTCOMES: OnceLock<Vec<Outcome>> = OnceLock::new();
    OUTCOMES.get_or_init(|| run(8))
}

fn states(outcomes: &[Outcome], f: impl Fn(&Outcome) -> &[f64]) -> Vec<Vector6<f64>> {
    outcomes.iter().map(|o| Vector6::from_column_slice(&f(o)[..6])).collect()
}

/// Sample mean and covariance of `x`, two-pass.
fn moments(x: &[Vector6<f64>]) -> (Vector6<f64>, Matrix6<f64>) {
    let n = x.len() as f64;
    let m = x.iter().sum::<Vector6<f64>>() / n;
    (m, x.iter().map(|x| (x - m) * (x - m).transpose()).sum::<Matrix6<f64>>() / (n - 1.0))
}

/// The worst |error| / bound of the 21 Wishart entries and 6 means of `x` about mean `y` and covariance `c`.
fn worst_ratio(x: &[Vector6<f64>], y: &Vector6<f64>, c: &Matrix6<f64>) -> f64 {
    let (n, (m, s)) = (x.len() as f64, moments(x));
    let entries = (0..6).flat_map(|i| (i..6).map(move |j| (i, j)));
    let wishart = entries.map(|(i, j)| {
        (s[(i, j)] - c[(i, j)]).abs()
            / (5.0 * ((c[(i, i)] * c[(j, j)] + c[(i, j)].powi(2)) / (n - 1.0)).sqrt())
    });
    let mean = (0..6).map(|i| (m[i] - y[i]).abs() / (5.0 * (c[(i, i)] / n).sqrt()));
    wishart.chain(mean).fold(0.0, f64::max)
}

/// sqrt(n) D of the Mahalanobis distances of `x` to `y` against chi-square with 6 degrees of freedom.
fn ks(x: &[Vector6<f64>], y: &Vector6<f64>, c: &Matrix6<f64>) -> f64 {
    let chol = Cholesky::new(*c).expect("positive definite");
    let mut d2: Vec<f64> = x.iter().map(|x| (x - y).dot(&chol.solve(&(x - y)))).collect();
    d2.sort_by(f64::total_cmp);
    let n = d2.len() as f64;
    let cdf = |x: f64| 1.0 - (-x / 2.0).exp() * (1.0 + x / 2.0 + x * x / 8.0);
    let d = d2
        .iter()
        .enumerate()
        .map(|(i, &x)| (cdf(x) - i as f64 / n).max((i + 1) as f64 / n - cdf(x)));
    n.sqrt() * d.fold(0.0, f64::max)
}

#[test]
fn end_states_match_the_wishart_and_mean_bounds_and_the_summary() {
    let (y, c) = nominal();
    let outcomes = shared();
    let x = states(outcomes, |o| &o.outputs);
    let ratio = worst_ratio(&x, &y, &c);
    assert!(ratio < 1.0, "worst ratio to its bound {ratio}");
    let (m, s) = moments(&x);
    let summary = summarize(outcomes, 1);
    for i in 0..6 {
        assert_relative_eq!(summary.columns[i].mean, m[i], max_relative = 1e-12);
        for j in 0..6 {
            assert_relative_eq!(summary.covariance[0][(i, j)], s[(i, j)], max_relative = 1e-12);
        }
    }
}

#[test]
fn end_state_mahalanobis_distances_are_chi_square_6() {
    let (y, c) = nominal();
    let d = ks(&states(shared(), |o| &o.outputs), &y, &c);
    assert!(d < 1.949, "sqrt(n) D {d}");
}

#[test]
fn drawn_inputs_match_p_and_zero_mean_and_chi_square_6() {
    let x = states(shared(), |o| &o.inputs);
    let ratio = worst_ratio(&x, &Vector6::zeros(), &p());
    let d = ks(&x, &Vector6::zeros(), &p());
    assert!(ratio < 1.0, "worst ratio to its bound {ratio}");
    assert!(d < 1.949, "sqrt(n) D {d}");
}

/// The bits of every input and output, and of the summary: the constant propellant column has a NaN
/// correlation, so `==` on a `Summary` would fail on equal bits.
fn bits(o: &[Outcome]) -> (Vec<Vec<u64>>, Vec<u64>) {
    let b = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    let all = o.iter().flat_map(|o| [b(&o.inputs), b(&o.outputs)]).collect();
    let summary = summarize(o, 1);
    let columns = summary.columns.iter().flat_map(|c| {
        let head = [c.mean, c.sd];
        [vec![c.valid], b(&head), b(&c.quantiles), b(&c.fraction), b(&c.correlation)].concat()
    });
    (all, columns.chain(b(summary.covariance[0].as_slice())).collect())
}

#[test]
fn outcomes_and_summary_have_equal_bits_on_1_and_8_threads_and_on_a_repeat() {
    let eight = bits(&run(8));
    assert_eq!(bits(&run(1)), eight);
    assert_eq!(bits(&run(8)), eight);
}
