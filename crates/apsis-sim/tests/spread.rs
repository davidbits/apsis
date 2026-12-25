//! A campaign's spread along time (ADR 0057, "Amendment: the live session", item 5): `Spread` and `record_each`.
//!
//! The layout of `Spread::add`'s argument: one branch's states (not differences from the nominal), m and m/s in
//! the nominal's frame, one `Vector6` per sample and craft, per sample then per craft, so sample `s` of
//! `SpacecraftId(c)` is element `s * crafts + c`, `crafts` being the nominal's number of spacecraft.
//!
//! The linear reference is C = Phi P Phi^T of the nominal run (ADR 0036, 0039) with the Wishart and mean bounds
//! of ADR 0039. The seed is fixed (2026). For a correct implementation each bound fails on a new seed with the
//! probability of a 5 sigma normal tail, 5.7e-7: at most 4e-4 for the 648 of them.
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::propagator::{EventFunction, Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::branch::{Branch, predict};
use apsis_sim::campaign::{Campaign, Outcome, Spread, Variation, record, record_each, summarize};
use apsis_sim::run::{Detector, Plan, Run};
use apsis_sim::schedule::Schedule;
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix6, Vector3, Vector6};
use std::num::NonZeroUsize;
use std::sync::LazyLock;
use std::sync::atomic::AtomicBool;

const MU: f64 = 3.986004418e14;
const AU: f64 = 149_597_870_700.0;
/// Orbit radii of the two spacecraft, m.
const R: [f64; 2] = [6.878e6, 7.5e6];
/// Their dispersions, as factors of [`p`]: apart, so that one craft's spread cannot pass for the other's.
const SCALE: [f64; 2] = [1.0, 0.25];
/// Samples of a branch forked at the plan's start: a period of spacecraft 0.
const SAMPLES: usize = 12;

type Forces = Vec<Vec<Box<dyn ForceModel>>>;
type Track = Vec<Vector6<f64>>;

fn craft_id(c: usize) -> SpacecraftId {
    SpacecraftId(u32::try_from(c).expect("two spacecraft"))
}

/// ADR 0037's covariance: sigma (100, 200, 50 m, 0.1, 0.05, 0.2 m/s), correlation 0.3 (-1)^(i+j) / (1 + |i - j|).
fn p() -> Matrix6<f64> {
    let sigma = Vector6::new(100.0, 200.0, 50.0, 0.1, 0.05, 0.2);
    let corr = Matrix6::from_fn(|i, j| {
        if i == j { 1.0 } else { 0.3 * [1.0, -1.0][(i + j) % 2] / (1 + i.abs_diff(j)) as f64 }
    });
    corr.component_mul(&(sigma * sigma.transpose()))
}

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

/// A twelfth of spacecraft 0's period, to the nanosecond.
fn step() -> Duration {
    std::f64::consts::TAU * (R[0].powi(3) / MU).sqrt() / SAMPLES as f64 * Unit::Second
}

/// Two circular orbits, inclined 0 and 55 degrees; `with_p` gives each its dispersion to propagate.
fn plan(with_p: bool, end: Duration) -> Plan {
    let craft = |i: usize| {
        let (r, incl) = (R[i], [0.0_f64, 55.0][i].to_radians());
        let v = (MU / r).sqrt();
        let orbit = State {
            epoch: start(),
            frame: FrameId::EARTH_J2000,
            position: Vector3::x() * r,
            velocity: Vector3::new(0.0, v * incl.cos(), v * incl.sin()),
        };
        SpacecraftState {
            orbit,
            propellant_mass: 1.0,
            covariance: with_p
                .then(|| Covariance::new(&(p() * SCALE[i])).expect("positive definite")),
            attitude: None,
            subsystems: None,
            control: None,
            phase: Phase::Free,
        }
    };
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 1.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method, max_steps: 1_000_000 },
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let state = WorldState { spacecraft: vec![craft(0), craft(1)] };
    let world = World::new(vec![config; 2].into(), state).expect("lengths");
    Plan { world, end: start() + end, output: step(), schedule: Schedule::new(vec![]) }
}

fn whole() -> Duration {
    step() * i64::try_from(SAMPLES).expect("small")
}

fn forces() -> &'static Forces {
    static FORCES: LazyLock<Forces> = LazyLock::new(|| {
        let point = || vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>];
        vec![point(), point()]
    });
    &FORCES
}

/// A branch at the plan's start (sample 0).
fn fork(with_p: bool) -> Branch<'static> {
    let mut run = Run::new(plan(with_p, whole()), forces(), &[], &[]).expect("valid plan");
    run.next_sample().expect("propagates");
    run.fork().expect("after a sample")
}

fn samples(mut run: Run<'_>) -> Vec<WorldState> {
    std::iter::from_fn(|| run.next_sample().expect("propagates").cloned()).collect()
}

/// The unchanged branch's samples, carrying the covariance, which moves no bit of the orbit (ADR 0036).
fn nominal() -> Vec<WorldState> {
    let worlds = samples(fork(true).start().expect("valid branch"));
    assert_eq!(worlds.len(), SAMPLES);
    worlds
}

fn track(worlds: &[WorldState]) -> Track {
    worlds.iter().flat_map(|w| w.spacecraft.iter().map(|s| s.orbit.to_vector())).collect()
}

/// Branches `0..n` of the campaign, run `chunk` at a time on `threads` threads: each one's track and outputs,
/// in branch order.
fn branches(n: usize, chunk: usize, threads: usize) -> Vec<(Track, Vec<f64>)> {
    let dispersed = |i: usize| {
        let c = Covariance::new(&(p() * SCALE[i])).expect("positive definite");
        Variation::State(craft_id(i), c)
    };
    let campaign = Campaign { seed: 2026, variations: vec![dispersed(0), dispersed(1)] };
    let plan = plan(false, whole());
    let cancel = AtomicBool::new(false);
    let threads = NonZeroUsize::new(threads).expect("positive");
    let mut all = vec![];
    for first in (0..n).step_by(chunk) {
        let branch = |k: usize| {
            let mut b = fork(false);
            campaign.apply((first + k) as u64, &plan.schedule, &plan.world, &mut b)?;
            Ok(b)
        };
        let drain = |_, run: Run<'_>| {
            let mut worlds = vec![];
            let outputs = record_each(run, &[], |w| worlds.push(w.clone()))?;
            Ok((track(&worlds), outputs))
        };
        let done = predict(threads, chunk.min(n - first), &cancel, branch, drain);
        all.extend(done.into_iter().map(|r| r.expect("branch runs")));
    }
    all
}

fn spread_of(nominal: Vec<WorldState>, branches: &[(Track, Vec<f64>)]) -> Spread {
    let mut spread = Spread::new(nominal);
    for (track, _) in branches {
        spread.add(track);
    }
    spread
}

#[test]
fn a_linear_campaign_spreads_as_phi_p_phi_transposed_at_every_sample() {
    const N: usize = 2000;
    let nominal = nominal();
    let spread = spread_of(nominal.clone(), &branches(N, N, 8));
    let n = N as f64;
    for (s, world) in nominal.iter().enumerate() {
        for (c, craft) in world.spacecraft.iter().enumerate() {
            let want = craft.covariance.expect("propagated").matrix();
            // Linear: the second order shift of the mean, the sagitta tr(C_rr) / 2r of the orbit's curve, is
            // under a tenth of each position component's mean bound.
            let sagitta = (0..3).map(|i| want[(i, i)]).sum::<f64>() / (2.0 * R[c]);
            let (mean, cov) = spread.at(s, craft_id(c)).expect("2000 branches");
            for i in 0..6 {
                let bound = 5.0 * (want[(i, i)] / n).sqrt();
                assert!(i >= 3 || sagitta < 0.1 * bound, "not linear: {s} {c} {i}");
                assert!(mean[i].abs() < bound, "mean {} at {s} {c} {i}: {bound}", mean[i]);
                for j in 0..6 {
                    // Wishart (ADR 0039).
                    let var = want[(i, i)] * want[(j, j)] + want[(i, j)].powi(2);
                    let bound = 5.0 * (var / (n - 1.0)).sqrt();
                    let error = (cov[(i, j)] - want[(i, j)]).abs();
                    assert!(error < bound, "C {i} {j} at {s} {c}: {error} for {bound}");
                }
            }
        }
    }
}

#[test]
fn the_last_sample_has_the_mean_and_covariance_of_summarize() {
    const N: usize = 64;
    let nominal = nominal();
    let done = branches(N, N, 8);
    let outcomes: Vec<_> =
        done.iter().map(|(_, o)| Outcome { inputs: vec![], outputs: o.clone() }).collect();
    let summary = summarize(&outcomes, 2);
    let spread = spread_of(nominal.clone(), &done);
    for (c, craft) in nominal[SAMPLES - 1].spacecraft.iter().enumerate() {
        let (mean, cov) = spread.at(SAMPLES - 1, craft_id(c)).expect("64 branches");
        let y = craft.orbit.to_vector();
        for i in 0..6 {
            // `summarize`'s mean is rounded at the size of the state, not of the spread: 2 ulp of |r| or |v|.
            let size =
                if i < 3 { craft.orbit.position.norm() } else { craft.orbit.velocity.norm() };
            let want = summary.columns[7 * c + i].mean - y[i];
            assert!((mean[i] - want).abs() <= 2.0 * f64::EPSILON * size, "mean {c} {i}");
            for j in 0..6 {
                let s = &summary.covariance[c];
                // A sum of n products errs by at most (n + 2) u sum |a b| (Higham, 3.1), u = EPSILON / 2, and
                // sum |a b| <= (n - 1) sqrt(S_ii S_jj). Two such sums, doubled for the two that an uncentred
                // form subtracts (the mean is far inside one sigma), and as much again for the means: 8.
                let rel = 8.0 * (N + 2) as f64 * f64::EPSILON / 2.0;
                let bound = rel * (s[(i, i)] * s[(j, j)]).sqrt();
                let error = (cov[(i, j)] - s[(i, j)]).abs();
                assert!(error <= bound, "C {c} {i} {j}: {error} for {bound}");
            }
        }
    }
}

/// `samples` samples of two spacecraft at `position` on each axis, m.
fn placed(position: f64, samples: usize) -> Vec<WorldState> {
    let mut world = plan(false, whole()).world.state().clone();
    for craft in &mut world.spacecraft {
        craft.orbit.position = Vector3::repeat(position);
    }
    vec![world; samples]
}

/// The offset of slot `m` of a track, m and m/s: dyadic, so exact when added to a state 1 AU out (ulp 2^-15 m).
fn offset(m: usize) -> Vector6<f64> {
    Vector6::new(1.0, 2.0, -3.0, 0.5, -0.25, 0.125) * (m + 1) as f64
}

/// Three branches k = 0, 1, 2 at nominal + k offset(slot): every slot then has mean - nominal = offset and
/// covariance offset offset^T (deviations -1, 0, 1 offsets, over n - 1 = 2), exactly in floating point.
fn assert_exact_spread(position: f64) {
    let nominal = placed(position, 3);
    let y = track(&nominal);
    let mut spread = Spread::new(nominal);
    for k in 0..3 {
        let branch = y.iter().enumerate().map(|(m, y)| y + offset(m) * f64::from(k));
        spread.add(&branch.collect::<Track>());
    }
    for s in 0..3 {
        for c in 0..2 {
            let d = offset(2 * s + c);
            let got = spread.at(s, craft_id(c));
            assert_eq!(got, Some((d, d * d.transpose())), "sample {s} craft {c} at {position} m");
        }
    }
}

#[test]
fn add_reads_a_branch_per_sample_then_per_craft_and_at_gives_mean_minus_nominal() {
    assert_exact_spread(0.0);
}

#[test]
fn a_campaign_1_au_from_the_origin_keeps_the_precision_of_one_at_the_origin() {
    // Sums of states instead of branch - nominal would cancel 2e22 m^2 down to 1 m^2 and keep no digit.
    assert_exact_spread(AU);
}

#[test]
fn at_is_none_under_two_branches_past_the_last_sample_and_for_an_unknown_craft() {
    let nominal = placed(7e6, 3);
    let y = track(&nominal);
    let mut spread = Spread::new(nominal);
    let craft = SpacecraftId(0);
    assert_eq!(spread.at(0, craft), None, "no branch");
    spread.add(&y);
    assert_eq!(spread.at(0, craft), None, "one branch");
    spread.add(&y);
    assert_eq!(spread.at(2, craft), Some((Vector6::zeros(), Matrix6::zeros())), "two branches");
    for (s, c) in [(3, 0), (usize::MAX, 0), (0, 2), (2, 2), (0, u32::MAX)] {
        assert_eq!(spread.at(s, SpacecraftId(c)), None, "sample {s} craft {c}");
    }
}

/// The bits of every sample's and craft's mean and covariance.
fn bits(spread: &Spread) -> Vec<u64> {
    let slots = (0..SAMPLES).flat_map(|s| [0, 1].map(|c| (s, SpacecraftId(c))));
    slots
        .flat_map(|(s, id)| {
            let (mean, cov) = spread.at(s, id).expect("two branches or more");
            mean.iter().chain(cov.iter()).map(|x| x.to_bits()).collect::<Vec<_>>()
        })
        .collect()
}

#[test]
fn the_bits_are_the_same_for_any_chunking_and_thread_count() {
    const N: usize = 130;
    let nominal = nominal();
    let of = |chunk, threads| bits(&spread_of(nominal.clone(), &branches(N, chunk, threads)));
    let want = of(N, 1);
    for (chunk, threads) in [(N, 8), (3, 1), (3, 8), (64, 1), (64, 8)] {
        assert_eq!(of(chunk, threads), want, "chunks of {chunk} on {threads} threads");
    }
}

/// z - 1e6 m: crossed by the inclined spacecraft 1, never by the equatorial spacecraft 0.
struct Level;

impl EventFunction for Level {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[2] - 1e6
    }
}

/// `record_each` and `record` of the run `make` gives, against a hand drain of it, times from the plan's start.
fn assert_records<'a>(make: impl Fn() -> Run<'a>) {
    let ids = [(SpacecraftId(1), 1), (SpacecraftId(0), 1)];
    let (mut run, mut worlds, mut first) = (make(), vec![], None);
    loop {
        let sample = run.next_sample().expect("propagates").cloned();
        first = first.or_else(|| {
            let found = run.events().iter().find(|e| e.spacecraft == ids[0].0);
            found.map(|e| (e.state.epoch - start()).to_seconds())
        });
        let Some(world) = sample else { break };
        worlds.push(world);
    }
    // The end is between two samples, so the world there is in no sample and `each` must not get it.
    let end = run.finish().expect("propagates").state().clone();
    assert_ne!(Some(&end), worlds.last());
    let mut want = vec![];
    for s in &end.spacecraft {
        want.extend(s.orbit.to_vector().iter().chain([&s.propellant_mass]));
    }
    want.extend([first.expect("spacecraft 1 crosses"), f64::NAN]);
    let want: Vec<_> = want.into_iter().map(f64::to_bits).collect();

    let mut seen = vec![];
    let got = record_each(make(), &ids, |w| seen.push(w.clone())).expect("propagates");
    assert_eq!(seen, worlds);
    let to_bits = |v: Vec<f64>| v.into_iter().map(f64::to_bits).collect::<Vec<_>>();
    assert_eq!(to_bits(got), want, "record_each");
    assert_eq!(to_bits(record(make(), &ids).expect("propagates")), want, "record");
}

#[test]
fn record_each_gives_each_sample_once_in_order_and_returns_what_record_returns() {
    let plan = plan(true, step() * 13 / 2);
    let level = || vec![Detector { id: 1, function: Box::new(Level) }];
    let detectors = vec![level(), level()];
    let new = || Run::new(plan.clone(), forces(), &detectors, &[]).expect("valid plan");
    assert_records(new);
    let mut live = new();
    live.next_sample().expect("propagates");
    assert_records(|| live.fork().expect("after a sample").start().expect("valid branch"));
}
