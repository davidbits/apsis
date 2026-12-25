//! The covariance a run propagates (ADR 0036) against 12 differenced runs and P = Phi P0 Phi^T on `Matrix6`.

use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{read, write};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix6, Vector3, Vector6};
use std::iter::from_fn;

const MU: f64 = 3.986004418e14;
/// The bound on the largest difference in a 3 x 3 block, as a fraction of the block's largest entry. The
/// differenced reference carries step noise: DOP853 truncation of about rtol * |r| = 7e-7 m in each run, over
/// the 2 m of the position step, so Phi has an absolute error of the order 1e-7 that falls with the step
/// (measured 10 times smaller at 10 m, 10 times larger at 0.1 m) and shows most at the early samples, where Phi is
/// close to I. Measured against a scratch chain of `Propagator::transition` and `jacobian` over the same
/// segments (the run's algorithm), at rtol = atol = 1e-13: 3.5e-8 (coast), 9.2e-8 (maneuvers; the fork test's
/// reference to sample 5 included) and 8.4e-7 (finite burn, at the sample 150 s in); at 1e-12 they were
/// 1.3e-7, 1.3e-6 and 2.1e-6.
/// ADR 0036 measured 2.95e-8 over a day at 1e-12.
const TOL: f64 = 1e-6;
/// The finite burn's: its early samples (150 s to 450 s, before the burn) carry 8.4e-7 of that noise, so 3e-6.
const BURN_TOL: f64 = 3e-6;

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

/// Radius `r` m at `k` times circular speed, inclination `deg`, velocity perpendicular to the radius.
fn orbit(r: f64, k: f64, deg: f64) -> State {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

/// Period 5677 s.
fn leo() -> State {
    orbit(6.878e6, 1.005, 51.6)
}

/// Position sigmas 100 m, velocity sigmas 0.1 m/s, correlation 0.4^|i - j|: symmetric and positive definite.
fn p0() -> Matrix6<f64> {
    let sigma = [100.0, 100.0, 100.0, 0.1, 0.1, 0.1];
    let rho = [1.0, 0.4, 0.16, 0.064, 0.0256, 0.01024];
    Matrix6::from_fn(|i, j| rho[i.abs_diff(j)] * (sigma[i] * sigma[j]))
}

fn cov0() -> Covariance {
    Covariance::new(&p0()).expect("positive definite")
}

/// Zonal J2 of Earth (Vallado 5e eq. 8-29): a force without data, whose partials are the default differences.
struct J2;

impl ForceModel for J2 {
    fn accelerate(&self, _: &Segment, _: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let (r, z2) = (y.fixed_rows::<3>(0).norm(), y[2] * y[2]);
        let k = -1.5 * 1.08262668e-3 * MU * 6378137.0_f64.powi(2) / r.powi(5);
        let q = 5.0 * z2 / (r * r);
        *a += Vector3::new(y[0] * (1.0 - q), y[1] * (1.0 - q), y[2] * (3.0 - q)) * k;
    }
}

fn forces(n: usize, j2: bool) -> Vec<Vec<Box<dyn ForceModel>>> {
    let one = || {
        let mut f: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: MU })];
        f.extend(j2.then(|| Box::new(J2) as Box<dyn ForceModel>));
        f
    };
    (0..n).map(|_| one()).collect()
}

fn impulse(id: u32, s: f64, dv: [f64; 3]) -> Event {
    let m = ImpulsiveManeuver { epoch: at(s), delta_v: dv.into(), axes: Axes::Rtn };
    Event::Maneuver(SpacecraftId(id), m)
}

/// 400 N and isp 300 s on a 1000 kg craft, with a radial and a normal part so the RTN rotation matters.
fn burn(id: u32, start: f64, duration: f64) -> Event {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    Event::Burn(
        SpacecraftId(id),
        FiniteBurn { start: at(start), duration: duration * Unit::Second, thrust },
    )
}

/// One spacecraft per entry, dry mass 800 kg and propellant 200 kg, samples every `output` s to `end` s.
fn plan(crafts: &[(State, Option<Covariance>)], events: &[Event], end: f64, output: f64) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method, max_steps: 1_000_000 },
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let spacecraft = crafts
        .iter()
        .map(|&(orbit, covariance)| SpacecraftState {
            orbit,
            propellant_mass: 200.0,
            covariance,
            attitude: None,
            subsystems: None,
            control: None,
            phase: Phase::Free,
        })
        .collect();
    Plan {
        world: World::new(vec![config; crafts.len()].into(), WorldState { spacecraft })
            .expect("equal lengths"),
        end: at(end),
        output: output * Unit::Second,
        schedule: Schedule::new(events.to_vec()),
    }
}

/// Every sample, then the world's final state.
fn drain(mut run: Run) -> Vec<WorldState> {
    let mut states: Vec<_> = from_fn(|| run.next_sample().expect("propagates").cloned()).collect();
    states.push(run.finish().expect("propagates").state().clone());
    states
}

/// The states as Debug text, which prints floats exactly and tells -0.0 from 0.0.
fn text(states: &[WorldState]) -> Vec<String> {
    states.iter().map(|s| format!("{s:?}")).collect()
}

/// Every sample, without the final state.
fn samples(run: Run) -> Vec<WorldState> {
    let mut states = drain(run);
    states.pop();
    states
}

/// Spacecraft 0's covariance at every sample of `plan`.
fn covariances(plan: Plan, j2: bool) -> Vec<Covariance> {
    let f = forces(1, j2);
    samples(Run::new(plan, &f, &[], &[]).expect("valid plan"))
        .iter()
        .map(|w| w.spacecraft[0].covariance.expect("a covariance"))
        .collect()
}

/// The largest difference in each 3 x 3 block is at most `tol` of the block's largest entry in `want`.
fn assert_close(got: &Covariance, want: &Matrix6<f64>, tol: f64, what: &str) {
    let got = got.matrix();
    for (r, c) in [(0, 0), (0, 3), (3, 0), (3, 3)] {
        let block = |m: &Matrix6<f64>| m.fixed_view::<3, 3>(r, c).into_owned();
        let error = (block(&got) - block(want)).amax() / block(want).amax();
        assert!(error <= tol, "{what}: block ({r}, {c}) {error:e} against {tol:e}");
    }
}

/// The step in component `j` of the differenced runs: 1 m, or 1e-3 m/s.
fn step(j: usize) -> f64 {
    if j < 3 { 1.0 } else { 1e-3 }
}

/// Phi by central differences: `ends[j]` is the end state of the runs started from `from` less and plus
/// `step(j)` in component `j`.
fn phi(from: &Vector6<f64>, ends: &[[Vector6<f64>; 2]; 6]) -> Matrix6<f64> {
    Matrix6::from_columns(&std::array::from_fn::<_, 6, _>(|j| {
        (ends[j][1] - ends[j][0]) / ((from[j] + step(j)) - (from[j] - step(j)))
    }))
}

fn moved(s: &State, by: &Vector6<f64>) -> State {
    State {
        position: s.position + by.fixed_rows::<3>(0),
        velocity: s.velocity + by.fixed_rows::<3>(3),
        ..*s
    }
}

/// The reference: spacecraft 0's samples for the start moved by 12 steps, and P0 propagated by the
/// differenced Phi at each sample.
fn reference(events: &[Event], end: f64, output: f64, j2: bool) -> Vec<Matrix6<f64>> {
    let orbits = |by: Vector6<f64>| -> Vec<Vector6<f64>> {
        let p = plan(&[(moved(&leo(), &by), None)], events, end, output);
        let f = forces(1, j2);
        samples(Run::new(p, &f, &[], &[]).expect("valid plan"))
            .iter()
            .map(|w| w.spacecraft[0].orbit.to_vector())
            .collect()
    };
    let runs: [[Vec<_>; 2]; 6] =
        std::array::from_fn(|j| [-step(j), step(j)].map(|d| orbits(Vector6::ith(j, d))));
    (0..runs[0][0].len())
        .map(|k| phi(&leo().to_vector(), &std::array::from_fn(|j| [0, 1].map(|i| runs[j][i][k]))))
        .map(|phi| phi * p0() * phi.transpose())
        .collect()
}

/// Spacecraft 0's covariance at samples `ks`, against the reference.
fn check(events: &[Event], (end, output): (f64, f64), tol: f64, ks: &[usize]) {
    let got = covariances(plan(&[(leo(), Some(cov0()))], events, end, output), true);
    let want = reference(events, end, output, true);
    assert_eq!(got.len(), want.len());
    for &k in ks {
        assert_close(&got[k], &want[k], tol, &format!("sample {k}"));
    }
}

#[test]
fn a_coast_of_four_revolutions_gives_p0_at_the_start_and_the_differenced_matrix_after() {
    let got = covariances(plan(&[(leo(), Some(cov0()))], &[], 23_000.0, 2_300.0), true);
    assert_eq!(got.len(), 11);
    assert_eq!(got[0], cov0());
    check(&[], (23_000.0, 2_300.0), TOL, &[5, 10]);
}

#[test]
fn impulsive_maneuvers_in_the_rtn_frame_carry_their_jacobian() {
    // Leaving the Jacobians out (M = I, computed once on a scratch chain) moves the worst block by 4.8e-2 of its
    // largest entry over the samples, 4.1e-2 at the last: 4e4 times TOL.
    let events =
        [impulse(0, 1500.5, [50.0, 200.0, 100.0]), impulse(0, 9000.25, [-30.0, -80.0, 150.0])];
    check(&events, (14_400.0, 1_800.0), TOL, &(0..9).collect::<Vec<_>>());
}

#[test]
fn a_finite_burn_carries_the_matrix_through_its_start_and_end() {
    // The burn is 600.5 s to 900.5 s: samples 0 to 4 are before it, 5 and 6 (750 s, 900 s) during it, 7 to 20 after it.
    check(&[burn(0, 600.5, 300.0)], (3_000.0, 150.0), BURN_TOL, &(0..21).collect::<Vec<_>>());
}

#[test]
fn a_spacecraft_without_a_covariance_has_none_and_the_orbits_ignore_the_other_one() {
    let (a, b) = (leo(), orbit(26.56e6, 1.0, 55.0));
    let events = [
        burn(0, 600.5, 300.0),
        burn(1, 1200.5, 200.0),
        impulse(1, 2000.5, [1.0, 5.0, -4.0]),
        impulse(0, 2500.25, [0.0, 10.0, 0.0]),
    ];
    let run = |crafts: &[(State, Option<Covariance>)]| {
        drain(Run::new(plan(crafts, &events, 3_600.0, 300.0), &forces(2, true), &[], &[]).unwrap())
    };
    let (with, without) = (run(&[(a, Some(cov0())), (b, None)]), run(&[(a, None), (b, None)]));
    let orbits = |w: &[WorldState]| -> Vec<String> {
        let each = |s: &WorldState| -> Vec<_> {
            s.spacecraft.iter().map(|s| (s.orbit, s.propellant_mass)).collect()
        };
        w.iter().map(|s| format!("{:?}", each(s))).collect()
    };
    assert_eq!(orbits(&with), orbits(&without));
    assert!(with[..with.len() - 1].iter().all(|s| s.spacecraft[0].covariance.is_some()));
    assert!(with.iter().all(|s| s.spacecraft[1].covariance.is_none()));
}

/// A finite burn and an impulse inside it, point-mass gravity only, 60 s samples to 1500 s.
fn restorable() -> Plan {
    let events = [burn(0, 600.5, 300.0), impulse(0, 800.5, [0.0, 10.0, 0.0])];
    plan(&[(leo(), Some(cov0()))], &events, 1_500.0, 60.0)
}

#[test]
fn restore_after_every_sample_continues_to_the_uninterrupted_samples_with_the_covariance() {
    let f = forces(1, false);
    let mut run = Run::new(restorable(), &f, &[], &[]).expect("valid plan");
    let mut checkpoints = vec![run.checkpoint()];
    while run.next_sample().expect("propagates").is_some() {
        checkpoints.push(run.checkpoint());
    }
    let want = drain(Run::new(restorable(), &f, &[], &[]).expect("valid plan"));
    assert!(want[1..want.len() - 1].iter().all(|s| s.spacecraft[0].covariance.is_some()));
    let want = text(&want);
    for (k, cp) in checkpoints.into_iter().enumerate() {
        let mut file = vec![];
        write(&mut file, &restorable(), &[MU], &cp).expect("writes to memory");
        let back = read(&file[..], &restorable(), &[MU]).expect("own snapshot reads");
        for from in [cp, back] {
            let rest = Run::resume(restorable(), &f, &[], &[], from).expect("valid checkpoint");
            assert_eq!(text(&drain(rest)), want[k..], "resumed from {k}");
        }
    }
}

/// Impulses at 1500.5 s, before the fork, and 12000.5 s, after it; 1800 s samples to 21600 s.
fn forked() -> Plan {
    let events =
        [impulse(0, 1500.5, [50.0, 200.0, 100.0]), impulse(0, 12_000.5, [-30.0, 40.0, 60.0])];
    plan(&[(leo(), Some(cov0()))], &events, 21_600.0, 1_800.0)
}

/// The run advanced to sample `k`.
fn run_to(f: &[Vec<Box<dyn ForceModel>>], k: usize) -> Run<'_> {
    let mut run = Run::new(forked(), f, &[], &[]).expect("valid plan");
    (0..=k).for_each(|_| _ = run.next_sample().expect("propagates"));
    run
}

#[test]
fn an_unchanged_branch_forked_after_any_sample_gives_the_uninterrupted_samples() {
    let f = forces(1, true);
    let want = text(&drain(Run::new(forked(), &f, &[], &[]).expect("valid plan")));
    for k in 0..want.len() - 2 {
        let branch = run_to(&f, k).fork().expect("after a sample");
        assert_eq!(text(&drain(branch.start().expect("valid branch"))), want[k + 1..], "fork {k}");
    }
}

/// Spacecraft 0's last sample of the branch forked after sample `k` and displaced by `by`.
fn displaced(f: &[Vec<Box<dyn ForceModel>>], k: usize, by: &Vector6<f64>) -> WorldState {
    let mut branch = run_to(f, k).fork().expect("after a sample");
    branch.displace(SpacecraftId(0), by).expect("spacecraft 0");
    samples(branch.start().expect("valid branch")).pop().expect("a sample")
}

#[test]
fn displacing_a_branch_keeps_the_covariance_at_the_fork_and_the_end_follows_the_new_trajectory() {
    const K: usize = 5;
    let f = forces(1, true);
    let by = Vector6::new(20.0, -35.0, 10.0, 0.03, -0.02, 0.05);
    let fork = run_to(&f, K);
    let live = fork.world().state().spacecraft[0];
    let mut branch = fork.fork().expect("after a sample");
    branch.displace(SpacecraftId(0), &by).expect("spacecraft 0");
    let run = branch.start().expect("valid branch");
    assert_eq!(run.world().state().spacecraft[0].covariance, live.covariance);
    assert_ne!(run.world().state().spacecraft[0].orbit, live.orbit);

    let last = samples(run).pop().expect("a sample");
    // Phi from the fork to the last sample, of the displaced trajectory: 12 branches displaced further.
    let end = |extra: Vector6<f64>| displaced(&f, K, &(by + extra)).spacecraft[0].orbit.to_vector();
    let phi =
        phi(&by, &std::array::from_fn(|j| [-step(j), step(j)].map(|d| end(Vector6::ith(j, d)))));
    let p_fork = reference(&[impulse(0, 1500.5, [50.0, 200.0, 100.0])], 9_000.0, 1_800.0, true)[K];
    assert_close(
        &last.spacecraft[0].covariance.expect("a covariance"),
        &(phi * p_fork * phi.transpose()),
        TOL,
        "last",
    );
}
