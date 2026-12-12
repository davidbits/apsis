//! The covariance a run propagates (ADR 0036) against 12 differenced runs and P = Phi P0 Phi^T on `Matrix6`.

use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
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
    };
    let spacecraft = crafts
        .iter()
        .map(|&(orbit, covariance)| SpacecraftState { orbit, propellant_mass: 200.0, covariance })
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

/// Spacecraft 0's covariance at every sample of `plan`.
fn covariances(plan: Plan, j2: bool) -> Vec<Covariance> {
    let f = forces(1, j2);
    let mut states = drain(Run::new(plan, &f, &[], &[]).expect("valid plan"));
    states.pop();
    states.iter().map(|w| w.spacecraft[0].covariance.expect("a covariance")).collect()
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

/// Phi from `down` and `up`, the sample states of runs whose start moved by -`d` and +`d` in component `j`:
/// central differences, columns j = 0..6 of 1 m and 1e-3 m/s.
fn differenced(runs: &[[Vec<Vector6<f64>>; 2]; 6], start: &Vector6<f64>) -> Vec<Matrix6<f64>> {
    (0..runs[0][0].len())
        .map(|k| {
            Matrix6::from_columns(&std::array::from_fn::<_, 6, _>(|j| {
                let d = if j < 3 { 1.0 } else { 1e-3 };
                (runs[j][1][k] - runs[j][0][k]) / ((start[j] + d) - (start[j] - d))
            }))
        })
        .collect()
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
        let mut states = drain(Run::new(p, &forces(1, j2), &[], &[]).expect("valid plan"));
        states.pop();
        states.iter().map(|w| w.spacecraft[0].orbit.to_vector()).collect()
    };
    let runs = std::array::from_fn(|j| {
        let d = if j < 3 { 1.0 } else { 1e-3 };
        [-d, d].map(|d| orbits(Vector6::ith(j, d)))
    });
    let phi = differenced(&runs, &leo().to_vector());
    phi.iter().map(|phi| phi * p0() * phi.transpose()).collect()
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
    // The burn is 600.5 s to 900.5 s: samples 5 (750 s) to 6 (900 s) are during it, the rest after it.
    check(&[burn(0, 600.5, 300.0)], (3_000.0, 150.0), BURN_TOL, &(0..21).collect::<Vec<_>>());
}
