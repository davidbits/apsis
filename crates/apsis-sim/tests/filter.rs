//! `Input::Observe` and `Twin::prior` (ADR 0045, tests (d) to (f)), against `data/lyapunov.py` for the mapped noise.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance::Given};
use apsis_core::filter::{Measurement, Observation, Update, UpdateError, range, update};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_sim::branch::BranchError::{Outside, Spacecraft};
use apsis_sim::random::Draws;
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::Schedule;
use apsis_sim::snapshot::digest;
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::{
    Phase, SpacecraftConfig as Config, SpacecraftId, SpacecraftState, World, WorldState,
};
use hifitime::{Epoch, Unit};
use nalgebra::{Cholesky, Matrix6, Vector3, Vector6};
use std::iter::from_fn;
use std::ops::RangeInclusive;
use std::sync::LazyLock;

const MU: f64 = 3.986004418e14;
const SPAN: f64 = 21_600.0;
const ID: SpacecraftId = SpacecraftId(0);

/// Zonal J2 of Earth (Vallado 5e eq. 8-29).
struct J2;

impl ForceModel for J2 {
    fn accelerate(&self, _: &Segment, _: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let (r, z2) = (y.fixed_rows::<3>(0).norm(), y[2] * y[2]);
        let k = -1.5 * 1.08262668e-3 * MU * 6378137.0_f64.powi(2) / r.powi(5);
        let q = 5.0 * z2 / (r * r);
        *a += Vector3::new(y[0] * (1.0 - q), y[1] * (1.0 - q), y[2] * (3.0 - q)) * k;
    }
}

static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> = LazyLock::new(|| {
    (0..2).map(|_| vec![Box::new(PointMass { mu: MU }) as _, Box::new(J2) as _]).collect()
});

fn solo(orbit: State, covariance: Option<Covariance>, noise: &'static [f64]) -> Twin<'static> {
    Twin::new(pair(&[(orbit, covariance)]), &FORCES[..1], &[], &[], noise)
}

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(8.07e8) + s * Unit::Second
}

/// 1.0005 times circular speed at radius `r` m, inclination `deg`, velocity perpendicular to the radius.
fn orbit(r: f64, deg: f64) -> State {
    let i = deg.to_radians();
    let v = 1.0005 * (MU / r).sqrt();
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn leo() -> State {
    orbit(6.878e6, 51.6)
}

fn pair(crafts: &[(State, Option<Covariance>)]) -> Plan {
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let c = Config {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let state = |&(orbit, covariance)| SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let spacecraft = crafts.iter().map(state).collect();
    let world = World::new(vec![c; crafts.len()].into(), WorldState { spacecraft });
    let (end, output) = (crafts[0].0.epoch + SPAN * Unit::Second, 30 * Unit::Second);
    Plan { world: world.expect("one each"), end, output, schedule: Schedule::new(vec![]) }
}

fn diag(r: f64, v: f64) -> Matrix6<f64> {
    Matrix6::from_diagonal(&Vector6::new(r, r, r, v, v, v))
}

/// A twin of the 6878 km, 51.6 deg orbit with variances 1e4 m^2 and 1e-2 m^2/s^2 (100 m, 0.1 m/s) and q = 1e-8 m^2/s^3.
fn fresh(known: bool) -> Twin<'static> {
    let covariance = known.then(|| Covariance::new(&diag(1e4, 1e-2)).expect("positive definite"));
    solo(leo(), covariance, &[1e-8])
}

/// Station 45 N 7.5 E 300 m on WGS 84, Earth spinning at 7.292115e-5 rad/s from 0 at t = 0: ([s; w], up), J2000.
fn station(t: f64) -> (Vector6<f64>, Vector3<f64>) {
    let (a, f, omega) = (6378137.0, 1.0 / 298.257223563, 7.292115e-5);
    let e2 = f * (2.0 - f);
    let (lat, lon, h) = (45.0_f64.to_radians(), 7.5_f64.to_radians(), 300.0);
    let n = a / (1.0 - e2 * lat.sin().powi(2)).sqrt();
    let th = lon + omega * t;
    let (c, s) = (lat.cos(), lat.sin());
    let p = Vector3::new((n + h) * c * th.cos(), (n + h) * c * th.sin(), (n * (1.0 - e2) + h) * s);
    let w = Vector3::new(0.0, 0.0, omega).cross(&p);
    (Vector6::new(p.x, p.y, p.z, w.x, w.y, w.z), Vector3::new(c * th.cos(), c * th.sin(), s))
}

/// The range at `t` of `x` from the station, `bias` m off, sigma 5 m.
fn observe(x: &State, t: f64, bias: f64) -> Observation {
    let station = station(t).0;
    let range = range(&x.to_vector(), &station).0 + bias;
    let measurement = Measurement::Range { station, range, sigma: 5.0 };
    Observation { epoch: at(t), frame: FrameId::EARTH_J2000, measurement }
}

fn updated(twin: &Twin, o: &Observation) -> Result<Update, UpdateError> {
    let (world, p) = twin.prior(ID, o.epoch).expect("inside the plan");
    update(&world.state().spacecraft[0].orbit, &p, &o.measurement)
}

fn near(twin: &Twin, t: f64, bias: f64) -> Observation {
    observe(&prior_of(twin, ID, t).0, t, bias)
}

/// `twin`'s orbit and covariance of `id` at `t` s, before any observation at it.
fn prior_of(twin: &Twin, id: SpacecraftId, t: f64) -> (State, Matrix6<f64>) {
    let (world, p) = twin.prior(id, at(t)).expect("inside the plan");
    (world.state().spacecraft[id.0 as usize].orbit, p)
}

fn id(twin: &Twin) -> [u8; 32] {
    digest(twin.plan(), &MU).expect("serialises")
}

/// The two-sided 99 % band of chi-square with `k` dof over `n`, Wilson-Hilferty at z = 2.5758293.
fn band(k: f64, n: f64) -> RangeInclusive<f64> {
    let quantile = |z: f64| k * (1.0 - 2.0 / (9.0 * k) + z * (2.0 / (9.0 * k)).sqrt()).powi(3) / n;
    quantile(-2.5758293)..=quantile(2.5758293)
}

/// One branch of (d): (end e^T P^-1 e, NIS of each accepted range, ranges refused, end inside 3 sigma).
fn branch(truth: &[State], k: u64) -> (f64, Vec<f64>, usize, bool) {
    let mut draws = Draws::branch(2026, k);
    let p0 = diag(1e4, 1e-2);
    let x0 = draws.multivariate(&truth[0].to_vector(), &Cholesky::new(p0).expect("positive"));
    let (position, velocity) = (x0.fixed_rows::<3>(0).into(), x0.fixed_rows::<3>(3).into());
    let start = State { position, velocity, ..truth[0] };
    let mut twin = solo(start, Covariance::new(&p0).ok(), &[]);
    let (mut nis, mut refused) = (vec![], 0);
    for (i, x) in truth.iter().enumerate().skip(1) {
        let t = 30.0 * i as f64;
        let (st, up) = station(t);
        if up.dot(&(x.position - st.fixed_rows::<3>(0)).normalize()).asin() < 5.0_f64.to_radians() {
            continue;
        }
        let o = observe(x, t, 5.0 * draws.normal());
        let u = updated(&twin, &o);
        assert_eq!(twin.apply(&Input::Observe(ID, o)), u.map(|_| ()).map_err(RunError::Update));
        match u {
            Ok(u) => nis.push(u.nis),
            Err(_) => refused += 1,
        }
    }
    let (end, p) = prior_of(&twin, ID, SPAN);
    let e = end.to_vector() - truth.last().expect("samples").to_vector();
    let quad = p.cholesky().expect("positive definite").solve(&e).dot(&e);
    let inside = e.fixed_rows::<3>(0).norm() < 3.0 * p.fixed_view::<3, 3>(0, 0).trace().sqrt();
    (quad, nis, refused, inside)
}

/// Expected, not asserted (ADR 0045): mean end e^T P^-1 e 6.107, mean NIS 0.9885 over 2792, 8 of 2800 refused.
/// 50 branches sum to 300 dof, m innovations to m dof.
#[test]
fn fifty_branches_of_observed_ranges_are_consistent_with_the_filters_own_covariance() {
    let mut run = Run::new(pair(&[(leo(), None)]), &FORCES[..1], &[], &[]).expect("valid plan");
    let truth: Vec<_> =
        from_fn(|| run.next_sample().expect("propagates").map(|w| w.spacecraft[0].orbit)).collect();
    let branches: Vec<_> = (0..50).map(|k| branch(&truth, k)).collect();
    let quad = branches.iter().map(|b| b.0).sum::<f64>() / 50.0;
    let nis: Vec<f64> = branches.iter().flat_map(|b| b.1.iter().copied()).collect();
    let (m, refused) = (nis.len() as f64, branches.iter().map(|b| b.2).sum::<usize>() as f64);
    let mean = nis.iter().sum::<f64>() / m;
    assert!(band(300.0, 50.0).contains(&quad), "mean end e^T P^-1 e {quad}");
    assert!(band(m, m).contains(&mean), "mean NIS {mean} over {m}");
    assert!(refused < 0.01 * (m + refused), "{refused} refused of {}", m + refused);
    assert!(branches.iter().all(|b| b.3), "an end error beyond 3 sigma");
}

#[test]
fn an_observation_is_the_estimate_of_the_update_of_the_prior_bit_for_bit() {
    let range = near(&fresh(true), 300.0, 3.0);
    let r = prior_of(&fresh(true), ID, 300.0).0.position + Vector3::new(4.0, -6.0, 8.0);
    let fix = Measurement::Position { r, sigma: 10.0 };
    for o in [range, Observation { measurement: fix, ..range }] {
        let (mut a, mut b) = (fresh(true), fresh(true));
        a.apply(&Input::Observe(ID, o)).expect("accepted");
        let u = updated(&b, &o).expect("accepted");
        let e = EstimatedState { state: u.state, covariance: u.covariance, provenance: Given };
        b.apply(&Input::Estimate(ID, e)).expect("inside the plan");
        assert_eq!(id(&a), id(&b), "{:?}", o.measurement);
    }
}

#[test]
fn a_refused_observation_changes_nothing_and_names_why() {
    let t = fresh(true);
    let (good, wild) = (near(&t, 300.0, 3.0), near(&t, 300.0, 1e6));
    let itrf = Observation { frame: FrameId::EARTH_ITRF93, ..good };
    let (early, late) = (Observation { epoch: at(-1.0), ..good }, near(&t, 200.0, 3.0));
    let cases = [
        (true, None, ID, itrf, RunError::Branch(Spacecraft)),
        (false, None, ID, good, RunError::Branch(Spacecraft)),
        (true, None, SpacecraftId(1), good, RunError::Branch(Spacecraft)),
        (true, None, ID, wild, RunError::Update(updated(&t, &wild).expect_err("gated"))),
        (true, None, ID, early, RunError::Branch(Outside)),
        (true, Some(good), ID, late, RunError::Branch(Outside)),
    ];
    for (known, first, who, o, error) in cases {
        let mut twin = fresh(known);
        if let Some(first) = first {
            twin.apply(&Input::Observe(ID, first)).expect("accepted");
        }
        let before = id(&twin);
        assert_eq!(twin.apply(&Input::Observe(who, o)), Err(error), "{o:?}");
        assert_eq!(id(&twin), before);
    }
}

#[test]
fn a_prior_of_an_unknown_or_uncertain_spacecraft_or_outside_the_plan_is_refused() {
    let cases = [
        (true, SpacecraftId(1), 300.0, Spacecraft),
        (false, ID, 300.0, Spacecraft),
        (true, ID, -1.0, Outside),
        (true, ID, SPAN + 1e-3, Outside),
    ];
    for (known, who, t, error) in cases {
        let refused = fresh(known).prior(who, at(t)).map(|_| ());
        assert_eq!(refused, Err(RunError::Branch(error)), "{who:?} at {t}");
    }
}

// 1e-3 of sqrt(P_ii P_jj): ADR 0045 measured 7.4e-4 for the mapped noise in 30 s pieces against this
// reference (RK4 at 1 s), and the reference's own step error is far below.
#[test]
fn the_prior_with_process_noise_matches_the_lyapunov_integration() {
    let twin = solo(leo(), Covariance::new(&diag(1.0, 1e-6)).ok(), &[1e-8]);
    // The 21 upper-triangle entries after t, row by row.
    let rows = include_str!("data/lyapunov.csv").lines().filter(|l| !l.starts_with('#')).skip(1);
    for row in rows {
        let v: Vec<f64> = row.split(',').map(|x| x.parse().expect("a float")).collect();
        let (t, r) =
            (v[0], Matrix6::from_fn(|i, j| v[1 + i.min(j) * (11 - i.min(j)) / 2 + i.max(j)]));
        let p = prior_of(&twin, ID, t).1;
        assert_close(&p, &r);
    }
}

#[test]
fn the_prior_without_process_noise_is_the_runs_covariance_in_every_bit() {
    let (t, covariance) = (6120.0, Covariance::new(&diag(1e4, 1e-2)).ok());
    let cut = Plan { end: at(t), ..pair(&[(leo(), covariance)]) };
    let run = Run::new(cut, &FORCES[..1], &[], &[]).expect("valid").finish().expect("propagates");
    let expected =
        run.state().spacecraft[0].covariance.expect("covariance").matrix().map(f64::to_bits);
    for noise in [&[][..], &[0.0]] {
        let twin = solo(leo(), covariance, noise);
        assert_eq!(prior_of(&twin, ID, t).1.map(f64::to_bits), expected, "{noise:?}");
    }
}

const B: SpacecraftId = SpacecraftId(1);
const T1: f64 = 6000.0;

/// A: 6878 km at 51.6 deg, prior 100 m, 0.1 m/s. B: 7000 km at 40 deg, prior 1 m, 1 mm/s.
fn duo(noise: &'static [f64]) -> Twin<'static> {
    let [a, b] = [diag(1e4, 1e-2), diag(1.0, 1e-6)].map(|p| Covariance::new(&p).ok());
    Twin::new(pair(&[(leo(), a), (orbit(7e6, 40.0), b)]), &FORCES, &[], &[], noise)
}

fn assert_close(p: &Matrix6<f64>, r: &Matrix6<f64>) {
    for (i, j) in (0..36).map(|k| (k / 6, k % 6)) {
        let err = (p[(i, j)] - r[(i, j)]).abs() / (r[(i, i)] * r[(j, j)]).sqrt();
        assert!(err < 1e-3, "[{i}][{j}]: {} against {}", p[(i, j)], r[(i, j)]);
    }
}

// B's prior 120 s after A is updated at T1 against that of an identical twin without it. Not bit-equal: the
// first's pieces start at the new plan start, the second's at 0. Without the amendment B loses its noise
// before T1, q T1^3 / 3 = 720 m^2 per position variance and q T1 = 6e-5 m^2/s^2 per velocity variance. B's
// 1 m, 1 mm/s prior is 1 m^2 and 1e-6 m^2/s^2 (about 40 m^2 and 1e-6 m^2/s^2 after 6000 s of free motion),
// so the noise is about 0.9 of sqrt(P_ii P_jj) on the diagonal in both: some 900 times the 1e-3 allowed.
#[test]
fn an_observation_or_an_estimate_of_a_keeps_the_noise_b_gathered_before_it() {
    let observe: fn(&Twin) -> Input = |t| Input::Observe(ID, near(t, T1, 3.0));
    let estimate: fn(&Twin) -> Input = |t| {
        let state = prior_of(t, ID, T1).0;
        let state = State { position: state.position + Vector3::new(10.0, 0.0, 0.0), ..state };
        let covariance = Covariance::new(&diag(1e2, 1e-4)).expect("positive definite");
        Input::Estimate(ID, EstimatedState { state, covariance, provenance: Given })
    };
    for first in [observe, estimate] {
        let (mut seen, unseen) = (duo(&[1e-8; 2]), duo(&[1e-8; 2]));
        seen.apply(&first(&seen)).expect("accepted");
        assert_close(&prior_of(&seen, B, T1 + 120.0).1, &prior_of(&unseen, B, T1 + 120.0).1);
    }
}

#[test]
fn b_without_process_noise_keeps_the_cut_runs_covariance_in_every_bit_after_an_observation_of_a() {
    let mut twin = duo(&[1e-8, 0.0]);
    let cut = Plan { end: at(T1), ..twin.plan().clone() };
    twin.apply(&Input::Observe(ID, near(&twin, T1, 3.0))).expect("accepted");
    let run = Run::new(cut, &FORCES, &[], &[]).expect("valid").finish().expect("propagates");
    let covariance =
        |w: &World| w.state().spacecraft[1].covariance.expect("known").matrix().map(f64::to_bits);
    assert_eq!(covariance(&twin.plan().world), covariance(&run));
}
