//! `Input::Observe` and `Twin::prior` (ADR 0045, tests (d) to (f)), against `data/lyapunov.py` for the mapped noise.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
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
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Cholesky, Matrix6, Vector3, Vector6};
use std::iter::from_fn;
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

static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
    LazyLock::new(|| vec![vec![Box::new(PointMass { mu: MU }), Box::new(J2)]]);

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(8.07e8) + s * Unit::Second
}

/// 6878 km at 1.0005 times circular speed, 51.6 deg, velocity perpendicular to the radius.
fn leo() -> State {
    let (r, i) = (6.878e6, 51.6_f64.to_radians());
    let v = 1.0005 * (MU / r).sqrt();
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn plan(orbit: State, covariance: Option<Covariance>) -> Plan {
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
    };
    let state = SpacecraftState { orbit, propellant_mass: 0.0, covariance };
    let world = World::new([config].into(), WorldState { spacecraft: vec![state] });
    let (end, output) = (orbit.epoch + SPAN * Unit::Second, 30 * Unit::Second);
    Plan { world: world.expect("one each"), end, output, schedule: Schedule::new(vec![]) }
}

fn diag(r: f64, v: f64) -> Matrix6<f64> {
    Matrix6::from_diagonal(&Vector6::new(r, r, r, v, v, v))
}

/// A twin of `leo()` with variances 1e4 m^2 and 1e-2 m^2/s^2 (100 m, 0.1 m/s) and q = 1e-8 m^2/s^3.
fn fresh(known: bool) -> Twin<'static> {
    let covariance = known.then(|| Covariance::new(&diag(1e4, 1e-2)).expect("positive definite"));
    Twin::new(plan(leo(), covariance), &FORCES, &[], &[], &[1e-8])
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
    observe(&twin.prior(ID, at(t)).expect("inside the plan").0.state().spacecraft[0].orbit, t, bias)
}

fn id(twin: &Twin) -> [u8; 32] {
    digest(twin.plan(), &MU).expect("serialises")
}

/// Wilson-Hilferty quantile of chi-square, `k` dof, at normal quantile `z`.
fn chi2(k: f64, z: f64) -> f64 {
    k * (1.0 - 2.0 / (9.0 * k) + z * (2.0 / (9.0 * k)).sqrt()).powi(3)
}

/// One branch of (d): (end e^T P^-1 e, NIS of each accepted range, ranges refused, end inside 3 sigma).
fn branch(truth: &[State], k: u64) -> (f64, Vec<f64>, usize, bool) {
    let mut draws = Draws::branch(2026, k);
    let p0 = diag(1e4, 1e-2);
    let x0 = draws.multivariate(&truth[0].to_vector(), &Cholesky::new(p0).expect("positive"));
    let (position, velocity) = (x0.fixed_rows::<3>(0).into(), x0.fixed_rows::<3>(3).into());
    let start = plan(State { position, velocity, ..truth[0] }, Covariance::new(&p0).ok());
    let mut twin = Twin::new(start, &FORCES, &[], &[], &[]);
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
    let (world, p) = twin.prior(ID, at(SPAN)).expect("inside the plan");
    let e =
        world.state().spacecraft[0].orbit.to_vector() - truth.last().expect("samples").to_vector();
    let quad = p.cholesky().expect("positive definite").solve(&e).dot(&e);
    (
        quad,
        nis,
        refused,
        e.fixed_rows::<3>(0).norm() < 3.0 * p.fixed_view::<3, 3>(0, 0).trace().sqrt(),
    )
}

/// Expected, not asserted (ADR 0045): mean end e^T P^-1 e 6.107, mean NIS 0.9885 over 2792, 8 of 2800 refused.
/// Bands: two-sided 99 % (z = 2.5758293), Wilson-Hilferty; 50 branches sum to 300 dof, m innovations to m dof.
#[test]
fn fifty_branches_of_observed_ranges_are_consistent_with_the_filters_own_covariance() {
    let mut run = Run::new(plan(leo(), None), &FORCES, &[], &[]).expect("valid plan");
    let truth: Vec<_> =
        from_fn(|| run.next_sample().expect("propagates").map(|w| w.spacecraft[0].orbit)).collect();
    let branches: Vec<_> = (0..50).map(|k| branch(&truth, k)).collect();
    let quad = branches.iter().map(|b| b.0).sum::<f64>() / 50.0;
    let nis: Vec<f64> = branches.iter().flat_map(|b| b.1.iter().copied()).collect();
    let (m, refused) = (nis.len() as f64, branches.iter().map(|b| b.2).sum::<usize>() as f64);
    let (mean, z) = (nis.iter().sum::<f64>() / m, 2.5758293035489);
    let band = |k: f64, n: f64| (chi2(k, -z) / n)..=(chi2(k, z) / n);
    assert!(band(300.0, 50.0).contains(&quad), "mean end e^T P^-1 e {quad}");
    assert!(band(m, m).contains(&mean), "mean NIS {mean} over {m}");
    assert!(refused < 0.01 * (m + refused), "{refused} refused of {}", m + refused);
    assert!(branches.iter().all(|b| b.3), "an end error beyond 3 sigma");
}

#[test]
fn an_observation_is_the_estimate_of_the_update_of_the_prior_bit_for_bit() {
    let range = near(&fresh(true), 300.0, 3.0);
    let r = fresh(true).prior(ID, range.epoch).expect("inside").0.state().spacecraft[0].orbit;
    let fix = Measurement::Position { r: r.position + Vector3::new(4.0, -6.0, 8.0), sigma: 10.0 };
    for o in [range, Observation { measurement: fix, ..range }] {
        let (mut a, mut b) = (fresh(true), fresh(true));
        a.apply(&Input::Observe(ID, o)).expect("accepted");
        let u = updated(&b, &o).expect("accepted");
        let (state, covariance) = (u.state, u.covariance);
        let e = EstimatedState { state, covariance, provenance: Provenance::Given };
        b.apply(&Input::Estimate(ID, e)).expect("inside the plan");
        assert_eq!(id(&a), id(&b), "{:?}", o.measurement);
    }
}

#[test]
fn a_refused_observation_changes_nothing_and_names_why() {
    let t = fresh(true);
    let (good, wild) = (near(&t, 300.0, 3.0), near(&t, 300.0, 1e6));
    let itrf = Observation { frame: FrameId::EARTH_ITRF93, ..good };
    let cases = [
        (true, ID, itrf, RunError::Branch(Spacecraft)),
        (false, ID, good, RunError::Branch(Spacecraft)),
        (true, SpacecraftId(1), good, RunError::Branch(Spacecraft)),
        (true, ID, wild, RunError::Update(updated(&t, &wild).expect_err("gated"))),
        (true, ID, Observation { epoch: at(-1.0), ..good }, RunError::Branch(Outside)),
    ];
    for (known, who, o, error) in cases {
        let mut twin = fresh(known);
        let before = id(&twin);
        assert_eq!(twin.apply(&Input::Observe(who, o)), Err(error), "{o:?}");
        assert_eq!(id(&twin), before);
    }
}

#[test]
fn a_prior_of_an_unknown_or_uncertain_spacecraft_or_outside_the_plan_is_refused() {
    let end = SPAN + 1e-3;
    let cases = [
        (true, SpacecraftId(1), 300.0, Spacecraft),
        (false, ID, 300.0, Spacecraft),
        (true, ID, -1.0, Outside),
        (true, ID, end, Outside),
    ];
    for (known, who, t, error) in cases {
        let refused = fresh(known).prior(who, at(t)).map(|_| ());
        assert_eq!(refused, Err(RunError::Branch(error)), "{who:?} at {t}");
    }
}

#[test]
fn an_observation_after_a_later_accepted_one_is_refused_outside_and_changes_nothing() {
    let mut twin = fresh(true);
    let (late, first) = (near(&twin, 200.0, 3.0), near(&twin, 300.0, 3.0));
    twin.apply(&Input::Observe(ID, first)).expect("accepted");
    let before = id(&twin);
    assert_eq!(twin.apply(&Input::Observe(ID, late)), Err(RunError::Branch(Outside)));
    assert_eq!(id(&twin), before);
}

// 1e-3 of sqrt(P_ii P_jj): ADR 0045 measured 7.4e-4 for the mapped noise in 30 s pieces against this
// reference (RK4 at 1 s), and the reference's own step error is far below.
#[test]
fn the_prior_with_process_noise_matches_the_lyapunov_integration() {
    let twin =
        Twin::new(plan(leo(), Covariance::new(&diag(1.0, 1e-6)).ok()), &FORCES, &[], &[], &[1e-8]);
    // The 21 upper-triangle entries after t, row by row.
    let rows = include_str!("data/lyapunov.csv").lines().filter(|l| !l.starts_with('#')).skip(1);
    for row in rows {
        let v: Vec<f64> = row.split(',').map(|x| x.parse().expect("a float")).collect();
        let (t, r) =
            (v[0], Matrix6::from_fn(|i, j| v[1 + i.min(j) * (11 - i.min(j)) / 2 + i.max(j)]));
        let p = twin.prior(ID, at(t)).expect("inside the plan").1;
        for (i, j) in (0..36).map(|k| (k / 6, k % 6)) {
            let err = (p[(i, j)] - r[(i, j)]).abs() / (r[(i, i)] * r[(j, j)]).sqrt();
            assert!(err < 1e-3, "t {t} [{i}][{j}]: {} against {}", p[(i, j)], r[(i, j)]);
        }
    }
}

#[test]
fn the_prior_without_process_noise_is_the_runs_covariance_in_every_bit() {
    let (t, covariance) = (6120.0, Covariance::new(&diag(1e4, 1e-2)).ok());
    let cut = Plan { end: at(t), ..plan(leo(), covariance) };
    let run = Run::new(cut, &FORCES, &[], &[]).expect("valid").finish().expect("propagates");
    let expected = run.state().spacecraft[0].covariance.expect("covariance").matrix();
    let bits = |p: Matrix6<f64>| p.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
    for noise in [&[][..], &[0.0]] {
        let twin = Twin::new(plan(leo(), covariance), &FORCES, &[], &[], noise);
        assert_eq!(bits(twin.prior(ID, at(t)).expect("inside").1), bits(expected), "{noise:?}");
    }
}
