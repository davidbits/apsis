//! Phase 5 milestone (ADR 0048): a twin of Sentinel-1C fed 516 RESORB position fixes, compared with POEORB it never sees.
//!
//! Contains modified Copernicus Sentinel data 2026.
//!
//! Measured, this run (ADR 0048's prototype in brackets): synchronised, max error 0.117 m (0.117), max e^T P^-1 e
//! 2.18 (2.18); gaps, NIS 0.92, 0.60, 3.95 (same), error 0.025, 0.007, 0.024 m (same); predictions at 1, 3, 6, 12 h,
//! RMS 0.686, 1.082, 2.046, 5.742 m (0.683, 1.079, 2.072, 5.755), max 1.502, 2.184, 3.621, 12.348 m (1.526, 2.193,
//! 3.756, 12.300), e^T P^-1 e mean 0.60, 0.59, 2.16, 1.83 (0.62, 0.58, 2.28, 1.85), max 3.42, 2.81, 4.92, 7.42
//! (3.42, 2.92, 4.99, 7.37). `--no-capture` prints them. The predictions differ slightly from the ADR's table
//! because the prototype's truth grid was 60 s and the committed one is 300 s, so the compared epochs differ.
//!
//! The bounds are the prototype's values times about 2, so they guard regressions; they are not accuracy claims.
//! The e^T P^-1 e bound is chi-square, 3 dof, 0.9973 (14.16). The predicted covariance is known to be too wide
//! (along-track sigma 158 m at 12 h against 12.3 m worst error; ADR 0048), so a small e^T P^-1 e there is no merit.
//!
//! The truth is read only by `compare_*`, after the fold, which sees the observations alone; each prediction starts
//! from a copy of the plan at its fix. One fold takes 29 s and `nextest` gives each test its own process, so the
//! four assertions run in one test: one fold, then the serve and replay folds of the fourth.

use apsis_core::filter::{Observation, update};
use apsis_io::telemetry::parse;
use apsis_io::{
    scenario::{self, Scenario},
    session::read,
};
use apsis_net::proto::{self, twin_client::TwinClient};
use apsis_sim::{
    run::Plan,
    snapshot::digest,
    twin::{Input, Twin},
    world::SpacecraftId,
};
use hifitime::Epoch;
use nalgebra::{Matrix6, Vector3, Vector6};
use std::io::{BufRead, BufReader};
use std::time::Duration;
use std::{
    fs,
    path::Path,
    process::{Child, Command, Stdio},
};
use tonic::transport::Endpoint;

const DATA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/s1c");
const SCENARIO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/s1c-twin.toml");
const ID: SpacecraftId = SpacecraftId(0);
const FIXES: u64 = 516;
const HANG_GUARD: Duration = Duration::from_secs(600);
/// chi-square, 3 dof, 0.9973 (the gate of `filter::update`, 14.156, rounded up).
const CHI_BOUND: f64 = 14.16;
/// Posterior position error bound, m: 2.1 x the prototype's 0.117 m.
const POSTERIOR_M: f64 = 0.25;
/// The filter has settled from this fix on; the first prediction starts at the first multiple of `EVERY` from here.
const SETTLED: usize = 4;
const EVERY: usize = 24;
/// (horizon h, bound on the max position error m): 2x the prototype's max of 1.526, 2.193, 3.756, 12.300, rounded.
const HORIZONS: [(f64, f64); 4] = [(1.0, 3.0), (3.0, 4.5), (6.0, 7.5), (12.0, 25.0)];

struct Fold {
    /// State and covariance after each fix, or the last accepted ones if it was refused.
    posterior: Vec<(Vector6<f64>, Matrix6<f64>)>,
    refused: Vec<usize>,
    /// (fix, NIS of the prior against it) for each fix after a gap of over an hour.
    gaps: Vec<(usize, f64)>,
    /// The plan after each fix a prediction starts from.
    starts: Vec<Plan>,
    last_digest: [u8; 32],
}

fn observations() -> Vec<Observation> {
    let text = fs::read_to_string(format!("{DATA}/observations.jsonl")).expect("observations");
    let observe =
        |(k, line): (usize, &str)| match parse(line.as_bytes(), k as u64).expect("a line").input {
            Input::Observe(ID, o) => o,
            other => panic!("{k}: {other:?}"),
        };
    text.lines().enumerate().map(observe).collect()
}

fn state_of(plan: &Plan) -> (Vector6<f64>, Matrix6<f64>) {
    let s = plan.world.state().spacecraft[0];
    (s.orbit.to_vector(), s.covariance.expect("a covariance").matrix())
}

/// The twin folds every fix with `apply`; the truth is not read.
fn fold(s: &Scenario, observations: &[Observation]) -> Fold {
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    let mut f = Fold {
        posterior: vec![],
        refused: vec![],
        gaps: vec![],
        starts: vec![],
        last_digest: [0; 32],
    };
    for (k, o) in observations.iter().enumerate() {
        let after = |j: usize| (observations[j].epoch - observations[k].epoch).to_seconds().abs();
        if k > 0 && after(k - 1) > 3600.0 {
            let (world, p) = twin.prior(ID, o.epoch).expect("a prior");
            let nis = update(&world.state().spacecraft[0].orbit, &p, &o.measurement)
                .expect("a gap fix passes the gate")
                .nis;
            f.gaps.push((k, nis));
        }
        if twin.apply(&Input::Observe(ID, *o)).is_err() {
            f.refused.push(k);
        }
        f.posterior.push(state_of(twin.plan()));
        let before_gap = k + 1 < observations.len() && after(k + 1) > 300.0;
        if k >= EVERY && (k % EVERY == 0 || before_gap || k + 1 == observations.len()) {
            f.starts.push(twin.plan().clone());
        }
    }
    f.last_digest = digest(twin.plan(), &s.physics).expect("serialises");
    f
}

/// e^T P^-1 e of the position block, 3 dof.
fn chi(e: &Vector3<f64>, p: &Matrix6<f64>) -> f64 {
    let inverse = p.fixed_view::<3, 3>(0, 0).into_owned().try_inverse().expect("a covariance");
    e.dot(&(inverse * e))
}

struct Truth {
    fixes: Vec<(f64, Vector6<f64>)>,
    /// Every 300 s to the end of the POEORB.
    grid: Vec<(f64, Vector6<f64>)>,
}

/// ET seconds and the state of each row; the file's `#` lines and header dropped.
fn truth() -> Truth {
    let text = fs::read_to_string(format!("{DATA}/truth.csv")).expect("truth");
    let (mut fixes, mut grid) = (vec![], vec![]);
    for line in text.lines().filter(|l| !l.starts_with('#')).skip(1) {
        let c: Vec<&str> = line.split(',').collect();
        let y = Vector6::from_iterator(c[2..8].iter().map(|x| x.parse::<f64>().expect("number")));
        let row = (c[0].parse().expect("et"), y);
        if c[1] == "fix" { fixes.push(row) } else { grid.push(row) }
    }
    Truth { fixes, grid }
}

fn position_error(y: &Vector6<f64>, truth: &Vector6<f64>) -> Vector3<f64> {
    (y - truth).fixed_rows::<3>(0).into_owned()
}

fn compare_synchronised(f: &Fold, observations: &[Observation], truth: &Truth) {
    assert!(f.refused.is_empty(), "refused fixes {:?}", f.refused);
    assert_eq!(truth.fixes.len(), observations.len());
    let (mut worst, mut worst_chi) = (0.0_f64, 0.0_f64);
    for (k, ((y, p), (et, t))) in f.posterior.iter().zip(&truth.fixes).enumerate().skip(SETTLED) {
        assert!(
            (et - observations[k].epoch.to_et_seconds()).abs() < 2e-6,
            "truth row {k} is another epoch"
        );
        let e = position_error(y, t);
        (worst, worst_chi) = (worst.max(e.norm()), worst_chi.max(chi(&e, p)));
    }
    eprintln!("synchronised: max error {worst:.3} m, max e^T P^-1 e {worst_chi:.2}");
    assert!(worst < POSTERIOR_M && worst_chi < CHI_BOUND, "{worst} m, {worst_chi}");
}

fn compare_gaps(f: &Fold, truth: &Truth) {
    let ks: Vec<usize> = f.gaps.iter().map(|g| g.0).collect();
    assert_eq!(ks.len(), 3, "the three gaps of ADR 0048: {ks:?}");
    for &(k, nis) in &f.gaps {
        let error = position_error(&f.posterior[k].0, &truth.fixes[k].1).norm();
        eprintln!("gap at fix {k}: NIS {nis:.2}, posterior error {error:.3} m");
        assert!(
            f.refused.binary_search(&k).is_err() && nis < CHI_BOUND && error < POSTERIOR_M,
            "{k}: {nis}, {error} m"
        );
    }
}

fn compare_predictions(s: &Scenario, f: &Fold, truth: &Truth) {
    assert_eq!(f.starts.len(), 42, "ADR 0048: 42 starts");
    for (h, bound) in HORIZONS {
        let (mut errors, mut chis) = (vec![], vec![]);
        for plan in &f.starts {
            let from = plan.world.state().spacecraft[0].orbit.epoch.to_et_seconds();
            let (g, y) =
                truth.grid.iter().find(|r| r.0 >= from + h * 3600.0).expect("truth to the horizon");
            // Truth reaches only these comparisons: `fold` takes none and `truth()` is read after it. The row is
            // at least `h` after the start, never the start's own.
            let twin = Twin::new(plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
            let (world, p) = twin.prior(ID, Epoch::from_et_seconds(*g)).expect("a prior");
            let e = position_error(&world.state().spacecraft[0].orbit.to_vector(), y);
            errors.push(e.norm());
            chis.push(chi(&e, &p));
        }
        let n = errors.len() as f64;
        let (max, max_chi) =
            (errors.iter().copied().fold(0.0, f64::max), chis.iter().copied().fold(0.0, f64::max));
        let rms = (errors.iter().map(|e| e * e).sum::<f64>() / n).sqrt();
        let mean_chi = chis.iter().sum::<f64>() / n;
        eprintln!(
            "{h} h: RMS {rms:.3} m, max {max:.3} m, e^T P^-1 e mean {mean_chi:.2}, max {max_chi:.2}"
        );
        assert!(max < bound && max_chi < CHI_BOUND, "{h} h: {max} m, {max_chi}");
    }
}

/// A running `apsis serve`, killed when dropped so that no failure leaves it behind.
struct Served(Child);

impl Drop for Served {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn apsis(args: &[&str]) -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_apsis"));
    c.args(args);
    c
}

/// The twin serves the lines from the file, the record replays with 516 inputs, none refused, and ends on `last`.
fn through_serve_and_replay(s: &Scenario, last: [u8; 32]) {
    let record = format!("{}/twin-milestone.rec", env!("CARGO_TARGET_TMPDIR"));
    let _ = fs::remove_file(&record);
    let source = format!("file:{DATA}/observations.jsonl");
    let args =
        ["serve", SCENARIO, "--record", &record, "--listen", "127.0.0.1:0", "--telemetry", &source];
    let mut child = apsis(&args).stdout(Stdio::piped()).spawn().expect("spawns");
    let mut line = String::new();
    BufReader::new(child.stdout.take().expect("piped")).read_line(&mut line).expect("reads");
    let mut served = Served(child);
    let url = line.trim_end().strip_prefix("listening ").expect("the listening line").to_owned();
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().expect("runtime");
    rt.block_on(async {
        let channel = Endpoint::from_shared(format!("http://{url}"))
            .expect("uri")
            .connect()
            .await
            .expect("connects");
        let mut client = TwinClient::new(channel);
        let mut sources = vec![];
        // A hang guard for a lost fix, not a performance bound: a loaded machine must not trip it.
        let delivered = tokio::time::timeout(HANG_GUARD, async {
            loop {
                sources =
                    client.health(proto::Empty {}).await.expect("answered").into_inner().sources;
                assert!(sources.iter().all(|s| s.invalid == 0), "an invalid line: {sources:?}");
                if matches!(&sources[..], [s] if s.delivered == FIXES) {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(500)).await;
            }
        });
        assert!(delivered.await.is_ok(), "not {FIXES} delivered in {HANG_GUARD:?}: {sources:?}");
    });
    let pid = served.0.id().to_string();
    assert!(Command::new("kill").args(["-TERM", &pid]).status().expect("kill").success());
    assert_eq!(served.0.wait().expect("exits").code(), Some(0));

    let out = apsis(&["replay", SCENARIO, "--session", &record]).output().expect("replays");
    let text = String::from_utf8(out.stdout).expect("utf-8");
    assert!(out.status.success() && text.ends_with(" 516 inputs, 0 refused\n"), "{text}");
    let frames = read(fs::File::open(&record).expect("opens"), &s.plan, &s.physics).expect("reads");
    assert_eq!(frames.len() as u64, FIXES);
    assert_eq!(
        frames.last().and_then(|f| f.1),
        Some(last),
        "the served twin ends on another plan than the library's"
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, egm2008, space_weather"]
fn a_twin_of_sentinel_1c_stays_inside_its_covariance_against_truth_it_never_sees() {
    let s = scenario::load(Path::new(SCENARIO)).expect("loads");
    let observations = observations();
    assert_eq!(observations.len() as u64, FIXES);
    let f = fold(&s, &observations);
    let truth = truth();
    compare_synchronised(&f, &observations, &truth);
    compare_gaps(&f, &truth);
    compare_predictions(&s, &f, &truth);
    through_serve_and_replay(&s, f.last_digest);
}
