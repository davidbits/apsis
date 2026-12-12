//! `apsis monte-carlo` (ADR 0039): the branches file against the library, the summary file, thread count,
//! the dropped covariance, the refusals and a failing branch.

use apsis_io::campaign::{event_columns, write_csv};
use apsis_io::scenario::{self, Scenario};
use apsis_sim::campaign::{Outcome, record, summarize};
use apsis_sim::run::Run;
use apsis_sim::world::SpacecraftId;
use std::{ffi::OsString, fs, path::Path, path::PathBuf, process::Command};

const N: usize = 200;
const HEAD: &str = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 3600.0\n\
    output_step_s = 600.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
    central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
    integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n\
    [[spacecraft]]\nname = \"s\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 100.0\n\
    initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }\n\
    covariance = [[100.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 100.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 100.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.01, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.01, 0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.01]]\n\
    maneuvers = [{ epoch_utc = \"2025-06-01T12:20:00Z\", axes = \"rtn\", delta_v_m_s = [0.0, 10.0, 0.0] }]\n\
    burns = [{ start_utc = \"2025-06-01T12:40:00Z\", duration_s = 300.0, axes = \"rtn\", thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }]\n\
    [[spacecraft]]\nname = \"t\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 0.0\n\
    initial_state.cartesian = { position_m = [0.0, 7.0e6, 0.0], velocity_m_s = [-7.5e3, 0.0, 0.0] }\n";
const TABLE: &str = "[monte_carlo]\nseed = 2026\nvariations = [\
    { spacecraft = \"s\", vary = \"state\" }, \
    { spacecraft = \"s\", maneuver = 0, vary = \"magnitude\", sigma = 0.05 }]\n";
const WIDE_START: &str = "[monte_carlo]\nseed = 2026\nvariations = [\
    { spacecraft = \"s\", burn = 0, vary = \"start\", sigma_s = 800.0 }]\n";

/// A fresh directory under the workspace `target/`, one per test.
fn dir(name: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(path.join("out")).expect("create test directory");
    path
}

fn write(d: &Path, table: &str) -> String {
    let path = d.join("s.toml");
    fs::write(&path, format!("{HEAD}{table}")).expect("write scenario");
    path.to_string_lossy().into_owned()
}

/// Runs `apsis` with `words`; its stdout, or the error text.
fn apsis(words: &[&str]) -> Result<String, String> {
    let mut stdout = vec![];
    let args = ["apsis"].iter().chain(words).map(OsString::from);
    apsis_cli::execute(args, &mut stdout).map_err(|e| format!("{e:#}"))?;
    Ok(String::from_utf8(stdout).expect("utf-8"))
}

/// The command on `scenario` with `n` runs and `threads`, writing `d/out/c.csv`.
fn campaign(d: &Path, scenario: &str, threads: &str) -> String {
    let out = d.join("out/c.csv");
    let words = ["monte-carlo", scenario, "--runs", &N.to_string(), "--out"];
    apsis(&[&words[..], &[out.to_str().expect("utf-8"), "--threads", threads]].concat())
        .expect("campaign runs")
}

/// The rows of a branches file: the branch index is dropped, the numbers are parsed.
fn rows(path: &Path) -> Vec<Vec<f64>> {
    let text = fs::read_to_string(path).expect("branches file");
    let data = text.lines().filter(|l| !l.starts_with('#')).skip(1);
    data.map(|l| l.split(',').skip(1).map(|x| x.parse().expect("number")).collect()).collect()
}

/// Branch `k` of the library: the fork of the plan without covariances at sample 0, its inputs and outputs.
fn library(s: &Scenario, k: u64) -> Vec<f64> {
    let mut plan = s.plan.clone();
    for i in 0..2 {
        plan.world.spacecraft_mut(SpacecraftId(i)).expect("two").covariance = None;
    }
    let mut run = Run::new(plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid plan");
    run.next_sample().expect("propagates");
    let mut branch = run.fork().expect("after a sample");
    let c = s.campaign.as_ref().expect("campaign");
    let mut all = c.apply(k, &plan.schedule, &plan.world, &mut branch).expect("applies");
    all.extend(record(branch.start().expect("starts"), &event_columns(s)).expect("runs"));
    all
}

fn bits(x: &[f64]) -> Vec<u64> {
    x.iter().map(|x| x.to_bits()).collect()
}

#[test]
fn rows_equal_branches_of_the_plan_without_p_bit_for_bit_and_the_summary_equals_write_csv_of_summarize()
 {
    let d = dir("mc_rows");
    let path = write(&d, TABLE);
    let s = scenario::load(Path::new(&path)).expect("loads");
    assert!(s.plan.world.state().spacecraft[0].covariance.is_some(), "the file carries P");
    campaign(&d, &path, "2");
    let got = rows(&d.join("out/c.csv"));
    assert_eq!(got.len(), N);
    for (k, row) in got.iter().enumerate() {
        assert_eq!(bits(row), bits(&library(&s, k as u64)), "row {k}: the plan without P");
    }
    let split = |r: &Vec<f64>| Outcome { inputs: r[..7].to_vec(), outputs: r[7..].to_vec() };
    let outcomes: Vec<_> = got.iter().map(split).collect();
    let (mut branches, mut table) = (vec![], vec![]);
    let c = s.campaign.as_ref().expect("campaign");
    write_csv(&mut branches, &mut table, &s, c, &outcomes, &summarize(&outcomes, 2))
        .expect("writes");
    assert_eq!(fs::read(d.join("out/c.csv")).expect("branches"), branches);
    assert_eq!(fs::read(d.join("out/c.summary.csv")).expect("summary"), table);
}

#[test]
fn one_thread_eight_threads_and_a_repeat_give_equal_files_and_stdout() {
    let d = dir("mc_threads");
    let path = write(&d, TABLE);
    let mut seen = vec![];
    for threads in ["1", "8", "8"] {
        let stdout = campaign(&d, &path, threads);
        let files = ["out/c.csv", "out/c.summary.csv"].map(|f| fs::read(d.join(f)).expect("file"));
        seen.push((stdout, files));
    }
    assert!(seen[0] == seen[1] && seen[1] == seen[2]);
    let stdout = &seen[0].0;
    let hashes = stdout.lines().take_while(|l| l.starts_with('#')).count();
    assert!(hashes >= 10 && stdout.contains("c.summary.csv"));
    let mean = stdout.lines().find(|l| l.starts_with("s mean ")).expect("mean line");
    assert_eq!(mean.matches(',').count(), 5);
    assert_eq!(stdout.matches("s covariance ").count(), 6);
}

#[test]
fn each_refusal_creates_no_file() {
    let d = dir("mc_refused");
    let (path, plain) = (write(&d, TABLE), d.join("plain.toml"));
    fs::write(&plain, HEAD).expect("write");
    let (plain, out) = (plain.to_str().expect("utf-8"), d.join("out/c.csv"));
    let out = out.to_str().expect("utf-8");
    let bin = d.join("out/c.bin");
    let bin = bin.to_str().expect("utf-8");
    let cases: [(&str, &[&str]); 7] = [
        ("--runs", &["monte-carlo", &path, "--out", out]),
        ("--runs", &["monte-carlo", &path, "--runs", "0", "--out", out]),
        ("--runs", &["monte-carlo", &path, "--runs", "x", "--out", out]),
        ("--threads", &["monte-carlo", &path, "--runs", "3", "--out", out, "--threads", "0"]),
        ("[monte_carlo]", &["monte-carlo", plain, "--runs", "3", "--out", out]),
        (".csv", &["monte-carlo", &path, "--runs", "3", "--out", bin]),
        ("--out", &["monte-carlo", &path, "--runs", "3"]),
    ];
    for (needle, words) in cases {
        let err = apsis(words).expect_err("refused");
        assert!(err.contains(needle), "{words:?}: {err}");
    }
    assert_eq!(fs::read_dir(d.join("out")).expect("dir").count(), 0);
}

/// Runs the command on 8 threads in the binary; its stderr, after exit code 1 and no file in `d/out`.
fn failure(d: &Path, path: &str) -> String {
    let out = d.join("out/c.csv");
    let run = Command::new(env!("CARGO_BIN_EXE_apsis"))
        .args(["monte-carlo", path, "--runs", "200", "--threads", "8", "--out"])
        .arg(out)
        .output()
        .expect("spawn");
    assert_eq!(run.status.code(), Some(1));
    assert_eq!(fs::read_dir(d.join("out")).expect("dir").count(), 0);
    String::from_utf8(run.stderr).expect("utf-8")
}

#[test]
fn a_failing_branch_names_the_first_k_exits_1_and_leaves_no_file() {
    let d = dir("mc_failing");
    let path = write(&d, WIDE_START);
    let s = scenario::load(Path::new(&path)).expect("loads");
    let fails = |k: u64| {
        let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("valid");
        run.next_sample().expect("propagates");
        let mut b = run.fork().expect("after a sample");
        let c = s.campaign.as_ref().expect("campaign");
        c.apply(k, &s.plan.schedule, &s.plan.world, &mut b).is_err()
    };
    let first = (0..N as u64).find(|&k| fails(k)).expect("some k fails at sigma 800 s");
    assert!(first > 0, "an earlier branch succeeds");
    let stderr = failure(&d, &path);
    assert!(stderr.starts_with(&format!("error: branch {first}: ")), "{stderr}");
}

#[test]
fn a_summary_path_that_cannot_be_written_removes_the_branches_file() {
    let d = dir("mc_summary_dir");
    fs::create_dir(d.join("out/c.summary.csv")).expect("directory in the way");
    let path = write(&d, TABLE);
    let out = d.join("out/c.csv");
    let words = ["monte-carlo", &path, "--runs", "3", "--out", out.to_str().expect("utf-8")];
    let err = apsis(&words).expect_err("summary unwritable");
    assert!(err.contains("c.summary.csv"), "{err}");
    assert!(!out.exists());
}
