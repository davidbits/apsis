//! `apsis monte-carlo` (ADR 0039): the branches file against the library, the summary file, thread count,
//! the dropped covariance, the refusals and a failing branch.

use apsis_io::campaign::{event_columns, read_spread, spread_path, write_csv};
use apsis_io::scenario::{self, Scenario};
use apsis_sim::campaign::{Outcome, record, summarize};
use apsis_sim::run::Run;
use apsis_sim::world::SpacecraftId;
use hifitime::Duration;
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
fn a_failing_nominal_run_is_named_and_leaves_no_file() {
    let d = dir("mc_nominal");
    // `t` at rest falls into the centre about 1000 s in, after the sample the branches fork at.
    let text = format!("{HEAD}{TABLE}").replace("[-7.5e3, 0.0, 0.0]", "[0.0, 0.0, 0.0]");
    let path = d.join("s.toml");
    fs::write(&path, text).expect("write scenario");
    let out = d.join("out/c.csv");
    let [path, out] = [&path, &out].map(|p| p.to_str().expect("utf-8"));
    let err = apsis(&["monte-carlo", path, "--runs", "3", "--out", out]).expect_err("falls");
    assert!(err.starts_with("the nominal run, without variations: "), "{err}");
    assert_eq!(fs::read_dir(d.join("out")).expect("dir").count(), 0);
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

#[test]
fn a_spread_path_that_cannot_be_written_removes_the_other_two_files() {
    let d = dir("mc_spread_dir");
    fs::create_dir(d.join("out/c.spread.csv")).expect("directory in the way");
    let path = write(&d, TABLE);
    let out = d.join("out/c.csv");
    let words = ["monte-carlo", &path, "--runs", "3", "--out", out.to_str().expect("utf-8")];
    let err = apsis(&words).expect_err("spread unwritable");
    assert!(err.contains("c.spread.csv"), "{err}");
    assert!(!out.exists() && !d.join("out/c.summary.csv").exists());
}

#[test]
#[ignore = "dataset: de440s"]
fn the_spread_of_a_shipped_campaign_ends_at_the_summarys_covariance_on_any_thread_count() {
    // More than one chunk of 64.
    const RUNS: &str = "70";
    let d = dir("mc_spread");
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-campaign.toml");
    let out = d.join("out/c.csv");
    let written = |threads| {
        let words = ["monte-carlo", path, "--runs", RUNS, "--threads", threads, "--out"];
        let stdout = apsis(&[&words[..], &[out.to_str().expect("utf-8")]].concat()).expect("runs");
        (stdout, fs::read_to_string(spread_path(&out)).expect("spread file"))
    };
    let (stdout, text) = written("1");
    assert!(written("8").1 == text, "the spread's bytes depend on the threads");

    let s = scenario::load(Path::new(path)).expect("loads");
    let spread = read_spread(&s, &spread_path(&out)).expect("reads").expect("written");
    // A day at 60 s; the fork's own sample has no row.
    assert_eq!((spread.branches, spread.rows.len()), (70, 1440));
    let last = spread.rows.last().expect("rows");
    assert_eq!(last.epoch, s.plan.end);
    let lines = stdout.lines().filter_map(|l| l.split_once(" covariance ["));
    let want: Vec<Vec<f64>> = lines
        .map(|(_, l)| {
            l.trim_end_matches(']').split(", ").map(|x| x.parse().expect("number")).collect()
        })
        .collect();
    assert_eq!(want.len(), 6);
    let got = last.covariance.matrix();
    for i in 0..6 {
        for j in 0..6 {
            // Relative to the two sigmas, as an entry may be near zero.
            let bound = 1e-12 * (want[i][i] * want[j][j]).sqrt();
            let error = (got[(i, j)] - want[i][j]).abs();
            assert!(error <= bound, "C {i} {j}: {error} for {bound}");
        }
    }
}

/// `HEAD` on the ephemeris, which gives the Earth's radius, with an altitude floor on `s` that some draws of
/// its state break.
fn floored() -> String {
    let bodies = "central_body = { naif_id = 399 }\n\
        ephemeris = { kernels = [\"de440s\"], gm = \"gm_de440\", pck = \"pck00011\" }";
    let floor = "constraints = [{ altitude = { name = \"floor\", spacecraft = \"s\", at_least_m = 474.5e3 } }]";
    let head = HEAD.replace("central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }", bodies);
    head.replacen("[[spacecraft]]", &format!("{floor}\n[[spacecraft]]"), 1)
}

/// `apsis run` on the plan of draw `k`, the floored state plus `offsets` without the covariance: the floor's
/// least margin, and the first violation's start in s after `t0_ns`, NaN if none.
fn run_draw(d: &Path, k: usize, offsets: &[f64], t0_ns: i128) -> [f64; 2] {
    let at = |i: usize, x: f64| x + offsets[i];
    let state = format!(
        "position_m = [{:?}, {:?}, {:?}], velocity_m_s = [{:?}, {:?}, {:?}]",
        at(0, 7.0e6),
        at(1, 0.0),
        at(2, 0.0),
        at(3, 0.0),
        at(4, 7.5e3),
        at(5, 0.0),
    );
    let nominal = "position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0]";
    let plan = floored().replace(nominal, &state);
    let plan: Vec<_> = plan.lines().filter(|l| !l.starts_with("covariance")).collect();
    let (file, csv) = (d.join(format!("{k}.toml")), d.join(format!("{k}.csv")));
    fs::write(&file, plan.join("\n")).expect("write draw");
    let run = ["run", file.to_str().expect("utf-8"), "--out", csv.to_str().expect("utf-8")];
    let result = apsis(&run);
    let data = |extension: &str| -> Vec<Vec<String>> {
        let text = fs::read_to_string(csv.with_extension(extension)).expect("run file");
        text.lines().skip(2).map(|l| l.split(',').map(String::from).collect()).collect()
    };
    let least = data("margins.csv")[0][3].parse().expect("least");
    // The violations file is in the order of delivery: the first row is the first violation.
    let start = data("violations.csv").first().map(|v| match v[2].parse::<i128>() {
        Ok(ns) => Duration::from_total_nanoseconds(ns - t0_ns).to_seconds(),
        Err(_) => 0.0,
    });
    assert_eq!(result.is_err(), start.is_some(), "draw {k}: {result:?}");
    [least, start.unwrap_or(f64::NAN)]
}

#[test]
#[ignore = "dataset: de440s"]
fn margins_and_violation_starts_equal_those_of_apsis_run_on_each_draws_plan() {
    const RUNS: usize = 20;
    let d = dir("mc_constraints");
    let path = d.join("s.toml");
    let table =
        "[monte_carlo]\nseed = 2026\nvariations = [{ spacecraft = \"s\", vary = \"state\" }]\n";
    fs::write(&path, floored() + table).expect("write scenario");
    let path = path.to_str().expect("utf-8");
    let files = ["out/c.csv", "out/c.summary.csv"].map(|f| d.join(f));
    let out = files[0].to_str().expect("utf-8");
    let words = ["monte-carlo", path, "--runs", &RUNS.to_string(), "--out", out];
    let written = || {
        apsis(&words).expect("campaign runs");
        files.each_ref().map(|f| fs::read_to_string(f).expect("file"))
    };
    let [branches, summary] = written();
    assert_eq!(written(), [branches.clone(), summary.clone()]);

    let t0 = branches.lines().find_map(|l| l.strip_prefix("# t0_et_ns ")).expect("t0");
    let t0: i128 = t0.parse().expect("ns");
    let mut lines = branches.lines().filter(|l| !l.starts_with('#'));
    let head: Vec<_> = lines.next().expect("header").split(',').collect();
    assert_eq!(head[head.len() - 2..], ["floor.margin_m", "floor.violated_s"]);
    let got = rows(&files[0]);
    let mut broken = 0;
    for (k, row) in got.iter().enumerate() {
        let [least, start] = run_draw(&d, k, &row[..6], t0);
        broken += usize::from(!start.is_nan());
        assert_eq!(bits(&row[row.len() - 2..]), bits(&[least, start]), "draw {k}");
    }
    assert!(0 < broken && broken < RUNS, "{broken} of {RUNS} draws break the floor");
    let line = summary.lines().find(|l| l.starts_with("floor.violated_s,")).expect("column");
    let names = summary.lines().find(|l| l.starts_with("column,")).expect("header");
    let i = names.split(',').position(|n| n == "fraction").expect("fraction");
    let fraction: f64 = line.split(',').nth(i).expect("cell").parse().expect("number");
    assert_eq!(fraction, broken as f64 / RUNS as f64);
}
