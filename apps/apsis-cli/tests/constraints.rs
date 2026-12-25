//! Constraint files from the command line (ADR 0054): `<stem>.violations.csv` and `<stem>.margins.csv`, exit 3.

use apsis_io::{scenario, trajectory};
use apsis_sim::{constraint::Violation, run::Run};
use std::{collections::BTreeMap, fs, path::Path, path::PathBuf, process::Command};

const CONSTRAINED: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-constraints.toml");
const EVERY: &str = "5400";
const HEADER: &str =
    "# apsis-violations 1\nconstraint,spacecraft,start_et_ns,end_et_ns,worst,worst_et_ns\n";

fn dir(name: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("create test directory");
    path
}

fn text(path: &Path) -> &str {
    path.to_str().unwrap_or_default()
}

fn cli(words: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_apsis")).args(words).output().expect("run apsis")
}

fn files(dir: &Path) -> BTreeMap<String, Vec<u8>> {
    let entries = fs::read_dir(dir).expect("read directory").map(|e| e.expect("entry").path());
    entries.map(|p| (text(&p).to_owned(), fs::read(&p).expect("read file"))).collect()
}

fn met(d: &Path) -> PathBuf {
    let body = fs::read_to_string(CONSTRAINED).expect("read scenario");
    fs::write(d.join("met.toml"), body.replace("at_least_m = 25000.0", "at_least_m = 1000.0"))
        .expect("write scenario");
    d.join("met.toml")
}

fn library(path: &str) -> Vec<Violation> {
    let s = scenario::load(Path::new(path)).expect("load");
    let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("run");
    run.constrain(&s.constraints).expect("constrain");
    let mut all = vec![];
    while run.next_sample().expect("sample").is_some() {
        all.extend_from_slice(run.violations());
    }
    all.extend_from_slice(run.violations());
    all
}

#[test]
fn run_writes_both_files_and_exits_3_with_the_libraries_violations() {
    let d = dir("cn_run");
    let out = d.join("r.csv");
    let o = cli(&["run", CONSTRAINED, "--out", text(&out)]);
    let want = library(CONSTRAINED);
    assert_eq!(o.status.code(), Some(3), "{}", String::from_utf8_lossy(&o.stderr));
    let stderr = String::from_utf8_lossy(&o.stderr);
    assert!(stderr.contains(&format!("error: {} constraint violations", want.len())), "{stderr}");
    let s = scenario::load(Path::new(CONSTRAINED)).expect("load");
    let file = fs::File::open(out.with_extension("violations.csv")).expect("open");
    let read = trajectory::read_violations_csv(file, &s.physics.constraints).expect("read");
    assert_eq!(read, want);
    let margins = fs::read_to_string(out.with_extension("margins.csv")).expect("margins");
    let counts: Vec<_> = margins.lines().skip(2).map(|l| l.rsplit(',').next()).collect();
    assert_eq!(counts, [Some("0"), Some(want.len().to_string().as_str())]);
}

#[test]
fn constraints_all_met_exit_0_with_an_empty_violations_body_and_full_margins() {
    let d = dir("cn_met");
    let out = d.join("r.csv");
    let o = cli(&["run", text(&met(&d)), "--out", text(&out)]);
    assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
    assert_eq!(fs::read_to_string(out.with_extension("violations.csv")).expect("read"), HEADER);
    let margins = fs::read_to_string(out.with_extension("margins.csv")).expect("read");
    let rows: Vec<_> = margins.lines().skip(2).collect();
    assert!(rows.len() == 2 && rows.iter().all(|l| l.ends_with(",0") && !l.contains(",,")));
}

#[test]
fn a_scenario_without_constraints_writes_neither_file() {
    let out = dir("cn_bare").join("r.csv");
    let bare = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
    assert_eq!(cli(&["run", bare, "--out", text(&out)]).status.code(), Some(0));
    assert!(!out.with_extension("violations.csv").exists());
    assert!(!out.with_extension("margins.csv").exists());
}

#[test]
fn resumed_from_each_snapshot_the_files_equal_the_uninterrupted_runs_and_replay_is_identical() {
    let d = dir("cn_resume");
    let out = d.join("r.csv");
    let o = cli(&["run", CONSTRAINED, "--out", text(&out), "--snapshot-every", EVERY]);
    assert_eq!(o.status.code(), Some(3));
    let whole = files(&d);
    let snaps: Vec<_> = whole
        .keys()
        .filter(|p| p.rsplit_once('.').is_some_and(|(_, e)| e == "snp"))
        .cloned()
        .collect();
    assert_eq!(snaps.len(), 4, "{snaps:?}");
    let n = library(CONSTRAINED).len();
    let line =
        |ext: &str, what: &str| format!("identical {} {what}\n", out.with_extension(ext).display());
    let want = [
        line("leo.csv", "361 samples"),
        line("chaser.csv", "361 samples"),
        line("events.csv", "0 events"),
        line("outcomes.csv", "1 outcomes"),
        line("violations.csv", &format!("{n} violations")),
        line("margins.csv", "2 constraints"),
    ]
    .concat();
    for from in [None, Some(&snaps[1])] {
        let mut words = vec!["replay", CONSTRAINED, "--record", text(&out)];
        words.extend(from.into_iter().flat_map(|p| ["--from", p.as_str()]));
        let o = cli(&words);
        assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
        assert_eq!(String::from_utf8(o.stdout).expect("UTF-8"), want, "{from:?}");
    }
    for snap in &snaps {
        let o = cli(&["run", CONSTRAINED, "--out", text(&out), "--from", snap]);
        assert_eq!(o.status.code(), Some(3), "{snap}");
        assert!(files(&d) == whole, "{snap}");
    }
}

#[test]
fn replay_reports_a_changed_margins_file() {
    let d = dir("cn_margins");
    let out = d.join("r.csv");
    cli(&["run", CONSTRAINED, "--out", text(&out)]);
    let margins = out.with_extension("margins.csv");
    let body = fs::read_to_string(&margins).expect("read");
    fs::write(&margins, body.replacen("tilt,leo,rad,", "tilt,leo,rad,9", 1)).expect("write");
    let o = cli(&["replay", CONSTRAINED, "--record", text(&out)]);
    assert_eq!(o.status.code(), Some(1));
    let stderr = String::from_utf8_lossy(&o.stderr);
    assert!(stderr.ends_with(&format!("error: {} differs\n", margins.display())), "{stderr}");
}

#[test]
fn replay_of_a_record_without_the_constraint_files_is_identical_on_the_others() {
    let out = dir("cn_nofiles").join("r.csv");
    cli(&["run", CONSTRAINED, "--out", text(&out)]);
    for e in ["violations.csv", "margins.csv"] {
        fs::remove_file(out.with_extension(e)).expect("remove");
    }
    let o = cli(&["replay", CONSTRAINED, "--record", text(&out)]);
    assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
    assert_eq!(String::from_utf8_lossy(&o.stdout).lines().count(), 4);
}

#[test]
fn predict_on_a_constrained_scenario_writes_neither_file_and_exits_0() {
    let out = dir("cn_predict").join("p.csv");
    let o = cli(&["predict", CONSTRAINED, "--hours", "2", "--out", text(&out)]);
    assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
    assert!(!out.with_extension("violations.csv").exists());
    assert!(!out.with_extension("margins.csv").exists());
}

#[test]
fn replay_refuses_a_record_with_only_one_of_the_constraint_files() {
    let out = dir("cn_onefile").join("r.csv");
    cli(&["run", CONSTRAINED, "--out", text(&out)]);
    fs::remove_file(out.with_extension("margins.csv")).expect("remove");
    let o = cli(&["replay", CONSTRAINED, "--record", text(&out)]);
    assert_eq!(o.status.code(), Some(1));
}
