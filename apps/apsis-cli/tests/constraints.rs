//! Constraint files from the command line (ADR 0054): `<stem>.violations.csv` and `<stem>.margins.csv`, exit 3.

use apsis_io::{scenario, trajectory};
use apsis_sim::{constraint::Violation, run::Run};
use std::{
    collections::BTreeMap, fs, path::Path, path::PathBuf, process::Command, process::Output,
};

const CONSTRAINED: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-constraints.toml");
const BARE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
/// A snapshot every 90 minutes of the 6 h run: at 5400, 10 800, 16 200 and 21 600 s.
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

fn cli(words: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_apsis")).args(words).output().expect("run apsis")
}

fn files(dir: &Path) -> BTreeMap<String, Vec<u8>> {
    let entries = fs::read_dir(dir).expect("read directory").map(|e| e.expect("entry").path());
    entries.map(|p| (text(&p).to_owned(), fs::read(&p).expect("read file"))).collect()
}

/// The scenario with the keep-out loosened to 1 km, so that nothing is violated.
fn met(d: &Path) -> PathBuf {
    let body = fs::read_to_string(CONSTRAINED).expect("read scenario");
    assert!(body.contains("at_least_m = 25000.0"));
    fs::write(d.join("met.toml"), body.replace("at_least_m = 25000.0", "at_least_m = 1000.0"))
        .expect("write scenario");
    d.join("met.toml")
}

/// What the library alone delivers for the scenario.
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
    assert_ne!(want.len(), 0);
    assert_eq!(o.status.code(), Some(3), "{}", String::from_utf8_lossy(&o.stderr));
    let stdout = String::from_utf8(o.stdout).expect("UTF-8");
    assert!(stdout.ends_with(&format!("{} violations\n", want.len())), "{stdout}");
    let s = scenario::load(Path::new(CONSTRAINED)).expect("load");
    let file = fs::File::open(out.with_extension("violations.csv")).expect("open");
    let read = trajectory::read_violations_csv(file, &s.physics.constraints).expect("read");
    assert_eq!(read, want);
    let margins = fs::read_to_string(out.with_extension("margins.csv")).expect("margins");
    let rows: Vec<_> = margins.lines().skip(2).map(|l| l.split(',').collect::<Vec<_>>()).collect();
    let counts = [("tilt", "0"), ("keepout", &want.len().to_string() as &str)];
    assert_eq!(rows.len(), 2);
    for (row, (name, count)) in rows.iter().zip(counts) {
        assert_eq!((row[0], row[5]), (name, count), "{margins}");
    }
}

#[test]
fn constraints_all_met_exit_0_with_an_empty_violations_body_and_full_margins() {
    let d = dir("cn_met");
    let out = d.join("r.csv");
    let o = cli(&["run", text(&met(&d)), "--out", text(&out)]);
    assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
    assert_eq!(fs::read_to_string(out.with_extension("violations.csv")).expect("read"), HEADER);
    let margins = fs::read_to_string(out.with_extension("margins.csv")).expect("read");
    for row in margins.lines().skip(2) {
        let f: Vec<_> = row.split(',').collect();
        assert!(!f[3].is_empty() && !f[4].is_empty() && f[5] == "0", "{row}");
    }
    assert_eq!(margins.lines().count(), 4);
}

#[test]
fn a_scenario_without_constraints_writes_neither_file() {
    let out = dir("cn_bare").join("r.csv");
    assert_eq!(cli(&["run", BARE, "--out", text(&out)]).status.code(), Some(0));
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
    let replay = ["replay", CONSTRAINED, "--record", text(&out)];
    let o = cli(&replay);
    assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
    let stdout = String::from_utf8(o.stdout).expect("UTF-8");
    for file in ["violations.csv", "margins.csv"] {
        assert!(stdout.contains(&format!("identical {}", out.with_extension(file).display())));
    }
    for snap in &snaps {
        let o = cli(&["run", CONSTRAINED, "--out", text(&out), "--from", snap]);
        assert_eq!(o.status.code(), Some(3), "{snap}");
        assert!(files(&d) == whole, "{snap}");
        assert_eq!(
            cli(&["replay", CONSTRAINED, "--record", text(&out), "--from", snap]).status.code(),
            Some(0)
        );
    }
}
