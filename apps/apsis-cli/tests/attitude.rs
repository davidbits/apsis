//! A tumbling scenario writes its attitude to CSV and binary trajectories, and `replay` reproduces it (ADR 0049).

use apsis_io::{scenario, trajectory};
use apsis_sim::world::SpacecraftState as State;
use std::{fs, path::Path, path::PathBuf, process::Command};

const TUMBLE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-tumble.toml");
const LEO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");

fn apsis(command: &str, scenario: &str, flag: &str, path: &Path) -> String {
    let words = [command, scenario, flag, path.to_str().expect("utf-8 path")];
    let o = Command::new(env!("CARGO_BIN_EXE_apsis")).args(words).output().expect("run apsis");
    assert_eq!(o.status.code(), Some(0), "{}", String::from_utf8_lossy(&o.stderr));
    String::from_utf8(o.stdout).expect("utf-8 stdout")
}

/// Runs `scenario` to `<test>.<ext>`; returns the file of spacecraft `craft`.
fn run(scenario: &str, test: &str, ext: &str, craft: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"));
    let out = dir.join(format!("attitude_{test}.{ext}"));
    apsis("run", scenario, "--out", &out);
    out.with_extension(format!("{craft}.{ext}"))
}

fn bin(path: &Path) -> Vec<State> {
    trajectory::read_binary(fs::File::open(path).expect("open record")).expect("read binary")
}

#[test]
fn csv_column_line_ends_with_the_attitude_and_rows_have_15_fields() {
    let text = fs::read_to_string(run(TUMBLE, "columns", "csv", "tumbler")).expect("read csv");
    let mut lines = text.lines().skip(1);
    let header = lines.next().expect("column line");
    assert!(header.ends_with(",qx,qy,qz,qw,wx_rad_s,wy_rad_s,wz_rad_s"));
    assert_eq!(header.split(',').count(), 15);
    assert!(lines.all(|l| l.split(',').count() == 15));
}

#[test]
fn binary_samples_carry_the_scenarios_attitude_as_unit_quaternions() -> anyhow::Result<()> {
    let samples = bin(&run(TUMBLE, "binary", "bin", "tumbler"));
    let first = scenario::load(Path::new(TUMBLE))?.plan.world.state().spacecraft[0].attitude;
    assert_eq!(samples[0].attitude, first);
    assert_ne!(samples.last().expect("samples").attitude, first);
    let unit = |s: &State| s.attitude.is_some_and(|a| (a.orientation.norm() - 1.0).abs() < 1e-12);
    assert!(samples.iter().all(unit));
    Ok(())
}

#[test]
fn csv_and_binary_of_one_run_read_back_to_the_same_samples() {
    let csv = fs::File::open(run(TUMBLE, "same", "csv", "tumbler")).expect("open csv");
    let binary = bin(&run(TUMBLE, "same", "bin", "tumbler"));
    assert_eq!(trajectory::read_csv(csv).expect("read csv"), binary);
}

#[test]
fn a_run_without_attitude_has_flag_byte_zero_and_no_attitude() {
    let path = run(LEO, "plain", "bin", "leo");
    assert_eq!(fs::read(&path).expect("read record")[18], 0);
    assert!(bin(&path).iter().all(|s| s.attitude.is_none()));
}

#[test]
fn replay_of_a_tumbling_record_is_identical() {
    let file = run(TUMBLE, "replay", "bin", "tumbler");
    let record = file.with_file_name("attitude_replay.bin");
    let said = apsis("replay", TUMBLE, "--record", &record);
    assert!(said.starts_with(&format!("identical {} 361 samples\n", file.display())), "{said}");
}
