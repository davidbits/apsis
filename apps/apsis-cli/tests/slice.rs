//! The first vertical slice (ADR 0012): `scenarios/leo-24h.toml` through the CLI against `kepler::propagate`.

use apsis_core::{kepler, state::CartesianState as State};
use apsis_io::{scenario, trajectory};
use hifitime::{Epoch, Unit};
use std::{ffi::OsString, fs, path::Path, path::PathBuf, process::Command};

const SCENARIO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
/// ADR 0011 measured 6.9e-5 m before and 1.5e-4 m after the burn over 24 h at DOP853 rtol = atol = 1e-12.
const POSITION_TOL: f64 = 1e-3;
/// The velocity error is the position error times the mean motion, about 1e-3 /s, so 1e-6 m/s is generous.
const VELOCITY_TOL: f64 = 1e-6;
const SHORT: &str = "schema = 1\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 2.0\noutput_step_s = 1.0\n\
    frame_orientation = 1\nforces = [\"point_mass\"]\ncentral_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
    integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\nmaneuvers = []\n\
    initial_state.keplerian = { semi_major_axis_m = 6878000.0, eccentricity = 0.01, inclination_deg = 51.6,\n\
    raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }\n";

fn tmp(name: &str) -> PathBuf {
    Path::new(env!("CARGO_TARGET_TMPDIR")).join(name)
}

fn write_scenario(name: &str, text: &str) -> anyhow::Result<PathBuf> {
    let path = tmp(name);
    fs::write(&path, text)?;
    Ok(path)
}

/// Runs `apsis run <scenario> --out <out> [extra]` in process; returns what it printed.
fn run(scenario: &Path, out: &Path, extra: &[&str]) -> anyhow::Result<Vec<u8>> {
    let mut args: Vec<OsString> =
        vec!["apsis".into(), "run".into(), scenario.into(), "--out".into(), out.into()];
    args.extend(extra.iter().map(OsString::from));
    let mut stdout = vec![];
    apsis_cli::execute(args, &mut stdout)?;
    Ok(stdout)
}

/// The analytical state at `epoch`: coast from the initial state, through the scenario's burn once reached.
fn reference(s: &scenario::Scenario, epoch: Epoch) -> anyhow::Result<State> {
    let coast = |from: &State, to: Epoch| State {
        epoch: to,
        ..kepler::propagate(from, s.mu, (to - from.epoch).to_seconds())
    };
    let burn = s.maneuvers[0];
    let before =
        if epoch >= burn.epoch { burn.apply(&coast(&s.initial, burn.epoch))? } else { s.initial };
    Ok(coast(&before, epoch))
}

fn samples(path: &Path) -> anyhow::Result<Vec<State>> {
    Ok(trajectory::read_csv(fs::File::open(path)?)?)
}

fn bits(states: &[State]) -> Vec<(Epoch, Vec<u64>)> {
    let words = |s: &State| s.position.iter().chain(&s.velocity).map(|x| x.to_bits()).collect();
    states.iter().map(|s| (s.epoch, words(s))).collect()
}

fn binary(args: &[&str]) -> anyhow::Result<std::process::Output> {
    Ok(Command::new(env!("CARGO_BIN_EXE_apsis")).args(args).output()?)
}

#[test]
fn csv_run_matches_the_chained_kepler_reference_and_the_burn_is_in_its_sample() -> anyhow::Result<()>
{
    let (path, out) = (Path::new(SCENARIO), tmp("csv_run.csv"));
    run(path, &out, &[])?;
    let (s, got) = (scenario::load(path)?, samples(&out)?);
    assert_eq!(got.len(), 1441);
    for (k, g) in (0..).zip(&got) {
        assert_eq!(
            (g.epoch, g.frame.centre, g.frame.orientation),
            (s.initial.epoch + 60 * k * Unit::Second, 399, 1)
        );
        let want = reference(&s, g.epoch)?;
        assert!((g.position - want.position).norm() < POSITION_TOL, "position {k}");
        assert!((g.velocity - want.velocity).norm() < VELOCITY_TOL, "velocity {k}");
    }
    // ADR 0009: the UTC burn lands 5.9 us before sample 360, so that sample already holds the 10 m/s,
    // and gravity bends it by only n^2 dv t = 6e-11 m/s over the coast.
    let burn = s.maneuvers[0].epoch;
    assert!(got[359].epoch < burn && burn < got[360].epoch);
    assert!(got[360].epoch - burn < 10 * Unit::Microsecond);
    let unburnt =
        kepler::propagate(&s.initial, s.mu, (got[360].epoch - s.initial.epoch).to_seconds());
    assert!(((got[360].velocity - unburnt.velocity).norm() - 10.0).abs() < VELOCITY_TOL);
    Ok(())
}

#[test]
fn binary_samples_equal_csv_samples_bit_for_bit() -> anyhow::Result<()> {
    let (csv, bin) = (tmp("formats.csv"), tmp("formats.bin"));
    run(Path::new(SCENARIO), &csv, &[])?;
    run(Path::new(SCENARIO), &bin, &[])?;
    assert_eq!(bits(&trajectory::read_binary(fs::File::open(bin)?)?), bits(&samples(&csv)?));
    Ok(())
}

#[test]
fn two_runs_give_identical_files_and_stdout_that_names_the_sample_count() -> anyhow::Result<()> {
    let [a, b] = ["det_a", "det_b"].map(|n| tmp(&format!("{n}.bin")));
    let (out_a, out_b) = (run(Path::new(SCENARIO), &a, &[])?, run(Path::new(SCENARIO), &b, &[])?);
    assert_eq!(fs::read(a)?, fs::read(b)?);
    assert_eq!(out_a, out_b);
    assert!(String::from_utf8(out_a)?.contains("1441"));
    Ok(())
}

#[test]
fn pacing_does_not_change_the_output() -> anyhow::Result<()> {
    let short = write_scenario("short_pacing.toml", SHORT)?;
    let [fast, paced] = ["pace_fast", "pace_slow"].map(|n| tmp(&format!("{n}.csv")));
    let (out_fast, out_paced) =
        (run(&short, &fast, &[])?, run(&short, &paced, &["--speed", "1000"])?);
    assert_eq!(fs::read(fast)?, fs::read(paced)?);
    assert_eq!(out_fast, out_paced);
    Ok(())
}

#[test]
fn validate_prints_ok_and_the_binary_writes_the_bytes_execute_writes() -> anyhow::Result<()> {
    let ok = binary(&["validate", SCENARIO])?;
    assert_eq!((ok.status.code(), ok.stdout), (Some(0), format!("ok {SCENARIO}\n").into_bytes()));
    let [lib, bin] = ["bin_lib", "bin_bin"].map(|n| tmp(&format!("{n}.csv")));
    run(Path::new(SCENARIO), &lib, &[])?;
    let ran = binary(&["run", SCENARIO, "--out", bin.to_str().unwrap_or_default()])?;
    assert_eq!(ran.status.code(), Some(0));
    assert_eq!(fs::read(lib)?, fs::read(bin)?);
    Ok(())
}

#[test]
fn schema_2_exits_1_with_the_schema_error_and_writes_nothing() -> anyhow::Result<()> {
    let bad = write_scenario("schema2.toml", "schema = 2\n")?;
    let out = tmp("schema2.csv");
    let _ = fs::remove_file(&out);
    let (bad, out_arg) = (bad.to_str().unwrap_or_default(), out.to_str().unwrap_or_default());
    for args in [vec!["validate", bad], vec!["run", bad, "--out", out_arg]] {
        let o = binary(&args)?;
        assert_eq!(o.status.code(), Some(1), "{args:?}");
        assert!(String::from_utf8(o.stderr)?.contains("schema 2 is not supported"), "{args:?}");
    }
    assert!(!out.exists());
    Ok(())
}

#[test]
fn usage_errors_exit_2() -> anyhow::Result<()> {
    let txt = tmp("usage.txt");
    let txt = txt.to_str().unwrap_or_default();
    for args in [vec!["run", SCENARIO, "--out", txt], vec!["run", SCENARIO], vec!["frobnicate"]] {
        assert_eq!(binary(&args)?.status.code(), Some(2), "{args:?}");
    }
    Ok(())
}

#[test]
fn execute_fails_for_a_missing_scenario_and_an_unwritable_output() -> anyhow::Result<()> {
    let short = write_scenario("short_errors.toml", SHORT)?;
    assert!(run(&tmp("no_such_scenario.toml"), &tmp("missing.csv"), &[]).is_err());
    assert!(run(&short, &tmp("no_such_dir").join("out.csv"), &[]).is_err());
    Ok(())
}
