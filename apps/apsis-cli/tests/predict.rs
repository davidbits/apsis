//! `apsis predict` (ADR 0039): the run of `--hours`, and the covariance file beside it.

use apsis_io::scenario;
use apsis_sim::run::Run;
use std::{ffi::OsString, fs, path::Path, path::PathBuf};

const PLAIN: &str = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 3600.0\n\
    output_step_s = 600.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
    central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
    integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n\
    [[spacecraft]]\nname = \"s\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.0\n\
    initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }\n";
const COVARIANCE: &str = "covariance = [[100.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 100.0, 0.0, 0.0, 0.0, 0.0], \
    [0.0, 0.0, 100.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.01, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.01, 0.0], \
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.01]]\n";

/// A fresh directory under the workspace `target/`, one per test.
fn dir(name: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("create test directory");
    path
}

fn apsis(words: &[&str]) -> anyhow::Result<String> {
    let mut stdout = vec![];
    apsis_cli::execute(["apsis"].iter().chain(words).map(OsString::from), &mut stdout)?;
    Ok(String::from_utf8(stdout)?)
}

/// `PLAIN` with `duration_s` and, if asked, the covariance, written to `d/<name>.toml`.
fn scenario_in(d: &Path, name: &str, duration: &str, covariance: bool) -> String {
    let body = PLAIN.replace("3600.0", duration) + if covariance { COVARIANCE } else { "" };
    let path = d.join(format!("{name}.toml"));
    fs::write(&path, body).expect("write scenario");
    path.to_string_lossy().into_owned()
}

/// The numbers of each data row of a covariance file.
fn rows(path: &Path) -> Vec<Vec<f64>> {
    let text = fs::read_to_string(path).expect("covariance file");
    let data = text.lines().filter(|l| !l.starts_with('#')).skip(1);
    data.map(|l| l.split(',').skip(2).map(|x| x.parse().expect("number")).collect()).collect()
}

#[test]
fn predict_equals_run_to_the_same_end_and_the_covariance_follows_the_library() -> anyhow::Result<()>
{
    let d = dir("predict_equal");
    let long = scenario_in(&d, "long", "3600.0", true);
    let short = scenario_in(&d, "short", "1800.0", true);
    let (p, r) = (d.join("p.csv"), d.join("r.csv"));
    let out =
        apsis(&["predict", &long, "--hours", "0.5", "--out", p.to_str().unwrap_or_default()])?;
    assert!(
        out.starts_with("4 samples\nfinal s ") && out.ends_with("\nno process noise (ADR 0036)\n")
    );
    let run_out = apsis(&["run", &short, "--out", r.to_str().unwrap_or_default()])?;
    assert_eq!(out.trim_end_matches("no process noise (ADR 0036)\n"), run_out);
    assert_eq!(fs::read(d.join("p.s.csv"))?, fs::read(d.join("r.s.csv"))?);
    assert!(!d.join("r.covariance.csv").exists(), "run writes no covariance file");

    let got = rows(&d.join("p.covariance.csv"));
    let s = scenario::load(Path::new(&short))?;
    let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs)?;
    let first = s.plan.world.state().spacecraft[0].covariance.expect("covariance").matrix();
    let upper = (0..6).flat_map(|i| (i..6).map(move |j| first[(i, j)]));
    assert_eq!(got.len(), 4);
    assert_eq!(got[0], upper.collect::<Vec<_>>());
    while run.next_sample()?.is_some() {}
    let last = run.finish()?.state().spacecraft[0].covariance.expect("covariance").matrix();
    let upper = (0..6).flat_map(|i| (i..6).map(move |j| last[(i, j)].to_bits()));
    let bits = got[3].iter().map(|x| x.to_bits());
    assert!(bits.eq(upper));
    Ok(())
}

#[test]
fn no_covariance_writes_no_second_file_and_a_repeat_gives_equal_bytes() -> anyhow::Result<()> {
    let d = dir("predict_plain");
    let path = scenario_in(&d, "s", "3600.0", false);
    let out = d.join("p.bin");
    let words = ["predict", &path, "--hours", "0.5", "--out", out.to_str().unwrap_or_default()];
    apsis(&words)?;
    let first = fs::read(d.join("p.s.bin"))?;
    assert!(!d.join("p.covariance.csv").exists());
    apsis(&words)?;
    assert_eq!(fs::read(d.join("p.s.bin"))?, first);
    let whole = ["predict", &path, "--hours", "1", "--out", out.to_str().unwrap_or_default()];
    assert!(apsis(&whole)?.starts_with("7 samples"), "the scenario's own end is allowed");
    Ok(())
}

#[test]
fn a_bad_hours_is_refused() {
    let d = dir("predict_refused");
    let path = scenario_in(&d, "s", "3600.0", false);
    let out = d.join("p.csv");
    let out = out.to_str().unwrap_or_default();
    for hours in
        [&[][..], &["--hours", "0"], &["--hours", "-1"], &["--hours", "x"], &["--hours", "1.5"]]
    {
        let mut words = vec!["predict", &path, "--out", out];
        words.extend(hours);
        assert!(apsis(&words).is_err(), "{hours:?}");
    }
    assert!(!d.join("p.s.csv").exists());
}
