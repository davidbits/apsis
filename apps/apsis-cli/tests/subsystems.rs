//! `apsis monte-carlo` and `apsis run --from` on a scenario with subsystems (ADR 0050): `scenarios/leo-power.toml`
//! cut to 600 s.

use std::{ffi::OsString, fs, path::Path};

const POWER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-power.toml");

/// The cut scenario with `tail` appended, and an output path, both named after `name`.
fn files(name: &str, tail: &str) -> anyhow::Result<[String; 2]> {
    let text = fs::read_to_string(POWER)?;
    assert!(text.contains("duration_s = 21600.0"));
    let file = |end| format!("{}/power_{name}.{end}", env!("CARGO_TARGET_TMPDIR"));
    let [scenario, out] = [file("toml"), file("csv")];
    fs::write(&scenario, text.replace("duration_s = 21600.0", "duration_s = 600.0") + tail)?;
    Ok([scenario, out])
}

fn apsis(words: &[&str]) -> anyhow::Result<()> {
    let words = ["apsis"].iter().chain(words).map(OsString::from);
    apsis_cli::execute(words, &mut vec![])
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_campaign_runs_with_subsystems() -> anyhow::Result<()> {
    let table = "\n[monte_carlo]\nseed = 1\n\
        variations = [{ spacecraft = \"leo\", vary = \"dry_mass\", sigma = 1.0 }]\n";
    let [scenario, out] = files("campaign", table)?;
    apsis(&["monte-carlo", &scenario, "--runs", "2", "--out", &out])?;
    let rows = fs::read_to_string(&out)?;
    assert_eq!(rows.lines().filter(|l| l.starts_with(['0', '1'])).count(), 2, "{rows}");
    Ok(())
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_run_resumed_with_subsystems_writes_the_uninterrupted_runs_bytes() -> anyhow::Result<()> {
    let [scenario, out] = files("resume", "")?;
    let out = Path::new(&out);
    let text = out.to_string_lossy();
    apsis(&["run", &scenario, "--out", &text, "--snapshot-every", "300"])?;
    let track = out.with_extension("leo.csv");
    let whole = fs::read(&track)?;
    // The first sample at or after 300 s is the sixth: k = 6 (ADR 0022).
    let snapshot = out.with_extension("6.snp");
    apsis(&["run", &scenario, "--out", &text, "--from", &snapshot.to_string_lossy()])?;
    assert_eq!(fs::read(&track)?, whole);
    Ok(())
}
