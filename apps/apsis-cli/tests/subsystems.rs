//! `apsis monte-carlo`, `apsis run` and `run --from` on a scenario with subsystems (ADR 0050):
//! `scenarios/leo-power.toml`, cut to 600 s for the campaign.

use apsis_io::scenario;
use apsis_sim::run::Run;
use apsis_sim::subsystem::Crossing;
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

/// The rows of the rule crossings `scenarios/leo-power.toml`'s run reports, as the changes file writes them.
fn rule_rows() -> anyhow::Result<Vec<String>> {
    let s = scenario::load(Path::new(POWER))?;
    let (env, plan) = (&s.environment, s.plan.clone());
    let mut run = Run::with_subsystems(plan, &s.forces, &s.detectors, &s.pairs, env, None)?;
    let mut rows = vec![];
    loop {
        let more = run.next_sample()?.is_some();
        for c in run.changes() {
            let Crossing::Rule(j) = c.crossing else { continue };
            let ns = c.epoch.to_et_duration().total_nanoseconds();
            let (rule, mode) = (["low", "charged"][usize::from(j)], ["nominal", "safe"]);
            rows.push(format!("{ns},leo,rule:{rule},{}", mode[usize::from(c.mode)]));
        }
        if !more {
            return Ok(rows);
        }
    }
}

/// The first field of a row, ET ns.
fn et_ns(row: &str) -> i64 {
    row.split(',').next().and_then(|x| x.parse().ok()).expect("a row starts with et_ns")
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_run_writes_the_subsystem_files_and_resumes_them_byte_identical() -> anyhow::Result<()> {
    let out = Path::new(env!("CARGO_TARGET_TMPDIR")).join("power_files.csv");
    let text = out.to_string_lossy();
    apsis(&["run", POWER, "--out", &text, "--snapshot-every", "10800"])?;
    let paths = ["leo.csv", "leo.subsystems.csv", "changes.csv"].map(|e| out.with_extension(e));
    let read = || paths.iter().map(fs::read_to_string).collect::<Result<Vec<_>, _>>();
    let whole = read()?;
    let [track, levels, changes] = [0, 1, 2].map(|i| whole[i].lines().collect::<Vec<_>>());
    assert_eq!(levels[..2], ["# modes nominal safe", "et_ns,mode,energy_j,data_bit,temperature_k"]);
    // Both files have two header lines and a row per sample.
    let epochs = |rows: &[&str]| rows[2..].iter().map(|r| et_ns(r)).collect::<Vec<_>>();
    assert_eq!(epochs(&levels), epochs(&track));
    assert_eq!(changes[0], "et_ns,spacecraft,crossing,mode");
    let rules: Vec<_> = changes.iter().filter(|r| r.contains(",rule:")).collect();
    assert_ne!(rules, [] as [&&str; 0]);
    assert_eq!(rules, rule_rows()?.iter().collect::<Vec<_>>());

    // The first sample at or after 10800 s is the 181st: k = 181 (ADR 0022). Cut the record to those samples
    // and add a change at the last one's epoch, which a resume keeps, and one 1 ns later, which it drops.
    let cut = epochs(&track)[180];
    assert!(changes[1..].iter().any(|r| et_ns(r) <= cut));
    assert!(changes[1..].iter().any(|r| et_ns(r) > cut));
    let at = 1 + changes[1..].iter().take_while(|r| et_ns(r) <= cut).count();
    let (kept, dropped) =
        (format!("{cut},leo,full:data,nominal"), format!("{},leo,full:data,safe", cut + 1));
    let mut want = changes.clone();
    want.insert(at, &kept);
    let mut record = want.clone();
    record.insert(at + 1, &dropped);
    let lines = |rows: &[&str]| rows.join("\n") + "\n";
    let snapshot = out.with_extension("181.snp");
    let resume = ["run", POWER, "--out", &text, "--from", &snapshot.to_string_lossy()];
    fs::write(&paths[1], lines(&levels[..2 + 181]))?;
    fs::write(&paths[2], lines(&record))?;
    apsis(&resume)?;
    assert_eq!(read()?, [whole[0].clone(), whole[1].clone(), lines(&want)]);

    fs::write(&paths[1], lines(&levels[..2 + 180]))?;
    let error = apsis(&resume).expect_err("180 rows are not enough").to_string();
    assert!(error.ends_with("leo.subsystems.csv holds fewer than 181 samples"), "{error}");
    Ok(())
}

#[test]
fn a_run_without_subsystems_writes_neither_file() -> anyhow::Result<()> {
    let file = |end| Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("power_none.{end}"));
    let (scenario, out) = (file("toml"), file("csv"));
    let text = fs::read_to_string(POWER)?;
    // Up to the subsystems, without the ephemeris and stations only they use.
    let (bare, _) = text.split_once("[spacecraft.subsystems]").expect("the table is there");
    let bare: Vec<_> = bare
        .lines()
        .filter(|l| !l.starts_with("ephemeris") && !l.starts_with("stations"))
        .collect();
    // Without an ephemeris the central body needs its GM.
    let bare = bare.join("\n").replace("naif_id = 399", "naif_id = 399, mu_m3_s2 = 3.986004418e14");
    fs::write(&scenario, bare)?;
    apsis(&["run", &scenario.to_string_lossy(), "--out", &out.to_string_lossy()])?;
    assert!(file("leo.csv").exists());
    assert!(!file("changes.csv").exists() && !file("leo.subsystems.csv").exists());
    Ok(())
}
