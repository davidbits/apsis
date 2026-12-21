//! Every scenario in `scenarios/`: `apsis validate` accepts it and `apsis run` writes its planned sample count.

use apsis_io::scenario;
use std::{fs, path::Path, path::PathBuf, process::Command};

const SCENARIOS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios");

fn binary(args: &[&str]) -> anyhow::Result<std::process::Output> {
    Ok(Command::new(env!("CARGO_BIN_EXE_apsis")).args(args).output()?)
}

#[test]
#[ignore = "dataset: de440s"]
fn every_scenario_validates_and_runs_to_its_sample_count() -> anyhow::Result<()> {
    let mut paths: Vec<PathBuf> =
        fs::read_dir(SCENARIOS)?.map(|e| Ok(e?.path())).collect::<anyhow::Result<_>>()?;
    paths.retain(|p| matches!(p.extension().and_then(|e| e.to_str()), Some("toml" | "json")));
    paths.sort();
    assert!(!paths.is_empty(), "no scenarios in {SCENARIOS}");
    let mut violated = 0;
    for path in paths {
        let text = path.to_str().unwrap_or_default();
        let validated = binary(&["validate", text])?;
        assert_eq!(validated.status.code(), Some(0), "{text}");
        assert_eq!(validated.stdout, format!("ok {text}\n").into_bytes(), "{text}");

        let s = scenario::load(Path::new(text))?;
        let start = s.plan.world.state().spacecraft[0].orbit.epoch;
        let planned = (s.plan.end - start).to_seconds() / s.plan.output.to_seconds() + 1.0;

        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or_default();
        let out = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}.bin"));
        let ran = binary(&["run", text, "--out", out.to_str().unwrap_or_default()])?;
        let first = format!("{planned:.0} samples\n");
        assert!(ran.stdout.starts_with(first.as_bytes()), "{text}");
        let stdout = String::from_utf8(ran.stdout)?;
        let last = stdout.lines().last().unwrap_or_default();
        match (s.constraints.is_empty(), ran.status.code()) {
            (true, Some(0)) => {}
            (false, Some(0)) => assert_eq!(last, "0 violations", "{text}"),
            (false, Some(3)) => {
                violated += 1;
                let n = last.strip_suffix(" violations").and_then(|n| n.parse::<usize>().ok());
                assert!(n.is_some_and(|n| n > 0), "{text}: {last}");
            }
            (_, code) => panic!("{text}: exit {code:?}"),
        }
    }
    assert!(violated > 0, "no shipped scenario exits 3");
    Ok(())
}
