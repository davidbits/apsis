//! Phase 4 milestone: 300 futures of a LEO day compared, faster than real time, and reproducible (ADR 0039).

use std::{fs, path::Path, process::Command, time::Instant};

const RUNS: usize = 300;
const SCENARIO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-campaign.toml");
/// 1/100 of one simulated day, s: the campaign simulates 300 days, so this is 30 000 times real time.
const WALL_LIMIT_S: f64 = 864.0;

/// Runs the campaign into `dir/name.csv` on `threads` (all cores if `None`); its two files and the wall time in seconds.
fn campaign(dir: &Path, name: &str, threads: Option<&str>) -> (Vec<u8>, Vec<u8>, f64) {
    let out = dir.join(format!("{name}.csv"));
    let start = Instant::now();
    let run = Command::new(env!("CARGO_BIN_EXE_apsis"))
        .args(["monte-carlo", SCENARIO, "--runs", &RUNS.to_string(), "--out"])
        .arg(&out)
        .args(threads.map(|t| ["--threads", t]).iter().flatten())
        .output()
        .expect("spawn");
    let wall = start.elapsed().as_secs_f64();
    assert_eq!(run.status.code(), Some(0), "{}", String::from_utf8_lossy(&run.stderr));
    let read = |p: &Path| fs::read(p).expect("campaign file");
    (read(&out), read(&out.with_extension("summary.csv")), wall)
}

/// The cells of a CSV file's rows after its header, `#` lines dropped.
fn table(bytes: &[u8]) -> (Vec<String>, Vec<Vec<String>>) {
    let text = String::from_utf8(bytes.to_vec()).expect("utf-8");
    let mut lines = text.lines().filter(|l| !l.starts_with('#'));
    let cells = |l: &str| l.split(',').map(str::to_owned).collect::<Vec<_>>();
    let header = cells(lines.next().expect("header"));
    (header, lines.map(cells).collect())
}

#[test]
#[ignore = "dataset: de440s"]
fn three_hundred_futures_compare_faster_than_real_time_and_repeat_byte_for_byte() {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("milestone");
    fs::create_dir_all(&dir).expect("directory");
    let (branches, summary, wall) = campaign(&dir, "a", None);
    eprintln!("campaign wall time: {wall:.1} s");

    let (header, rows) = table(&branches);
    assert_eq!(rows.len(), RUNS);
    let ends = ["x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "propellant_kg"]
        .map(|s| format!("leo.{s}"));
    let end_cols: Vec<usize> =
        ends.iter().map(|e| header.iter().position(|h| h == e).expect("column")).collect();
    assert!(
        rows.iter()
            .all(|r| end_cols.iter().all(|&i| r[i].parse::<f64>().is_ok_and(f64::is_finite)))
    );

    let (head, summary_rows) = table(&summary);
    let col = |name: &str| head.iter().position(|h| h == name).expect(name);
    let (valid, sd) = (col("valid"), col("sd"));
    assert_eq!(
        summary_rows.len(),
        8,
        "an output each: the end state, the propellant and the umbra"
    );
    for row in summary_rows.iter().filter(|r| ends.contains(&r[0])) {
        assert_eq!(row[valid], RUNS.to_string(), "{}", row[0]);
    }
    for name in &ends[..3] {
        let row = summary_rows.iter().find(|r| &r[0] == name).expect("row");
        assert!(row[sd].parse::<f64>().expect("sd") > 0.0, "{name}");
    }
    let noise = 3.0 / (RUNS as f64).sqrt();
    let seen = summary_rows
        .iter()
        .flat_map(|r| head.iter().zip(r))
        .any(|(h, x)| h.starts_with("r_") && x.parse::<f64>().is_ok_and(|r| r.abs() > noise));
    assert!(seen, "no input correlates with an output beyond {noise}");

    assert!(wall < WALL_LIMIT_S, "{wall} s");
    for (name, threads) in [("b", None), ("c", Some("8"))] {
        let (b, s, _) = campaign(&dir, name, threads);
        assert!(b == branches && s == summary, "{name}: threads {threads:?}");
    }
}
