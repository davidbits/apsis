//! Snapshot, resume and replay from the command line (ADR 0022): every output equals the uninterrupted run's, byte for byte.

use apsis_io::{scenario, trajectory};
use apsis_sim::{schedule::Event, world::SpacecraftState as State};
use std::{collections::BTreeMap, ffi::OsString, fs, path::Path, path::PathBuf, process::Command};

const SCENARIOS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios");
/// leo-24h cut to 61 samples, 10 s apart, with its burn at sample 30.
const EDITS: [(&str, &str); 3] = [
    ("duration_s = 86400.0", "duration_s = 600.0"),
    ("output_step_s = 60.0", "output_step_s = 10.0"),
    ("2025-06-01T18:00:00Z", "2025-06-01T12:05:00Z"),
];
/// The first sample at or after 195 s, 390 s and 585 s is 20, 39 and 59, so k = 21, 40 and 60 (ADR 0022);
/// 390 s is a sample time itself, which pins "at or after".
const EVERY: &str = "195";
const KS: [u32; 3] = [21, 40, 60];
const GEO_EVERY: &str = "130200";

/// A fresh, empty directory under the workspace `target/`, one per test.
fn dir(name: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("create test directory");
    path
}

fn text(path: &Path) -> &str {
    path.to_str().unwrap_or_default()
}

/// `scenarios/<from>` with each `(old, new)` replaced, written to `to`.
fn edited(from: &str, edits: &[(&str, &str)], to: &Path) -> anyhow::Result<PathBuf> {
    let mut body = fs::read_to_string(format!("{SCENARIOS}/{from}"))?;
    for (old, new) in edits {
        assert!(body.contains(old), "{from} lost {old}");
        body = body.replace(old, new);
    }
    fs::write(to, body)?;
    Ok(to.to_path_buf())
}

fn named(out: &Path, name: &str) -> PathBuf {
    let ext = out.extension().and_then(|e| e.to_str()).unwrap_or_default();
    out.with_extension(format!("{name}.{ext}"))
}

fn events(out: &Path) -> PathBuf {
    out.with_extension("events.csv")
}

fn outcomes(out: &Path) -> PathBuf {
    out.with_extension("outcomes.csv")
}

fn snp(out: &Path, k: u32) -> PathBuf {
    out.with_extension(format!("{k}.snp"))
}

/// Every file in `dir` with its bytes.
fn files(dir: &Path) -> BTreeMap<String, Vec<u8>> {
    let entries = fs::read_dir(dir).expect("read directory").map(|e| e.expect("entry").path());
    entries.map(|p| (text(&p).to_owned(), fs::read(&p).expect("read file"))).collect()
}

/// The k of every `r.<k>.snp` in `dir`, ascending.
fn snaps(dir: &Path) -> Vec<u32> {
    let names = files(dir).into_keys().filter_map(|p| p.strip_suffix(".snp").map(str::to_owned));
    let mut ks: Vec<u32> = names.filter_map(|n| n.rsplit('.').next()?.parse().ok()).collect();
    ks.sort_unstable();
    ks
}

/// `apsis run` in process; returns stdout.
fn run(scenario: &Path, out: &Path, extra: &[&str]) -> anyhow::Result<Vec<u8>> {
    let mut words = vec!["apsis", "run", text(scenario), "--out", text(out)];
    words.extend(extra);
    let mut stdout = vec![];
    apsis_cli::execute(words.into_iter().map(OsString::from), &mut stdout)?;
    Ok(stdout)
}

fn cli(words: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_apsis")).args(words).output().expect("run apsis")
}

fn read(path: &Path) -> Vec<State> {
    let file = fs::File::open(path).expect("open record");
    match path.extension().and_then(|e| e.to_str()) {
        Some("bin") => trajectory::read_binary(file),
        _ => trajectory::read_csv(file),
    }
    .expect("read record")
}

fn write(path: &Path, states: &[State]) {
    let (file, frame) = (fs::File::create(path).expect("create record"), states[0].orbit.frame);
    match path.extension().and_then(|e| e.to_str()) {
        Some("bin") => trajectory::write_binary(file, frame, states),
        _ => trajectory::write_csv(file, frame, states),
    }
    .expect("write record");
}

/// Writes the first `keep` samples of `from` to `to`.
fn copy_head(from: &Path, to: &Path, keep: usize) {
    write(to, &read(from)[..keep]);
}

/// A leo run of 61 samples into `<name>/r.<ext>` with snapshots; returns (dir, scenario, out, stdout).
fn recorded(name: &str, ext: &str) -> anyhow::Result<(PathBuf, PathBuf, PathBuf, Vec<u8>)> {
    let d = dir(name);
    let scenario = edited("leo-24h.toml", &EDITS, &d.join("s.toml"))?;
    let out = d.join(format!("r.{ext}"));
    let stdout = run(&scenario, &out, &["--snapshot-every", EVERY])?;
    Ok((d, scenario, out, stdout))
}

/// The whole run without the new flags: stdout and the file of every spacecraft in `names`.
fn whole(name: &str, scenario: &Path, ext: &str, names: &[&str]) -> (Vec<u8>, Vec<Vec<u8>>) {
    let out = dir(name).join(format!("r.{ext}"));
    let stdout = run(scenario, &out, &[]).expect("whole run");
    (stdout, names.iter().map(|n| fs::read(named(&out, n)).expect("whole file")).collect())
}

fn replay_words<'a>(scenario: &'a Path, out: &'a Path, from: Option<&'a Path>) -> Vec<&'a str> {
    let mut words = vec!["replay", text(scenario), "--record", text(out)];
    words.extend(from.into_iter().flat_map(|p| ["--from", text(p)]));
    words
}

#[test]
fn snapshot_every_changes_nothing_but_adds_the_snapshots_the_rule_gives() -> anyhow::Result<()> {
    for ext in ["csv", "bin"] {
        let (d, scenario, out, stdout) = recorded(&format!("snap_{ext}"), ext)?;
        let (want_stdout, want) = whole(&format!("snap_whole_{ext}"), &scenario, ext, &["leo"]);
        assert_eq!(stdout, want_stdout, "{ext}");
        assert!(stdout.starts_with(b"61 samples\nfinal leo "));
        assert_eq!(fs::read(named(&out, "leo"))?, want[0], "{ext}");
        assert_eq!(snaps(&d), KS, "{ext}");
        assert!(!out.exists(), "{ext}: only the per-spacecraft file is written");
    }
    Ok(())
}

#[test]
fn resume_rewrites_every_file_byte_identical_whether_the_record_holds_k_or_more()
-> anyhow::Result<()> {
    for ext in ["csv", "bin"] {
        let (_, scenario, src, _) = recorded(&format!("resume_src_{ext}"), ext)?;
        let (want_stdout, want) = whole(&format!("resume_whole_{ext}"), &scenario, ext, &["leo"]);
        for k in KS {
            for kept in [61, k as usize] {
                let out = dir(&format!("resume_{ext}_{k}_{kept}")).join(format!("r.{ext}"));
                fs::copy(snp(&src, k), snp(&out, k))?;
                fs::copy(events(&src), events(&out))?;
                fs::copy(outcomes(&src), outcomes(&out))?;
                copy_head(&named(&src, "leo"), &named(&out, "leo"), kept);
                let stdout = run(&scenario, &out, &["--from", text(&snp(&out, k))])?;
                assert_eq!(stdout, want_stdout, "{ext} {k} {kept}");
                assert_eq!(fs::read(named(&out, "leo"))?, want[0], "{ext} {k} {kept}");
            }
        }
    }
    Ok(())
}

#[test]
fn pacing_with_from_does_not_change_the_files() -> anyhow::Result<()> {
    let (_, scenario, out, _) = recorded("pace_from", "csv")?;
    let (want_stdout, want) = whole("pace_from_whole", &scenario, "csv", &["leo"]);
    let stdout = run(&scenario, &out, &["--from", text(&snp(&out, 40)), "--speed", "1000"])?;
    assert_eq!(stdout, want_stdout);
    assert_eq!(fs::read(named(&out, "leo"))?, want[0]);
    Ok(())
}

#[test]
fn replay_reports_identical_reads_only_and_finds_the_first_changed_sample() -> anyhow::Result<()> {
    for ext in ["csv", "bin"] {
        let (d, scenario, out, _) = recorded(&format!("replay_{ext}"), ext)?;
        let (file, before) = (named(&out, "leo"), files(&d));
        let identical = format!(
            "identical {} 61 samples\nidentical {} 0 events\nidentical {} 1 outcomes\n",
            file.display(),
            events(&out).display(),
            outcomes(&out).display()
        );
        for from in [None, Some(snp(&out, 40))] {
            let o = cli(&replay_words(&scenario, &out, from.as_deref()));
            assert_eq!(String::from_utf8(o.stdout)?, identical, "{ext} {from:?}");
            assert_eq!(o.status.code(), Some(0), "{ext} {from:?}");
            assert!(files(&d) == before, "{ext} {from:?}: replay wrote");
        }
        let mut states = read(&file);
        for i in [45, 30] {
            let x = &mut states[i].orbit.position.x;
            *x = f64::from_bits(x.to_bits() + 1);
        }
        write(&file, &states);
        let before = files(&d);
        for from in [None, Some(snp(&out, 21))] {
            let o = cli(&replay_words(&scenario, &out, from.as_deref()));
            let want = format!("{} differs from sample 30", file.display());
            assert_eq!(o.status.code(), Some(1), "{ext} {from:?}");
            assert!(String::from_utf8(o.stderr)?.contains(&want), "{ext} {from:?}");
            assert!(files(&d) == before, "{ext} {from:?}: replay wrote");
        }
    }
    Ok(())
}

#[test]
fn replay_finds_a_record_changed_only_in_propellant() -> anyhow::Result<()> {
    for ext in ["csv", "bin"] {
        let (d, scenario, out, _) = recorded(&format!("replay_propellant_{ext}"), ext)?;
        let file = named(&out, "leo");
        let mut states = read(&file);
        let p = &mut states[30].propellant_mass;
        *p = f64::from_bits(p.to_bits() + 1);
        write(&file, &states);
        let before = files(&d);
        for from in [None, Some(snp(&out, 21))] {
            let o = cli(&replay_words(&scenario, &out, from.as_deref()));
            let want = format!("{} differs from sample 30", file.display());
            assert_eq!(o.status.code(), Some(1), "{ext} {from:?}");
            assert!(String::from_utf8(o.stderr)?.contains(&want), "{ext} {from:?}");
            assert!(files(&d) == before, "{ext} {from:?}: replay wrote");
        }
    }
    Ok(())
}

/// Runs `--from snapshot` expecting exit 1 and every file in `d` unchanged.
fn assert_refused(d: &Path, scenario: &Path, snapshot: &Path, label: &str) {
    let before = files(d);
    let out = d.join("r.csv");
    let o = cli(&["run", text(scenario), "--out", text(&out), "--from", text(snapshot)]);
    assert_eq!(o.status.code(), Some(1), "{label}");
    assert!(files(d) == before, "{label}: a file changed");
}

#[test]
fn from_is_refused_with_exit_1_and_no_file_changed() -> anyhow::Result<()> {
    let (d, scenario, out, _) = recorded("refuse", "csv")?;
    let (good, other) = (snp(&out, 40), dir("refuse_scenarios"));
    let mut heavier = EDITS.to_vec();
    heavier.push(("dry_mass_kg = 500.0", "dry_mass_kg = 500.5"));
    let heavier = edited("leo-24h.toml", &heavier, &other.join("m.toml"))?;
    assert_refused(&d, &heavier, &good, "mass edited");
    let bytes = fs::read(&good)?;
    for at in [0, 20, 50, bytes.len() - 1] {
        let mut flipped = bytes.clone();
        flipped[at] ^= 1;
        let bad = other.join("flipped.snp");
        fs::write(&bad, flipped)?;
        assert_refused(&d, &scenario, &bad, &format!("byte {at} flipped"));
    }
    for not_snapshot in [scenario.clone(), named(&out, "leo"), d.join("none.40.snp")] {
        assert_refused(&d, &scenario, &not_snapshot, &format!("{not_snapshot:?}"));
    }
    let (missing, short) = (dir("refuse_missing"), dir("refuse_short"));
    for case in [&missing, &short] {
        fs::copy(&good, snp(&case.join("r.csv"), 40))?;
        fs::copy(events(&out), events(&case.join("r.csv")))?;
        fs::copy(outcomes(&out), outcomes(&case.join("r.csv")))?;
    }
    copy_head(&named(&out, "leo"), &named(&short.join("r.csv"), "leo"), 39);
    assert_refused(&missing, &scenario, &snp(&missing.join("r.csv"), 40), "record missing");
    assert_refused(&short, &scenario, &snp(&short.join("r.csv"), 40), "record under k samples");
    Ok(())
}

#[test]
fn usage_errors_exit_2() -> anyhow::Result<()> {
    let (good, fresh) = (dir("usage"), dir("usage_fresh"));
    let ok = edited("leo-24h.toml", &EDITS, &good.join("s.toml"))?;
    let o = cli(&["run", text(&ok), "--out", text(&good.join("r.csv")), "--snapshot-every", EVERY]);
    assert_eq!(o.status.code(), Some(0), "a positive interval is accepted");
    let scenario = format!("{SCENARIOS}/leo-24h.toml");
    let out = text(&fresh.join("r.csv")).to_owned();
    let mut bad: Vec<Vec<&str>> = ["0", "nan", "inf", "-inf"]
        .map(|v| vec!["run", &scenario, "--out", &out, "--snapshot-every", v])
        .into();
    bad.push(vec!["run", &scenario, "--out", &out, "--snapshot-every=-1"]);
    bad.push(vec!["replay", &scenario]);
    bad.push(vec!["replay", &scenario, "--record", "r.txt"]);
    bad.push(vec!["replay", &scenario, "--record", "r"]);
    for words in bad {
        assert_eq!(cli(&words).status.code(), Some(2), "{words:?}");
    }
    assert!(files(&fresh).is_empty());
    Ok(())
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_pair_resumes_mid_burn_in_a_second_process_and_is_refused_without_the_moon()
-> anyhow::Result<()> {
    let geo = PathBuf::from(format!("{SCENARIOS}/geo-pair.toml"));
    let names = ["geo-a", "geo-b"];
    for ext in ["csv", "bin"] {
        let src_dir = dir(&format!("geo_src_{ext}"));
        let src = src_dir.join(format!("r.{ext}"));
        let o = cli(&["run", text(&geo), "--out", text(&src), "--snapshot-every", GEO_EVERY]);
        let (want_stdout, want) = whole(&format!("geo_whole_{ext}"), &geo, ext, &names);
        assert_eq!((o.status.code(), &o.stdout), (Some(0), &want_stdout), "{ext}");
        assert_eq!(snaps(&src_dir)[0], 218, "{ext}");

        let out = dir(&format!("geo_resume_{ext}")).join(format!("r.{ext}"));
        fs::copy(snp(&src, 218), snp(&out, 218))?;
        for n in names {
            fs::copy(named(&src, n), named(&out, n))?;
        }
        fs::copy(events(&src), events(&out))?;
        fs::copy(outcomes(&src), outcomes(&out))?;
        let from = snp(&out, 218);
        let resumed = cli(&["run", text(&geo), "--out", text(&out), "--from", text(&from)]);
        assert_eq!((resumed.status.code(), &resumed.stdout), (Some(0), &want_stdout), "{ext}");
        for (n, w) in names.iter().zip(&want) {
            assert_eq!(&fs::read(named(&out, n))?, w, "{ext} {n}");
        }
        // Sample 217 (130200 s) is mid-burn: 300 - mdot (t - t_start), mdot = F / (isp g0), within 2 ulp of
        // the 1800 kg total mass (ulp = 2^-52 * 1024), as slice.rs pins for every burn sample.
        let loaded = scenario::load(&geo)?;
        let Some(Event::Burn(_, burn)) =
            loaded.plan.schedule.events().iter().copied().find(|e| matches!(e, Event::Burn(..)))
        else {
            anyhow::bail!("no burn")
        };
        let mid = read(&named(&out, "geo-a"))[217];
        let closed = 300.0 - 10.0 / (300.0 * 9.80665) * (mid.orbit.epoch - burn.start).to_seconds();
        assert!((mid.propellant_mass - closed).abs() <= 2.0 * f64::EPSILON * 1024.0, "{ext}");
        let replay = cli(&replay_words(&geo, &out, Some(&from)));
        let lines = names.map(|n| format!("identical {} 1009 samples\n", named(&out, n).display()));
        let tail = format!(
            "identical {} 0 events\nidentical {} 2 outcomes\n",
            events(&out).display(),
            outcomes(&out).display()
        );
        assert_eq!(String::from_utf8(replay.stdout)?, lines.concat() + &tail, "{ext}");
    }
    let d = dir("geo_refuse");
    let out = d.join("r.csv");
    run(&geo, &out, &["--snapshot-every", GEO_EVERY])?;
    let to = dir("geo_refuse_scenario").join("g.toml");
    let no_moon = edited("geo-pair.toml", &[(", { third_body = 301 }", "")], &to)?;
    assert_refused(&d, &no_moon, &snp(&out, 218), "moon removed");
    Ok(())
}

/// Records `scenarios/leo-power.toml` in `<name>` and replays it, after `damage` to the lines of `file`.
fn powered(name: &str, file: &str, damage: impl FnOnce(&mut Vec<String>)) -> (PathBuf, String) {
    let scenario = PathBuf::from(format!("{SCENARIOS}/leo-power.toml"));
    let out = dir(name).join("r.csv");
    run(&scenario, &out, &[]).expect("record");
    let file = out.with_extension(file);
    let body = fs::read_to_string(&file).expect("read");
    let mut lines: Vec<String> = body.lines().map(str::to_owned).collect();
    damage(&mut lines);
    if lines.is_empty() {
        fs::remove_file(&file).expect("remove");
    } else {
        fs::write(&file, lines.join("\n") + "\n").expect("write");
    }
    let o = cli(&replay_words(&scenario, &out, None));
    let text = [o.stdout, o.stderr].concat();
    (file, String::from_utf8_lossy(&text).into_owned())
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn replay_compares_the_subsystem_and_change_files_of_an_untouched_run() {
    let (file, text) = powered("power_identical", "changes.csv", |_| ());
    let levels = file.with_file_name("r.leo.subsystems.csv");
    assert!(text.contains(&format!("identical {} 361 samples", levels.display())), "{text}");
    assert!(text.contains(&format!("identical {} ", file.display())), "{text}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn replay_finds_a_changed_value_epoch_or_header_of_the_subsystems_file() {
    let name = "leo.subsystems.csv";
    // Two header lines, so line 32 is sample 30; a leading 1 changes its temperature.
    let value = powered("power_value", name, |lines| {
        let at = lines[32].rfind(',').expect("columns") + 1;
        lines[32].insert(at, '1');
    });
    let epoch = powered("power_levels_epoch", name, |lines| lines[32].insert(1, '1'));
    for (file, text) in [value, epoch] {
        assert!(text.contains(&format!("{} differs from sample 30", file.display())), "{text}");
    }
    let (file, text) = powered("power_modes", name, |lines| lines[0].push('x'));
    assert!(text.ends_with(&format!("error: {} differs\n", file.display())), "{text}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn replay_finds_a_changed_epoch_or_a_removed_row_of_the_changes_file() {
    // One header line, so line 2 is change 1; one more digit moves its epoch.
    let epoch = powered("power_epoch", "changes.csv", |lines| lines[2].insert(1, '1'));
    let removed = powered("power_removed", "changes.csv", |lines| drop(lines.remove(2)));
    for (file, text) in [epoch, removed] {
        assert!(text.contains(&format!("{} differs from change 1", file.display())), "{text}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn replay_names_a_subsystems_or_changes_file_that_is_missing_or_does_not_parse() {
    let unparsable = |lines: &mut Vec<String>| lines[3].insert(0, 'x');
    for name in ["leo.subsystems.csv", "changes.csv"] {
        let missing = powered(&format!("power_no_{name}"), name, Vec::clear);
        let bad = powered(&format!("power_bad_{name}"), name, unparsable);
        for (file, text) in [missing, bad] {
            assert!(text.contains(&format!("error: {}: ", file.display())), "{text}");
        }
    }
}

/// The leo run with a covariance, an impulse at sample 20 and a burn that ends at sample 39, each the last
/// sample of a snapshot, and a burn that ends with the run, after every snapshot.
fn eventful(name: &str) -> anyhow::Result<PathBuf> {
    let burn = |start: &str, duration: f64| {
        format!(
            "{{ start_utc = \"2025-06-01T12:{start}Z\", duration_s = {duration:?}, axes = \"rtn\", \
             thrust_n = [0.0, 1.0, 0.0], isp_s = 300.0 }}"
        )
    };
    let tail = format!(
        "burns = [{}, {}]\ncovariance = [[100.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 100.0, 0.0, 0.0, 0.0, 0.0], \
         [0.0, 0.0, 100.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.01, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.01, 0.0], \
         [0.0, 0.0, 0.0, 0.0, 0.0, 0.01]]\n",
        burn("04:50", 100.0),
        burn("08:20", 100.0)
    );
    let mut edits = EDITS.to_vec();
    edits[2].1 = "2025-06-01T12:03:20Z";
    edits.push(("propellant_mass_kg = 0.0", "propellant_mass_kg = 10.0"));
    let path = edited("leo-24h.toml", &edits, &dir(name).join("s.toml"))?;
    fs::write(&path, fs::read_to_string(&path)? + &tail)?;
    Ok(path)
}

/// The files `--from` needs, beside `out`.
fn record_of(src: &Path, out: &Path, k: u32) -> anyhow::Result<()> {
    for file in [events, outcomes, |p: &Path| p.with_extension("covariance.csv")] {
        fs::copy(file(src), file(out))?;
    }
    fs::copy(snp(src, k), snp(out, k))?;
    fs::copy(named(src, "leo"), named(out, "leo"))?;
    Ok(())
}

#[test]
fn from_and_replay_give_the_outcomes_and_covariance_of_the_uninterrupted_run() -> anyhow::Result<()>
{
    let scenario = eventful("eventful")?;
    let src = dir("eventful_src").join("r.csv");
    run(&scenario, &src, &["--snapshot-every", EVERY])?;
    let rows: Vec<_> = fs::read_to_string(outcomes(&src))?
        .lines()
        .skip(2)
        .filter_map(|l| l.rsplit(',').next().map(str::to_owned))
        .collect();
    assert_eq!(rows, ["applied", "burned:duration", "burned:duration"]);
    let want = files(src.parent().expect("a directory"));
    for k in KS {
        let d = dir(&format!("eventful_{k}"));
        let out = d.join("r.csv");
        record_of(&src, &out, k)?;
        let o = cli(&replay_words(&scenario, &out, Some(&snp(&out, k))));
        let stdout = String::from_utf8(o.stdout)?;
        assert!(stdout.ends_with(&format!("identical {} 3 outcomes\n", outcomes(&out).display())));
        run(&scenario, &out, &["--from", text(&snp(&out, k))])?;
        for (path, bytes) in files(&d) {
            let name = Path::new(&path).file_name().expect("name");
            let whole = src.with_file_name(name);
            let snapshot = whole.extension().is_some_and(|e| e == "snp");
            assert!(snapshot || want[text(&whole)] == bytes, "{k} {path}");
        }
    }
    Ok(())
}

#[test]
fn from_names_a_missing_or_short_outcomes_or_covariance_file() -> anyhow::Result<()> {
    let scenario = eventful("needs")?;
    let src = dir("needs_src").join("r.csv");
    run(&scenario, &src, &["--snapshot-every", EVERY])?;
    let covariance = |p: &Path| p.with_extension("covariance.csv");
    // The header lines and 39 of the 40 rows.
    let short = |p: &Path| -> anyhow::Result<()> {
        let head: Vec<_> = fs::read_to_string(p)?.lines().take(2 + 39).map(str::to_owned).collect();
        Ok(fs::write(p, head.join("\n") + "\n")?)
    };
    for label in ["no_outcomes", "no_covariance", "short_covariance"] {
        let d = dir(&format!("needs_{label}"));
        let out = d.join("r.csv");
        record_of(&src, &out, 40)?;
        let file = if label == "no_outcomes" { outcomes(&out) } else { covariance(&out) };
        if label == "short_covariance" {
            short(&file)?;
        } else {
            fs::remove_file(&file)?;
        }
        assert_refused(&d, &scenario, &snp(&out, 40), label);
        let o = cli(&["run", text(&scenario), "--out", text(&out), "--from", text(&snp(&out, 40))]);
        let stderr = String::from_utf8(o.stderr)?;
        assert!(stderr.contains(text(&file)), "{label}: {stderr}");
    }
    Ok(())
}

#[test]
fn replay_refuses_another_digest_unpropagated_and_tells_outcomes_that_differ_or_are_not_there()
-> anyhow::Result<()> {
    let scenario = eventful("outcomes_replay")?;
    let out = dir("outcomes_replay_run").join("r.csv");
    run(&scenario, &out, &[])?;
    let file = outcomes(&out);
    let body = fs::read_to_string(&file)?;
    let replay = || {
        let o = cli(&replay_words(&scenario, &out, None));
        (o.status.code(), String::from_utf8_lossy(&[o.stdout, o.stderr].concat()).into_owned())
    };
    let (first, rows) = body.split_once('\n').expect("lines");
    let (head, digest) = first.rsplit_once(' ').expect("digest");
    fs::write(&file, format!("{head} {}\n{rows}", "0".repeat(64)))?;
    let (code, said) = replay();
    assert_eq!(code, Some(1));
    assert!(said.contains("not a run of this scenario") && !said.contains("propagated"), "{said}");
    // Another snapshot version cannot tell an edit: the rows are compared, and the first line is not.
    let older = head.rsplit_once(' ').expect("version").0;
    fs::write(&file, format!("{older} 0 {digest}\n{rows}"))?;
    let (code, said) = replay();
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains(&format!("identical {} 3 outcomes", file.display())), "{said}");
    for (damaged, at) in [
        (body.replace("burned:duration", "burned:propellant"), 1),
        (body.rsplit_once("leo,").expect("rows").0.to_owned(), 2),
    ] {
        fs::write(&file, damaged)?;
        let (code, said) = replay();
        assert_eq!(code, Some(1));
        assert!(said.contains(&format!("{} differs from outcome {at}", file.display())), "{said}");
    }
    fs::remove_file(&file)?;
    let (code, said) = replay();
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains(&format!("not recorded {}", file.display())), "{said}");
    Ok(())
}

/// Point-mass spacecraft `a`, `b` and `c`, `a` and `c` with their own covariances, `b` with none, 61 samples
/// 10 s apart.
fn covariant(name: &str) -> anyhow::Result<PathBuf> {
    let craft = |name: &str, x: f64, variance: Option<f64>| {
        let covariance = variance.map_or_else(String::new, |v| {
            let rows: Vec<Vec<f64>> =
                (0..6).map(|i| (0..6).map(|j| if i == j { v } else { 0.0 }).collect()).collect();
            format!("covariance = {rows:?}\n")
        });
        format!(
            "[[spacecraft]]\nname = \"{name}\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.0\n\
             initial_state.cartesian = {{ position_m = [{x:?}, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }}\n\
             {covariance}"
        )
    };
    let body = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 600.0\n\
        output_step_s = 10.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
        central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
        integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n"
        .to_owned()
        + &craft("a", 7.0e6, Some(100.0))
        + &craft("b", 7.1e6, None)
        + &craft("c", 7.2e6, Some(400.0));
    let path = dir(name).join("s.toml");
    fs::write(&path, body)?;
    Ok(path)
}

/// Every file beside `src` but the snapshots, and snapshot `k`, copied into the directory of `out`.
fn record_at(src: &Path, out: &Path, k: u32) -> anyhow::Result<()> {
    for path in files(src.parent().expect("a directory")).into_keys() {
        let path = PathBuf::from(path);
        if path.extension().is_none_or(|e| e != "snp") {
            fs::copy(&path, out.with_file_name(path.file_name().expect("name")))?;
        }
    }
    fs::copy(snp(src, k), snp(out, k))?;
    Ok(())
}

#[test]
fn from_gives_each_spacecraft_its_own_covariance_rows() -> anyhow::Result<()> {
    let scenario = covariant("covariant")?;
    let src = dir("covariant_src").join("r.csv");
    run(&scenario, &src, &["--snapshot-every", EVERY])?;
    let want = fs::read(src.with_extension("covariance.csv"))?;
    for k in KS {
        let out = dir(&format!("covariant_{k}")).join("r.csv");
        record_at(&src, &out, k)?;
        run(&scenario, &out, &["--from", text(&snp(&out, k))])?;
        assert!(fs::read(out.with_extension("covariance.csv"))? == want, "{k}");
    }
    Ok(())
}

#[test]
fn from_refuses_a_covariance_file_that_lost_a_middle_row() -> anyhow::Result<()> {
    let scenario = covariant("lost_row")?;
    let src = dir("lost_row_src").join("r.csv");
    run(&scenario, &src, &["--snapshot-every", EVERY])?;
    let d = dir("lost_row_40");
    let out = d.join("r.csv");
    record_at(&src, &out, 40)?;
    let file = out.with_extension("covariance.csv");
    let body = fs::read_to_string(&file)?;
    let mut lines: Vec<_> = body.lines().collect();
    // Two header lines, then `a` and `c` at each sample: `c` at sample 10. It still has 60 rows, over 40.
    lines.remove(2 + 2 * 10 + 1);
    fs::write(&file, lines.join("\n") + "\n")?;
    assert_refused(&d, &scenario, &snp(&out, 40), "a row lost");
    let o = cli(&["run", text(&scenario), "--out", text(&out), "--from", text(&snp(&out, 40))]);
    let stderr = String::from_utf8(o.stderr)?;
    let want = format!("{} has rows at other epochs than the samples of c", file.display());
    assert!(stderr.contains(&want), "{stderr}");
    Ok(())
}
