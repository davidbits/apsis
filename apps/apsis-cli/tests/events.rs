//! State events from the command line (ADR 0024): `<stem>.events.csv` from `apsis run`, `--from` and `replay`.

use anyhow::Context;
use apsis_core::frame::FrameId;
use apsis_io::{scenario, trajectory};
use apsis_sim::run::{Run, StateEvent};
use hifitime::{Epoch, Unit};
use std::collections::{BTreeMap, BTreeSet};
use std::{ffi::OsString, fs, path::Path, path::PathBuf, process::Command};

const SCENARIOS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios");
const LEO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
const HEADER: &str = "# apsis-events 2 399 1\n\
    et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n";
const SPACECRAFT: [&str; 2] = ["geo-a", "geo-b"];
const DETECTORS: [&str; 2] = ["umbra", "penumbra"];
const LEO_EVERY: &str = "50000";
/// geo-pair's maneuver and burn.
const OUTCOMES: usize = 2;
/// One snapshot of the eclipse run, at sample 434 (130 200 s), 600 s into its burn.
const EVERY: &str = "130200";
/// geo-pair in eclipse season for 3 days, its maneuver and burn at their offsets.
const SEASON: [(&str, &str); 5] = [
    ("\"2025-06-01T12:00:00Z\"", "\"2025-03-18T12:00:00Z\""),
    ("2025-06-02T00:00:00Z", "2025-03-19T00:00:00Z"),
    ("2025-06-03T00:00:00Z", "2025-03-20T00:00:00Z"),
    ("duration_s = 604800.0", "duration_s = 259200.0"),
    ("output_step_s = 600.0", "output_step_s = 300.0"),
];
const WITH_DETECTORS: (&str, &str) = (
    "max_steps = 100_000 }\n",
    "max_steps = 100_000 }\ndetectors = [{ eclipse = { name = \"umbra\", body = 399, shadow = \"umbra\" } },\n  \
     { eclipse = { name = \"penumbra\", body = 399, shadow = \"penumbra\" } }]\n",
);

fn record(name: &str, ext: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}_{ext}"));
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(&path).expect("create test directory");
    path.join(format!("r.{ext}"))
}

fn parent(path: &Path) -> &Path {
    path.parent().expect("parent")
}

fn text(path: &Path) -> &str {
    path.to_str().unwrap_or_default()
}

fn edited(from: &Path, edits: &[(&str, &str)], to: &Path) -> anyhow::Result<PathBuf> {
    let mut body = fs::read_to_string(from)?;
    for (old, new) in edits {
        assert!(body.contains(old), "{} lost {old}", from.display());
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

fn files(dir: &Path) -> BTreeMap<String, Vec<u8>> {
    let entries = fs::read_dir(dir).expect("read directory").map(|e| e.expect("entry").path());
    entries.map(|p| (text(&p).to_owned(), fs::read(&p).expect("read file"))).collect()
}

fn snapshot(out: &Path) -> PathBuf {
    let snaps: Vec<_> = files(parent(out))
        .into_keys()
        .filter(|p| p.rsplit_once('.').is_some_and(|(_, e)| e == "snp"))
        .collect();
    assert_eq!(snaps.len(), 1, "{snaps:?}");
    PathBuf::from(&snaps[0])
}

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

fn replay_words<'a>(scenario: &'a Path, out: &'a Path, from: Option<&'a Path>) -> Vec<&'a str> {
    let mut words = vec!["replay", text(scenario), "--record", text(out)];
    words.extend(from.into_iter().flat_map(|p| ["--from", text(p)]));
    words
}

fn encode(events: &[StateEvent]) -> Vec<u8> {
    let [sc, det] =
        [&SPACECRAFT, &DETECTORS].map(|l| l.iter().map(ToString::to_string).collect::<Vec<_>>());
    let mut bytes = vec![];
    trajectory::write_events_csv(&mut bytes, FrameId::EARTH_J2000, &sc, &det, events)
        .expect("encode");
    bytes
}

/// The eclipse scenario and what the library alone gives for it.
struct Season {
    scenario: PathBuf,
    /// The same scenario without detectors.
    bare: PathBuf,
    /// Every `Run::events()` after every `next_sample` call, in delivery order.
    events: Vec<StateEvent>,
    samples: usize,
    /// The epoch of sample k - 1, k the snapshot's.
    cut: Epoch,
}

fn season(name: &str) -> anyhow::Result<Season> {
    let geo = PathBuf::from(format!("{SCENARIOS}/geo-pair.toml"));
    let d = record(name, "csv").with_file_name("");
    let bare = edited(&geo, &SEASON, &d.join("bare.toml"))?;
    let scenario = edited(&bare, &[WITH_DETECTORS], &d.join("s.toml"))?;
    let s = scenario::load(&scenario)?;
    let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors, &[])?;
    let (mut events, mut epochs) = (vec![], vec![]);
    loop {
        let next = run.next_sample()?.map(|w| w.spacecraft[0].orbit.epoch);
        events.extend_from_slice(run.events());
        let Some(epoch) = next else { break };
        epochs.push(epoch);
    }
    let at = epochs.iter().position(|e| (*e - epochs[0]).to_seconds() >= 130_200.0);
    let cut = epochs[at.context("no sample at 130200 s")?];
    let keys = |keep: &dyn Fn(Epoch) -> bool| -> BTreeSet<_> {
        let kept = events.iter().filter(|e| keep(e.state.epoch));
        kept.map(|e| (e.spacecraft.0, e.detector, e.rising)).collect()
    };
    // Entry and exit of both detectors on both spacecraft: 8 keys on each side of the snapshot.
    assert_eq!((keys(&|t| t <= cut).len(), keys(&|t| t > cut).len()), (8, 8));
    Ok(Season { scenario, bare, events, samples: epochs.len(), cut })
}

fn assert_same_files(got: &Path, want: &Path, label: &str) {
    let all = SPACECRAFT.map(|n| (named(got, n), named(want, n)));
    for (g, w) in all.into_iter().chain([(events(got), events(want))]) {
        assert!(fs::read(g).expect("read") == fs::read(w).expect("read"), "{label}");
    }
}

/// `apsis replay` of the record: exit 0, the trajectory lines, the events and outcomes lines, no file changed.
fn assert_replays(scenario: &Path, out: &Path, from: Option<&Path>, who: &[&str], n: [usize; 3]) {
    let before = files(parent(out));
    let o = cli(&replay_words(scenario, out, from));
    let line = |p: &Path, n: usize, what: &str| format!("identical {} {n} {what}\n", p.display());
    let mut want: String = who.iter().map(|s| line(&named(out, s), n[0], "samples")).collect();
    want += &line(&events(out), n[1], "events");
    want += &line(&out.with_extension("outcomes.csv"), n[2], "outcomes");
    assert_eq!(String::from_utf8(o.stdout).expect("UTF-8"), want, "{from:?}");
    assert_eq!(o.status.code(), Some(0), "{from:?}");
    assert!(files(parent(out)) == before, "{from:?}: replay wrote");
}

fn assert_refused(d: &Path, words: &[&str], label: &str) {
    let before = files(d);
    assert_eq!(cli(words).status.code(), Some(1), "{label}");
    assert!(files(d) == before, "{label}: a file changed");
}

#[test]
fn a_run_without_detectors_leaves_the_two_header_lines_for_csv_and_bin() -> anyhow::Result<()> {
    for ext in ["csv", "bin"] {
        let out = record("ev_leo", ext);
        let stdout = String::from_utf8(run(Path::new(LEO), &out, &[])?)?;
        assert_eq!(fs::read_to_string(events(&out))?, HEADER, "{ext}");
        let first = "1441 samples\nfinal leo 2025-06-02T12:00:00.";
        assert!(stdout.starts_with(first) && stdout.lines().count() == 2, "{ext}: {stdout}");
        let want = [events(&out), named(&out, "leo"), out.with_extension("outcomes.csv")];
        let mut want = want.map(|p| text(&p).to_owned());
        want.sort();
        assert!(files(parent(&out)).into_keys().eq(want), "{ext}: files written");
    }
    Ok(())
}

#[test]
fn replay_prints_the_events_line_after_the_trajectory_line_with_and_without_from()
-> anyhow::Result<()> {
    let out = record("ev_leo_replay", "csv");
    run(Path::new(LEO), &out, &["--snapshot-every", LEO_EVERY])?;
    for from in [None, Some(snapshot(&out))] {
        assert_replays(Path::new(LEO), &out, from.as_deref(), &["leo"], [1441, 0, 1]);
    }
    Ok(())
}

#[test]
fn from_and_replay_refuse_a_missing_events_file_before_writing() -> anyhow::Result<()> {
    let out = record("ev_leo_missing", "csv");
    run(Path::new(LEO), &out, &["--snapshot-every", LEO_EVERY])?;
    let snap = snapshot(&out);
    fs::remove_file(events(&out))?;
    let from = ["run", LEO, "--out", text(&out), "--from", text(&snap)];
    assert_refused(parent(&out), &from, "run --from");
    assert_refused(parent(&out), &replay_words(Path::new(LEO), &out, None), "replay");
    assert_refused(parent(&out), &replay_words(Path::new(LEO), &out, Some(&snap)), "replay --from");
    Ok(())
}

#[test]
#[ignore = "dataset: de440s"]
fn eclipse_events_equal_the_library_events_and_trajectories_equal_the_run_without_detectors()
-> anyhow::Result<()> {
    let s = season("ev_content")?;
    for ext in ["csv", "bin"] {
        let (out, plain) = (record("ev_c", ext), record("ev_p", ext));
        run(&s.scenario, &out, &[])?;
        run(&s.bare, &plain, &[])?;
        assert_eq!(fs::read(events(&out))?, encode(&s.events), "{ext}");
        assert_eq!(fs::read_to_string(events(&plain))?, HEADER, "{ext}");
        for n in SPACECRAFT {
            assert_eq!(fs::read(named(&out, n))?, fs::read(named(&plain, n))?, "{ext} {n}");
        }
    }
    Ok(())
}

#[test]
#[ignore = "dataset: de440s"]
fn snapshots_change_nothing_and_a_second_process_resumes_mid_burn_byte_identical()
-> anyhow::Result<()> {
    let s = season("ev_resume")?;
    let cut: Vec<_> = s.events.iter().filter(|e| e.state.epoch <= s.cut).copied().collect();
    assert!(!cut.is_empty() && cut.len() < s.events.len(), "events on both sides of the snapshot");
    for ext in ["csv", "bin"] {
        let (want, src) = (record("ev_rw", ext), record("ev_rs", ext));
        run(&s.scenario, &want, &[])?;
        run(&s.scenario, &src, &["--snapshot-every", EVERY])?;
        assert_same_files(&src, &want, ext);
        let snap = snapshot(&src);
        for (kept, in_record) in [("whole", &s.events), ("cut", &cut)] {
            let out = record(&format!("ev_r{kept}"), ext);
            let to = out.with_file_name(snap.file_name().expect("name"));
            fs::copy(&snap, &to)?;
            for n in SPACECRAFT {
                fs::copy(named(&src, n), named(&out, n))?;
            }
            fs::copy(src.with_extension("outcomes.csv"), out.with_extension("outcomes.csv"))?;
            fs::write(events(&out), encode(in_record))?;
            let o = cli(&["run", text(&s.scenario), "--out", text(&out), "--from", text(&to)]);
            assert_eq!(o.status.code(), Some(0), "{ext} {kept}");
            assert_same_files(&out, &want, &format!("{ext} {kept}"));
        }
    }
    Ok(())
}

#[test]
#[ignore = "dataset: de440s"]
fn a_line_of_sight_run_writes_the_other_spacecraft_by_name_and_resumes_byte_identical()
-> anyhow::Result<()> {
    let crosslink = PathBuf::from(format!("{SCENARIOS}/leo-crosslink.toml"));
    let (want, src) = (record("ev_cross_want", "csv"), record("ev_cross_src", "csv"));
    run(&crosslink, &want, &[])?;
    let written = fs::read_to_string(events(&want))?;
    let (head, body) = written.split_at(HEADER.len());
    assert_eq!(head, HEADER);
    let rows: Vec<Vec<_>> = body.lines().map(|l| l.split(',').collect()).collect();
    assert!(!rows.is_empty(), "the LEO passes behind the Earth");
    for r in rows {
        assert_eq!(r[1..4], ["relay", "leo", "crosslink"], "{r:?}");
    }
    let (relay, leo) = (["relay", "leo"].map(String::from), ["crosslink".to_string()]);
    let first = trajectory::read_events_csv(fs::File::open(events(&want))?, &relay, &leo)?[0];
    let start = scenario::load(&crosslink)?.plan.world.state().spacecraft[0].orbit.epoch;
    let every = ((first.state.epoch - start).to_seconds().ceil() + 60.0).to_string();
    run(&crosslink, &src, &["--snapshot-every", &every])?;
    let snaps = files(parent(&src))
        .into_keys()
        .filter(|p| p.rsplit_once('.').is_some_and(|(_, e)| e == "snp"));
    let k = |p: &String| p.rsplit('.').nth(1).and_then(|k| k.parse::<u32>().ok());
    let snap = snaps.min_by_key(k).expect("a snapshot");
    let out = record("ev_cross_out", "csv");
    let to = out.with_file_name(Path::new(&snap).file_name().expect("name"));
    fs::copy(&snap, &to)?;
    for n in relay.iter().map(String::as_str) {
        fs::copy(named(&src, n), named(&out, n))?;
    }
    fs::copy(events(&src), events(&out))?;
    fs::copy(src.with_extension("outcomes.csv"), out.with_extension("outcomes.csv"))?;
    run(&crosslink, &out, &["--from", text(&to)])?;
    for (got, wanted) in [(events(&out), events(&want))]
        .into_iter()
        .chain(relay.iter().map(|n| (named(&out, n), named(&want, n))))
    {
        assert!(fs::read(got)? == fs::read(wanted)?);
    }
    Ok(())
}

type Edit = fn(&mut StateEvent);
const FIELDS: [(&str, Edit); 6] = [
    ("epoch", |e| e.state.epoch += Unit::Nanosecond),
    ("spacecraft", |e| e.spacecraft.0 ^= 1),
    ("detector", |e| e.detector ^= 1),
    ("rising", |e| e.rising = !e.rising),
    ("vz", |e| e.state.velocity.z = f64::from_bits(e.state.velocity.z.to_bits() + 1)),
    ("x", |e| e.state.position.x = f64::from_bits(e.state.position.x.to_bits() + 1)),
];

#[test]
#[ignore = "dataset: de440s"]
fn replay_reports_the_first_changed_event_and_counts_a_length_difference_from_the_shorter()
-> anyhow::Result<()> {
    let s = season("ev_replay")?;
    let (out, n) = (record("ev_replay_run", "csv"), s.events.len());
    run(&s.scenario, &out, &["--snapshot-every", EVERY])?;
    let snap = snapshot(&out);
    for from in [None, Some(&snap)] {
        assert_replays(
            &s.scenario,
            &out,
            from.map(PathBuf::as_path),
            &SPACECRAFT,
            [s.samples, n, OUTCOMES],
        );
    }
    let more = [&s.events[..], &s.events[n - 1..]].concat();
    let mut cases = vec![("fewer", s.events[..n - 1].to_vec(), n - 1, n - 1), ("more", more, n, n)];
    for (field, edit) in FIELDS {
        let mut changed = s.events.clone();
        edit(&mut changed[n / 3]);
        edit(&mut changed[n - 1]);
        cases.push((field, changed, n / 3, n - 1));
    }
    for (label, changed, whole, after_cut) in cases {
        fs::write(events(&out), encode(&changed))?;
        let before = files(parent(&out));
        for (from, first) in [(None, whole), (Some(&snap), after_cut)] {
            let o = cli(&replay_words(&s.scenario, &out, from.map(PathBuf::as_path)));
            let want = format!("{} differs from event {first}", events(&out).display());
            assert_eq!(o.status.code(), Some(1), "{label} {from:?}");
            assert!(String::from_utf8(o.stderr)?.contains(&want), "{label} {from:?}");
            assert!(files(parent(&out)) == before, "{label} {from:?}: replay wrote");
        }
    }
    // With --from the record's events at or before the cut are taken as they are (ADR 0022 for samples).
    assert!(s.events[n / 3].state.epoch <= s.cut);
    for (_, edit) in FIELDS.iter().filter(|(f, _)| *f != "epoch") {
        let mut changed = s.events.clone();
        edit(&mut changed[n / 3]);
        fs::write(events(&out), encode(&changed))?;
        assert_replays(&s.scenario, &out, Some(&snap), &SPACECRAFT, [s.samples, n, OUTCOMES]);
    }
    Ok(())
}

#[test]
#[ignore = "dataset: de440s"]
fn from_is_refused_for_a_renamed_or_re_shadowed_detector() -> anyhow::Result<()> {
    let s = season("ev_digest")?;
    let out = record("ev_digest_run", "csv");
    run(&s.scenario, &out, &["--snapshot-every", EVERY])?;
    let snap = snapshot(&out);
    let cases = [
        ("renamed", ("name = \"umbra\"", "name = \"umbra2\"")),
        ("re-shadowed", ("shadow = \"umbra\"", "shadow = \"penumbra\"")),
    ];
    for (label, edit) in cases {
        let changed = edited(&s.scenario, &[edit], &parent(&out).join(format!("{label}.toml")))?;
        let words = ["run", text(&changed), "--out", text(&out), "--from", text(&snap)];
        assert_refused(parent(&out), &words, label);
    }
    Ok(())
}
