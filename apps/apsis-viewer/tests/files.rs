//! A finished run's files, read back as the viewer shows them.

use apsis_io::record::{self, Output, Product, RecordError, write_tracks};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_sim::{run::Run, world::WorldState};
use apsis_viewer::source::files;
use std::{fs, path::PathBuf};

/// Two spacecraft in LEO, no dataset.
fn scenario() -> Scenario {
    parse(include_str!("../../../scenarios/leo-constraints.toml"), Format::Toml).expect("valid")
}

/// Runs `s` and writes its files as `apsis run --out` does.
fn written(s: &Scenario, name: &str, binary: bool) -> (Output, Product) {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    fs::create_dir_all(&dir).expect("creates");
    let out = Output { path: dir.join("run.out"), binary };
    let (plan, env) = (s.plan.clone(), &s.environment);
    let mut run =
        Run::with_subsystems(plan, &s.forces, &s.detectors, &s.pairs, env, None).expect("starts");
    run.constrain(&s.constraints).expect("watches");
    let mut p = Product {
        tracks: vec![vec![]; s.plan.world.config().len()],
        events: vec![],
        violations: vec![],
        least: vec![],
        changes: vec![],
    };
    while let Some(world) = run.next_sample().expect("runs") {
        p.tracks.iter_mut().zip(&world.spacecraft).for_each(|(t, s)| t.push(*s));
        p.events.extend_from_slice(run.events());
        p.violations.extend_from_slice(run.violations());
        p.changes.extend_from_slice(run.changes());
    }
    p.events.extend_from_slice(run.events());
    p.violations.extend_from_slice(run.violations());
    p.changes.extend_from_slice(run.changes());
    p.least = run.least();
    write_tracks(&out, s, &p).expect("writes");
    (out, p)
}

/// The run's samples after the plan's start, as a session predicts them.
fn predicted(p: &Product) -> Vec<WorldState> {
    (1..p.tracks[0].len())
        .map(|k| WorldState { spacecraft: p.tracks.iter().map(|t| t[k]).collect() })
        .collect()
}

fn reads_back_the_samples(name: &str, binary: bool) {
    let (out, p) = written(&scenario(), name, binary);
    let shown = files(scenario(), &out).expect("reads").1;
    let samples = &shown.prediction.expect("read").samples;
    // 6 h at 60 s.
    assert_eq!((samples.len(), samples[0].spacecraft.len()), (360, 2));
    assert_eq!(*samples, predicted(&p));
}

#[test]
fn csv_files_give_the_runs_samples() {
    reads_back_the_samples("files_csv", false);
}

#[test]
fn binary_files_give_the_runs_samples() {
    reads_back_the_samples("files_binary", true);
}

#[test]
fn a_track_file_that_is_missing_or_short_is_the_error_that_names_it() {
    let (out, _) = written(&scenario(), "files_missing", false);
    let path = record::track_path(&out, "chaser");
    let text = fs::read_to_string(&path).expect("written");
    let refused = || match files(scenario(), &out) {
        Err(RecordError::File { path, .. }) => path,
        other => panic!("{:?}", other.map(|_| ())),
    };
    let last = text.trim_end().rfind('\n').expect("rows");
    fs::write(&path, &text[..=last]).expect("writes");
    assert_eq!(refused(), path);
    fs::remove_file(&path).expect("removes");
    assert_eq!(refused(), path);
}

#[test]
fn a_scenario_naming_a_spacecraft_the_files_do_not_hold_is_refused() {
    let (out, _) = written(&scenario(), "files_unknown", false);
    let text = include_str!("../../../scenarios/leo-constraints.toml").replace("chaser", "other");
    let renamed = parse(&text, Format::Toml).expect("valid");
    let Err(RecordError::File { path, .. }) = files(renamed, &out) else { panic!("accepted") };
    assert_eq!(path, record::track_path(&out, "other"));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_events_violations_changes_and_levels_read_are_the_runs() {
    // `leo-power` has subsystems, so changes; an eclipse detector and a band below its inclination are added.
    let power = || {
        let text = format!(
            "detectors = [{{ eclipse = {{ name = \"umbra\", body = 399, shadow = \"umbra\" }} }}]\n\
             constraints = [{{ element = {{ name = \"tilt\", spacecraft = \"leo\",\n\
             quantity = \"inclination_deg\", at_most = 50.0 }} }}]\n{}",
            include_str!("../../../scenarios/leo-power.toml")
        );
        parse(&text, Format::Toml).expect("valid")
    };
    let (out, p) = written(&power(), "files_events", false);
    assert!(!p.events.is_empty() && !p.violations.is_empty() && !p.changes.is_empty());
    let read = files(power(), &out).expect("reads").1.prediction.expect("read");
    assert_eq!(read.events, p.events);
    assert_eq!(read.violations, p.violations);
    assert_eq!(read.changes, p.changes);
    assert_eq!(read.samples, predicted(&p));
}
