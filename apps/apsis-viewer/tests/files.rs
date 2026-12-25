//! A finished run's files, read back as the viewer shows them.

use apsis_core::estimate::Covariance;
use apsis_io::record::{self, Output, Product, RecordError, write_tracks};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_sim::schedule::{Fate, Outcome};
use apsis_sim::world::{SpacecraftId, World, WorldState};
use apsis_sim::{branch::Origin, run::Run, schedule::Schedule, snapshot::digest};
use apsis_viewer::recording::Recording;
use apsis_viewer::source::{Live, files};
use nalgebra::{Matrix6, Rotation3, Vector3, Vector6};
use std::{fs, fs::File, path::Path, path::PathBuf};

/// Two spacecraft in LEO, no dataset.
fn scenario() -> Scenario {
    parse(include_str!("../../../scenarios/leo-constraints.toml"), Format::Toml).expect("valid")
}

/// `leo-power`, which has subsystems and so changes, with an eclipse detector and a band below its inclination.
fn power() -> Scenario {
    let text = format!(
        "detectors = [{{ eclipse = {{ name = \"umbra\", body = 399, shadow = \"umbra\" }} }}]\n\
         constraints = [{{ element = {{ name = \"tilt\", spacecraft = \"leo\",\n\
         quantity = \"inclination_deg\", at_most = 50.0 }} }}]\n{}",
        include_str!("../../../scenarios/leo-power.toml")
    );
    parse(&text, Format::Toml).expect("valid")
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
        outcomes: vec![],
    };
    while let Some(world) = run.next_sample().expect("runs") {
        p.tracks.iter_mut().zip(&world.spacecraft).for_each(|(t, s)| t.push(*s));
        p.events.extend_from_slice(run.events());
        p.violations.extend_from_slice(run.violations());
        p.changes.extend_from_slice(run.changes());
        p.outcomes.extend_from_slice(run.outcomes());
    }
    p.events.extend_from_slice(run.events());
    p.violations.extend_from_slice(run.violations());
    p.changes.extend_from_slice(run.changes());
    p.outcomes.extend_from_slice(run.outcomes());
    p.least = run.least();
    if p.tracks[0].last().is_some_and(|last| last.orbit.epoch < s.plan.end) {
        let end = run.finish().expect("finishes");
        p.tracks.iter_mut().zip(&end.state().spacecraft).for_each(|(t, s)| t.push(*s));
    }
    write_tracks(&out, s, &p).expect("writes");
    (out, p)
}

/// The run's rows after the plan's start.
fn predicted(p: &Product) -> Vec<WorldState> {
    (1..p.tracks[0].len())
        .map(|k| WorldState { spacecraft: p.tracks.iter().map(|t| t[k]).collect() })
        .collect()
}

/// The file `files` refuses `s`'s run by.
fn refused(s: Scenario, out: &Output) -> PathBuf {
    match files(s, out) {
        Err(RecordError::File { path, .. }) => path,
        other => panic!("{:?}", other.map(|_| ())),
    }
}

/// Why `files` refuses `s`'s run, with the cause of each error in it.
fn why(s: Scenario, out: &Output) -> String {
    let error = files(s, out).err().expect("refused");
    let mut causes = vec![error.to_string()];
    let mut next = std::error::Error::source(&error);
    while let Some(cause) = next {
        causes.push(cause.to_string());
        next = cause.source();
    }
    causes.join(": ")
}

fn drop_last_row(path: &Path) {
    let text = fs::read_to_string(path).expect("written");
    let end = text.trim_end().rfind('\n').expect("rows");
    fs::write(path, &text[..=end]).expect("writes");
}

#[test]
fn csv_files_give_the_runs_samples_under_a_sessions_digests() {
    let s = scenario();
    let (out, p) = written(&s, "files_csv", false);
    let shown = files(scenario(), &out).expect("reads").1;
    // A run's files are one part, the last.
    let [prediction] = &shown.prediction[..] else { panic!("one part") };
    assert_eq!(prediction.stop, Some(Ok(())));
    // 6 h at 60 s.
    assert_eq!((prediction.samples.len(), prediction.samples[0].spacecraft.len()), (360, 2));
    assert_eq!(prediction.samples, predicted(&p));
    let published = digest(&s.plan, &s.physics).expect("serialises");
    assert_eq!(shown.plan.1, published);
    let fork = Some(s.plan.world.state().spacecraft[0].orbit.epoch);
    let origin = Origin { plan: digest(&s.plan, &()).expect("serialises"), fork };
    assert_eq!(prediction.provenance.origin, origin);
}

#[test]
fn binary_files_give_the_runs_samples() {
    let (out, p) = written(&scenario(), "files_binary", true);
    let shown = files(scenario(), &out).expect("reads").1;
    assert_eq!(shown.prediction[0].samples, predicted(&p));
}

#[test]
fn the_least_margins_read_are_the_runs() {
    let (out, p) = written(&scenario(), "files_least", false);
    let shown = files(scenario(), &out).expect("reads").1;
    assert_eq!(shown.prediction[0].least, p.least);
}

#[test]
fn an_end_off_the_output_grid_is_last_and_not_a_sample() {
    let off = || {
        let text = include_str!("../../../scenarios/leo-constraints.toml");
        let text = text.replace("duration_s = 21600.0", "duration_s = 21630.0");
        parse(&text, Format::Toml).expect("valid")
    };
    let (out, p) = written(&off(), "files_off_grid", false);
    let prediction = &files(off(), &out).expect("reads").1.prediction[0];
    let mut rows = predicted(&p);
    let end = rows.pop();
    assert_eq!((rows.len(), &prediction.samples, &prediction.last), (360, &rows, &end));
}

#[test]
fn a_scenario_without_constraints_has_no_violations_or_margins() {
    let day =
        || parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid");
    let (out, _) = written(&day(), "files_unconstrained", false);
    let prediction = &files(day(), &out).expect("reads").1.prediction[0];
    assert!(prediction.violations.is_empty() && prediction.least.is_empty());
}

#[test]
fn a_missing_track_file_is_the_error_that_names_it() {
    let (out, _) = written(&scenario(), "files_missing", false);
    let path = record::track_path(&out, "chaser");
    fs::remove_file(&path).expect("removes");
    assert_eq!(refused(scenario(), &out), path);
}

#[test]
fn a_track_that_stops_before_the_plans_end_is_the_one_named() {
    let (out, _) = written(&scenario(), "files_short", false);
    let [leo, chaser] = ["leo", "chaser"].map(|name| record::track_path(&out, name));
    // Only the first: the intact second is not blamed. Then both, to the same length.
    for cut in [&leo, &chaser] {
        drop_last_row(cut);
        assert_eq!(refused(scenario(), &out), leo);
    }
}

#[test]
fn a_scenario_edited_after_its_run_is_refused_by_what_differs_at_the_start() {
    let (out, _) = written(&scenario(), "files_edited", false);
    let edited = |edit: &dyn Fn(&mut apsis_sim::world::SpacecraftState)| {
        let mut s = scenario();
        let mut state = s.plan.world.state().clone();
        edit(&mut state.spacecraft[1]);
        s.plan.world = World::new(s.plan.world.config().clone(), state).expect("consistent");
        why(s, &out)
    };
    for (what, text) in [
        ("position", edited(&|s| s.orbit.position.x += 1e-6)),
        ("velocity", edited(&|s| s.orbit.velocity.z += 1e-9)),
        ("propellant", edited(&|s| s.propellant_mass += 1e-9)),
    ] {
        let cause = format!("the {what} of its first row is not the scenario's at the start");
        assert!(text.contains("run.chaser.csv: ") && text.contains(&cause), "{text}");
    }
    let text = include_str!("../../../scenarios/leo-constraints.toml");
    let later = text.replace("2025-06-01T12:00:00Z", "2025-06-01T12:00:01Z");
    let text = why(parse(&later, Format::Toml).expect("valid"), &out);
    assert!(
        text.contains("run.leo.csv: ") && text.contains("the epoch of its first row"),
        "{text}"
    );
}

/// `scenario` with chaser's maneuver, `along` m/s along track, at the start.
fn burnt_at_the_start(along: &str) -> Scenario {
    let text = include_str!("../../../scenarios/leo-constraints.toml");
    let text = text.replace("2025-06-01T13:00:00Z", "2025-06-01T12:00:00Z");
    let text = text.replace("[0.0, 2.0, 0.0]", &format!("[0.0, {along}, 0.0]"));
    parse(&text, Format::Toml).expect("valid")
}

#[test]
fn a_velocity_edited_by_less_than_an_impulse_at_the_start_is_refused() {
    let burnt = || burnt_at_the_start("2.0");
    let (out, _) = written(&burnt(), "files_burnt_edited", false);
    let velocity = burnt().plan.world.state().spacecraft[1].orbit.velocity;
    let turned = Rotation3::from_axis_angle(&Vector3::z_axis(), 1e-4) * velocity;
    for edited in [velocity + velocity.normalize() * 0.5, velocity * (1.0 + 1e-12), turned] {
        assert!((edited - velocity).norm() < 2.0);
        let mut s = burnt();
        let mut state = s.plan.world.state().clone();
        state.spacecraft[1].orbit.velocity = edited;
        s.plan.world = World::new(s.plan.world.config().clone(), state).expect("consistent");
        let text = why(s, &out);
        assert!(text.contains("the velocity of its first row is not the scenario's"), "{text}");
    }
}

#[test]
fn a_tiny_impulse_at_the_start_and_one_that_was_skipped_are_no_difference() {
    for (along, name) in [("1e-6", "files_tiny"), ("-3e-9", "files_tinier")] {
        let (out, p) = written(&burnt_at_the_start(along), name, false);
        let start = scenario().plan.world.state().spacecraft[1].orbit.velocity;
        assert_ne!(p.tracks[1][0].orbit.velocity, start);
        assert!(files(burnt_at_the_start(along), &out).is_ok(), "{along}");
    }
    // As a run writes them whose impulse was skipped.
    let mut idle = burnt_at_the_start("2.0");
    idle.plan.schedule = Schedule::new(vec![]);
    let (out, mut p) = written(&idle, "files_skipped", false);
    let (burnt, spacecraft) = (burnt_at_the_start("2.0"), SpacecraftId(1));
    let start = burnt.plan.schedule.events()[0].epoch();
    p.outcomes = vec![Outcome { spacecraft, index: 0, start, end: start, fate: Fate::Failed }];
    write_tracks(&out, &burnt, &p).expect("writes");
    assert!(files(burnt_at_the_start("2.0"), &out).is_ok());
}

#[test]
fn an_impulse_at_the_start_is_no_difference() {
    let burnt = || burnt_at_the_start("2.0");
    let (out, p) = written(&burnt(), "files_burnt", false);
    let start = burnt().plan.world.state().spacecraft[1].orbit.velocity;
    assert!((p.tracks[1][0].orbit.velocity - start).norm() > 1.9);
    assert!(files(burnt(), &out).is_ok());
}

#[test]
fn a_track_of_fewer_than_two_rows_is_refused_with_its_count() {
    let (out, _) = written(&scenario(), "files_rows", false);
    let path = record::track_path(&out, "leo");
    let text = fs::read_to_string(&path).expect("written");
    for rows in [1, 0] {
        // Two lines are the header.
        let kept: Vec<_> = text.lines().take(2 + rows).collect();
        fs::write(&path, kept.join("\n") + "\n").expect("writes");
        let text = why(scenario(), &out);
        let cause =
            format!("run.leo.csv: a run has at least two states, and this file holds {rows}");
        assert!(text.contains(&cause), "{text}");
    }
}

#[test]
fn a_scenario_naming_a_spacecraft_the_files_do_not_hold_is_refused() {
    let (out, _) = written(&scenario(), "files_unknown", false);
    let text = include_str!("../../../scenarios/leo-constraints.toml").replace("chaser", "other");
    let renamed = parse(&text, Format::Toml).expect("valid");
    assert_eq!(refused(renamed, &out), record::track_path(&out, "other"));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_events_violations_changes_and_levels_read_are_the_runs() {
    let (out, p) = written(&power(), "files_events", false);
    assert!(!p.events.is_empty() && !p.violations.is_empty() && !p.changes.is_empty());
    let read = &files(power(), &out).expect("reads").1.prediction[0];
    assert_eq!(read.events, p.events);
    assert_eq!(read.violations, p.violations);
    assert_eq!(read.changes, p.changes);
    assert_eq!(read.samples, predicted(&p));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_short_subsystems_file_is_the_error_that_names_it() {
    let (out, _) = written(&power(), "files_levels", false);
    let path = record::subsystems_path(&out, "leo");
    drop_last_row(&path);
    assert_eq!(refused(power(), &out), path);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn both_modes_give_the_scenarios_ephemeris() {
    let (out, _) = written(&power(), "files_ephemeris", false);
    let (scene, live) = Live::open(power(), File::create("/dev/null").expect("opens"));
    live.close().expect("recorded");
    assert!(scene.ephemeris.is_some());
    assert!(files(power(), &out).expect("reads").0.ephemeris.is_some());
}

/// `leo-constraints` with a covariance of leo.
fn uncertain() -> Scenario {
    let mut s = scenario();
    let sigma = Vector6::new(30.0, 30.0, 30.0, 0.05, 0.05, 0.05);
    let p = Covariance::new(&Matrix6::from_diagonal(&sigma.component_mul(&sigma)));
    let craft = s.plan.world.spacecraft_mut(SpacecraftId(0)).expect("known");
    craft.covariance = Some(p.expect("positive definite"));
    s
}

#[test]
fn the_covariance_read_is_the_runs_and_a_short_file_of_it_is_refused() {
    let (out, p) = written(&uncertain(), "files_covariance", false);
    assert!(p.tracks[0].iter().all(|row| row.covariance.is_some()));
    assert_eq!(files(uncertain(), &out).expect("reads").1.prediction[0].samples, predicted(&p));
    let path = record::covariance_path(&out);
    drop_last_row(&path);
    assert_eq!(refused(uncertain(), &out), path);
}

#[test]
fn a_scenario_edited_after_its_start_is_refused_by_the_digest_of_the_outcomes() {
    let (out, p) = written(&scenario(), "files_digest", false);
    let read = files(scenario(), &out).expect("reads").1;
    assert_eq!((read.prediction[0].outcomes.as_ref(), read.checked), (Some(&p.outcomes), true));
    // A maneuver an hour after the first rows, which tell nothing of it.
    let edited = || {
        let text = include_str!("../../../scenarios/leo-constraints.toml");
        parse(&text.replace("[0.0, 2.0, 0.0]", "[0.0, 2.5, 0.0]"), Format::Toml).expect("valid")
    };
    assert_eq!(refused(edited(), &out), record::outcomes_path(&out));
    // By another version's encoding no edit can be told, and that is said.
    let path = record::outcomes_path(&out);
    let text = fs::read_to_string(&path).expect("written");
    let version = format!("# apsis-outcomes 1 {} ", apsis_sim::snapshot::VERSION);
    assert!(text.starts_with(&version));
    fs::write(&path, text.replacen(&version, "# apsis-outcomes 1 1 ", 1)).expect("writes");
    let run = Recording::read("edited".to_owned(), edited(), &out).expect("reads");
    let [caveat] = &run.caveats[..] else { panic!("{:?}", run.caveats) };
    assert!(caveat.starts_with("The plan is not checked: another version wrote this run"));
}
