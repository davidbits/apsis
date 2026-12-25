//! A run's files (ADR 0022, 0024, 0050, 0054, 0057): each kind read back as written, their names, and the refusals.

use apsis_core::estimate::Covariance;
use apsis_core::event::Shadow;
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{Mode, Quantity, Rule, SubsystemState, Subsystems};
use apsis_io::record::{
    Outcomes, Output, Product, RecordError, read_changes, read_events, read_margins, read_outcomes,
    read_subsystems, read_track, read_violations, write_tracks,
};
use apsis_io::scenario::{self, DetectorKind, DetectorTerm, Format, Scenario};
use apsis_io::trajectory::{TrajectoryError, read_covariance_csv};
use apsis_sim::schedule::{Event, Fate, Outcome, Schedule};
use apsis_sim::snapshot;
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::world::{SpacecraftId, SpacecraftState, World, WorldState};
use apsis_sim::{constraint::Violation, run::StateEvent};
use hifitime::{Duration, Epoch};
use std::{fs, io::ErrorKind, path::PathBuf};

const SCENARIO: &str = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 2.0\n\
    output_step_s = 1.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
    central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
    integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n\
    [[spacecraft]]\nname = \"s\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.5\n\
    initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }\n";

fn scenario() -> Scenario {
    scenario::parse(SCENARIO, Format::Toml).expect("loads")
}

/// Writes [`product`] in the given form and reads both spacecraft's tracks back.
fn tracks_read_back(dir: &str, binary: bool) -> Output {
    let (_, out, p) = written(dir, binary);
    let ext = if binary { "bin" } else { "csv" };
    for (name, track) in ["s", "t"].into_iter().zip(p.tracks) {
        let read = read_track(&out, &out.path.with_extension(format!("{name}.{ext}")));
        let want: Vec<_> =
            track.into_iter().map(|k| SpacecraftState { subsystems: None, ..k }).collect();
        assert_eq!(read.expect("reads"), want);
    }
    out
}

#[test]
fn csv_tracks_read_back_as_written() {
    let out = tracks_read_back("record_csv", false);
    // The layout of ADR 0010 and 0024.
    let text = fs::read_to_string(out.path.with_extension("s.csv")).expect("named after --out");
    let want = "# apsis-trajectory 3 399 1\net_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg\n\
        1000000000,1.1,1.2,1.3,1.4,1.5,1.6,1.0\n";
    assert!(text.starts_with(want), "{text}");
}

#[test]
fn binary_tracks_read_back_as_written() {
    tracks_read_back("record_bin", true);
}

#[test]
fn a_missing_file_is_the_error_that_names_it() {
    let out = fresh("record_missing", false);
    let path = out.path.with_extension("absent.csv");
    let error = read_track(&out, &path).expect_err("no such file");
    assert_eq!(error.to_string(), path.display().to_string());
    let RecordError::File { source: TrajectoryError::Io(cause), .. } = error else {
        panic!("{error:?}");
    };
    assert_eq!(cause.kind(), ErrorKind::NotFound);
}

#[test]
fn an_unknown_spacecraft_name_is_refused() {
    let path = fresh("record_ghost", false).path.with_extension("events.csv");
    let text = "# apsis-events 2 399 1\n\
        et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n\
        0,ghost,,umbra,true,0.0,0.0,0.0,0.0,0.0,0.0\n";
    fs::write(&path, text).expect("writes");
    let error = read_events(&scenario(), &path).expect_err("no such spacecraft");
    let RecordError::File { source: TrajectoryError::UnknownName(name), .. } = error else {
        panic!("{error:?}");
    };
    assert_eq!(name, "ghost");
}

/// Two spacecraft, `s` and `t`, with two detectors, two constraints and, on each, subsystems.
fn full_scenario() -> Scenario {
    let second = &SCENARIO[SCENARIO.find("[[spacecraft]]").expect("a craft")..];
    let text = format!(
        "constraints = [{{ element = {{ name = \"tilt\", spacecraft = \"s\", quantity = \"inclination_deg\",\n\
         at_least = 1.0 }} }}, {{ range = {{ name = \"keepout\", spacecraft = \"t\", to = \"s\",\n\
         at_least_m = 10.0 }} }}]\n{SCENARIO}{}",
        second.replace("\"s\"", "\"t\"")
    );
    let mut s = scenario::parse(&text, Format::Toml).expect("loads");
    let eclipse = |name: &str, shadow| DetectorTerm {
        name: name.into(),
        kind: DetectorKind::Eclipse { body: 399, shadow },
    };
    s.physics.detectors =
        vec![eclipse("umbra", Shadow::Umbra), eclipse("penumbra", Shadow::Penumbra)];
    let mode = |name: &str| {
        let name = name.into();
        Mode { name, load: 1.0, data: 0.0, pointing: None, thrust: true, transmit: true }
    };
    let low = Rule {
        name: "low".into(),
        quantity: Quantity::Energy,
        level: 1.0,
        rising: false,
        mode: Some(1),
    };
    let (array, battery, storage, thermal) = (None, None, None, None);
    let modes = vec![mode("nominal"), mode("safe")];
    let subsystems = Subsystems { array, battery, storage, thermal, modes, rules: vec![low] };
    let mut config = s.plan.world.config().to_vec();
    for c in &mut config {
        c.subsystems = Some(subsystems.clone());
    }
    let idle = Some(SubsystemState { mode: 0, energy: None, data: None, temperature: None });
    let first = SpacecraftState { subsystems: idle, ..s.plan.world.state().spacecraft[0] };
    let spacecraft = vec![first; 2];
    s.plan.world = World::new(config.into(), WorldState { spacecraft }).expect("a world");
    s
}

fn at(seconds: f64) -> Epoch {
    Epoch::from_et_duration(Duration::from_seconds(seconds))
}

/// The `k`th sample of a run, no value shared with another `k`.
fn sample(s: &Scenario, k: u16) -> SpacecraftState {
    let x = f64::from(k);
    let orbit = CartesianState {
        epoch: at(x),
        position: [x + 0.1, x + 0.2, x + 0.3].into(),
        velocity: [x + 0.4, x + 0.5, x + 0.6].into(),
        ..s.plan.world.state().spacecraft[0].orbit
    };
    let (energy, data, temperature) = (Some(x + 0.7), Some(x + 0.8), Some(x + 0.9));
    let subsystems = Some(SubsystemState { mode: k % 2, energy, data, temperature });
    let first = s.plan.world.state().spacecraft[0];
    SpacecraftState { orbit, propellant_mass: x, subsystems, ..first }
}

fn product(s: &Scenario) -> Product {
    let event = |k: u16, spacecraft, detector, rising, other| StateEvent {
        spacecraft: SpacecraftId(spacecraft),
        detector,
        rising,
        state: sample(s, k).orbit,
        other,
    };
    let violation =
        |constraint, start, end, worst, t| Violation { constraint, start, end, worst, at: at(t) };
    let change = |spacecraft, t, crossing, mode| Change {
        spacecraft: SpacecraftId(spacecraft),
        epoch: at(t),
        crossing,
        mode,
    };
    Product {
        tracks: vec![vec![sample(s, 1), sample(s, 2)], vec![sample(s, 3), sample(s, 4)]],
        events: vec![event(5, 0, 0, true, None), event(6, 1, 1, false, Some(SpacecraftId(0)))],
        violations: vec![
            violation(0, None, Some(at(5.0)), -0.5, 2.0),
            violation(1, Some(at(7.0)), None, -1.5, 8.0),
        ],
        least: vec![Some((-0.5, at(2.0))), Some((-1.5, at(8.0)))],
        changes: vec![
            change(0, 11.0, Crossing::Full(Quantity::Data), 1),
            change(1, 12.0, Crossing::Rule(0), 0),
        ],
        outcomes: vec![],
    }
}

fn fresh(dir: &str, binary: bool) -> Output {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(dir);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("creates");
    Output { path: dir.join("r.csv"), binary }
}

fn written(dir: &str, binary: bool) -> (Scenario, Output, Product) {
    let (s, out) = (full_scenario(), fresh(dir, binary));
    let p = product(&s);
    write_tracks(&out, &s, &p).expect("writes");
    (s, out, p)
}

fn files(out: &Output) -> Vec<String> {
    let dir = fs::read_dir(out.path.parent().expect("a directory")).expect("lists");
    let mut names: Vec<_> =
        dir.map(|e| e.expect("an entry").file_name().to_string_lossy().into_owned()).collect();
    names.sort();
    names
}

#[test]
fn every_file_of_two_spacecraft_is_named_after_the_output() {
    let want = [
        "r.changes.csv",
        "r.events.csv",
        "r.margins.csv",
        "r.outcomes.csv",
        "r.s.csv",
        "r.s.subsystems.csv",
        "r.t.csv",
        "r.t.subsystems.csv",
        "r.violations.csv",
    ];
    assert_eq!(files(&written("record_names", false).1), want);
}

#[test]
fn a_run_without_subsystems_or_constraints_writes_only_events_and_tracks() {
    let (s, out) = (scenario(), fresh("record_bare", false));
    let p = Product { tracks: vec![vec![sample(&s, 1)]], events: vec![], ..product(&s) };
    write_tracks(&out, &s, &p).expect("writes");
    assert_eq!(files(&out), ["r.events.csv", "r.outcomes.csv", "r.s.csv"]);
}

#[test]
fn each_spacecrafts_subsystem_levels_read_back_as_written() {
    let (_, out, p) = written("record_subsystems", false);
    for (name, track) in ["s", "t"].into_iter().zip(p.tracks) {
        let read = read_subsystems(&out.path.with_extension(format!("{name}.subsystems.csv")));
        let want: Vec<_> = track.iter().filter_map(|k| k.subsystems).collect();
        assert_eq!(read.expect("reads"), want);
    }
}

#[test]
fn events_changes_and_violations_read_back_as_written() {
    let (s, out, p) = written("record_lists", false);
    let file = |ext| out.path.with_extension(ext);
    assert_eq!(read_events(&s, &file("events.csv")).expect("reads"), p.events);
    assert_eq!(read_changes(&s, &file("changes.csv")).expect("reads"), p.changes);
    assert_eq!(read_violations(&s, &file("violations.csv")).expect("reads"), p.violations);
}

#[test]
fn margins_read_back_as_written_with_and_without_a_least() {
    let (s, out) = (full_scenario(), fresh("record_least", false));
    let least = vec![None, Some((-1.5, at(8.0)))];
    let p = Product { least: least.clone(), ..product(&s) };
    write_tracks(&out, &s, &p).expect("writes");
    assert_eq!(read_margins(&s, &out.path.with_extension("margins.csv")).expect("reads"), least);
}

#[test]
fn the_margins_file_holds_each_constraints_least_margin() {
    let (_, out, _) = written("record_margins", false);
    let text = fs::read_to_string(out.path.with_extension("margins.csv")).expect("reads");
    // The layout of ADR 0054.
    assert_eq!(
        text,
        "# apsis-margins 1\nconstraint,spacecraft,unit,least,least_et_ns,violations\n\
         tilt,s,rad,-0.5,2000000000,1\nkeepout,t,m,-1.5,8000000000,1\n"
    );
}

/// `full_scenario` with, for `s`, eight impulses and a burn, and for `t` one impulse.
fn scheduled() -> Scenario {
    let mut s = full_scenario();
    let impulse = |id, t| {
        let delta_v = [1.0, 0.0, 0.0].into();
        let m = ImpulsiveManeuver { epoch: at(t), delta_v, axes: Axes::Inertial };
        Event::Maneuver(SpacecraftId(id), m)
    };
    let thrust = Thrust { force: [1.0, 0.0, 0.0].into(), isp: 300.0, axes: Axes::Inertial };
    let burn = FiniteBurn { start: at(8.0), duration: Duration::from_seconds(1.0), thrust };
    let mut events: Vec<_> = (0..8).map(|k| impulse(0, f64::from(k))).collect();
    events.extend([Event::Burn(SpacecraftId(0), burn), impulse(1, 9.0)]);
    s.plan.schedule = Schedule::new(events);
    s
}

/// Every fate once, then the other spacecraft's first.
fn outcomes() -> Vec<Outcome> {
    let fates = [
        Fate::Applied,
        Fate::Completed,
        Fate::Depleted,
        Fate::Cut,
        Fate::Open,
        Fate::Failed,
        Fate::Mode(1),
        Fate::Empty,
        Fate::Completed,
    ];
    let one = |spacecraft, index: usize, end, fate| Outcome {
        spacecraft: SpacecraftId(spacecraft),
        index,
        start: at(end - 0.5),
        end: at(end),
        fate,
    };
    let mut rows: Vec<_> = (0..).zip(fates).map(|(k, f)| one(0, k, k as f64, f)).collect();
    rows.push(one(1, 0, 9.0, Fate::Applied));
    rows
}

/// The file of [`outcomes`] for `s`: ADR 0057, the run's files, item 1.
fn expected(s: &Scenario) -> String {
    format!(
        "# apsis-outcomes 1 {} {}\nspacecraft,index,event,start_et_ns,end_et_ns,outcome\n\
         s,0,maneuver,-500000000,0,applied\n\
         s,1,maneuver,500000000,1000000000,burned:duration\n\
         s,2,maneuver,1500000000,2000000000,burned:propellant\n\
         s,3,maneuver,2500000000,3000000000,burned:thruster\n\
         s,4,maneuver,3500000000,4000000000,burned:open\n\
         s,5,maneuver,4500000000,5000000000,skipped:thruster\n\
         s,6,maneuver,5500000000,6000000000,skipped:mode:safe\n\
         s,7,maneuver,6500000000,7000000000,skipped:propellant\n\
         s,8,burn,7500000000,8000000000,burned:duration\n\
         t,0,maneuver,8500000000,9000000000,applied\n",
        snapshot::VERSION,
        digest(s),
    )
}

/// [`expected`] written to a file of its own, with the scenario, the path and the text.
fn outcomes_file(dir: &str) -> (Scenario, PathBuf, String) {
    let (s, out) = (scheduled(), fresh(dir, false));
    let (path, text) = (out.path.with_extension("outcomes.csv"), expected(&s));
    fs::write(&path, &text).expect("writes");
    (s, path, text)
}

fn digest(s: &Scenario) -> String {
    let digest = snapshot::digest(&s.plan, &s.physics).expect("encodes");
    digest.map(|b| format!("{b:02x}")).concat()
}

#[test]
fn every_fate_word_reads_back() {
    let (s, path, _) = outcomes_file("record_read");
    let read = read_outcomes(&s, &path).expect("reads");
    assert_eq!(read, Some(Outcomes { rows: outcomes(), checked: true }));
}

#[test]
fn every_fate_is_written_as_its_word() {
    let (s, out) = (scheduled(), fresh("record_outcomes", false));
    let p = Product { outcomes: outcomes(), ..product(&s) };
    write_tracks(&out, &s, &p).expect("writes");
    let text = fs::read_to_string(out.path.with_extension("outcomes.csv")).expect("reads");
    assert_eq!(text, expected(&s));
}

#[test]
fn outcomes_of_every_fate_read_back_as_written() {
    let (s, out) = (scheduled(), fresh("record_every_fate", false));
    let mut rows = outcomes();
    rows[8].fate = Fate::Grounded;
    let p = Product { outcomes: rows.clone(), ..product(&s) };
    write_tracks(&out, &s, &p).expect("writes");
    let read = read_outcomes(&s, &out.path.with_extension("outcomes.csv")).expect("reads");
    assert_eq!(read, Some(Outcomes { rows, checked: true }));
}

#[test]
fn outcomes_of_another_digest_are_refused_unless_the_snapshot_version_differs() {
    let (s, path, text) = outcomes_file("record_digest");
    let other = text.replacen(&digest(&s), &"0".repeat(64), 1);
    fs::write(&path, &other).expect("writes");
    let error = read_outcomes(&s, &path).expect_err("another plan");
    let RecordError::File { path: named, source: TrajectoryError::PlanMismatch } = error else {
        panic!("{error:?}");
    };
    assert_eq!(named, path);
    let head = |v: u16| format!("# apsis-outcomes 1 {v} ");
    let older = other.replacen(&head(snapshot::VERSION), &head(snapshot::VERSION - 1), 1);
    fs::write(&path, older).expect("writes");
    let read = read_outcomes(&s, &path).expect("reads");
    assert_eq!(read, Some(Outcomes { rows: outcomes(), checked: false }));
}

#[test]
fn a_run_without_an_outcomes_file_reads_as_none() {
    let out = fresh("record_no_outcomes", false);
    let path = out.path.with_extension("outcomes.csv");
    assert_eq!(read_outcomes(&scheduled(), &path).expect("no file"), None);
}

#[test]
fn a_damaged_outcomes_file_is_refused_naming_the_file_and_line() {
    let (s, path, text) = outcomes_file("record_damaged");
    let cut = "is cut or malformed";
    let unknown = "unknown spacecraft, detector, crossing or mode";
    let edit = |old: &str, new: &str| {
        assert!(text.contains(old), "{old}");
        text.replacen(old, new, 1)
    };
    let cases = [
        (text[..text.len() - 1].to_owned(), format!("line 12 {cut}")),
        (text[..30].to_owned(), format!("line 1 {cut}")),
        (edit(&digest(&s), "abc"), format!("line 1 {cut}")),
        (edit(&digest(&s), &"g".repeat(64)), format!("line 1 {cut}")),
        (edit("# apsis-outcomes 1 ", "# apsis-outcomes x "), format!("line 1 {cut}")),
        (edit(&format!(" {} ", snapshot::VERSION), " x "), format!("line 1 {cut}")),
        (edit("apsis-outcomes 1", "apsis-outcomes 2"), "unsupported trajectory version 2".into()),
        (edit("# apsis-outcomes", "# apsis-events"), "not an Apsis trajectory".into()),
        (edit(",outcome\n", "\n"), format!("line 2 {cut}")),
        (edit(",applied\n", "\n"), format!("line 3 {cut}")),
        (edit("s,1,", "s,one,"), format!("line 4 {cut}")),
        (edit("burned:propellant", "burned:fuel"), format!("{unknown} burned:fuel at line 5")),
        (edit("mode:safe", "mode:idle"), format!("{unknown} skipped:mode:idle at line 9")),
        (edit("s,0,", "ghost,0,"), format!("{unknown} ghost at line 3")),
        (edit("s,8,burn", "s,8,maneuver"), format!("{unknown} maneuver 8 at line 11")),
        (edit("t,0,", "t,1,"), format!("{unknown} maneuver 1 at line 12")),
    ];
    for (body, want) in cases {
        fs::write(&path, &body).expect("writes");
        let error = read_outcomes(&s, &path).expect_err(&want);
        let RecordError::File { path: named, source } = error else { panic!("{error:?}") };
        assert_eq!((named, source.to_string()), (path.clone(), want), "{body}");
    }
    // Not a missing file, so not `None`.
    let under = path.join("outcomes.csv");
    assert!(read_outcomes(&s, &under).is_err());
}

#[test]
fn an_outcome_that_names_nothing_in_the_scenario_is_not_written() {
    let s = scheduled();
    let first = outcomes()[0];
    let cases = [
        Outcome { spacecraft: SpacecraftId(2), ..first },
        Outcome { index: 9, ..first },
        Outcome { fate: Fate::Mode(2), ..first },
    ];
    for bad in cases {
        let p = Product { outcomes: vec![bad], ..product(&s) };
        let error = write_tracks(&fresh("record_bad_outcome", false), &s, &p).expect_err("refused");
        assert!(matches!(error, RecordError::Encode(TrajectoryError::UnknownName(_))), "{error:?}");
    }
}

#[test]
fn a_sample_with_a_covariance_adds_the_covariance_file() {
    let (s, out) = (scenario(), fresh("record_covariance", false));
    let covariance = Covariance::pack(&nalgebra::Matrix6::identity());
    let track =
        vec![sample(&s, 1), SpacecraftState { covariance: Some(covariance), ..sample(&s, 2) }];
    let p = Product { tracks: vec![track], events: vec![], ..product(&s) };
    write_tracks(&out, &s, &p).expect("writes");
    let file = fs::File::open(out.path.with_extension("covariance.csv")).expect("written");
    let read = read_covariance_csv(file, &["s".to_owned()]).expect("reads");
    assert_eq!(read, [(SpacecraftId(0), at(2.0), covariance)]);
}
