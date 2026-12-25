//! Scenario loading against ADR 0009 and 0020: the shipped fixtures field by field, and one edit per rejection.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::elements::{KeplerianElements as Kepler, to_cartesian};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment, ThirdBody};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState, time::parse_utc};
use apsis_io::dataset::{DatasetError, locate, manifest};
use apsis_io::scenario::{
    ForceTerm, Format, Physics, Scenario, ScenarioError, load, parse, rewrite,
};
use apsis_sim::campaign::{Campaign, Scale, Variation};
use apsis_sim::optimise::{
    Bound, Condition, Control, Element, Problem, Quantity, Solution, Status, Variable,
};
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::digest;
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix6, Vector3};
use std::{fs, path::Path, sync::Arc};

const TEXT: &str = include_str!("../../../scenarios/leo-24h.toml");
const GEO_TOML: &str = include_str!("../../../scenarios/geo-pair.toml");
const GEO_JSON: &str = include_str!("../../../scenarios/geo-pair.json");
const MU: f64 = 3.986004418e14;
const FRAME: FrameId = FrameId { centre: 399, orientation: 1 };
const CENTRE: &str = "central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }";
const JSON: &str = r#"{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":60.0,"output_step_s":10.0,
  "frame_orientation":1,"central_body":{"naif_id":399,"mu_m3_s2":3.986004418e14},"forces":["point_mass"],
  "integrator":{"dop853":{"rtol":1e-12,"atol":1e-12,"max_steps":1000}},"spacecraft":[{"name":"s",
  "dry_mass_kg":1.0,"propellant_mass_kg":0.0,"initial_state":{"cartesian":{"position_m":POSITION,
  "velocity_m_s":[0.0,7500.0,0.0]}}}]}"#;
const TABLE: &str = "[[spacecraft]]";
const CARTESIAN: &str =
    "initial_state.cartesian = { position_m = [1.0, 0.0, 0.0], velocity_m_s = [0.0, 1.0, 0.0] }";
const PROPELLANT: &str = "propellant_mass_kg = 0.0";
const EPHEMERIS: &str =
    "ephemeris = { kernels = [\"de440s\"], gm = \"gm_de440\", pck = \"pck00011\" }";

fn epoch(text: &str) -> Epoch {
    parse_utc(text).expect("valid epoch")
}

fn seconds(s: f64) -> Duration {
    Duration::from_seconds(s)
}

fn edited(edits: &[(&str, &str)]) -> String {
    edits.iter().fold(TEXT.to_owned(), |text, (from, to)| {
        assert!(text.contains(from), "fixture lacks `{from}`");
        text.replacen(from, to, 1)
    })
}

/// The fixture with the spacecraft's initial state replaced by `state`.
fn with_state(state: &str) -> String {
    let (head, tail) = TEXT.split_once("initial_state").expect("state");
    format!("{head}{state}\n{}", &tail[tail.find("maneuvers").expect("burns")..])
}

/// A burn of 10 N along N, isp 300 s, RTN axes.
fn burn(start: &str, duration: f64, id: u32) -> Event {
    let thrust = Thrust { force: Vector3::new(0.0, 0.0, 10.0), isp: 300.0, axes: Axes::Rtn };
    let burn = FiniteBurn { start: epoch(start), duration: seconds(duration), thrust };
    Event::Burn(SpacecraftId(id), burn)
}

fn burn_text(start: &str) -> String {
    format!(
        "{{ start_utc = \"{start}\", duration_s = 600.0, axes = \"rtn\", thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }}"
    )
}

fn kepler(a: f64, e: f64, inclination: f64, raan: f64) -> Kepler {
    let [inclination, raan] = [inclination, raan].map(f64::to_radians);
    Kepler {
        semi_major_axis: a,
        eccentricity: e,
        inclination,
        raan,
        arg_periapsis: 0.0,
        true_anomaly: 0.0,
    }
}

fn leo_orbit() -> CartesianState {
    let start = epoch("2025-06-01T12:00:00Z");
    to_cartesian(&kepler(6_878_000.0, 0.01, 51.6, 30.0), MU, start, FRAME)
}

fn leo_maneuver(id: u32) -> Event {
    let delta_v = Vector3::new(0.0, 10.0, 0.0);
    let m = ImpulsiveManeuver { epoch: epoch("2025-06-01T18:00:00Z"), delta_v, axes: Axes::Rtn };
    Event::Maneuver(SpacecraftId(id), m)
}

fn orbit(s: &Scenario, i: usize) -> CartesianState {
    s.plan.world.state().spacecraft[i].orbit
}

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

/// The error `text` is rejected with: its kind, and its key or message.
fn error_of(text: &str) -> (&'static str, String) {
    let error = parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}"));
    match &error {
        ScenarioError::Toml(e) => ("toml", e.to_string()),
        ScenarioError::Time { key, .. } => ("time", key.clone()),
        ScenarioError::Invalid { key, .. } => ("invalid", key.clone()),
        ScenarioError::Dataset(DatasetError::Unknown(name)) => ("unknown", name.clone()),
        _ => ("other", format!("{error:?}")),
    }
}

/// The text must be rejected with an error of `kind` whose key, or message, contains `leaf`.
fn rejected(text: &str, kind: &str, leaf: &str) {
    let (got, key) = error_of(text);
    assert_eq!((got, key.contains(leaf)), (kind, true), "{leaf}: {key}\n{text}");
}

/// The text must be rejected as `Invalid` with exactly `key`.
fn rejected_key(text: &str, key: &str) {
    assert_eq!(error_of(text), ("invalid", key.to_owned()), "{text}");
}

fn assert_same_plan(a: &Scenario, b: &Scenario) {
    let (a, b) = (&a.plan, &b.plan);
    assert_eq!((a.world.config(), a.world.state()), (b.world.config(), b.world.state()));
    assert_eq!((a.end, a.output, &a.schedule), (b.end, b.output, &b.schedule));
}

/// The fixtures' integrator.
fn dop853() -> Integrator {
    Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 100_000 }
}

fn ephemeris() -> Arc<Ephemeris> {
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let (spk, gm, pck) = (path("de440s"), path("gm_de440"), path("pck00011"));
    Arc::new(Ephemeris::load(&[spk.as_path()], &gm, &pck).expect("kernels load"))
}

#[test]
fn leo_fixture_fields_equal_the_adr_values() {
    let s = ok(TEXT);
    let config = SpacecraftConfig {
        name: "leo".into(),
        dry_mass: 500.0,
        drag: None,
        radiation: None,
        integrator: dop853(),
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    assert_eq!(s.plan.world.config().to_vec(), [config]);
    let state = SpacecraftState {
        orbit: leo_orbit(),
        propellant_mass: 0.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    assert_eq!(s.plan.world.state().spacecraft, [state]);
    assert_eq!(s.plan.schedule.events(), [leo_maneuver(0)]);
    let start = epoch("2025-06-01T12:00:00Z");
    assert_eq!((s.plan.end, s.plan.output), (start + seconds(86_400.0), seconds(60.0)));
    assert_eq!((s.forces.len(), s.forces[0].len(), s.mu), (1, 1, Some(MU)));
    // ADR 0009 prints r and |v| to 7 digits: half a unit in the last digit is below 1e-7 relative.
    let initial = orbit(&s, 0);
    assert!((initial.position.norm() / 6_809_220.0 - 1.0).abs() < 1e-7);
    assert!((initial.velocity.norm() / 7689.195 - 1.0).abs() < 1e-7);
}

#[test]
fn leo_run_starts_and_its_first_samples_equal_the_plan_built_by_hand() {
    let s = ok(TEXT);
    let config: Arc<[_]> = Arc::new([SpacecraftConfig {
        name: "leo".into(),
        dry_mass: 500.0,
        drag: None,
        radiation: None,
        integrator: dop853(),
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    }]);
    let state = vec![SpacecraftState {
        orbit: leo_orbit(),
        propellant_mass: 0.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    }];
    let by_hand = Plan {
        world: World::new(config, WorldState { spacecraft: state }).unwrap(),
        schedule: Schedule::new(vec![leo_maneuver(0)]),
        ..s.plan.clone()
    };
    let hand_forces = vec![vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]];
    // 400 samples reach past the burn, which sample 360 (6 h) already holds.
    let first = |plan, forces: &[Vec<Box<dyn ForceModel>>]| {
        let mut run = Run::new(plan, forces, &[], &[]).expect("run starts");
        (0..400).map(|_| run.next_sample().unwrap().unwrap().clone()).collect::<Vec<_>>()
    };
    assert_eq!(first(s.plan.clone(), &s.forces), first(by_hand, &hand_forces));
}

fn conic(a: f64, e: f64, nu: f64) -> String {
    with_state(&format!(
        "initial_state.keplerian = {{ semi_major_axis_m = {a:?}, eccentricity = {e:?}, inclination_deg = 51.6, raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = {nu:?} }}"
    ))
}

#[test]
fn valid_conics_near_the_anomaly_limit_parse_to_the_core_state() {
    for (a, e, nu) in [(6_878_000.0, 0.01, 180.0), (-6_878_000.0, 1.5, 100.0)] {
        let elements = Kepler { true_anomaly: f64::to_radians(nu), ..kepler(a, e, 51.6, 30.0) };
        let want = to_cartesian(&elements, MU, epoch("2025-06-01T12:00:00Z"), FRAME);
        assert_eq!(orbit(&ok(&conic(a, e, nu)), 0), want);
    }
}

#[test]
fn cartesian_state_is_taken_as_written() {
    let text = with_state(
        "initial_state.cartesian = { position_m = [7.0e6, 1.0, -2.0], velocity_m_s = [0.5, 7500.0, 1000.0] }",
    );
    let got = orbit(&ok(&text), 0);
    assert_eq!(got.position, Vector3::new(7.0e6, 1.0, -2.0));
    assert_eq!(got.velocity, Vector3::new(0.5, 7500.0, 1000.0));
}

#[test]
fn integrator_alternatives_map_to_their_methods() {
    let dop853 = "integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }";
    let integrator = |text| ok(&edited(&[(dop853, text)])).plan.world.config()[0].integrator;
    let method = Method::Dopri5 { rtol: 1e-9, atol: 1e-6 };
    let dopri5 = integrator("integrator.dopri5 = { rtol = 1e-9, atol = 1e-6, max_steps = 500 }");
    assert_eq!(dopri5, Integrator { method, max_steps: 500 });
    assert_eq!(integrator("integrator.rk4 = { step_s = 10.0 }").method, Method::Rk4 { step: 10.0 });
}

#[test]
fn inertial_axes_parse_and_absent_maneuvers_and_burns_default_to_none() {
    let inertial = ok(&edited(&[("\"rtn\"", "\"inertial\"")]));
    let Event::Maneuver(_, m) = inertial.plan.schedule.events()[0] else { panic!("maneuver") };
    assert_eq!(m.axes, Axes::Inertial);
    assert_eq!(ok(&TEXT[..TEXT.find("maneuvers").unwrap()]).plan.schedule.events(), []);
}

#[test]
fn a_second_spacecraft_gets_id_1_its_own_burn_and_the_same_forces() {
    let second = TEXT[TEXT.find(TABLE).unwrap()..].replace("\"leo\"", "\"other\"");
    let second = second.replace(PROPELLANT, "propellant_mass_kg = 100.0");
    let s = ok(&format!("{TEXT}\n{second}burns = [{}]\n", burn_text("2025-06-01T13:00:00Z")));
    assert_eq!(s.plan.world.config()[1].name, "other");
    let events = [burn("2025-06-01T13:00:00Z", 600.0, 1), leo_maneuver(0), leo_maneuver(1)];
    assert_eq!(s.plan.schedule.events(), events);
    assert_eq!(s.plan.world.state().spacecraft[1].propellant_mass, 100.0);
    assert_eq!(s.forces.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1]);
}

#[test]
fn load_reads_the_leo_fixture_as_parse_does() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/leo-24h.toml");
    let (loaded, parsed) = (load(&path).unwrap(), ok(TEXT));
    assert_same_plan(&loaded, &parsed);
    assert_eq!((loaded.mu, loaded.forces.len(), loaded.forces[0].len()), (Some(MU), 1, 1));
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_pair_toml_and_json_load_to_equal_plans_with_the_ephemeris_gm() {
    let (toml, json) = (ok(GEO_TOML), parse(GEO_JSON, Format::Json).unwrap());
    assert_same_plan(&toml, &json);
    let gm = ephemeris().gm(399).unwrap();
    assert_eq!((toml.mu, json.mu), (Some(gm), Some(gm)));
    let config = |name: &str, dry_mass| SpacecraftConfig {
        name: name.into(),
        dry_mass,
        drag: None,
        radiation: None,
        integrator: dop853(),
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let names = [config("geo-a", 1500.0), config("geo-b", 2000.0)];
    assert_eq!(toml.plan.world.config().to_vec(), names);
    let (state, start) = (&toml.plan.world.state().spacecraft, epoch("2025-06-01T12:00:00Z"));
    let a = to_cartesian(&kepler(42_164_137.0, 0.0002, 0.05, 0.0), gm, start, FRAME);
    assert_eq!((state[0].orbit, state[0].propellant_mass), (a, 300.0));
    let b = (state[1].orbit.position, state[1].orbit.velocity, state[1].propellant_mass);
    assert_eq!(b, (Vector3::new(-42_164_137.0, 0.0, 0.0), Vector3::new(0.0, -3074.6599, 0.0), 0.0));
    let delta_v = Vector3::new(0.0, 0.5, 0.0);
    let maneuver =
        ImpulsiveManeuver { epoch: epoch("2025-06-02T00:00:00Z"), delta_v, axes: Axes::Rtn };
    let events =
        [Event::Maneuver(SpacecraftId(0), maneuver), burn("2025-06-03T00:00:00Z", 1200.0, 0)];
    assert_eq!(toml.plan.schedule.events(), events);
    assert_eq!(toml.forces.iter().map(Vec::len).collect::<Vec<_>>(), [3, 3]);
    assert_eq!((toml.plan.end, toml.plan.output), (start + seconds(604_800.0), seconds(600.0)));
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/geo-pair.json");
    assert_same_plan(&load(&path).unwrap(), &toml);
    for s in [toml, json] {
        assert!(Run::new(s.plan.clone(), &s.forces, &[], &[]).is_ok());
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_scenario_with_an_ephemeris_keeps_the_one_its_forces_use() {
    let s = ok(GEO_TOML);
    let kept = s.ephemeris.expect("kept");
    let moon = |e: &Ephemeris| e.state(301, FRAME, epoch("2025-06-01T12:00:00Z")).unwrap();
    assert_eq!(moon(&kept), moon(&ephemeris()));
    let shared = Arc::strong_count(&kept);
    drop(s.forces);
    assert!(Arc::strong_count(&kept) < shared);
}

#[test]
fn a_scenario_without_an_ephemeris_keeps_none() {
    assert!(ok(TEXT).ephemeris.is_none());
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_pair_forces_sum_point_mass_sun_and_moon_in_order_bit_for_bit() {
    let (s, e) = (ok(GEO_TOML), ephemeris());
    let direct: Vec<Box<dyn ForceModel>> = vec![
        Box::new(PointMass { mu: e.gm(399).unwrap() }),
        Box::new(ThirdBody::new(e.clone(), 10).unwrap()),
        Box::new(ThirdBody::new(e, 301).unwrap()),
    ];
    let at = orbit(&s, 0);
    let segment = Segment {
        epoch: at.epoch,
        frame: at.frame,
        mass: 1800.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    let sum = |models: &[Box<dyn ForceModel>]| {
        let mut a = Vector3::zeros();
        for m in models {
            m.accelerate(&segment, 0.0, &at.to_vector(), &mut a);
        }
        a
    };
    assert_eq!(sum(&s.forces[0]), sum(&direct));
}

#[test]
fn json_numbers_read_exactly_as_the_toml_twin() {
    // xorshift64 from a fixed seed: 42 positions in [1e6, 1e8) m, nearly all with 16 or 17 significant digits.
    let mut x: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next = || {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        1e6 + 9.9e7 * ((x >> 11) as f64 / (1_u64 << 53) as f64)
    };
    for _ in 0..14 {
        let p = [next(), next(), next()];
        let state = format!(
            "initial_state.cartesian = {{ position_m = {p:?}, velocity_m_s = [0.0, 7500.0, 0.0] }}"
        );
        assert_eq!(orbit(&ok(&with_state(&state)), 0).position, Vector3::from(p));
        assert_eq!(
            orbit(&parse(&JSON.replace("POSITION", &format!("{p:?}")), Format::Json).unwrap(), 0)
                .position,
            Vector3::from(p),
            "{p:?}"
        );
    }
}

#[test]
fn any_schema_but_2_is_a_version_error_before_any_other() {
    for (text, found) in
        [(edited(&[("schema = 2", "schema = 1")]), 1), ("schema = 3\nbogus = 1".into(), 3)]
    {
        let error = parse(&text, Format::Toml).err();
        assert!(matches!(error, Some(ScenarioError::Version { found: f }) if f == found), "{text}");
    }
    let json = parse(r#"{"schema": 1, "bogus": 1}"#, Format::Json).err();
    assert!(matches!(json, Some(ScenarioError::Version { found: 1 })));
}

#[test]
fn bad_values_are_rejected_naming_kind_and_key() {
    // (fixture line, values it takes instead, kind): the error must name the key left of `=`.
    let by_value: [(&str, &[&str], &str); 12] = [
        ("duration_s = 86400.0", &["0.0", "-1.0", "inf"], "invalid"),
        ("duration_s = 86400.0", &["\"long\""], "toml"),
        ("mu_m3_s2 = 3.986004418e14", &["0.0"], "invalid"),
        ("output_step_s = 60.0", &["0.0", "90000.0"], "invalid"),
        ("frame_orientation = 1", &["17"], "invalid"),
        ("eccentricity = 0.01", &["1.0", "-0.1"], "invalid"),
        ("semi_major_axis_m = 6878000.0", &["0.0", "-6878000.0"], "invalid"),
        ("inclination_deg = 51.6", &["181.0"], "invalid"),
        ("rtol = 1e-12", &["0.0"], "invalid"),
        ("dry_mass_kg = 500.0", &["0.0", "-1.0", "inf", "nan"], "invalid"),
        ("propellant_mass_kg = 0.0", &["-1.0", "inf"], "invalid"),
        ("delta_v_m_s = [0.0, 10.0, 0.0]", &["[0.0, inf, 0.0]"], "invalid"),
    ];
    for (from, values, kind) in by_value {
        let key = from.split_once(" =").unwrap().0;
        for value in values {
            rejected(&edited(&[(from, &format!("{key} = {value}"))]), kind, key);
        }
    }
    for name in ["", "a b", "a/b", "é"] {
        rejected(&edited(&[("\"leo\"", &format!("\"{name}\""))]), "invalid", "spacecraft[0].name");
    }
}

fn burning(burns: &str) -> String {
    let burns = format!("burns = [{burns}]\nmaneuvers = [");
    edited(&[(PROPELLANT, "propellant_mass_kg = 100.0"), ("maneuvers = [", &burns)])
}

#[test]
fn bad_burns_are_rejected_naming_kind_and_key() {
    let (burn, two) = (burn_text("2025-06-01T13:00:00Z"), burn_text("2025-06-01T13:05:00Z"));
    let burns = [
        (burn.replace("600.0", "0.0"), "duration_s"),
        (burn.replace("600.0", "-1.0"), "duration_s"),
        (burn.replace("600.0", "inf"), "duration_s"),
        (burn.replace("300.0", "0.0"), "isp_s"),
        (burn.replace("300.0", "-1.0"), "isp_s"),
        (burn.replace("300.0", "nan"), "isp_s"),
        (burn.replace("[0.0, 0.0, 10.0]", "[0.0, 0.0, 0.0]"), "thrust_n"),
        (burn.replace("[0.0, 0.0, 10.0]", "[0.0, 0.0, inf]"), "thrust_n"),
        (burn.replace("[0.0, 0.0, 10.0]", "[nan, 0.0, 10.0]"), "thrust_n"),
        (burn.replace("06-01T13:00:00", "06-02T11:55:00"), "burns[0]"),
        (burn.replace("13:00:00", "11:59:59"), "burns[0]"),
        (burn.replace("06-01T13:00:00", "06-02T12:00:01"), "burns[0]"),
        (format!("{burn}, {two}"), "burns["),
    ];
    for (b, leaf) in burns {
        rejected(&burning(&b), "invalid", leaf);
    }
}

#[test]
fn bad_structure_is_rejected_naming_kind_and_key() {
    let position = |p: &str| {
        format!(
            "initial_state.cartesian = {{ position_m = {p}, velocity_m_s = [0.0, 7500.0, 0.0] }}"
        )
    };
    let no_gm = edited(&[(CENTRE, "central_body = { naif_id = 399 }"), ("[\"point_mass\"]", "[]")]);
    let pck = EPHEMERIS.replace(", pck = \"pck00011\"", "");
    let (head, table) = TEXT.split_at(TEXT.find(TABLE).unwrap());
    let cases = [
        (burning(&burn_text("2025-06-01T13:00:60Z")), "time", "burns[0].start_utc"),
        (edited(&[("12:00:00Z", "12:00:60Z")]), "time", "epoch_utc"),
        (edited(&[("duration_s = 86400.0", "")]), "toml", "duration_s"),
        (edited(&[("axes = \"rtn\", ", "")]), "toml", "axes"),
        (edited(&[("\"point_mass\"", "\"gravity\"")]), "toml", "gravity"),
        (edited(&[("naif_id = 399", "naif_id = 399, colour = 1")]), "toml", "colour"),
        (edited(&[("schema = 2\n", "")]), "toml", "schema"),
        (
            edited(&[("maneuvers = [", &format!("{CARTESIAN}\nmaneuvers = ["))]),
            "toml",
            "initial_state",
        ),
        (edited(&[("eccentricity = 0.01", "eccentricity = 1.5")]), "invalid", "semi_major_axis_m"),
        (conic(-6_878_000.0, 2.0, 150.0), "invalid", "true_anomaly_deg"),
        (with_state(&position("[0.0, 0.0, 0.0]")), "invalid", "position_m"),
        (edited(&[("18:00:00Z", "11:59:59Z")]), "invalid", "maneuvers[0]"),
        (edited(&[("06-01T18:00:00Z", "06-02T12:00:01Z")]), "invalid", "maneuvers[0]"),
        (edited(&[(TABLE, "bogus = 1\n[[spacecraft]]")]), "toml", "bogus"),
        (
            edited(&[(TABLE, "integrator.rk4 = { step_s = 1.0 }\n[[spacecraft]]")]),
            "toml",
            "integrator",
        ),
        (format!("{head}spacecraft = []\n"), "invalid", "spacecraft"),
        (format!("{TEXT}\n{table}"), "invalid", "spacecraft[1].name"),
        (with_state(&position("[nan, 0.0, 0.0]")), "invalid", "position_m"),
        (
            edited(&[("\"point_mass\"]", "\"point_mass\", { third_body = 10 }]")]),
            "invalid",
            "forces[1]",
        ),
        (edited(&[(CENTRE, &format!("{CENTRE}\n{pck}"))]), "toml", "pck"),
    ];
    for (text, kind, leaf) in cases {
        rejected(&text, kind, leaf);
    }
    let point_mass = no_gm.replace("[]", "[\"point_mass\"]");
    rejected_key(&no_gm, "spacecraft[0].initial_state.keplerian");
    rejected_key(&point_mass, "forces[0]");
    rejected_key(&edited(&[("\"point_mass\"]", "\"point_mass\", \"point_mass\"]")]), "forces");
}

#[test]
fn json_rejects_an_unknown_key_naming_it() {
    let error = parse(&GEO_JSON.replacen('{', "{ \"bogus\": 1,", 1), Format::Json).err();
    assert!(matches!(&error, Some(ScenarioError::Json(e)) if e.to_string().contains("bogus")));
}

/// The fixture with the ephemeris instead of `mu_m3_s2` and the Moon as a third body, then `edits`.
fn with_moon(edits: &[(&str, &str)]) -> String {
    let centre = format!("central_body = {{ naif_id = 399 }}\n{EPHEMERIS}");
    let moon = ("\"point_mass\"]", "\"point_mass\", { third_body = 301 }]");
    edited(&[&[(CENTRE, centre.as_str()), moon], edits].concat())
}

#[test]
fn ephemeris_scenarios_reject_what_needs_no_kernels() {
    let with_mu = format!("central_body = {{ naif_id = 399, mu_m3_s2 = {MU:e} }}\n{EPHEMERIS}");
    rejected_key(&edited(&[(CENTRE, &with_mu)]), "central_body.mu_m3_s2");
    rejected(&with_moon(&[("301", "399")]), "invalid", "forces[1]");
    rejected(&with_moon(&[("de440s", "no-such-kernel")]), "unknown", "no-such-kernel");
}

#[test]
#[ignore = "dataset: de440s"]
fn a_run_outside_the_kernels_is_rejected_at_the_third_body() {
    rejected(&with_moon(&[("86400.0", "5.0e9")]), "invalid", "forces[1]");
    rejected(
        &with_moon(&[("2025-06-01T12", "1840-01-01T12"), ("2025-06-01T18", "1840-01-01T18")]),
        "invalid",
        "forces[1]",
    );
}

#[test]
fn load_reports_the_extension_and_the_missing_file() {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"));
    for name in ["scenario.yaml", "scenario"] {
        let path = dir.join(name);
        fs::write(&path, TEXT).unwrap();
        assert!(matches!(load(&path), Err(ScenarioError::Extension(p)) if p == path), "{name}");
    }
    let missing = Path::new("/nonexistent/apsis/scenario.toml");
    assert!(matches!(load(missing), Err(ScenarioError::Io { path, .. }) if path == missing));
}

// A failure of a pinned text means the snapshot digest changed: bump `apsis_sim::snapshot::VERSION` with the literal.
const LEO_PHYSICS: &str = r#"{"forces":[[{"PointMass":{"mu":398600441800000.0}}]],"datasets":[],"detectors":[],"bodies":[]}"#;
// GM values: `gm_de440.tpc` BODY399/10/301_GM in km^3/s^2, times 1e9, as `serde_json` prints them.
const GEO_PHYSICS: &str = concat!(
    r#"{"forces":[[{"PointMass":{"mu":398600435507022.7}},{"ThirdBody":{"body":10,"gm":1.3271244004127942e+20}},"#,
    r#"{"ThirdBody":{"body":301,"gm":4902800118457.55}}],[{"PointMass":{"mu":398600435507022.7}},{"ThirdBody":{"body":10,"gm":1.3271244004127942e+20}},"#,
    r#"{"ThirdBody":{"body":301,"gm":4902800118457.55}}]],"datasets":["#,
    r#""c1c7feeab882263fc493a9d5a5b2ddd71b54826cdf65d8d17a76126b260a49f2","#,
    r#""924ddf4fb9ead9fe8a1aa55780bcabde40b09d00065d58226e24b68d8092f140","#,
    r#""3dff7b1dbeceaa01f25467767d3fa25816051c85d162d1edf04acb310ee28bb1"],"detectors":[],"bodies":[]}"#
);

fn physics(s: &Scenario) -> Physics {
    assert!(s.forces.iter().zip(&s.physics.forces).all(|(f, terms)| f.len() == terms.len()));
    s.physics.clone()
}

#[test]
fn leo_physics_is_the_point_mass_without_datasets_and_pins_its_text() {
    let leo = physics(&ok(TEXT));
    let forces = vec![vec![ForceTerm::PointMass { mu: MU }]];
    assert_eq!(
        leo,
        Physics {
            forces,
            datasets: vec![],
            detectors: vec![],
            bodies: vec![],
            process_noise: vec![0.0],
            constraints: vec![],
            subsystem_stations: vec![]
        }
    );
    assert_eq!(serde_json::to_string(&leo).unwrap(), LEO_PHYSICS);
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_pair_physics_names_the_ephemeris_gms_and_manifest_hashes_in_both_formats() {
    let (toml, json) = (physics(&ok(GEO_TOML)), physics(&parse(GEO_JSON, Format::Json).unwrap()));
    let e = ephemeris();
    let list = vec![
        ForceTerm::PointMass { mu: e.gm(399).unwrap() },
        ForceTerm::ThirdBody { body: 10, gm: e.gm(10).unwrap() },
        ForceTerm::ThirdBody { body: 301, gm: e.gm(301).unwrap() },
    ];
    let forces = vec![list.clone(), list];
    let datasets = ["de440s", "gm_de440", "pck00011"].map(|n| manifest()[n].sha256.clone());
    assert_eq!(
        toml,
        Physics {
            forces,
            datasets: datasets.to_vec(),
            detectors: vec![],
            bodies: vec![],
            process_noise: vec![0.0; 2],
            constraints: vec![],
            subsystem_stations: vec![],
        }
    );
    assert_eq!(json, toml);
    assert_eq!(serde_json::to_string(&toml).unwrap(), GEO_PHYSICS);
}

#[test]
fn physics_ignores_everything_but_the_forces_and_the_central_body_mu() {
    let leo = physics(&ok(TEXT));
    let same = [
        format!("{TEXT}# a comment\n"),
        edited(&[("\"leo\"", "\"other\"")]),
        edited(&[("dry_mass_kg = 500.0", "dry_mass_kg = 600.0")]),
        edited(&[("[0.0, 10.0, 0.0]", "[0.0, 20.0, 0.0]")]),
        edited(&[("duration_s = 86400.0", "duration_s = 43200.0")]),
    ];
    assert!(same.iter().all(|text| physics(&ok(text)) == leo));
    let other_mu = edited(&[("mu_m3_s2 = 3.986004418e14", "mu_m3_s2 = 3.9e14")]);
    assert_ne!(physics(&ok(&other_mu)), leo);
}

#[test]
#[ignore = "dataset: de440s"]
fn physics_changes_when_forces_are_reordered_or_a_third_body_is_removed() {
    let geo = physics(&ok(GEO_TOML));
    let forces = r#"forces = ["point_mass", { third_body = 10 }, { third_body = 301 }]"#;
    for new in [
        r#"forces = ["point_mass", { third_body = 301 }, { third_body = 10 }]"#,
        r#"forces = ["point_mass", { third_body = 10 }]"#,
    ] {
        assert_ne!(physics(&ok(&GEO_TOML.replace(forces, new))), geo, "{new}");
    }
}

// ADR 0039: `[[spacecraft]] covariance` and `[monte_carlo]`.

/// Entry (i, j) of the covariance the fixtures give: diagonal with one symmetric coupling, positive definite.
fn entry(i: usize, j: usize) -> f64 {
    match (i, j) {
        (0, 3) | (3, 0) => 5.0,
        (i, j) if i == j => [1e4, 1e4, 1e4, 1e-2, 1e-2, 1e-2][i],
        _ => 0.0,
    }
}

/// `covariance = [[..], ..]`, entry (i, j) written as `text(i, j)`.
fn rows(text: impl Fn(usize, usize) -> String) -> String {
    let row = |i| format!("[{}]", (0..6).map(|j| text(i, j)).collect::<Vec<_>>().join(", "));
    format!("covariance = [{}]", (0..6).map(row).collect::<Vec<_>>().join(", "))
}

fn covariance_text() -> String {
    rows(|i, j| format!("{:?}", entry(i, j)))
}

fn message(text: &str) -> String {
    parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}")).to_string()
}

#[test]
fn a_covariance_is_read_back_equal_to_its_rows_and_absent_keys_give_none() {
    let s = ok(&edited(&[(PROPELLANT, &format!("{PROPELLANT}\n{}", covariance_text()))]));
    let read = s.plan.world.state().spacecraft[0].covariance;
    assert_eq!(read.map(|c| c.matrix()), Some(Matrix6::from_fn(entry)));
    let plain = ok(TEXT);
    assert!(
        plain.campaign.is_none() && plain.plan.world.state().spacecraft[0].covariance.is_none()
    );
}

#[test]
fn bad_covariances_are_refused_naming_the_spacecraft() {
    let cells = |cells: &[(usize, usize)], x: &str| {
        rows(|a, b| if cells.contains(&(a, b)) { x.into() } else { format!("{:?}", entry(a, b)) })
    };
    let (shape, finite) = ("must be 6 rows of 6", "must be finite");
    let (symmetric, definite) = ("must be symmetric bit for bit", "must be positive definite");
    let cases = [
        ("covariance = []".to_owned(), shape),
        (covariance_text().replacen(", 0.0]", "]", 1), shape),
        (covariance_text().replacen("]]", "], [0.0]]", 1), shape),
        (cells(&[(2, 2)], "nan"), finite),
        (cells(&[(1, 1)], "inf"), finite),
        (cells(&[(0, 1)], "0.5"), symmetric),
        (cells(&[(2, 2)], "-1.0"), definite),
        (cells(&[(0, 3), (3, 0)], "1e6"), definite),
    ];
    for (covariance, reason) in cases {
        let text = edited(&[(PROPELLANT, &format!("{PROPELLANT}\n{covariance}"))]);
        assert_eq!(message(&text), format!("spacecraft[0].covariance: {reason}"), "{covariance}");
    }
}

/// `{ spacecraft = "a", vary = "pointing", burn = 0, sigma_deg = 1.0 }` from `a/pointing/burn=0/sigma_deg=1.0`.
fn variation(text: &str) -> String {
    let mut parts = text.split('/');
    let (spacecraft, vary) = (parts.next().expect("spacecraft"), parts.next().expect("vary"));
    let keys = parts.fold(String::new(), |all, kv| all + ", " + &kv.replace('=', " = "));
    format!("{{ spacecraft = \"{spacecraft}\", vary = \"{vary}\"{keys} }}")
}

fn maneuver(at: &str) -> String {
    format!("{{ epoch_utc = \"{at}\", axes = \"rtn\", delta_v_m_s = [0.0, 10.0, 0.0] }}")
}

/// Two spacecraft whose events interleave in time (a: maneuvers 13:00 and 18:00, burn 15:00, covariance; b:
/// maneuver 14:00, burn 17:00), then `[monte_carlo]` with `variations`.
fn campaign_text(variations: &[&str]) -> String {
    let at = |t: &str| format!("2025-06-01T{t}:00:00Z");
    let a = edited(&[
        ("\"leo\"", "\"a\""),
        (PROPELLANT, &format!("propellant_mass_kg = 100.0\n{}", covariance_text())),
        (
            "maneuvers = [",
            &format!("burns = [{}]\nmaneuvers = [{}, ", burn_text(&at("15")), maneuver(&at("13"))),
        ),
    ]);
    let list: Vec<_> = variations.iter().map(|v| variation(v)).collect();
    format!(
        "{a}\n[[spacecraft]]\nname = \"b\"\ndry_mass_kg = 400.0\npropellant_mass_kg = 50.0\n\
         initial_state.cartesian = {{ position_m = [6878000.0, 0.0, 0.0], velocity_m_s = [0.0, 7600.0, 0.0] }}\n\
         maneuvers = [{}]\nburns = [{}]\n[monte_carlo]\nseed = 2026\nvariations = [{}]\n",
        maneuver(&at("14")),
        burn_text(&at("17")),
        list.join(",\n")
    )
}

/// `campaign_text` with the ephemeris, drag and solar radiation, and the areas they need.
fn with_areas(text: &str) -> String {
    let areas = "drag_coefficient = 2.2\ndrag_area_m2 = 2.0\nradiation_coefficient = 1.3\nradiation_area_m2 = 3.0\ndry_mass_kg";
    let forces = r#"["point_mass", { drag = { model = "exponential" } }, "solar_radiation"]"#;
    let centre = format!("central_body = {{ naif_id = 399 }}\n{EPHEMERIS}")
        .replace("\"de440s\"", "\"de440s\", \"earth_bpc\"");
    text.replace("dry_mass_kg", areas).replace(CENTRE, &centre).replace(r#"["point_mass"]"#, forces)
}

#[rustfmt::skip]
const SAMPLED: [&str; 13] = [
    "a/state", "a/dry_mass/sigma=0.01", "a/propellant/sigma=0.02", "a/magnitude/maneuver=1/sigma=0.05",
    "a/pointing/maneuver=1/sigma_deg=0.5", "a/magnitude/maneuver=0/sigma=0.06", "a/start/burn=0/sigma_s=2.0",
    "a/pointing/burn=0/sigma_deg=1.0", "b/magnitude/maneuver=0/sigma=0.07", "b/start/burn=0/sigma_s=3.0",
    "b/magnitude/burn=0/sigma=0.1", "b/propellant/sigma=0.03", "b/dry_mass/sigma=0.04",
];

/// `SAMPLED` as the campaign: the sorted schedule is a.m0 13:00 (0), b.m0 14:00 (1), a.b0 15:00 (2), b.b0 17:00
/// (3), a.m1 18:00 (4).
fn sampled() -> Campaign {
    let (a, b) = (SpacecraftId(0), SpacecraftId(1));
    let state = Covariance::new(&Matrix6::from_fn(entry)).expect("positive definite");
    #[rustfmt::skip]
    let variations = vec![
        Variation::State(a, state), Variation::Scale(a, Scale::DryMass, 0.01), Variation::Scale(a, Scale::Propellant, 0.02),
        Variation::Magnitude(4, 0.05), Variation::Pointing(4, 0.5_f64.to_radians()), Variation::Magnitude(0, 0.06),
        Variation::Start(2, 2.0), Variation::Pointing(2, 1.0_f64.to_radians()), Variation::Magnitude(1, 0.07),
        Variation::Start(3, 3.0), Variation::Magnitude(3, 0.1), Variation::Scale(b, Scale::Propellant, 0.03),
        Variation::Scale(b, Scale::DryMass, 0.04),
    ];
    Campaign { seed: 2026, variations }
}

#[test]
fn every_variation_kind_on_two_spacecraft_parses_to_the_hand_written_campaign_in_both_formats() {
    let text = campaign_text(&SAMPLED);
    assert_eq!(ok(&text).campaign, Some(sampled()));
    let json = serde_json::to_string(&toml::from_str::<toml::Value>(&text).expect("toml"));
    let s = parse(&json.expect("json"), Format::Json).expect("parses");
    assert_eq!(s.campaign, Some(sampled()));
    let states = &s.plan.world.state().spacecraft;
    assert_eq!(states[0].covariance.map(|c| c.matrix()), Some(Matrix6::from_fn(entry)));
    assert_eq!(states[1].covariance, None);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn drag_and_radiation_coefficients_parse_to_scales_beside_the_others() {
    let extra = ["a/drag_coefficient/sigma=0.1", "b/radiation_coefficient/sigma=0.2"];
    let text = with_areas(&campaign_text(&[&SAMPLED[..], &extra].concat()));
    let mut want = sampled();
    want.variations.extend([
        Variation::Scale(SpacecraftId(0), Scale::Cd, 0.1),
        Variation::Scale(SpacecraftId(1), Scale::Cr, 0.2),
    ]);
    assert_eq!(ok(&text).campaign, Some(want));
}

const APPLY: &str = "vary: does not apply to its target";
const T13: (&str, &str) = ("T13:00:00Z", "T12:00:00Z");
const T15: (&str, &str) = ("T15:00:00Z", "T12:00:00Z");
const ZERO: (&str, &str) = ("[0.0, 10.0, 0.0]", "[0.0, 0.0, 0.0]");
const NO_PROPELLANT: (&str, &str) = ("propellant_mass_kg = 50.0", "propellant_mass_kg = 0.0");
const NONE: (&str, &str) = ("", "");

/// (an edit of `campaign_text`, its one variation, the refusal: the key under `variations[0]` and why).
#[rustfmt::skip]
const REFUSED: [((&str, &str), &str, &str); 26] = [
    (NONE, "z/state", "spacecraft: names no spacecraft"),
    (NONE, "a/mass", "vary: is unknown"),
    (NONE, "a/start/maneuver=0/sigma_s=1.0", APPLY),
    (NONE, "a/drag_coefficient/sigma=0.1", APPLY),
    (NONE, "a/radiation_coefficient/sigma=0.1", APPLY),
    (NO_PROPELLANT, "b/propellant/sigma=0.1", APPLY),
    (NONE, "a/dry_mass/maneuver=0/sigma=0.1", APPLY),
    (NONE, "a/magnitude/sigma=0.1", APPLY),
    (NONE, "b/state", "vary: needs a covariance"),
    (NONE, "a/magnitude/maneuver=2/sigma=0.1", "maneuver: is out of range"),
    (NONE, "a/start/burn=1/sigma_s=1.0", "burn: is out of range"),
    (NONE, "b/magnitude/maneuver=0/burn=0/sigma=0.1", "burn: excludes maneuver"),
    (ZERO, "a/magnitude/maneuver=0/sigma=0.1", "maneuver: has a zero vector"),
    (ZERO, "a/pointing/maneuver=0/sigma_deg=1.0", "maneuver: has a zero vector"),
    (T13, "a/magnitude/maneuver=0/sigma=0.1", "maneuver: is at the start epoch"),
    (T15, "a/start/burn=0/sigma_s=1.0", "burn: is at the start epoch"),
    (NONE, "a/dry_mass", "sigma: must be finite and positive"),
    (NONE, "a/dry_mass/sigma=0.0", "sigma: must be finite and positive"),
    (NONE, "a/dry_mass/sigma=inf", "sigma: must be finite and positive"),
    (NONE, "a/pointing/maneuver=0", "sigma_deg: must be finite and positive"),
    (NONE, "a/start/burn=0", "sigma_s: must be finite and positive"),
    (NONE, "a/pointing/maneuver=0/sigma=1.0", "sigma: is not the sigma unit of this vary"),
    (NONE, "a/start/burn=0/sigma=1.0", "sigma: is not the sigma unit of this vary"),
    (NONE, "a/dry_mass/sigma_deg=1.0", "sigma_deg: is not the sigma unit of this vary"),
    (NONE, "a/magnitude/maneuver=0/sigma_s=1.0", "sigma_s: is not the sigma unit of this vary"),
    (NONE, "a/state/sigma=1.0", "sigma: is not the sigma unit of this vary"),
];

#[test]
fn bad_campaigns_are_refused_naming_the_variation_and_the_key() {
    for ((from, to), variation, refusal) in REFUSED {
        let text = campaign_text(&[variation]).replace(from, to);
        assert_eq!(message(&text), format!("monte_carlo.variations[0].{refusal}"), "{text}");
    }
    let twice = |v| message(&campaign_text(&[v, v]));
    for v in [
        "a/dry_mass/sigma=0.1",
        "a/magnitude/maneuver=0/sigma=0.1",
        "a/state",
        "a/start/burn=0/sigma_s=1.0",
    ] {
        assert_eq!(twice(v), "monte_carlo.variations[1].vary: is repeated on its target");
    }
    rejected(&campaign_text(&["a/state/bogus=1"]), "toml", "bogus");
    rejected(&campaign_text(&["a/state"]).replace("seed = 2026\n", ""), "toml", "seed");
}

#[test]
fn events_at_one_epoch_keep_their_declared_order_in_the_global_index() {
    // b's maneuver, declared after a's burn, moves to a's 18:00 maneuver's epoch: sorted a.m0, a.b0, b.b0, a.m1, b.m0.
    let text =
        campaign_text(&["a/magnitude/maneuver=1/sigma=0.05", "b/magnitude/maneuver=0/sigma=0.07"]);
    let s = ok(&text.replace("T14:00:00Z", "T18:00:00Z"));
    let variations = vec![Variation::Magnitude(3, 0.05), Variation::Magnitude(4, 0.07)];
    assert_eq!(s.campaign, Some(Campaign { seed: 2026, variations }));
    let owners: Vec<_> = s.plan.schedule.events().iter().map(Event::spacecraft).collect();
    assert_eq!(owners, [0, 0, 1, 0, 1].map(SpacecraftId));
}

// ADR 0045: `[[spacecraft]] process_noise_m2_s3`.
const NOISE: &str = "process_noise_m2_s3";

#[test]
fn process_noise_is_read_per_spacecraft_and_absent_is_zero() {
    let two = TEXT.to_owned() + &TEXT[TEXT.find(TABLE).unwrap()..].replacen("\"leo\"", "\"b\"", 1);
    let text = two.replacen(PROPELLANT, &format!("{PROPELLANT}\n{NOISE} = 2.5e-9"), 1);
    assert_eq!(ok(&text).process_noise, [2.5e-9, 0.0]);
    assert_eq!(ok(TEXT).process_noise, [0.0]);
}

fn with_noise(q: &str) -> String {
    edited(&[(PROPELLANT, &format!("{PROPELLANT}\n{NOISE} = {q}"))])
}

fn digest_of(text: &str) -> [u8; 32] {
    let s = ok(text);
    digest(&s.plan, &s.physics).expect("serialises")
}

#[test]
fn a_process_noise_that_is_negative_or_not_finite_is_refused() {
    for q in ["-1.0", "nan", "inf"] {
        assert_eq!(error_of(&with_noise(q)), ("invalid", format!("spacecraft[0].{NOISE}")), "{q}");
    }
}

// SHA-256 of `snapshot::digest(plan, physics)` of leo-24h.toml. A change here means the encoded plan changed: bump `snapshot::VERSION`.
const LEO_DIGEST: [u8; 32] = [
    169, 88, 32, 135, 164, 143, 138, 85, 57, 238, 92, 141, 237, 132, 78, 81, 49, 56, 140, 73, 139,
    67, 218, 124, 193, 88, 244, 35, 33, 34, 152, 98,
];

#[test]
fn leo_digest_is_pinned() {
    assert_eq!(digest_of(TEXT), LEO_DIGEST);
}

#[test]
fn files_differing_only_in_process_noise_digest_differently() {
    let q = |x: &str| digest_of(&with_noise(x));
    assert_ne!(q("1e-9"), q("2e-9"));
}

// ADR 0052: `[optimise]`.

const OPTIMISE: &str = include_str!("data/optimise.toml");

/// The fixture's scenario with its `[optimise]` table replaced by this one.
fn optimise_text(epoch: &str, objective: &str, variables: &str, conditions: &str) -> String {
    let scenario = OPTIMISE.split_once("\n[optimise]").expect("table").0;
    format!(
        "{scenario}\n[optimise]\nepoch_utc = \"{epoch}\"\nobjective = \"{objective}\"\n\
         variables = [{variables}]\nconditions = [{conditions}]\n"
    )
}

const END: &str = "2025-06-02T12:00:00Z";
const CHASER: SpacecraftId = SpacecraftId(0);
const TARGET: SpacecraftId = SpacecraftId(1);

fn condition(spacecraft: SpacecraftId, quantity: Quantity, bound: Bound, tol: f64) -> Condition {
    Condition { spacecraft, quantity, bound, tolerance: tol }
}

#[test]
fn the_adr_optimise_table_loads_field_for_field_from_toml_and_json() {
    let variable = |control, min, max| Variable { control, min, max };
    let want = Problem {
        epoch: epoch("2025-06-01T12:34:20Z"),
        variables: vec![
            variable(Control::DeltaV(1, 0), -1e3, 1e3),
            variable(Control::Epoch(1), -50.0, 1500.0),
        ],
        conditions: vec![
            condition(CHASER, Quantity::Relative(TARGET, 0), Bound::Equal(0.0), 1e-3),
            condition(
                CHASER,
                Quantity::Element(Element::Inclination),
                Bound::AtLeast(51.0_f64.to_radians()),
                1e-4_f64.to_radians(),
            ),
        ],
        delta_v: true,
        max_evaluations: 500,
    };
    assert_eq!(ok(OPTIMISE).optimise, Some(want.clone()));
    let json = serde_json::to_string(&toml::from_str::<toml::Value>(OPTIMISE).expect("toml"));
    let s = parse(&json.expect("json"), Format::Json).expect("parses");
    assert_eq!(s.optimise, Some(want));
    assert_eq!(ok(TEXT).optimise, None);
}

/// `{ spacecraft = "chaser", <keys> }`.
fn of(spacecraft: &str, keys: &str) -> String {
    format!("{{ spacecraft = \"{spacecraft}\", {keys} }}")
}

#[test]
fn every_control_takes_the_index_of_its_event_among_both_spacecraft() {
    let wide = "min = -1000.0, max = 1000.0";
    // (spacecraft, maneuver or burn, j, control, the loaded control, that event's epoch)
    let cases = [
        ("chaser", "maneuver", 1, "delta_v\", axis = 1", Control::DeltaV(4, 1), "15:00"),
        ("target", "maneuver", 0, "delta_v\", axis = 2", Control::DeltaV(0, 2), "12:05"),
        ("chaser", "maneuver", 0, "epoch\"", Control::Epoch(1), "12:10"),
        ("chaser", "burn", 0, "start\"", Control::Start(2), "13:00"),
        ("target", "burn", 0, "duration\"", Control::Duration(3), "14:00"),
        ("chaser", "burn", 0, "pointing_a\"", Control::Pointing(2, 0), "13:00"),
        ("target", "maneuver", 0, "pointing_b\"", Control::Pointing(0, 1), "12:05"),
    ];
    let list: Vec<_> = cases
        .iter()
        .map(|(name, kind, j, control, ..)| {
            of(name, &format!("{kind} = {j}, control = \"{control}, {wide}"))
        })
        .collect();
    let text = optimise_text(END, "none", &list.join(", "), "").replacen(
        "objective",
        "max_evaluations = 7\nobjective",
        1,
    );
    let s = ok(&text);
    let p = s.optimise.expect("table");
    assert_eq!(p.variables.iter().map(|v| v.control).collect::<Vec<_>>(), cases.map(|c| c.4));
    for (name, kind, _, _, control, at) in cases {
        let (Control::DeltaV(i, _)
        | Control::Epoch(i)
        | Control::Start(i)
        | Control::Duration(i)
        | Control::Pointing(i, _)) = control;
        let event = &s.plan.schedule.events()[i];
        let id = if name == "chaser" { CHASER } else { TARGET };
        let got = if matches!(event, Event::Burn(..)) { "burn" } else { "maneuver" };
        let at = epoch(&format!("2025-06-01T{at}:00Z"));
        assert_eq!((event.spacecraft(), got, event.epoch()), (id, kind, at), "{control:?}");
    }
    assert_eq!((p.delta_v, p.max_evaluations), (false, 7));
}

#[test]
fn every_quantity_and_bound_loads_in_si_with_wrapped_angles_in_half_open_pi() {
    use {Bound::*, Element::*, Quantity::State};
    let r = f64::to_radians;
    let element = Quantity::Element;
    let cases = [
        ("y_m\", equal = 1.0", State(1), Equal(1.0), 0.5),
        (
            "z_m\", relative_to = \"target\", at_most = -2.0",
            Quantity::Relative(TARGET, 2),
            AtMost(-2.0),
            0.5,
        ),
        ("vx_m_s\", at_least = 3.0", State(3), AtLeast(3.0), 0.5),
        ("vy_m_s\", equal = 4.0", State(4), Equal(4.0), 0.5),
        ("vz_m_s\", equal = 5.0", State(5), Equal(5.0), 0.5),
        ("range_m\", to = \"target\", at_most = 6.0", Quantity::Range(TARGET), AtMost(6.0), 0.5),
        ("semi_major_axis_m\", equal = 7e6", element(SemiMajorAxis), Equal(7e6), 0.5),
        ("eccentricity\", at_most = 1e-4", element(Eccentricity), AtMost(1e-4), 0.5),
        ("inclination_deg\", at_most = 180.0", element(Inclination), AtMost(r(180.0)), r(0.5)),
        ("raan_deg\", equal = 730.0", element(Raan), Equal(r(10.0)), r(0.5)),
        ("arg_periapsis_deg\", equal = -180.0", element(ArgPeriapsis), Equal(r(180.0)), r(0.5)),
        ("true_anomaly_deg\", equal = 270.0", element(TrueAnomaly), Equal(r(-90.0)), r(0.5)),
    ];
    let list: Vec<_> = cases
        .iter()
        .map(|c| of("chaser", &format!("quantity = \"{}, tolerance = 0.5", c.0)))
        .collect();
    let variables: Vec<_> = ["x", "y", "z"]
        .iter()
        .zip(0..)
        .map(|(_, a)| {
            format!("maneuver = 0, control = \"delta_v\", axis = {a}, min = -50.0, max = 50.0")
        })
        .chain(
            ["epoch", "pointing_a", "pointing_b"]
                .map(|c| format!("maneuver = 0, control = \"{c}\", min = -1.0, max = 1.0")),
        )
        .chain(
            ["start", "pointing_a"]
                .map(|c| format!("burn = 0, control = \"{c}\", min = -1.0, max = 1.0")),
        )
        .map(|v| of("chaser", &v))
        .collect();
    let text = optimise_text(END, "delta_v", &variables.join(", "), &list.join(", "));
    let got = ok(&text).optimise.expect("table").conditions;
    assert_eq!(got.len(), cases.len());
    for (got, (text, quantity, bound, tolerance)) in got.iter().zip(cases) {
        assert_eq!((got.spacecraft, got.quantity, got.tolerance), (CHASER, quantity, tolerance));
        let ((Equal(a), Equal(b)) | (AtLeast(a), AtLeast(b)) | (AtMost(a), AtMost(b))) =
            (got.bound, bound)
        else {
            panic!("{text}: {:?}", got.bound)
        };
        // Degrees to radians and one turn taken off: a few ulp of 2 pi.
        assert!((a - b).abs() <= 1e-14 * b.abs().max(1.0), "{text}: {a} {b}");
    }
}

#[test]
fn an_equatorial_plane_asked_of_one_spacecraft_leaves_the_others_node_free() {
    let wide = "maneuver = 0, control = \"epoch\", min = -1.0, max = 1.0";
    let variables = [of("chaser", wide), of("target", wide)].join(", ");
    let conditions = [
        of("chaser", "quantity = \"inclination_deg\", equal = 0.0, tolerance = 1.0"),
        of("target", "quantity = \"raan_deg\", equal = 1.0, tolerance = 1.0"),
    ];
    let text = optimise_text(END, "none", &variables, &conditions.join(", "));
    assert_eq!(ok(&text).optimise.expect("table").conditions.len(), 2);
}

const VARIABLE: &str =
    "{ spacecraft = \"chaser\", maneuver = 0, control = \"epoch\", min = -1.0, max = 1.0 }";
const CONDITION: &str =
    "{ spacecraft = \"chaser\", quantity = \"x_m\", equal = 0.0, tolerance = 1.0 }";

#[test]
fn bad_optimise_tables_are_refused_naming_the_key() {
    let good = optimise_text("2025-06-01T12:34:20Z", "delta_v", VARIABLE, CONDITION);
    assert!(ok(&good).optimise.is_some());
    // Rows of `|`-separated edits of `good` as (from, to), then the key under `optimise.`.
    let rows = include_str!("data/optimise_refused.txt").lines().filter(|l| !l.starts_with('#'));
    for row in rows {
        let mut parts: Vec<_> = row.split('|').collect();
        let key = parts.pop().expect("key");
        let text = parts.chunks(2).fold(good.clone(), |text, edit| {
            assert!(text.contains(edit[0]), "no `{}`: {row}", edit[0]);
            text.replacen(edit[0], &edit[1].replace("\\n", "\n"), 1)
        });
        assert_eq!(error_of(&text), ("invalid", format!("optimise.{key}")), "{row}\n{text}");
    }
    rejected(
        &good.replace("epoch_utc = \"2025-06-01T12:34:20Z\"", "epoch_utc = \"x\""),
        "time",
        "optimise.epoch_utc",
    );
    rejected(&good.replace("control", "bogus"), "toml", "bogus");
    // A known control on the wrong event shares its key with an unknown one.
    let misplaced = parse(&good.replace("\"epoch\"", "\"start\""), Format::Toml).err();
    let why = misplaced.expect("refused").to_string();
    assert!(why.ends_with("does not apply to its event"), "{why}");
    let no_mu = with_state(CARTESIAN)
        .replace(CENTRE, "central_body = { naif_id = 399 }")
        .replace("[\"point_mass\"]", "[]");
    let table = format!(
        "[optimise]\nepoch_utc = \"{END}\"\nobjective = \"none\"\nvariables = [{}]\nconditions = [{}]",
        VARIABLE.replace("chaser", "leo"),
        CONDITION.replace("chaser", "leo").replace("x_m", "eccentricity").replace("0.0", "0.1"),
    );
    rejected_key(&format!("{no_mu}\n{table}"), "optimise.conditions[0].quantity");
}

// ADR 0052: `rewrite`.

/// The text in TOML and as its JSON twin.
fn formats(toml: &str) -> [(String, Format); 2] {
    let json = serde_json::to_string(&toml::from_str::<toml::Value>(toml).expect("toml"));
    [(toml.to_owned(), Format::Toml), (json.expect("json"), Format::Json)]
}

fn solution(events: Vec<Event>) -> Solution {
    let (status, x, values, violated) = (Status::Converged, vec![], vec![], vec![]);
    Solution { status, x, values, violated, delta_v: 0.0, evaluations: 0, events }
}

/// Event `i` of `events` moved by `ns`, every other value of it changed to need all of an f64's digits.
fn moved(events: &mut [Event], i: usize, ns: i128) {
    let by = Duration::from_total_nanoseconds(ns);
    let changed = |v: Vector3<f64>| v.map(|x| x / 3.0 + 0.1 + 0.2);
    match &mut events[i] {
        Event::Maneuver(_, m) => (m.epoch, m.delta_v) = (m.epoch + by, changed(m.delta_v)),
        Event::Burn(_, b) => {
            b.start += by;
            // `Duration::from_seconds` of this one's `to_seconds` is 1 ns short.
            b.duration = Duration::from_total_nanoseconds(1_000_039_352);
            b.thrust.force = changed(b.thrust.force);
        }
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => panic!("not written"),
    }
}

/// `rewrite` of `text` with `events`, loaded again; its schedule is `events`.
fn rewritten(text: &str, format: Format, events: &[Event]) -> (String, Scenario) {
    let new = rewrite(text, format, &solution(events.to_vec())).expect("writes");
    let s = parse(&new, format).expect("loads");
    assert_eq!(s.plan.schedule, Schedule::new(events.to_vec()), "{new}");
    (new, s)
}

#[test]
fn a_rewritten_file_gives_the_solved_schedule_to_the_bit() {
    for (text, format) in formats(OPTIMISE) {
        let mut events = parse(&text, format).expect("parses").plan.schedule.events().to_vec();
        for (i, ns) in [1_234_567_891, 60_000_000_000, -7, 333_333_333, 2].into_iter().enumerate() {
            moved(&mut events, i, ns);
        }
        rewritten(&text, format, &events);
    }
}

#[test]
fn a_reordered_event_is_written_to_its_own_entry() {
    for (text, format) in formats(OPTIMISE) {
        let mut events = parse(&text, format).expect("parses").plan.schedule.events().to_vec();
        // The chaser's first maneuver, 12:10, to 16:00, after its second.
        moved(&mut events, 1, 13_800_000_000_000);
        let (new, _) = rewritten(&text, format, &events);
        let file: serde_json::Value = match format {
            Format::Toml => toml::from_str(&new).expect("toml"),
            Format::Json => serde_json::from_str(&new).expect("json"),
        };
        // Entry 0 holds nominal event 1, entry 1 nominal event 4.
        for (j, i) in [(0, 1), (1, 4)] {
            let got = file["spacecraft"][0]["maneuvers"][j]["epoch_utc"].as_str().expect("text");
            assert_eq!(epoch(got), events[i].epoch(), "{new}");
        }
    }
}

/// `geo-pair` with a detector, a constraint, a command and a failure before its events, and `[optimise]`.
fn equipped() -> String {
    let acts = "commands = [{ epoch_utc = \"2025-06-01T13:00:00Z\", mode = \"idle\" }]\n\
                failures = [{ epoch_utc = \"2025-06-01T14:00:00Z\", off = \"thruster\" }]\n\
                subsystems = { modes = [{ name = \"idle\" }] }\n";
    let text = GEO_TOML.replacen("name = ", &format!("{acts}name = "), 1);
    let variable = of("geo-a", "maneuver = 0, control = \"epoch\", min = -1.0, max = 1.0");
    let drawn = variation("geo-a/magnitude/maneuver=0/sigma=0.01");
    format!(
        "{text}\n[monte_carlo]\nseed = 7\nvariations = [{drawn}]\n[[detectors]]\neclipse = {{ name = \"dark\", body = 399, shadow = \"umbra\" }}\n\
         [[constraints]]\nrange = {{ name = \"apart\", spacecraft = \"geo-a\", to = \"geo-b\", at_least_m = 1.0 }}\n\
         [optimise]\nepoch_utc = \"2025-06-04T00:00:00Z\"\nobjective = \"none\"\nvariables = [{variable}]\n\
         conditions = []\n"
    )
}

#[test]
fn a_rewritten_file_keeps_everything_but_optimise_and_the_solved_values() {
    for (text, format) in formats(&equipped()) {
        let was = parse(&text, format).expect("parses");
        assert!(was.optimise.is_some() && was.campaign.is_some());
        let mut events = was.plan.schedule.events().to_vec();
        for changed in [false, true] {
            if changed {
                for i in 0..events.len() {
                    if matches!(events[i], Event::Maneuver(..) | Event::Burn(..)) {
                        moved(&mut events, i, 1_000_000_007);
                    }
                }
            }
            let (_, s) = rewritten(&text, format, &events);
            assert_eq!(s.optimise, None);
            let (new, old) = (&s.plan.world, &was.plan.world);
            assert_eq!((new.config(), new.state()), (old.config(), old.state()));
            assert_eq!((s.plan.end, s.plan.output, s.mu), (was.plan.end, was.plan.output, was.mu));
            assert_eq!(s.campaign, was.campaign);
            assert_eq!(s.physics, was.physics);
        }
    }
}

#[test]
fn rewrite_refuses_a_file_without_optimise_and_events_that_are_not_the_files() {
    let events = ok(OPTIMISE).plan.schedule.events().to_vec();
    let bare = OPTIMISE.split_once("\n[optimise]").expect("table").0;
    assert_eq!(refusal(bare, Format::Toml, events.clone()), "optimise");
    assert_eq!(refusal(OPTIMISE, Format::Toml, events[..4].to_vec()), "optimise");
    let mut kinds = events.clone();
    // The chaser's burn, replaced by its maneuver.
    kinds[2] = kinds[1];
    assert_eq!(refusal(OPTIMISE, Format::Toml, kinds), "optimise");
    let mut owners = events.clone();
    // The target's maneuver, replaced by the chaser's.
    owners[0] = owners[1];
    assert_eq!(refusal(OPTIMISE, Format::Toml, owners), "optimise");
    let mut leap = events;
    let Event::Maneuver(_, m) = &mut leap[0] else { panic!("maneuver") };
    // The inserted second 2016-12-31T23:59:60, which `parse_utc` refuses.
    m.epoch = epoch("2016-12-31T23:59:59Z") + seconds(1.0);
    assert_eq!(refusal(OPTIMISE, Format::Toml, leap), "spacecraft[1].maneuvers[0].epoch_utc");
    let got = rewrite("schema = 1", Format::Toml, &solution(vec![]));
    assert!(matches!(got, Err(ScenarioError::Version { found: 1 })), "{got:?}");
}

/// The `Invalid` key at which `rewrite` of `text` with `events` is refused.
fn refusal(text: &str, format: Format, events: Vec<Event>) -> String {
    let got = rewrite(text, format, &solution(events));
    let Err(ScenarioError::Invalid { key, .. }) = got else { panic!("{got:?}") };
    key
}

#[test]
fn a_solved_schedule_that_does_not_reload_as_it_is_is_refused() {
    let later = "burns = [{ start_utc = \"2025-06-01T14:30:00Z\", duration_s = 600.0, axes = \"rtn\", \
                 thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }, ";
    let text = OPTIMISE.replacen("burns = [", later, 1);
    let nominal = ok(&text).plan.schedule.events().to_vec();
    let edited = |change: fn(&mut FiniteBurn)| {
        let mut events = nominal.clone();
        let Event::Burn(_, b) = &mut events[2] else { panic!("the 13:00 burn") };
        change(b);
        refusal(&text, Format::Toml, events)
    };
    // Into the burn at 14:30, which is the file's first.
    assert_eq!(edited(|b| b.duration = seconds(6000.0)), "spacecraft[0].burns[1]");
    // To the epoch of the 15:00 maneuver, which reloads ahead of the burn.
    assert_eq!(edited(|b| b.start = epoch("2025-06-01T15:00:00Z")), "optimise");
    // 2^23 s and 1 ns: no f64 of seconds truncates to it.
    let long = |b: &mut FiniteBurn| {
        b.duration = Duration::from_total_nanoseconds(8_388_608_000_000_001);
    };
    assert_eq!(edited(long), "spacecraft[0].burns[1].duration_s");
}

#[test]
fn an_entry_written_as_an_array_is_refused() {
    let events = ok(OPTIMISE).plan.schedule.events().to_vec();
    let named =
        "{ epoch_utc = \"2025-06-01T12:10:00Z\", axes = \"rtn\", delta_v_m_s = [0.0, 10.0, 0.0] }";
    let array =
        OPTIMISE.replacen(named, "[\"2025-06-01T12:10:00Z\", \"rtn\", [0.0, 10.0, 0.0]]", 1);
    for (text, format) in formats(&array) {
        let got = refusal(&text, format, events.clone());
        assert_eq!(got, "spacecraft[0].maneuvers[0]");
    }
    // Every key of a spacecraft, in the order `parse` reads an array.
    let keys = "name profile dry_mass_kg propellant_mass_kg initial_state maneuvers burns drag_coefficient \
                drag_area_m2 radiation_coefficient radiation_area_m2 covariance process_noise_m2_s3 \
                inertia_kg_m2 propellant_inertia_m2 attitude subsystems commands failures";
    let mut file: serde_json::Value = toml::from_str(OPTIMISE).expect("toml");
    let chaser = &mut file["spacecraft"][0];
    *chaser = keys.split_whitespace().map(|k| chaser[k].clone()).collect::<Vec<_>>().into();
    assert_eq!(refusal(&file.to_string(), Format::Json, events), "spacecraft[0]");
}

// ADR 0054, "Amendment: the margin as a quantity".

/// The fixture with a range floor on the chaser, then an inclination floor on the target, and one
/// condition, on `spacecraft`, over the margin of the constraint `name`.
fn over_margin(spacecraft: &str, name: &str) -> String {
    let margin =
        format!("quantity = \"margin\", constraint = \"{name}\", at_least = 1.0, tolerance = 1e-3");
    let text = optimise_text(END, "delta_v", VARIABLE, &of(spacecraft, &margin));
    format!(
        "{text}[[constraints]]\n\
         range = {{ name = \"apart\", spacecraft = \"chaser\", to = \"target\", at_least_m = 1.0 }}\n\
         [[constraints]]\n\
         element = {{ name = \"tilt\", spacecraft = \"target\", quantity = \"inclination_deg\", at_least = 1.0 }}\n"
    )
}

/// The one condition of `over_margin`, over the constraint at `place`: bound and tolerance as written.
fn margin_of(spacecraft: SpacecraftId, place: usize) -> Vec<Condition> {
    vec![condition(spacecraft, Quantity::Margin(place), Bound::AtLeast(1.0), 1e-3)]
}

#[test]
fn a_margin_condition_names_a_floor_on_its_spacecraft() {
    let got = ok(&over_margin("chaser", "apart")).optimise.expect("table");
    assert_eq!(got.conditions, margin_of(CHASER, 0));
}

#[test]
fn a_margin_condition_takes_the_constraints_place_and_is_not_converted_from_degrees() {
    let got = ok(&over_margin("target", "tilt")).optimise.expect("table");
    assert_eq!(got.conditions, margin_of(TARGET, 1));
}

#[test]
fn a_rewritten_file_keeps_the_constraints_a_margin_condition_names() {
    let text = over_margin("target", "tilt");
    let table = &text
        [text.find("\n[optimise]").expect("table")..text.find("[[constraints]]").expect("list")];
    let was = ok(&text);
    let (new, s) = rewritten(&text, Format::Toml, was.plan.schedule.events());
    assert_eq!(s.physics.constraints, was.physics.constraints);
    assert_eq!(ok(&format!("{new}{table}")).optimise, was.optimise);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn a_margin_condition_over_a_constraint_without_a_band_is_refused() {
    let centre = format!("central_body = {{ naif_id = 399 }}\n{EPHEMERIS}");
    let text = over_margin("chaser", "dark").replacen(CENTRE, &centre, 1);
    let eclipse = "eclipse = { name = \"dark\", spacecraft = \"chaser\", body = 399, shadow = \"umbra\", at_most_s = 1.0 }";
    rejected_key(
        &format!("{text}[[constraints]]\n{eclipse}\n"),
        "optimise.conditions[0].constraint",
    );
}

#[test]
fn a_spacecraft_may_not_take_the_name_of_a_runs_file() {
    for name in ["events", "changes", "outcomes", "violations", "margins", "covariance"] {
        rejected_key(&edited(&[("\"leo\"", &format!("\"{name}\""))]), "spacecraft[0].name");
    }
    ok(&edited(&[("\"leo\"", "\"outcome\"")]));
}
