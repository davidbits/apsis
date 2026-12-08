//! Scenario loading against ADR 0009: the shipped fixture field by field, alternatives, and one edit per rejection.

use apsis_core::elements::{KeplerianElements as Kepler, to_cartesian};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, time::parse_utc};
use apsis_io::dataset::DatasetError;
use apsis_io::scenario::{Force, Scenario, ScenarioError, load, parse};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::path::Path;

const TEXT: &str = include_str!("../../../scenarios/leo-24h.toml");
const MU: f64 = 3.986004418e14;
const FRAME: FrameId = FrameId { centre: 399, orientation: 1 };
const BURN: &str = "2025-06-01T18:00:00Z";
const DOP853: &str = "integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }";
const CARTESIAN: &str =
    "initial_state.cartesian = { position_m = [1.0, 0.0, 0.0], velocity_m_s = [0.0, 1.0, 0.0] }";

fn start() -> Epoch {
    parse_utc("2025-06-01T12:00:00Z").expect("valid epoch")
}

fn edited(edits: &[(&str, &str)]) -> String {
    edits.iter().fold(TEXT.to_owned(), |text, (from, to)| {
        assert!(text.contains(from), "fixture lacks `{from}`");
        text.replacen(from, to, 1)
    })
}

fn with_state(state: &str) -> String {
    let (head, tail) = TEXT.split_once("initial_state").expect("state");
    format!("{head}{state}\n{}", &tail[tail.find("maneuvers").expect("burns")..])
}

fn conic(a: f64, e: f64, nu: f64) -> String {
    with_state(&format!(
        "initial_state.keplerian = {{ semi_major_axis_m = {a:?}, eccentricity = {e:?}, inclination_deg = 51.6, raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = {nu:?} }}"
    ))
}

fn kepler(a: f64, e: f64, true_anomaly_deg: f64) -> Kepler {
    let (inclination, raan) = (51.6_f64.to_radians(), 30.0_f64.to_radians());
    let true_anomaly = true_anomaly_deg.to_radians();
    Kepler {
        semi_major_axis: a,
        eccentricity: e,
        inclination,
        raan,
        arg_periapsis: 0.0,
        true_anomaly,
    }
}

fn kind_and_key(error: &ScenarioError) -> (&'static str, String) {
    match error {
        ScenarioError::Toml(e) => ("toml", e.to_string()),
        ScenarioError::Time { key, .. } => ("time", key.clone()),
        ScenarioError::Invalid { key, .. } => ("invalid", key.clone()),
        _ => ("other", String::new()),
    }
}

#[test]
fn fixture_fields_equal_the_adr_values() {
    let dop853 = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let expected = Scenario {
        initial: to_cartesian(&kepler(6_878_000.0, 0.01, 0.0), MU, start(), FRAME),
        mu: MU,
        forces: vec![Force::PointMass],
        integrator: Integrator { method: dop853, max_steps: 100_000 },
        duration: Duration::from_seconds(86_400.0),
        output_step: Duration::from_seconds(60.0),
        maneuvers: vec![ImpulsiveManeuver {
            epoch: parse_utc(BURN).unwrap(),
            delta_v: Vector3::new(0.0, 10.0, 0.0),
            axes: Axes::Rtn,
        }],
        datasets: std::collections::BTreeMap::default(),
    };
    let scenario = parse(TEXT).unwrap();
    assert_eq!(scenario, expected);
    // ADR 0009 prints r and |v| to 7 digits: half a unit in the last digit is below 1e-7 relative.
    assert!((scenario.initial.position.norm() / 6_809_220.0 - 1.0).abs() < 1e-7);
    assert!((scenario.initial.velocity.norm() / 7689.195 - 1.0).abs() < 1e-7);
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/leo-24h.toml");
    assert_eq!(load(&path).unwrap(), scenario);
}

#[test]
fn valid_conics_near_the_anomaly_limit_parse_to_the_core_state() {
    for (a, e, nu) in [(6_878_000.0, 0.01, 180.0), (-6_878_000.0, 1.5, 100.0)] {
        let initial = parse(&conic(a, e, nu)).unwrap().initial;
        assert_eq!(initial, to_cartesian(&kepler(a, e, nu), MU, start(), FRAME));
    }
}

#[test]
fn cartesian_state_is_taken_as_written() {
    let text = with_state(
        "initial_state.cartesian = { position_m = [7.0e6, 1.0, -2.0], velocity_m_s = [0.5, 7500.0, 1000.0] }",
    );
    let initial = parse(&text).unwrap().initial;
    assert_eq!(initial.position, Vector3::new(7.0e6, 1.0, -2.0));
    assert_eq!(initial.velocity, Vector3::new(0.5, 7500.0, 1000.0));
}

#[test]
fn integrator_alternatives_map_to_their_methods() {
    let integrator = |text| parse(&edited(&[(DOP853, text)])).unwrap().integrator;
    let method = Method::Dopri5 { rtol: 1e-9, atol: 1e-6 };
    let dopri5 = integrator("integrator.dopri5 = { rtol = 1e-9, atol = 1e-6, max_steps = 500 }");
    assert_eq!(dopri5, Integrator { method, max_steps: 500 });
    assert_eq!(integrator("integrator.rk4 = { step_s = 10.0 }").method, Method::Rk4 { step: 10.0 });
}

#[test]
fn inertial_axes_and_absent_maneuvers() {
    let inertial = parse(&edited(&[("\"rtn\"", "\"inertial\"")])).unwrap();
    assert_eq!(inertial.maneuvers[0].axes, Axes::Inertial);
    assert_eq!(parse(&TEXT[..TEXT.find("maneuvers").unwrap()]).unwrap().maneuvers, vec![]);
}

#[test]
fn force_model_is_the_point_mass_of_the_scenario() {
    let scenario = parse(TEXT).unwrap();
    let models = scenario.force_models();
    assert_eq!(models.len(), 1);
    let (segment, y) = (
        Segment { epoch: start(), frame: FRAME, mass: 1.0, thrust: None },
        scenario.initial.to_vector(),
    );
    let (mut got, mut want) = (Vector3::zeros(), Vector3::zeros());
    models[0].accelerate(&segment, 0.0, &y, &mut got);
    PointMass { mu: MU }.accelerate(&segment, 0.0, &y, &mut want);
    assert_eq!(got, want);
}

#[test]
fn schema_other_than_one_is_a_version_error_first() {
    for extra in ["", "\nbogus = 1"] {
        let text = edited(&[("schema = 1", "schema = 2")]) + extra;
        assert!(matches!(parse(&text), Err(ScenarioError::Version { found: 2 })), "{extra:?}");
    }
    assert!(parse(&edited(&[("schema = 1", "")])).is_err());
}

#[test]
fn bad_text_is_rejected_naming_the_key() {
    // (fixture text, its replacement value, kind): the error must name the key left of `=`.
    let by_value = [
        ("duration_s = 86400.0", "\"long\"", "toml"),
        ("duration_s = 86400.0", "0.0", "invalid"),
        ("duration_s = 86400.0", "-1.0", "invalid"),
        ("duration_s = 86400.0", "inf", "invalid"),
        ("mu_m3_s2 = 3.986004418e14", "0.0", "invalid"),
        ("output_step_s = 60.0", "0.0", "invalid"),
        ("output_step_s = 60.0", "90000.0", "invalid"),
        ("frame_orientation = 1", "17", "invalid"),
        ("eccentricity = 0.01", "-0.1", "invalid"),
        ("eccentricity = 0.01", "1.0", "invalid"),
        ("semi_major_axis_m = 6878000.0", "-6878000.0", "invalid"),
        ("semi_major_axis_m = 6878000.0", "0.0", "invalid"),
        ("inclination_deg = 51.6", "181.0", "invalid"),
        ("rtol = 1e-12", "0.0", "invalid"),
        ("forces = [\"point_mass\"]", "[\"point_mass\", \"point_mass\"]", "invalid"),
        ("delta_v_m_s = [0.0, 10.0, 0.0]", "[0.0, inf, 0.0]", "invalid"),
    ];
    let cases = by_value.map(|(from, to, kind)| {
        let key = from.split_once(" =").unwrap().0;
        (edited(&[(from, &format!("{key} = {to}"))]), kind, key)
    });
    let cartesian = |p: &str| {
        let velocity = "velocity_m_s = [0.0, 7500.0, 0.0]";
        with_state(&format!("initial_state.cartesian = {{ position_m = {p}, {velocity} }}"))
    };
    let others = [
        (edited(&[("schema = 1", "schema = 1\nbogus = 1")]), "toml", "bogus"),
        (edited(&[("naif_id = 399", "naif_id = 399, colour = 1")]), "toml", "colour"),
        (edited(&[("duration_s = 86400.0", "")]), "toml", "duration_s"),
        (edited(&[("\"point_mass\"", "\"gravity\"")]), "toml", "gravity"),
        (format!("{TEXT}{CARTESIAN}\n"), "toml", "initial_state"),
        (format!("{TEXT}integrator.rk4 = {{ step_s = 1.0 }}\n"), "toml", "integrator"),
        (edited(&[("12:00:00Z", "12:00:60Z")]), "time", "epoch_utc"),
        (edited(&[(BURN, "2025-06-01T18:00:60Z")]), "time", "maneuvers[0].epoch_utc"),
        (cartesian("[nan, 0.0, 0.0]"), "invalid", "position_m"),
        (cartesian("[0.0, 0.0, 0.0]"), "invalid", "position_m"),
        (edited(&[("eccentricity = 0.01", "eccentricity = 1.5")]), "invalid", "semi_major_axis_m"),
        (conic(-6_878_000.0, 2.0, 150.0), "invalid", "true_anomaly_deg"),
        (edited(&[(BURN, "2025-06-01T11:59:59Z")]), "invalid", "maneuvers[0]"),
        (edited(&[(BURN, "2025-06-02T12:00:01Z")]), "invalid", "maneuvers[0]"),
    ];
    for (text, kind, leaf) in cases.into_iter().chain(others) {
        let error = parse(&text).unwrap_err();
        let (got, key) = kind_and_key(&error);
        assert_eq!((got, key.contains(leaf)), (kind, true), "{leaf}: {error:?}\n{text}");
    }
}

#[test]
fn datasets_and_files_report_their_own_errors() {
    let unknown = format!("{TEXT}datasets = [\"no-such-dataset\"]\n");
    assert!(matches!(parse(&unknown), Err(ScenarioError::Dataset(DatasetError::Unknown(_)))));
    let missing = Path::new("/nonexistent/apsis/scenario.toml");
    assert!(matches!(load(missing), Err(ScenarioError::Io { path, .. }) if path == missing));
}
