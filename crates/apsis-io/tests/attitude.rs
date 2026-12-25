//! Attitude keys of `[[spacecraft]]` against ADR 0049: values loaded as given, one edit per refusal.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::maneuver::Axes;
use apsis_io::scenario::{Format, Scenario, ScenarioError, load, parse};
use apsis_sim::run::Run;
use apsis_sim::schedule::Event;
use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use std::path::Path;

const TUMBLE: &str = include_str!("../../../scenarios/leo-tumble.toml");
const INERTIA: &str = "inertia_kg_m2 = [[100.0, 0.0, 0.0], [0.0, 150.0, 0.0], [0.0, 0.0, 200.0]]";
const PER_KG: &str =
    "propellant_inertia_m2 = [[0.01, 0.0, 0.0], [0.0, 0.01, 0.0], [0.0, 0.0, 0.01]]";
const ATTITUDE: &str =
    "attitude = { quaternion = [0.0, 0.0, 0.0, 1.0], rate_deg_s = [0.5, 0.6, 0.62] }";

fn edited(from: &str, to: &str) -> String {
    assert!(TUMBLE.contains(from), "{from}");
    TUMBLE.replace(from, to)
}

fn load_text(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn diag(a: f64, b: f64, c: f64) -> Matrix3<f64> {
    Matrix3::from_diagonal(&Vector3::new(a, b, c))
}

#[test]
fn the_keys_load_to_the_mass_properties_and_attitude_given() {
    let s = load_text(&edited(
        ATTITUDE,
        "attitude = { quaternion = [0.0, 0.0, 0.6, 0.8], rate_deg_s = [180.0, 0.0, -90.0] }",
    ));
    let mass = MassProperties::new(diag(100.0, 150.0, 200.0), diag(0.01, 0.01, 0.01)).unwrap();
    let orientation = UnitQuaternion::from_quaternion(Quaternion::new(0.8, 0.0, 0.0, 0.6));
    let rate = Vector3::new(std::f64::consts::PI, 0.0, -std::f64::consts::FRAC_PI_2);
    assert_eq!(s.plan.world.config()[0].mass_properties, Some(mass));
    assert_eq!(s.plan.world.state().spacecraft[0].attitude, Some(Attitude { orientation, rate }));
}

#[test]
fn a_quaternion_off_unit_within_tolerance_is_normalised() {
    let s = load_text(&edited("0.0, 0.0, 0.0, 1.0", "0.0, 0.0, 0.0, 1.0000005"));
    let loaded = s.plan.world.state().spacecraft[0].attitude.unwrap().orientation;
    assert_eq!(loaded, UnitQuaternion::new_normalize(Quaternion::new(1.0000005, 0.0, 0.0, 0.0)));
    assert!((loaded.norm() - 1.0).abs() < 1e-15);
}

#[test]
fn propellant_inertia_defaults_to_zero() {
    let s = load_text(&edited(PER_KG, ""));
    let mass = MassProperties::new(diag(100.0, 150.0, 200.0), Matrix3::zeros()).unwrap();
    assert_eq!(s.plan.world.config()[0].mass_properties, Some(mass));
}

#[test]
fn a_file_without_the_keys_has_no_mass_properties_or_attitude() {
    let leo =
        load(Path::new(&format!("{}/../../scenarios/leo-24h.toml", env!("CARGO_MANIFEST_DIR"))))
            .unwrap();
    assert_eq!(leo.plan.world.config()[0].mass_properties, None);
    assert_eq!(leo.plan.world.state().spacecraft[0].attitude, None);
}

#[test]
fn each_refusal_names_its_key() {
    let leo = include_str!("../../../scenarios/leo-24h.toml");
    let with = |extra: &str| format!("{leo}\n{extra}\n");
    let covariance = "covariance = [[1e6,0,0,0,0,0],[0,1e6,0,0,0,0],[0,0,1e6,0,0,0],[0,0,0,1,0,0],[0,0,0,0,1,0],[0,0,0,0,0,1]]";
    let burn = "burns = [{ start_utc = \"2025-06-01T13:00:00Z\", duration_s = 600.0, axes = \"body\", thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }]";
    let cases = [
        ("inertia alone", with(INERTIA), "inertia_kg_m2"),
        ("propellant inertia alone", with(PER_KG), "propellant_inertia_m2"),
        ("attitude alone", with(ATTITUDE), "attitude"),
        ("inertia and propellant inertia", with(&format!("{INERTIA}\n{PER_KG}")), "inertia_kg_m2"),
        (
            "nan inertia",
            edited(
                INERTIA,
                "inertia_kg_m2 = [[nan, 0.0, 0.0], [0.0, 150.0, 0.0], [0.0, 0.0, 200.0]]",
            ),
            "inertia_kg_m2",
        ),
        (
            "infinite propellant inertia",
            edited(
                PER_KG,
                "propellant_inertia_m2 = [[inf, 0.0, 0.0], [0.0, 0.01, 0.0], [0.0, 0.0, 0.01]]",
            ),
            "propellant_inertia_m2",
        ),
        ("nan rate", edited("0.62]", "nan]"), "attitude.rate_deg_s"),
        (
            "nan quaternion",
            edited("0.0, 0.0, 0.0, 1.0", "0.0, 0.0, nan, 1.0"),
            "attitude.quaternion",
        ),
        (
            "quaternion off unit",
            edited("0.0, 0.0, 0.0, 1.0", "0.0, 0.0, 0.0, 1.00001"),
            "attitude.quaternion",
        ),
        ("asymmetric inertia", edited("[0.0, 150.0, 0.0]", "[0.1, 150.0, 0.0]"), "inertia_kg_m2"),
        ("indefinite inertia", edited("[0.0, 0.0, 200.0]", "[0.0, 0.0, -1.0]"), "inertia_kg_m2"),
        ("triangle inequality", edited("[0.0, 0.0, 200.0]", "[0.0, 0.0, 300.0]"), "inertia_kg_m2"),
        (
            "body maneuver without attitude",
            leo.replace("axes = \"rtn\"", "axes = \"body\""),
            "maneuvers[0].axes",
        ),
        ("body burn without attitude", format!("{leo}\n{burn}"), "burns[0].axes"),
        (
            "body burn with covariance",
            edited(ATTITUDE, &format!("{covariance}\n{ATTITUDE}")),
            "burns[0].axes",
        ),
    ];
    for (case, text, key) in cases {
        let Err(ScenarioError::Invalid { key: got, .. }) = parse(&text, Format::Toml) else {
            panic!("{case}: not refused as invalid");
        };
        assert_eq!(got, format!("spacecraft[0].{key}"), "{case}");
    }
}

#[test]
fn body_axes_load_for_a_maneuver_and_a_burn() {
    let events = load_text(TUMBLE).plan.schedule;
    let axes: Vec<Axes> = events
        .events()
        .iter()
        .map(|e| match e {
            Event::Maneuver(_, m) => m.axes,
            Event::Burn(_, b) => b.thrust.axes,
            Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => {
                unreachable!("the scenario has none")
            }
        })
        .collect();
    assert_eq!(axes, [Axes::Body; 2]);
}

#[test]
fn the_tumble_scenario_runs_to_a_different_attitude() {
    let s =
        load(Path::new(&format!("{}/../../scenarios/leo-tumble.toml", env!("CARGO_MANIFEST_DIR"))))
            .unwrap();
    let mut run = Run::new(s.plan, &s.forces, &[], &[]).unwrap();
    let attitudes: Vec<_> =
        std::iter::from_fn(|| run.next_sample().unwrap().map(|w| w.spacecraft[0].attitude))
            .collect();
    assert_eq!(attitudes.len(), 361);
    assert_ne!(attitudes[0], attitudes[360]);
    assert!(attitudes[360].is_some());
}
