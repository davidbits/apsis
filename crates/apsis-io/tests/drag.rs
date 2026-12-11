//! Drag in the scenario file against ADR 0027: the parsed force and spacecraft, the digest term, the run against
//! forces built by hand, and one edit per refusal.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::atmosphere::{Drag, DragArea, Exponential};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, ThirdBody};
use apsis_io::dataset::{locate, manifest};
use apsis_io::scenario::{AtmosphereModel, ForceTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::{Plan, Run};
use apsis_sim::world::WorldState;
use std::sync::Arc;

const DRAG: &str = "{ drag = { model = \"exponential\" } }";
const KEYS: &str = "drag_coefficient = 2.2\ndrag_area_m2 = 10.0";
const KERNELS: &str = "kernels = [\"de440s\", \"earth_bpc\"]";
const POINT_MASS: &str = "[\"point_mass\"]";
// ADR 0025: EGM2008's own GM, m^3/s^2, and reference radius, m, from its header.
const EGM_GM: f64 = 3.986004415e14;
const EGM_RADIUS: f64 = 6378136.3;
// Earth and Moon GM of gm_de440, m^3/s^2, as pinned in tests/gravity.rs and tests/scenario.rs.
const EARTH_GM: &str = "398600435507022.7";
const MOON_GM: &str = "4902800118457.55";
const HEAD: &str = r#"schema = 2
epoch_utc = "2025-06-01T12:00:00Z"
duration_s = 21600.0
output_step_s = 600.0
frame_orientation = 1
central_body = { naif_id = 399 }
ephemeris = { kernels = ["de440s", "earth_bpc"], gm = "gm_de440", pck = "pck00011" }
integrator.dop853 = { rtol = 1e-10, atol = 1e-10, max_steps = 100_000 }
"#;
const BURN: &str = "burns = [{ start_utc = \"2025-06-01T13:00:00Z\", duration_s = 600.0, axes = \"rtn\", \
                    thrust_n = [0.0, 200.0, 0.0], isp_s = 300.0 }]";
const JSON: &str = r#"{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":21600.0,"output_step_s":600.0,
  "frame_orientation":1,"central_body":{"naif_id":399},"forces":["point_mass",{"gravity_field":{"degree":70}},
  {"drag":{"model":"exponential"}}],"ephemeris":{"kernels":["de440s","earth_bpc"],"gm":"gm_de440","pck":"pck00011"},
  "integrator":{"dop853":{"rtol":1e-10,"atol":1e-10,"max_steps":100000}},"spacecraft":[{"name":"a",
  "dry_mass_kg":500.0,"propellant_mass_kg":100.0,"drag_coefficient":2.2,"drag_area_m2":10.0,
  "initial_state":{"cartesian":{"position_m":[6678137.0,0.0,0.0],"velocity_m_s":[0.0,7726.0,0.0]}}}]}"#;

/// A spacecraft table: a 300 km circle, 500 kg dry and 100 kg of propellant, then `extra` keys.
fn craft(name: &str, extra: &str) -> String {
    format!(
        "[[spacecraft]]\nname = \"{name}\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 100.0\n\
         initial_state.keplerian = {{ semi_major_axis_m = 6678137.0, eccentricity = 0.0, inclination_deg = 51.6, \
         raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }}\n{extra}\n"
    )
}

fn text(forces: &str, crafts: &[String]) -> String {
    format!("{HEAD}forces = {forces}\n{}", crafts.concat())
}

/// One spacecraft with the keys of the ADR's example, `forces` as given.
fn one(forces: &str) -> String {
    text(forces, &[craft("a", KEYS)])
}

fn replaced(text: &str, from: &str, to: &str) -> String {
    assert!(text.contains(from), "fixture lacks `{from}`");
    text.replacen(from, to, 1)
}

/// `text` without its ephemeris table, the central body giving its own GM: no dataset is read.
fn plain(text: &str) -> String {
    let text = replaced(text, HEAD.lines().nth(6).expect("line"), "");
    replaced(&text, "naif_id = 399 }", "naif_id = 399, mu_m3_s2 = 3.986004418e14 }")
}

fn with_drag(extra: &str) -> String {
    text(&format!("[\"point_mass\", {DRAG}]"), &[craft("a", extra)])
}

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn refused(text: &str) -> ScenarioError {
    parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}"))
}

/// The text must be refused as `Invalid` with exactly `key`.
fn refused_at(text: &str, key: &str) {
    let ScenarioError::Invalid { key: got, .. } = refused(text) else {
        panic!("not Invalid\n{text}")
    };
    assert_eq!(got, key, "{text}");
}

fn ephemeris() -> Arc<Ephemeris> {
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let [spk, bpc, gm, pck] = ["de440s", "earth_bpc", "gm_de440", "pck00011"].map(path);
    Arc::new(Ephemeris::load(&[spk.as_path(), bpc.as_path()], &gm, &pck).expect("kernels load"))
}

fn drags(s: &Scenario) -> Vec<Option<DragArea>> {
    s.plan.world.config().iter().map(|c| c.drag).collect()
}

/// `plan` run with `PointMass` and a `Drag` of each of `areas` (Cd 2.2) per spacecraft, built by hand.
fn by_hand(plan: &Plan, areas: &[f64]) -> Vec<WorldState> {
    let e = ephemeris();
    let craft = |&area| -> Vec<Box<dyn ForceModel>> {
        let drag = Drag::new(Arc::new(Exponential), e.clone(), DragArea { coefficient: 2.2, area });
        vec![Box::new(PointMass { mu: e.gm(399).expect("gm") }), Box::new(drag)]
    };
    let forces: Vec<_> = areas.iter().map(craft).collect();
    samples(plan, &forces)
}

fn samples(plan: &Plan, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<WorldState> {
    let mut run = Run::new(plan.clone(), forces, &[], &[]).expect("run starts");
    std::iter::from_fn(|| run.next_sample().expect("steps").cloned()).collect()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, egm2008"]
fn the_adr_example_parses_in_toml_and_json_to_the_expected_physics_and_spacecraft() {
    let toml =
        ok(&one(&format!("[\"point_mass\", {{ gravity_field = {{ degree = 70 }} }}, {DRAG}]")));
    let mu = ephemeris().gm(399).unwrap();
    let forces = vec![
        ForceTerm::PointMass { mu },
        ForceTerm::GravityField { degree: 70, order: 70, gm: EGM_GM, radius: EGM_RADIUS },
        ForceTerm::Drag { model: AtmosphereModel::Exponential, activity: None },
    ];
    assert_eq!(toml.physics.forces, [forces]);
    assert_eq!(toml.forces.iter().map(Vec::len).collect::<Vec<_>>(), [3]);
    // Drag reads no dataset: the four kernels, then the field's.
    let names = ["de440s", "earth_bpc", "gm_de440", "pck00011", "egm2008"];
    assert_eq!(toml.physics.datasets, names.map(|n| manifest()[n].sha256.clone()));
    assert_eq!(drags(&toml), [Some(DragArea { coefficient: 2.2, area: 10.0 })]);
    let json = parse(JSON, Format::Json).unwrap();
    assert_eq!(json.physics, toml.physics);
    assert_eq!(json.plan.world.config(), toml.plan.world.config());
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn drag_keeps_its_place_in_the_list_needs_no_point_mass_and_pins_its_serialised_term() {
    let s = ok(&one(&format!("[\"point_mass\", {DRAG}, {{ third_body = 301 }}]")));
    let want = format!(
        r#"[[{{"PointMass":{{"mu":{EARTH_GM}}}}},{{"Drag":{{"model":"exponential","activity":null}}}},{{"ThirdBody":{{"body":301,"gm":{MOON_GM}}}}}]]"#
    );
    assert_eq!(serde_json::to_string(&s.physics.forces).unwrap(), want);
    let mu = ephemeris().gm(399).unwrap();
    let first = ok(&one(&format!("[{DRAG}, \"point_mass\"]")));
    assert_eq!(
        first.physics.forces,
        [[
            ForceTerm::Drag { model: AtmosphereModel::Exponential, activity: None },
            ForceTerm::PointMass { mu }
        ]]
    );
    let alone = ok(&one(&format!("[{DRAG}]")));
    assert_eq!(
        alone.physics.forces,
        [[ForceTerm::Drag { model: AtmosphereModel::Exponential, activity: None }]]
    );
    assert_eq!(alone.forces.iter().map(Vec::len).collect::<Vec<_>>(), [1]);
}

#[test]
fn without_a_drag_force_the_spacecraft_have_none_and_the_physics_is_unchanged() {
    let s = ok(include_str!("../../../scenarios/leo-24h.toml"));
    assert_eq!(drags(&s), [None]);
    let text = serde_json::to_string(&s.physics).unwrap();
    // As pinned in tests/scenario.rs.
    assert_eq!(
        text,
        r#"{"forces":[[{"PointMass":{"mu":398600441800000.0}}]],"datasets":[],"detectors":[],"bodies":[]}"#
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_scenario_with_forces_but_no_drag_has_no_drag_on_any_spacecraft() {
    let s = ok(&text(POINT_MASS, &[craft("a", ""), craft("b", "")]));
    assert_eq!(drags(&s), [None, None]);
    assert_eq!(s.physics.forces.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn each_spacecraft_gets_its_own_area_from_its_own_keys() {
    let keys = |area: f64| format!("drag_coefficient = 2.2\ndrag_area_m2 = {area}");
    let s = ok(&text(
        &format!("[\"point_mass\", {DRAG}]"),
        &[craft("a", &keys(2.0)), craft("b", &keys(20.5))],
    ));
    let want = |area| Some(DragArea { coefficient: 2.2, area });
    assert_eq!(drags(&s), [want(2.0), want(20.5)]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn bad_missing_or_unexpected_spacecraft_keys_are_refused_at_their_key() {
    let coefficient = ("drag_coefficient", "drag_area_m2 = 10.0");
    let area = ("drag_area_m2", "drag_coefficient = 2.2");
    for (key, other) in [coefficient, area] {
        for value in ["0.0", "-1.0", "nan", "inf", "-inf"] {
            let given = format!("{key} = {value}\n{other}");
            refused_at(&with_drag(&given), &format!("spacecraft[0].{key}"));
        }
        // Missing, and the other key alone given.
        refused_at(&with_drag(other), &format!("spacecraft[0].{key}"));
    }
    let both = "drag_coefficient = 0.0\ndrag_area_m2 = 0.0";
    refused_at(&with_drag(both), "spacecraft[0].drag_coefficient");
    refused_at(&with_drag("drag_area_m2 = 0.0"), "spacecraft[0].drag_coefficient");
    refused_at(&with_drag(""), "spacecraft[0].drag_coefficient");
    let forces = format!("[\"point_mass\", {DRAG}]");
    for (second, key) in
        [("", "drag_coefficient"), (coefficient.1, "drag_coefficient"), (area.1, "drag_area_m2")]
    {
        refused_at(
            &text(&forces, &[craft("a", KEYS), craft("b", second)]),
            &format!("spacecraft[1].{key}"),
        );
    }
}

#[test]
fn keys_given_without_a_drag_force_are_refused_at_the_first_given() {
    let cases = [
        (KEYS, "drag_coefficient"),
        ("drag_coefficient = 2.2", "drag_coefficient"),
        ("drag_area_m2 = 10.0", "drag_area_m2"),
        ("drag_area_m2 = 0.0", "drag_area_m2"),
        ("drag_coefficient = nan", "drag_coefficient"),
    ];
    for (extra, key) in cases {
        refused_at(
            &plain(&text(POINT_MASS, &[craft("a", extra)])),
            &format!("spacecraft[0].{key}"),
        );
        let two = plain(&text(POINT_MASS, &[craft("a", ""), craft("b", extra)]));
        refused_at(&two, &format!("spacecraft[1].{key}"));
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_second_drag_is_refused_at_its_own_index() {
    refused_at(&one(&format!("[\"point_mass\", {DRAG}, {DRAG}]")), "forces[2]");
    refused_at(&one(&format!("[{DRAG}, {DRAG}]")), "forces[1]");
}

#[test]
fn drag_without_an_ephemeris_table_is_refused_at_its_forces_key() {
    refused_at(&plain(&one(&format!("[\"point_mass\", {DRAG}]"))), "forces[1]");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn drag_is_refused_for_another_centre_or_without_the_earth_orientation_at_start_or_end() {
    let drag = one(&format!("[\"point_mass\", {DRAG}]"));
    let moon = replaced(&drag, "naif_id = 399", "naif_id = 301");
    let no_bpc = replaced(&drag, KERNELS, "kernels = [\"de440s\"]");
    // earth_bpc covers 1962-01-20 to 2126-11-03 (ADR 0023); de440s reaches 1849 and 2150.
    let late = replaced(&drag, "duration_s = 21600.0", "duration_s = 3.7e9");
    let early =
        replaced(&replaced(&drag, "2025-06-01T12:00", "1962-01-19T23:00"), "21600.0", "7200.0");
    for text in [moon, no_bpc, late, early] {
        refused_at(&text, "forces[1]");
    }
}

#[test]
fn an_unknown_model_or_key_or_a_missing_model_is_the_formats_error_naming_it() {
    for (entry, name) in [
        ("{ drag = { model = \"nrlmsise\" } }", "nrlmsise"),
        ("{ drag = { model = \"exponential\", colour = 1 } }", "colour"),
        ("{ drag = {} }", "model"),
    ] {
        let ScenarioError::Toml(e) = refused(&one(&format!("[\"point_mass\", {entry}]"))) else {
            panic!("not a TOML error: {entry}")
        };
        assert!(e.to_string().contains(name), "{e}");
    }
    let json = replaced(JSON, "\"exponential\"", "\"nrlmsise\"");
    let Err(ScenarioError::Json(e)) = parse(&json, Format::Json) else {
        panic!("not a JSON error")
    };
    assert!(e.to_string().contains("nrlmsise"), "{e}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn two_spacecraft_differing_in_area_run_as_the_hand_built_forces_and_the_larger_area_ends_lower() {
    let forces = format!("[\"point_mass\", {DRAG}]");
    let keys = |area: f64| format!("drag_coefficient = 2.2\ndrag_area_m2 = {area}");
    let s = ok(&text(&forces, &[craft("small", &keys(2.0)), craft("large", &keys(20.0))]));
    let run = samples(&s.plan, &s.forces);
    assert!(run.len() >= 36, "{} samples", run.len());
    assert_eq!(run, by_hand(&s.plan, &[2.0, 20.0]));
    // At 300 km rho is about 2e-11 kg/m^3 (Vallado Table 8-4): over 4 revolutions the semi-major axis falls by
    // about 0.15 km (2 m^2) and 1.5 km (20 m^2), so the radii differ by over 500 m and the spacecraft by more than that.
    let [small, large] = run.last().unwrap().spacecraft[..] else { panic!("two spacecraft") };
    assert!(large.orbit.position.norm() < small.orbit.position.norm() - 500.0);
    assert!((large.orbit.position - small.orbit.position).norm() > 500.0);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn drag_across_a_finite_burn_uses_the_falling_mass_and_equals_the_hand_built_run() {
    let s =
        ok(&text(&format!("[\"point_mass\", {DRAG}]"), &[craft("a", &format!("{KEYS}\n{BURN}"))]));
    let run = samples(&s.plan, &s.forces);
    assert!(run.len() >= 36, "{} samples", run.len());
    assert_eq!(run, by_hand(&s.plan, &[10.0]));
    // 200 N at isp 300 s burns 200 / (9.80665 * 300) * 600 = 40.8 kg of the 100 kg.
    let propellant = run.last().unwrap().spacecraft[0].propellant_mass;
    assert!((59.0..60.0).contains(&propellant), "{propellant}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn drag_keeps_its_place_in_the_force_list_of_the_run() {
    let forces = format!("[{DRAG}, {{ third_body = 301 }}, \"point_mass\"]");
    let s = ok(&text(&forces, &[craft("a", KEYS)]));
    let e = ephemeris();
    let area = DragArea { coefficient: 2.2, area: 10.0 };
    let by_order = |drag_at: usize| {
        let mut list: Vec<Box<dyn ForceModel>> = vec![
            Box::new(ThirdBody::new(e.clone(), 301).expect("moon")),
            Box::new(PointMass { mu: e.gm(399).expect("gm") }),
        ];
        list.insert(drag_at, Box::new(Drag::new(Arc::new(Exponential), e.clone(), area)));
        samples(&s.plan, &[list])
    };
    let run = samples(&s.plan, &s.forces);
    assert!(run.len() >= 36, "{} samples", run.len());
    assert_eq!(run, by_order(0));
    // Drag and the Moon (2e-5 and 6e-8 m/s^2) are summed before the point mass (9 m/s^2): their sum rounds on
    // a finer grid than adding each to the point mass, so the order shows in the bits (447 of 1000 states).
    // Drag after the point mass, as in a list [point_mass, drag, ..], would not: all share one binade.
    assert_ne!(run, by_order(2));
}
