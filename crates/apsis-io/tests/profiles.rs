//! Fidelity profiles against ADR 0031: the reference is the same physics written out (a profile equals the
//! top-level pair), the digest ignores names and order, and one edit per refusal.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::atmosphere::DragArea;
use apsis_core::propagator::{Integrator, Method};
use apsis_io::dataset::manifest;
use apsis_io::scenario::{ForceTerm, Format, Scenario, ScenarioError, load, parse};
use apsis_sim::run::Run;
use apsis_sim::snapshot;
use apsis_sim::world::WorldState;
use serde_json::{Value, json};
use std::{fs, path::PathBuf, slice::from_ref};

const SCENARIOS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios");
const ADR: &str = include_str!("../../../docs/adr/0031-fidelity-profiles.md");
const POINT: &str = "[\"point_mass\"]";
const DRAG: &str = "{ drag = { model = \"exponential\" } }";
const KEYS: &str = "drag_coefficient = 2.2\ndrag_area_m2 = 10.0";
const DOP: &str = "dop853 = { rtol = 1e-10, atol = 1e-10, max_steps = 100_000 }";
const DOPRI: &str = "dopri5 = { rtol = 1e-8, atol = 1e-6, max_steps = 100_000 }";
const RK4: &str = "rk4 = { step_s = 30.0 }";

fn head(data: bool) -> String {
    let (centre, ephemeris) = if data {
        (
            "{ naif_id = 399 }",
            "ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }\n",
        )
    } else {
        ("{ naif_id = 399, mu_m3_s2 = 3.986004418e14 }", "")
    };
    format!(
        "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 21600.0\noutput_step_s = 600.0\n\
         frame_orientation = 1\ncentral_body = {centre}\n{ephemeris}"
    )
}

/// Spacecraft `i`: a 300 km circle, then the `extra` lines.
fn craft(i: usize, extra: &str) -> String {
    format!(
        "[[spacecraft]]\nname = \"s{i}\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 0.0\n\
         initial_state.keplerian = {{ semi_major_axis_m = 6678137.0, eccentricity = 0.0, inclination_deg = 51.6, \
         raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }}\n{extra}\n"
    )
}

fn profile(name: &str, forces: &str, integrator: &str) -> String {
    format!("{{ name = \"{name}\", forces = {forces}, integrator.{integrator} }}")
}

/// A file with the top-level pair `(forces, integrator)`, the `profiles` and one spacecraft per `extra`.
fn file(
    data: bool,
    (forces, integrator): (&str, &str),
    profiles: &[String],
    extras: &[&str],
) -> String {
    let profiles = if profiles.is_empty() {
        String::new()
    } else {
        format!("profiles = [{}]\n", profiles.join(","))
    };
    let crafts: String = extras.iter().enumerate().map(|(i, e)| craft(i, e)).collect();
    format!("{}forces = {forces}\nintegrator.{integrator}\n{profiles}{crafts}", head(data))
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

fn samples(s: &Scenario) -> Vec<WorldState> {
    let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors).expect("run starts");
    let mut out = vec![];
    while let Some(world) = run.next_sample().expect("steps") {
        out.push(world.clone());
    }
    out
}

/// The snapshot's digest of the plan and physics.
fn digest(s: &Scenario) -> Vec<u8> {
    let run = Run::new(s.plan.clone(), &s.forces, &s.detectors).expect("run starts");
    let mut bytes = vec![];
    snapshot::write(&mut bytes, &s.plan, &s.physics, &run.checkpoint()).expect("writes");
    bytes[10..42].to_vec()
}

fn same_plan(a: &Scenario, b: &Scenario) {
    assert_eq!(a.physics, b.physics);
    assert_eq!(digest(a), digest(b));
}

/// The shipped scenarios that name an ephemeris (`data`) or not, as JSON values.
fn shipped(data: bool) -> Vec<(PathBuf, Value)> {
    let mut out = vec![];
    for path in fs::read_dir(SCENARIOS).expect("lists").map(|e| e.expect("entry").path()) {
        let text = fs::read_to_string(&path).expect("reads");
        let value: Value = match path.extension().and_then(|e| e.to_str()) {
            Some("toml") => toml::from_str(&text).expect("toml"),
            Some("json") => serde_json::from_str(&text).expect("json"),
            _ => continue,
        };
        if value.get("ephemeris").is_some() == data {
            out.push((path, value));
        }
    }
    out
}

/// Each scenario against its copy with the top-level pair repeated as the profile `p` of every spacecraft
/// that names none, run bit for bit.
fn copies_equal(data: bool) {
    for (path, mut value) in shipped(data) {
        let pair =
            json!({ "name": "p", "forces": value["forces"], "integrator": value["integrator"] });
        let profiles = value.as_object_mut().expect("table").entry("profiles").or_insert(json!([]));
        profiles.as_array_mut().expect("array").push(pair);
        for s in value["spacecraft"].as_array_mut().expect("array") {
            s.as_object_mut().expect("table").entry("profile").or_insert(json!("p"));
        }
        let (plain, copy) =
            (load(&path).expect("loads"), parse(&value.to_string(), Format::Json).expect("copy"));
        same_plan(&plain, &copy);
        assert_eq!(samples(&plain), samples(&copy), "{}", path.display());
    }
}

#[test]
fn a_dataset_free_scenario_equals_its_copy_with_the_top_level_pair_as_a_profile() {
    copies_equal(false);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, egm2008"]
fn every_other_shipped_scenario_equals_its_copy_with_the_top_level_pair_as_a_profile() {
    copies_equal(true);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, egm2008"]
fn each_spacecraft_of_a_mixed_file_equals_its_profile_alone_bit_for_bit() {
    let precise = "dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }";
    let cases = [
        (POINT.to_owned(), DOP, ""),
        ("[\"point_mass\", { third_body = 301 }]".to_owned(), DOPRI, "profile = \"cheap\""),
        (
            format!("[\"point_mass\", {{ third_body = 10 }}, {DRAG}]"),
            precise,
            "profile = \"precise\"\n",
        ),
    ];
    let profiles = [profile("cheap", &cases[1].0, DOPRI), profile("precise", &cases[2].0, precise)];
    let extras = [cases[0].2, cases[1].2, &format!("{}{KEYS}", cases[2].2)];
    let mixed = ok(&file(true, (POINT, DOP), &profiles, &extras));
    let together = samples(&mixed);
    assert_eq!(mixed.physics.forces.iter().map(Vec::len).collect::<Vec<_>>(), [1, 2, 3]);
    for (i, (forces, integrator, _)) in cases.iter().enumerate() {
        let keys = if i == 2 { KEYS } else { "" };
        let alone = ok(&file(true, (forces, integrator), &[], &[keys]));
        assert_eq!(
            mixed.plan.world.config()[i].integrator,
            alone.plan.world.config()[0].integrator,
            "{i}"
        );
        let (own, mine) = (samples(&alone), together.iter().map(|w| &w.spacecraft[i]));
        assert!(own.iter().map(|w| &w.spacecraft[0]).eq(mine), "spacecraft {i}");
    }
}

#[test]
fn profile_names_and_their_order_are_not_in_the_physics_or_the_digest() {
    let (a, b) = (profile("a", "[\"point_mass\"]", RK4), profile("b", "[\"point_mass\"]", DOPRI));
    let base = ok(&file(
        false,
        (POINT, DOP),
        &[a.clone(), b.clone()],
        &["profile = \"a\"", "profile = \"b\""],
    ));
    let renamed = [a.replace("\"a\"", "\"x-1\""), b.replace("\"b\"", "\"y_2\"")];
    let extras = ["profile = \"x-1\"", "profile = \"y_2\""];
    same_plan(&base, &ok(&file(false, (POINT, DOP), &renamed, &extras)));
    same_plan(
        &base,
        &ok(&file(false, (POINT, DOP), &[b, a], &["profile = \"a\"", "profile = \"b\""])),
    );
    let swapped = ok(&file(false, (POINT, DOP), &renamed, &[extras[1], extras[0]]));
    assert_ne!(digest(&base), digest(&swapped), "the integrator of each spacecraft is digested");
}

#[test]
fn the_toml_and_json_forms_parse_to_equal_scenarios() {
    let profiles = [profile("a", "[\"point_mass\"]", RK4)];
    let text = file(false, (POINT, DOP), &profiles, &["", "profile = \"a\""]);
    let value: Value = toml::from_str(&text).expect("toml");
    let (toml, json) = (ok(&text), parse(&value.to_string(), Format::Json).expect("json"));
    same_plan(&toml, &json);
    assert_eq!(toml.plan.world.config(), json.plan.world.config());
    assert_ne!(toml.plan.world.config()[0].integrator, toml.plan.world.config()[1].integrator);
}
