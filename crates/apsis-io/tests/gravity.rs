//! The gravity field in the scenario file against ADR 0025: the parsed forces, the digest terms, the run
//! against forces built by hand, and one edit per refusal.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::gravity::{GravityField, Harmonics};
use apsis_io::dataset::{locate, manifest};
use apsis_io::scenario::{ForceTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::Run;
use apsis_sim::world::WorldState;
use std::{fs::File, io::BufReader, sync::Arc};

const LEO: &str = include_str!("../../../scenarios/leo-24h.toml");
const GEO: &str = include_str!("../../../scenarios/geo-pair.toml");
const CENTRE: &str = "central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }";
const KERNELS: &str = "kernels = [\"de440s\", \"earth_bpc\"]";
const EPHEMERIS: &str = "ephemeris = { KERNELS, gm = \"gm_de440\", pck = \"pck00011\" }";
const FIELD: &str = "{ gravity_field = { degree = 70, order = 70 } }";
// ADR 0025: EGM2008's own GM, m^3/s^2, and reference radius, m, from its header.
const EGM_GM: f64 = 3.986004415e14;
const EGM_RADIUS: f64 = 6378136.3;
// The forces and datasets of geo-pair.toml as pinned in tests/scenario.rs: a scenario without a field is unchanged.
const GEO_PHYSICS: &str = concat!(
    r#"{"forces":[{"PointMass":{"mu":398600435507022.7}},{"ThirdBody":{"body":10,"gm":1.3271244004127942e+20}},"#,
    r#"{"ThirdBody":{"body":301,"gm":4902800118457.55}}],"datasets":["#,
    r#""c1c7feeab882263fc493a9d5a5b2ddd71b54826cdf65d8d17a76126b260a49f2","#,
    r#""924ddf4fb9ead9fe8a1aa55780bcabde40b09d00065d58226e24b68d8092f140","#,
    r#""3dff7b1dbeceaa01f25467767d3fa25816051c85d162d1edf04acb310ee28bb1"],"detectors":[]}"#
);

fn replaced(text: &str, from: &str, to: &str) -> String {
    assert!(text.contains(from), "fixture lacks `{from}`");
    text.replacen(from, to, 1)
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

/// `LEO` on the ephemeris with Earth orientation, `forces` as given, then `edits`.
fn leo(forces: &str, edits: &[(&str, &str)]) -> String {
    let head =
        format!("central_body = {{ naif_id = 399 }}\n{}", EPHEMERIS.replace("KERNELS", KERNELS));
    let text = replaced(
        &replaced(LEO, CENTRE, &head),
        "forces = [\"point_mass\"]",
        &format!("forces = {forces}"),
    );
    edits.iter().fold(text, |t, (from, to)| replaced(&t, from, to))
}

fn field(degree: usize, order: usize) -> String {
    format!("[\"point_mass\", {{ gravity_field = {{ degree = {degree}, order = {order} }} }}]")
}

/// One hour from the LEO fixture, with its burn moved inside the run: 61 samples.
fn short(forces: &str) -> String {
    leo(forces, &[("duration_s = 86400.0", "duration_s = 3600.0"), ("T18:00", "T12:10")])
}

fn physics_text(text: &str) -> String {
    serde_json::to_string(&ok(text).physics).expect("serialises")
}

fn ephemeris() -> Arc<Ephemeris> {
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let [spk, bpc, gm, pck] = ["de440s", "earth_bpc", "gm_de440", "pck00011"].map(path);
    Arc::new(Ephemeris::load(&[spk.as_path(), bpc.as_path()], &gm, &pck).expect("kernels load"))
}

fn samples(s: &Scenario, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<WorldState> {
    let mut run = Run::new(s.plan.clone(), forces, &[]).expect("run starts");
    let mut samples = vec![];
    while let Some(world) = run.next_sample().expect("steps") {
        samples.push(world.clone());
    }
    samples
}

/// The scenario's plan run with `PointMass` and, from `degree` and `order`, `GravityField`, built by hand.
fn by_hand(s: &Scenario, field: Option<(usize, usize)>) -> Vec<WorldState> {
    let e = ephemeris();
    let mut forces: Vec<Box<dyn ForceModel>> =
        vec![Box::new(PointMass { mu: e.gm(399).expect("gm") })];
    if let Some((degree, order)) = field {
        let file = BufReader::new(File::open(locate("egm2008").expect("cached")).expect("opens"));
        let harmonics = Arc::new(Harmonics::read_gfc(file, degree, order).expect("reads"));
        forces.push(Box::new(GravityField::new(harmonics, e, 3000)));
    }
    samples(s, &[forces])
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn the_adr_line_parses_to_point_mass_and_the_field_and_omitted_order_is_the_degree() {
    let text = leo(&field(2, 0), &[]);
    let toml = ok(&text);
    let mu = ephemeris().gm(399).unwrap();
    let want = |degree, order| {
        vec![
            ForceTerm::PointMass { mu },
            ForceTerm::GravityField { degree, order, gm: EGM_GM, radius: EGM_RADIUS },
        ]
    };
    assert_eq!(toml.physics.forces, want(2, 0));
    assert_eq!(toml.forces.iter().map(Vec::len).collect::<Vec<_>>(), [2]);
    let omitted = ok(&leo("[\"point_mass\", { gravity_field = { degree = 4 } }]", &[]));
    assert_eq!(omitted.physics.forces, want(4, 4));
    assert_eq!(omitted.physics, ok(&leo(&field(4, 4), &[])).physics);
    let json = r#"{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":60.0,"output_step_s":10.0,
      "frame_orientation":1,"central_body":{"naif_id":399},"forces":["point_mass",{"gravity_field":{"degree":2,"order":0}}],
      "ephemeris":{"kernels":["de440s","earth_bpc"],"gm":"gm_de440","pck":"pck00011"},
      "integrator":{"dop853":{"rtol":1e-12,"atol":1e-12,"max_steps":1000}},"spacecraft":[{"name":"s",
      "dry_mass_kg":1.0,"propellant_mass_kg":0.0,"initial_state":{"cartesian":{"position_m":[7000000.0,0.0,0.0],
      "velocity_m_s":[0.0,7500.0,0.0]}}}]}"#;
    let json = parse(json, Format::Json).unwrap();
    assert_eq!(json.physics.forces, want(2, 0));
    assert_eq!(json.physics, toml.physics);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn the_field_dataset_hash_comes_last_and_without_a_field_the_geo_text_is_unchanged() {
    let manifest = manifest();
    let sha = |name: &str| manifest[name].sha256.clone();
    let names = ["de440s", "earth_bpc", "gm_de440", "pck00011", "egm2008"];
    assert_eq!(ok(&leo(&field(2, 0), &[])).physics.datasets, names.map(sha));
    assert_eq!(
        ok(&leo("[\"point_mass\"]", &[])).physics.datasets,
        names[..4].iter().map(|n| sha(n)).collect::<Vec<_>>()
    );
    assert_eq!(physics_text(GEO), GEO_PHYSICS);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn the_run_equals_the_library_run_with_forces_built_by_hand_bit_for_bit() {
    let point_mass = by_hand(&ok(&short("[\"point_mass\"]")), None);
    for (degree, order) in [(2, 0), (8, 8)] {
        let s = ok(&short(&field(degree, order)));
        let run = samples(&s, &s.forces);
        assert!(run.len() >= 20, "{} samples", run.len());
        assert_eq!(run, by_hand(&s, Some((degree, order))), "{degree} x {order}");
        // J2 alone moves a LEO spacecraft by kilometres in an hour: the field is applied.
        let end = |w: &[WorldState]| w.last().unwrap().spacecraft[0].orbit.position;
        assert!((end(&run) - end(&point_mass)).norm() > 1.0, "{degree} x {order}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn scenarios_differing_only_in_degree_or_in_order_have_different_physics_text() {
    let [base, degree, order] =
        [(4, 4), (5, 4), (4, 3)].map(|(d, o)| physics_text(&leo(&field(d, o), &[])));
    assert_ne!(base, degree);
    assert_ne!(base, order);
    assert_ne!(degree, order);
}

#[test]
fn a_field_without_an_ephemeris_table_is_refused_at_its_forces_key() {
    refused_at(
        &replaced(LEO, "forces = [\"point_mass\"]", &format!("forces = {}", field(70, 70))),
        "forces[1]",
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn the_field_is_refused_without_point_mass_for_another_centre_or_without_earth_orientation() {
    refused_at(&leo(&format!("[{FIELD}]"), &[]), "forces[0]");
    refused_at(&leo(&field(70, 70), &[("naif_id = 399", "naif_id = 301")]), "forces[1]");
    // Without `earth_bpc`, and with a run ending after its coverage (to 2126-11-03; de440s reaches 2150).
    let no_bpc = leo(&field(70, 70), &[(KERNELS, "kernels = [\"de440s\"]")]);
    let past = leo(&field(70, 70), &[("duration_s = 86400.0", "duration_s = 3.7e9")]);
    for text in [no_bpc, past] {
        match refused(&text) {
            ScenarioError::Invalid { key, .. } => assert_eq!(key, "forces[1]", "{text}"),
            ScenarioError::Ephemeris(_) => {}
            other => panic!("{other:?}\n{text}"),
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn bad_degree_order_and_repeats_are_refused_at_their_keys() {
    refused_at(&leo(&field(1, 0), &[]), "forces[1].gravity_field.degree");
    refused_at(&leo(&field(2, 3), &[]), "forces[1].gravity_field.order");
    refused_at(&leo(&field(2191, 0), &[]), "forces[1].gravity_field.degree");
    ok(&leo(&field(2, 2), &[]));
    let twice = format!("[\"point_mass\", {FIELD}, {FIELD}]");
    let ScenarioError::Invalid { key, .. } = refused(&leo(&twice, &[])) else {
        panic!("not Invalid")
    };
    // The ADR does not say which of the two entries carries the error.
    assert!(["forces[1]", "forces[2]"].contains(&key.as_str()), "{key}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, egm2008"]
fn an_unknown_key_inside_gravity_field_is_refused_naming_it() {
    let forces = "[\"point_mass\", { gravity_field = { degree = 2, order = 0, colour = 1 } }]";
    match refused(&leo(forces, &[])) {
        ScenarioError::Invalid { key, .. } => assert_eq!(key, "forces[1].gravity_field.colour"),
        ScenarioError::Toml(e) => assert!(e.to_string().contains("colour"), "{e}"),
        other => panic!("{other:?}"),
    }
}
