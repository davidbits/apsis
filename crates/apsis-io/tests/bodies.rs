//! Minor bodies in the scenario file against ADR 0032: user kernels by path and hash, `ephemeris.bodies`,
//! the refusals at their keys, and the digest of bytes rather than paths.
//!
//! The three few-kB SPKs of `apsis-core` hold body 2999001 about the Sun: type 13 in J2000 (ET 0 to 7000 s),
//! type 8 in ECLIPJ2000 and type 15, the last two of which `Ephemeris::load` refuses. Tests that read datasets
//! are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::ephemeris::{Body, Ephemeris};
use apsis_core::force::{ForceModel, PointMass, ThirdBody};
use apsis_io::dataset::{locate, manifest, sha256};
use apsis_io::scenario::{Format, Scenario, ScenarioError, load, parse};
use apsis_sim::run::Run;
use apsis_sim::world::WorldState;
use std::{fs, path::Path, path::PathBuf, sync::Arc};

const DATA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../apsis-core/tests/data");
// SHA-256 of the SPKs, from the header of minor_bodies_reference.py.
const TYPE13: &str = "1a0d7317ea40ad25b2a58d13239ce06e2d6858cca7e402d14e98a91d60e16fe7";
const ECLIPTIC: &str = "937d5ec3d36450301b5ddcc20778bbdb7a850dd8c73cc299dd3f850c558bf98b";
const TYPE15: &str = "49a5b9e354350c57d3f5706bc977d333b438a5c73f17181a22a4425b2d26d071";
const GM: f64 = 4.0e13;
const TP: &str = r#"["point_mass", { third_body = 2999001 }]"#;
const PM: &str = r#"["point_mass"]"#;

/// An Earth orbiter from ET 64 s (2000-01-01 12:00 UTC); 3000 s stays inside the type 13 file's 7000.
fn text(kernels: &str, bodies: &str, forces: &str, duration_s: f64) -> String {
    format!(
        r#"schema = 2
epoch_utc = "2000-01-01T12:00:00Z"
duration_s = {duration_s}
output_step_s = 500.0
frame_orientation = 1
central_body = {{ naif_id = 399 }}
forces = {forces}
ephemeris = {{ kernels = {kernels}, gm = "gm_de440", pck = "pck00011", bodies = {bodies} }}
integrator.dop853 = {{ rtol = 1e-12, atol = 1e-12, max_steps = 100000 }}
[[spacecraft]]
name = "orbiter"
dry_mass_kg = 100.0
propellant_mass_kg = 0.0
initial_state.keplerian = {{ semi_major_axis_m = 7.0e6, eccentricity = 0.01, inclination_deg = 60.0,
  raan_deg = 10.0, arg_periapsis_deg = 20.0, true_anomaly_deg = 30.0 }}
"#
    )
}

/// A user kernel entry; the hash is the file's, unless `sha` is given.
fn file(path: &Path, sha: Option<&str>) -> String {
    let sha = sha.map_or_else(|| sha256(path).expect("hashes"), str::to_owned);
    format!(r#"{{ path = "{}", sha256 = "{sha}" }}"#, path.display())
}

fn spk(name: &str) -> PathBuf {
    Path::new(DATA).join(format!("minor_bodies_{name}.bsp"))
}

fn kernels(extra: &[String]) -> String {
    format!("[\"de440s\", {}]", extra.join(", "))
}

fn gm_body() -> String {
    format!("[{{ naif_id = 2999001, mu_m3_s2 = {GM:e} }}]")
}

fn t13_scenario(forces: &str, bodies: &str) -> String {
    text(&kernels(&[file(&spk("type13"), None)]), bodies, forces, 3000.0)
}

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

/// The error's key and text.
fn refused(text: &str) -> (String, String) {
    let e = parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}"));
    let key = match &e {
        ScenarioError::Invalid { key, .. } | ScenarioError::Sha256 { key, .. } => key.clone(),
        ScenarioError::Segment { key, .. } => (*key).to_owned(),
        other => panic!("not a key error: {other}"),
    };
    (key, e.to_string())
}

fn samples(s: &Scenario, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<WorldState> {
    let mut run = Run::new(s.plan.clone(), forces, &[], &[]).expect("run starts");
    let mut samples = vec![];
    while let Some(world) = run.next_sample().expect("steps") {
        samples.push(world.clone());
    }
    samples
}

fn dataset_path(name: &str) -> PathBuf {
    locate(name).expect("dataset cached: run `cargo xtask fetch`")
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn mar099s_by_path_equals_mar099s_by_name_in_datasets_and_samples() {
    let forces = r#"["point_mass", { third_body = 401 }]"#;
    let mars = |kernels: &str| ok(&text(kernels, "[]", forces, 3000.0).replace("= 399", "= 499"));
    let by_name = mars(r#"["de440s", "mar099s"]"#);
    let by_path = mars(&kernels(&[file(&dataset_path("mar099s"), None)]));
    assert_eq!(by_name.physics.datasets[1], manifest()["mar099s"].sha256);
    assert_eq!(by_path.physics, by_name.physics);
    assert_eq!(samples(&by_path, &by_path.forces), samples(&by_name, &by_name.forces));
}

/// The scenario's plan run with the ephemeris of `de440s` and then `order`, forces built by hand.
fn hand_built(s: &Scenario, order: &[&Path]) -> Vec<WorldState> {
    let dataset = dataset_path("de440s");
    let spk: Vec<&Path> = [dataset.as_path()].into_iter().chain(order.iter().copied()).collect();
    let body = Body { naif_id: 2999001, gm: Some(GM), radius: None };
    let e = Ephemeris::load(&spk, &dataset_path("gm_de440"), &dataset_path("pck00011"))
        .expect("kernels load")
        .with_bodies(&[body]);
    let e = Arc::new(e);
    let forces: Vec<Box<dyn ForceModel>> = vec![
        Box::new(PointMass { mu: e.gm(399).expect("gm") }),
        Box::new(ThirdBody::new(e, 2999001).expect("has a GM")),
    ];
    samples(s, &[forces])
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn a_user_type_13_body_with_a_given_gm_runs_bit_identical_to_the_hand_built_forces() {
    let s = ok(&t13_scenario(TP, &gm_body()));
    let bodies = [Body { naif_id: 2999001, gm: Some(GM), radius: None }];
    assert_eq!(s.physics.bodies, bodies);
    assert_eq!(s.physics.datasets[1], TYPE13);
    assert_eq!(samples(&s, &s.forces), hand_built(&s, &[&spk("type13")]));
}

/// Each case `(what, scenario, key, text the message holds)` is refused at its key.
fn all_refused(cases: &[(&str, String, String, &str)]) {
    for (what, text, key, why) in cases {
        let (got, message) = refused(text);
        assert_eq!(got, *key, "{what}: {message}");
        assert!(message.contains(why), "{what}: {message}");
    }
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn a_kernel_the_loader_or_the_hash_refuses_is_refused_at_its_key() {
    let user = |name, sha: &str| text(&kernels(&[file(&spk(name), Some(sha))]), "[]", PM, 3000.0);
    let zero = "0".repeat(64);
    let missing = r#"{ path = "/nonexistent/apsis.bsp", sha256 = "00" }"#;
    let (zeroed, junk) = (format!("{TYPE13}, not {zero}"), format!("{TYPE13}, not xyz"));
    let (hash, key) = ("ephemeris.kernels[1].sha256".to_owned(), "ephemeris.kernels".to_owned());
    all_refused(&[
        ("ecliptic", user("ecliptic", ECLIPTIC), key.clone(), "SPK type 8 in frame 17"),
        ("type 15", user("type15", TYPE15), key, "SPK type 15 in frame 1"),
        ("hash", user("type13", &zero), hash.clone(), &zeroed),
        ("not hex", user("type13", "xyz"), hash, &junk),
        (
            "missing",
            text(&kernels(&[missing.into()]), "[]", PM, 3000.0),
            "ephemeris.kernels[1].path".into(),
            "",
        ),
    ]);
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn each_bodies_check_is_at_its_key() {
    let with = |bodies: &str| t13_scenario(TP, bodies);
    let twice = "[{ naif_id = 2999001, mu_m3_s2 = 4.0e13 }, { naif_id = 2999001, radius_m = 1.0 }]";
    let at = |k: &str| format!("ephemeris.bodies{k}");
    all_refused(&[
        ("repeated", with(twice), at("[1].naif_id"), ""),
        ("neither", with("[{ naif_id = 2999001 }]"), at("[0]"), ""),
        ("mu <= 0", with("[{ naif_id = 2999001, mu_m3_s2 = 0.0 }]"), at("[0].mu_m3_s2"), ""),
        ("radius nan", with("[{ naif_id = 2999001, radius_m = nan }]"), at("[0].radius_m"), ""),
        ("mu from gm", with("[{ naif_id = 10, mu_m3_s2 = 1.0 }]"), at("[0].mu_m3_s2"), ""),
        ("radius from pck", with("[{ naif_id = 399, radius_m = 1.0 }]"), at("[0].radius_m"), ""),
    ]);
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn a_third_body_without_gm_or_a_body_not_covered_over_the_run_is_refused_at_its_key() {
    let long = text(&kernels(&[file(&spk("type13"), None)]), &gm_body(), TP, 8000.0);
    let central = long.replace("naif_id = 399", "naif_id = 2999001").replace(TP, PM);
    let eclipse = r#"detectors = [{ eclipse = { name = "e", body = 2999001, shadow = "umbra" } }]"#;
    let radius = "[{ naif_id = 2999001, radius_m = 1.0e3 }]";
    let detector = long.replace(TP, PM).replace(&gm_body(), radius);
    let detector = detector.replace("[[spacecraft]]", &format!("{eclipse}\n[[spacecraft]]"));
    all_refused(&[
        ("no GM", t13_scenario(TP, "[]"), "forces[1]".into(), "has no GM"),
        ("third body gap", long, "forces[1]".into(), "is not covered"),
        ("central gap", central, "central_body.naif_id".into(), "is not covered"),
        ("eclipse gap", detector, "detectors[0].eclipse.body".into(), ""),
    ]);
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn a_third_body_with_a_hole_in_its_kernels_inside_the_run_is_refused_at_its_key() {
    let gap = |duration_s| text(&kernels(&[file(&spk("gap"), None)]), &gm_body(), TP, duration_s);
    all_refused(&[("hole", gap(30000.0), "forces[1]".into(), "is not covered by the ephemeris")]);
    ok(&gap(3000.0));
}

/// The type 13 SPK with `edit` applied, as `target/apsis-io-bodies/<name>/t13.bsp`.
fn copy(name: &str, edit: impl Fn(&mut [u8])) -> PathBuf {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/apsis-io-bodies").join(name);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("creates");
    let mut bytes = fs::read(spk("type13")).expect("reads");
    edit(&mut bytes);
    fs::write(dir.join("t13.bsp"), bytes).expect("writes");
    dir.join("t13.bsp")
}

// The first state of the segment starts at byte 3072 (record 4): this moves x = 1.5e8 km by 2^-12 of itself.
fn edited(bytes: &mut [u8]) {
    bytes[3072 + 5] ^= 0x40;
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn a_relative_path_is_the_scenario_files_in_load_and_the_cwds_in_parse() {
    let path = copy("relative", |_| {});
    let text = text(&kernels(&[file(&path, None)]), &gm_body(), TP, 3000.0);
    let text = text.replace(&path.display().to_string(), "t13.bsp");
    let scenario = path.with_file_name("s.toml");
    fs::write(&scenario, &text).expect("writes");
    assert_eq!(load(&scenario).expect("loads").physics.datasets[1], TYPE13);
    assert_eq!(refused(&text).0, "ephemeris.kernels[1].path");
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn the_digest_holds_bytes_not_paths_and_an_edited_copy_changes_it() {
    let original = ok(&t13_scenario(TP, &gm_body()));
    let at = |path: &Path| ok(&text(&kernels(&[file(path, None)]), &gm_body(), TP, 3000.0));
    assert_eq!(at(&copy("moved", |_| {})).physics, original.physics);
    let other = at(&copy("edited", edited)).physics;
    assert_ne!(other.datasets, original.physics.datasets);
    assert_eq!(other.forces, original.physics.forces);
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn a_later_kernel_wins_where_segments_overlap() {
    let (original, edited) = (spk("type13"), copy("overlap", edited));
    let run = |order: [&Path; 2]| {
        let s = ok(&text(&kernels(&order.map(|p| file(p, None))), &gm_body(), TP, 3000.0));
        (samples(&s, &s.forces), hand_built(&s, &order))
    };
    let (a, a_hand) = run([&original, &edited]);
    let (b, b_hand) = run([&edited, &original]);
    assert_eq!(a, a_hand);
    assert_eq!(b, b_hand);
    assert_ne!(a, b);
}

#[test]
#[ignore = "dataset: de440s, mar099s, gm_de440, pck00011"]
fn toml_and_json_forms_parse_to_equal_scenarios() {
    let toml = t13_scenario(TP, &gm_body());
    let value: serde_json::Value = toml::from_str(&toml).expect("is TOML");
    let json = parse(&value.to_string(), Format::Json).expect("parses");
    let toml = ok(&toml);
    assert_eq!(json.physics, toml.physics);
    assert_eq!(json.plan.world.state(), toml.plan.world.state());
    assert_eq!(json.mu, toml.mu);
}
