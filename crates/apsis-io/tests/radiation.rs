//! Solar radiation pressure in the scenario file against ADR 0028: the parsed force and spacecraft, the digest
//! term, the run against forces built by hand, and one edit per refusal.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::atmosphere::{Drag, DragArea, Exponential};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, Segment, ThirdBody};
use apsis_core::propagator::EventFunction;
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use apsis_io::dataset::{locate, manifest};
use apsis_io::scenario::{AtmosphereModel, ForceTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::{Plan, Run};
use apsis_sim::world::WorldState;
use std::sync::Arc;

const SRP: &str = "\"solar_radiation\"";
const DRAG: &str = "{ drag = { model = \"exponential\" } }";
const KEYS: &str = "radiation_coefficient = 1.5\nradiation_area_m2 = 20.0";
const POINT_MASS: &str = "[\"point_mass\"]";
// Earth, Moon and Sun GM of gm_de440, m^3/s^2, as pinned in tests/gravity.rs and tests/scenario.rs.
const EARTH_GM: &str = "398600435507022.7";
const MOON_GM: &str = "4902800118457.55";
const HEAD: &str = r#"schema = 2
epoch_utc = "2025-06-01T12:00:00Z"
duration_s = 21600.0
output_step_s = 600.0
frame_orientation = 1
central_body = { naif_id = 399 }
ephemeris = { kernels = ["de440s"], gm = "gm_de440", pck = "pck00011" }
integrator.dop853 = { rtol = 1e-10, atol = 1e-10, max_steps = 100_000 }
"#;
const JSON: &str = r#"{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":21600.0,"output_step_s":600.0,
  "frame_orientation":1,"central_body":{"naif_id":399},"forces":["point_mass","solar_radiation"],
  "ephemeris":{"kernels":["de440s"],"gm":"gm_de440","pck":"pck00011"},
  "integrator":{"dop853":{"rtol":1e-10,"atol":1e-10,"max_steps":100000}},"spacecraft":[{"name":"a",
  "dry_mass_kg":500.0,"propellant_mass_kg":100.0,"radiation_coefficient":1.5,"radiation_area_m2":20.0,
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

fn with_srp(extra: &str) -> String {
    text(&format!("[\"point_mass\", {SRP}]"), &[craft("a", extra)])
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

fn radiations(s: &Scenario) -> Vec<Option<RadiationArea>> {
    s.plan.world.config().iter().map(|c| c.radiation).collect()
}

fn area(coefficient: f64, area: f64) -> RadiationArea {
    RadiationArea { coefficient, area }
}

fn srp(e: &Arc<Ephemeris>, area: RadiationArea) -> Box<dyn ForceModel> {
    Box::new(SolarRadiation::new(e.clone(), area).expect("radii known"))
}

fn samples(plan: &Plan, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<WorldState> {
    let mut run = Run::new(plan.clone(), forces, &[], &[]).expect("run starts");
    std::iter::from_fn(|| run.next_sample().expect("steps").cloned()).collect()
}

/// `plan` run with a `PointMass` of `centre` and then the forces `extra` builds for spacecraft `i`.
fn by_hand(
    plan: &Plan,
    centre: i32,
    extra: impl Fn(&Arc<Ephemeris>, usize) -> Vec<Box<dyn ForceModel>>,
) -> Vec<WorldState> {
    let e = ephemeris();
    let forces: Vec<_> = (0..plan.world.config().len())
        .map(|i| {
            let mut list: Vec<Box<dyn ForceModel>> =
                vec![Box::new(PointMass { mu: e.gm(centre).expect("gm") })];
            list.extend(extra(&e, i));
            list
        })
        .collect();
    samples(plan, &forces)
}

/// Two GEO spacecraft at -x of Earth, 500 kg dry and 100 kg propellant, `areas` m^2 facing the Sun (Cr 1.5), and
/// `forces`, from 2025-03-18T12:00Z, 36 h: eclipse season, the Sun near +x, so they start in the umbra.
fn geo(forces: &str, areas: &[f64]) -> String {
    let head = replaced(HEAD, "2025-06-01T12:00:00Z", "2025-03-18T12:00:00Z");
    let head = replaced(&head, "21600.0", "129600.0");
    let craft = |i: usize, a: f64| {
        format!(
            "[[spacecraft]]\nname = \"g{i}\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 100.0\n\
             radiation_coefficient = 1.5\nradiation_area_m2 = {a:?}\n\
             initial_state.cartesian = {{ position_m = [-42164137.0, 0.0, 0.0], velocity_m_s = [0.0, -3074.6599, 0.0] }}\n"
        )
    };
    let crafts: String = areas.iter().enumerate().map(|(i, &a)| craft(i, a)).collect();
    format!("{head}forces = {forces}\n{crafts}")
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_adr_example_parses_in_toml_and_json_to_the_expected_physics_and_spacecraft() {
    let toml = ok(&one(&format!("[\"point_mass\", {SRP}]")));
    let mu = ephemeris().gm(399).unwrap();
    assert_eq!(toml.physics.forces, [[ForceTerm::PointMass { mu }, ForceTerm::SolarRadiation]]);
    assert_eq!(toml.forces.iter().map(Vec::len).collect::<Vec<_>>(), [2]);
    // Radiation pressure reads no dataset beyond the ephemeris table's own.
    let names = ["de440s", "gm_de440", "pck00011"];
    assert_eq!(toml.physics.datasets, names.map(|n| manifest()[n].sha256.clone()));
    assert_eq!(radiations(&toml), [Some(area(1.5, 20.0))]);
    let json = parse(JSON, Format::Json).unwrap();
    assert_eq!(json.physics, toml.physics);
    assert_eq!(json.plan.world.config(), toml.plan.world.config());
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn solar_radiation_keeps_its_place_in_the_list_needs_no_point_mass_and_pins_its_serialised_term() {
    let s = ok(&one(&format!("[\"point_mass\", {SRP}, {{ third_body = 301 }}]")));
    let want = format!(
        r#"[[{{"PointMass":{{"mu":{EARTH_GM}}}}},"SolarRadiation",{{"ThirdBody":{{"body":301,"gm":{MOON_GM}}}}}]]"#
    );
    assert_eq!(serde_json::to_string(&s.physics.forces).unwrap(), want);
    let mu = ephemeris().gm(399).unwrap();
    let first = ok(&one(&format!("[{SRP}, \"point_mass\"]")));
    assert_eq!(first.physics.forces, [[ForceTerm::SolarRadiation, ForceTerm::PointMass { mu }]]);
    let alone = ok(&one(&format!("[{SRP}]")));
    assert_eq!(alone.physics.forces, [[ForceTerm::SolarRadiation]]);
    assert_eq!(alone.forces.iter().map(Vec::len).collect::<Vec<_>>(), [1]);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn without_the_force_no_spacecraft_has_a_radiation_area() {
    let s = ok(&text(POINT_MASS, &[craft("a", ""), craft("b", "")]));
    assert_eq!(radiations(&s), [None, None]);
    assert_eq!(s.physics.forces.iter().map(Vec::len).collect::<Vec<_>>(), [1, 1]);
    let plain = ok(include_str!("../../../scenarios/leo-24h.toml"));
    assert_eq!(radiations(&plain), [None]);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn each_spacecraft_gets_its_own_area_from_its_own_keys() {
    let keys = |c: f64, a: f64| format!("radiation_coefficient = {c:?}\nradiation_area_m2 = {a:?}");
    let s = ok(&text(
        &format!("[\"point_mass\", {SRP}]"),
        &[craft("a", &keys(1.0, 2.0)), craft("b", &keys(1.8, 20.5))],
    ));
    assert_eq!(radiations(&s), [Some(area(1.0, 2.0)), Some(area(1.8, 20.5))]);
    assert_eq!(s.forces.iter().map(Vec::len).collect::<Vec<_>>(), [2, 2]);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn bad_missing_or_unexpected_spacecraft_keys_are_refused_at_their_key() {
    let coefficient = ("radiation_coefficient", "radiation_area_m2 = 20.0");
    let area = ("radiation_area_m2", "radiation_coefficient = 1.5");
    for (key, other) in [coefficient, area] {
        for value in ["0.0", "-1.0", "nan", "inf", "-inf"] {
            let given = format!("{key} = {value}\n{other}");
            refused_at(&with_srp(&given), &format!("spacecraft[0].{key}"));
        }
        // Missing, and the other key alone given.
        refused_at(&with_srp(other), &format!("spacecraft[0].{key}"));
    }
    let both = "radiation_coefficient = 0.0\nradiation_area_m2 = 0.0";
    refused_at(&with_srp(both), "spacecraft[0].radiation_coefficient");
    refused_at(&with_srp("radiation_area_m2 = 0.0"), "spacecraft[0].radiation_coefficient");
    refused_at(&with_srp(""), "spacecraft[0].radiation_coefficient");
    let forces = format!("[\"point_mass\", {SRP}]");
    for (second, key) in [
        ("", "radiation_coefficient"),
        (coefficient.1, "radiation_coefficient"),
        (area.1, "radiation_area_m2"),
    ] {
        refused_at(
            &text(&forces, &[craft("a", KEYS), craft("b", second)]),
            &format!("spacecraft[1].{key}"),
        );
    }
}

#[test]
fn keys_given_without_the_force_are_refused_at_the_first_given() {
    let cases = [
        (KEYS, "radiation_coefficient"),
        ("radiation_coefficient = 1.5", "radiation_coefficient"),
        ("radiation_area_m2 = 20.0", "radiation_area_m2"),
        ("radiation_area_m2 = 0.0", "radiation_area_m2"),
        ("radiation_coefficient = nan", "radiation_coefficient"),
        ("radiation_area_m2 = 20.0\nradiation_coefficient = 0.0", "radiation_coefficient"),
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
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn a_second_solar_radiation_is_refused_at_its_own_index() {
    refused_at(&one(&format!("[\"point_mass\", {SRP}, {SRP}]")), "forces[2]");
    refused_at(&one(&format!("[{SRP}, {SRP}]")), "forces[1]");
}

#[test]
fn solar_radiation_without_an_ephemeris_table_is_refused_at_its_forces_key() {
    refused_at(&plain(&one(&format!("[\"point_mass\", {SRP}]"))), "forces[1]");
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn solar_radiation_is_refused_for_a_centre_without_radii_or_without_the_sun_at_start_or_end() {
    let srp = one(&format!("[\"point_mass\", {SRP}]"));
    // Barycentres have a GM in gm_de440 and no RADII in pck00011.
    let barycentres = [3, 5].map(|id| replaced(&srp, "naif_id = 399", &format!("naif_id = {id}")));
    // de440s covers 1849-12-26 to 2150-01-22.
    let late = replaced(&srp, "duration_s = 21600.0", "duration_s = 5.0e9");
    let early = replaced(&srp, "2025-06-01T12", "1840-01-01T12");
    for text in barycentres.into_iter().chain([late, early]) {
        refused_at(&text, "forces[1]");
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn any_central_body_with_radii_is_accepted() {
    let moon =
        replaced(&one(&format!("[\"point_mass\", {SRP}]")), "naif_id = 399", "naif_id = 301");
    assert_eq!(radiations(&ok(&moon)), [Some(area(1.5, 20.0))]);
}

#[test]
fn an_unknown_force_name_is_the_formats_error_naming_it() {
    let ScenarioError::Toml(e) = refused(&one("[\"point_mass\", \"solar_pressure\"]")) else {
        panic!("not a TOML error")
    };
    assert!(e.to_string().contains("solar_pressure"), "{e}");
}

/// Sign changes of the umbra and penumbra values of the Earth's shadow along the first spacecraft's samples.
fn shadow_edges(e: &Arc<Ephemeris>, run: &[WorldState]) -> usize {
    let inside: Vec<[bool; 2]> = run
        .iter()
        .map(|w| {
            let o = w.spacecraft[0].orbit;
            let s = Segment { epoch: o.epoch, frame: o.frame, mass: 600.0, thrust: None };
            [Shadow::Penumbra, Shadow::Umbra].map(|shadow| {
                Eclipse::new(e.clone(), 399, shadow).expect("radii").value(&s, 0.0, &o.to_vector())
                    < 0.0
            })
        })
        .collect();
    inside.windows(2).map(|w| (0..2).filter(|&k| w[0][k] != w[1][k]).count()).sum()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn two_geo_spacecraft_differing_in_area_run_as_the_hand_built_forces_across_the_shadow_edges() {
    let s = ok(&geo(&format!("[\"point_mass\", {SRP}]"), &[2.0, 40.0]));
    let run = samples(&s.plan, &s.forces);
    assert_eq!(run.len(), 217);
    let hand = by_hand(&s.plan, 399, |e, i| vec![srp(e, area(1.5, [2.0, 40.0][i]))]);
    assert_eq!(run, hand);
    // Starting in the umbra at -x, the first spacecraft leaves the umbra and then the penumbra within the
    // first hour, re-enters both near +23 h and leaves both near +24.5 h: six edges, each ending a step.
    assert_eq!(shadow_edges(&ephemeris(), &run), 6);
    // The two differ in acceleration by f = 4.54e-6 N/m^2 * 1.5 * 38 m^2 / 600 kg = 4.3e-7 m/s^2 in light
    // (1 au, Cr and L as in ADR 0028), fixed in direction and about 3e-5 of the 0.22 m/s^2 of gravity. By
    // Gauss's equations such a force drifts the eccentricity vector at 3 f / (2 n a) (Vallado 5e, 9.2; n the
    // mean motion 7.29e-5 rad/s, n a = 3074 m/s at GEO), so over the 8.1e4 s of light before the +23 h shadow
    // the orbits differ by e a = 3 f t / (2 n) = 716 m, and the position difference swings between about e a
    // and 2 e a through each revolution; along-track terms only add. The swing makes the separation at one
    // instant (the end is near a node, 410 m) gives no bound; the bound is on the peak, over 500 m, below the
    // 716 m, which the along-track terms exceed. There is no upper bound to state (secular along-track growth).
    let apart =
        |w: &WorldState| (w.spacecraft[1].orbit.position - w.spacecraft[0].orbit.position).norm();
    let peak = run.iter().map(apart).fold(0.0, f64::max);
    assert!(peak > 500.0, "{peak}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn solar_radiation_keeps_its_place_in_the_force_list_of_the_run() {
    let forces = format!("[{SRP}, {{ third_body = 301 }}, \"point_mass\"]");
    let s = ok(&geo(&forces, &[20.0]));
    let by_order = |srp_at: usize| {
        let e = ephemeris();
        let mut list: Vec<Box<dyn ForceModel>> = vec![
            Box::new(ThirdBody::new(e.clone(), 301).expect("moon")),
            Box::new(PointMass { mu: e.gm(399).expect("gm") }),
        ];
        list.insert(srp_at, srp(&e, area(1.5, 20.0)));
        samples(&s.plan, &[list])
    };
    let run = samples(&s.plan, &s.forces);
    assert_eq!(run.len(), 217);
    assert_eq!(run, by_order(0));
    // The pressure and the Moon (2e-7 and 7e-6 m/s^2) are summed before the point mass (0.22 m/s^2): their sum
    // rounds on a finer grid than adding each to the point mass, so the order shows in the bits. A list
    // [moon, point_mass, pressure] adds the pressure to 0.22 m/s^2, rounded to its ulp of 2.8e-17.
    assert_ne!(run, by_order(2));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn a_heliocentric_scenario_with_solar_radiation_runs_as_the_hand_built_forces() {
    let sun = replaced(&one(&format!("[\"point_mass\", {SRP}]")), "naif_id = 399", "naif_id = 10");
    let sun = replaced(&sun, "21600.0", "864000.0");
    let sun = replaced(&sun, "6678137.0", "149597870700.0");
    let s = ok(&sun);
    let run = samples(&s.plan, &s.forces);
    assert_eq!(run.len(), 1441);
    assert_eq!(run, by_hand(&s.plan, 10, |e, _| vec![srp(e, area(1.5, 20.0))]));
    // 4.54e-6 N/m^2 * 1.5 * 20 m^2 / 600 kg = 2.3e-7 m/s^2 for 10 d: 1/2 a t^2 is 85 km, so well over 1 km
    // from the point mass alone.
    let bare = by_hand(&s.plan, 10, |_, _| vec![]);
    let (last, bare_last) = (run.last().unwrap(), bare.last().unwrap());
    let apart = (last.spacecraft[0].orbit.position - bare_last.spacecraft[0].orbit.position).norm();
    assert!(apart > 1000.0, "{apart}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn drag_and_solar_radiation_together_equal_the_hand_built_run_bit_for_bit() {
    let forces = format!("[\"point_mass\", {DRAG}, {SRP}]");
    let keys = |a: f64, r: f64| {
        format!(
            "drag_coefficient = 2.2\ndrag_area_m2 = {a:?}\nradiation_coefficient = 1.5\nradiation_area_m2 = {r:?}"
        )
    };
    let text = text(&forces, &[craft("a", &keys(2.0, 5.0)), craft("b", &keys(20.0, 30.0))]);
    let text = replaced(&text, "kernels = [\"de440s\"]", "kernels = [\"de440s\", \"earth_bpc\"]");
    let s = ok(&text);
    assert_eq!(radiations(&s), [Some(area(1.5, 5.0)), Some(area(1.5, 30.0))]);
    let run = samples(&s.plan, &s.forces);
    assert!(run.len() >= 36, "{} samples", run.len());
    let hand = by_hand(&s.plan, 399, |e, i| {
        let drag = DragArea { coefficient: 2.2, area: [2.0, 20.0][i] };
        vec![
            Box::new(Drag::new(Arc::new(Exponential), e.clone(), drag)),
            srp(e, area(1.5, [5.0, 30.0][i])),
        ]
    });
    assert_eq!(run, hand);
    assert_eq!(
        s.physics.forces[0][1],
        ForceTerm::Drag { model: AtmosphereModel::Exponential, activity: None }
    );
    assert_eq!(s.physics.forces[0][2], ForceTerm::SolarRadiation);
}
