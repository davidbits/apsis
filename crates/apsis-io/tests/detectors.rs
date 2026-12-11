//! Eclipse detectors in the scenario file against ADR 0024: the parsed lists, the digest term, the events
//! against detectors built by hand, and one edit per refusal.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::event::{Eclipse, Shadow};
use apsis_io::dataset::locate;
use apsis_io::scenario::{
    DetectorKind, DetectorTerm, Format, SCHEMA, Scenario, ScenarioError, parse,
};
use apsis_sim::run::{Detector, Run, StateEvent};
use apsis_sim::world::WorldState;
use std::sync::Arc;

const LEO: &str = include_str!("../../../scenarios/leo-24h.toml");
const GEO: &str = include_str!("../../../scenarios/geo-pair.toml");
const GEO_JSON: &str = include_str!("../../../scenarios/geo-pair.json");
const CENTRE: &str = "central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }";
const EPHEMERIS: &str =
    "ephemeris = { kernels = [\"de440s\"], gm = \"gm_de440\", pck = \"pck00011\" }";
const ADR: &str = "detectors = [{ eclipse = { name = \"umbra\", body = 399, shadow = \"umbra\" } },\n  \
    { eclipse = { name = \"penumbra\", body = 399, shadow = \"penumbra\" } }]";
// The forces and datasets of geo-pair.toml (GEO_PHYSICS in scenario.rs), then the two entries as `serde_json`
// prints the derived `Serialize`: field names as in ADR 0026's `DetectorTerm`, variant names as in `DetectorKind`
// and `Shadow`.
const TWO_ENTRY_PHYSICS: &str = concat!(
    r#"{"forces":[[{"PointMass":{"mu":398600435507022.7}},{"ThirdBody":{"body":10,"gm":1.3271244004127942e+20}},"#,
    r#"{"ThirdBody":{"body":301,"gm":4902800118457.55}}],[{"PointMass":{"mu":398600435507022.7}},{"ThirdBody":{"body":10,"gm":1.3271244004127942e+20}},"#,
    r#"{"ThirdBody":{"body":301,"gm":4902800118457.55}}]],"datasets":["#,
    r#""c1c7feeab882263fc493a9d5a5b2ddd71b54826cdf65d8d17a76126b260a49f2","#,
    r#""924ddf4fb9ead9fe8a1aa55780bcabde40b09d00065d58226e24b68d8092f140","#,
    r#""3dff7b1dbeceaa01f25467767d3fa25816051c85d162d1edf04acb310ee28bb1"],"#,
    r#""detectors":[{"name":"umbra","kind":{"Eclipse":{"body":399,"shadow":"Umbra"}}},"#,
    r#"{"name":"penumbra","kind":{"Eclipse":{"body":399,"shadow":"Penumbra"}}}],"bodies":[]}"#
);

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn eclipse(name: &str, body: i32, shadow: &str) -> String {
    format!("{{ eclipse = {{ name = \"{name}\", body = {body}, shadow = \"{shadow}\" }} }}")
}

fn replaced(text: &str, from: &str, to: &str) -> String {
    assert!(text.contains(from), "fixture lacks `{from}`");
    text.replacen(from, to, 1)
}

/// `GEO` with `line` as a top-level key before the spacecraft tables.
fn geo_with(line: &str) -> String {
    replaced(GEO, "[[spacecraft]]", &format!("{line}\n[[spacecraft]]"))
}

/// `LEO` on the ephemeris with `detectors = [entries]`, then `edits`.
fn leo_with(entries: &[String], edits: &[(&str, &str)]) -> String {
    let head = format!("central_body = {{ naif_id = 399 }}\n{EPHEMERIS}");
    let head = format!("{head}\ndetectors = [{}]", entries.join(", "));
    edits.iter().fold(replaced(LEO, CENTRE, &head), |t, (from, to)| replaced(&t, from, to))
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

/// The text must be refused by the parser with a message containing `word`.
fn refused_naming(text: &str, word: &str) {
    let ScenarioError::Toml(e) = refused(text) else { panic!("not a TOML error\n{text}") };
    assert!(e.to_string().contains(word), "{e}");
}

fn ephemeris() -> Arc<Ephemeris> {
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let (spk, gm, pck) = (path("de440s"), path("gm_de440"), path("pck00011"));
    Arc::new(Ephemeris::load(&[spk.as_path()], &gm, &pck).expect("kernels load"))
}

fn physics_text(text: &str) -> String {
    serde_json::to_string(&ok(text).physics).expect("serialises")
}

#[test]
fn without_the_key_every_spacecraft_has_an_empty_list_and_the_schema_stays_2() {
    assert_eq!(SCHEMA, 2);
    let second = LEO[LEO.find("[[spacecraft]]").unwrap()..].replace("\"leo\"", "\"other\"");
    for (text, n) in [(LEO.to_owned(), 1), (format!("{LEO}\n{second}"), 2)] {
        let s = ok(&text);
        assert_eq!(s.detectors.len(), n);
        assert!(s.detectors.iter().all(Vec::is_empty));
        assert_eq!(s.physics.detectors, vec![]);
    }
}

#[test]
fn without_an_ephemeris_table_a_detector_is_refused_at_its_ephemeris_key() {
    let line = format!("detectors = [{}]\nforces =", eclipse("u", 399, "umbra"));
    refused_at(&replaced(LEO, "forces =", &line), "detectors[0].eclipse.ephemeris");
}

#[test]
fn a_spacecraft_named_events_is_refused_at_its_name_without_detectors() {
    refused_at(&replaced(LEO, "\"leo\"", "\"events\""), "spacecraft[0].name");
}

#[test]
#[ignore = "dataset: de440s"]
fn two_entries_give_ids_0_and_1_per_spacecraft_and_equal_physics_in_both_formats() {
    let toml = ok(&geo_with(ADR));
    let json = concat!(
        r#"{"detectors":[{"eclipse":{"name":"umbra","body":399,"shadow":"umbra"}},"#,
        r#"{"eclipse":{"name":"penumbra","body":399,"shadow":"penumbra"}}],"#
    );
    let json = parse(&GEO_JSON.replacen('{', json, 1), Format::Json).unwrap();
    let ids = |s: &Scenario| -> Vec<Vec<u32>> {
        s.detectors.iter().map(|l| l.iter().map(|d| d.id).collect()).collect()
    };
    assert_eq!((ids(&toml), ids(&json)), (vec![vec![0, 1]; 2], vec![vec![0, 1]; 2]));
    let term = |name: &str, shadow| DetectorTerm {
        name: name.into(),
        kind: DetectorKind::Eclipse { body: 399, shadow },
    };
    let terms = vec![term("umbra", Shadow::Umbra), term("penumbra", Shadow::Penumbra)];
    assert_eq!(toml.physics.detectors, terms);
    assert_eq!(json.physics, toml.physics);
    assert_eq!(serde_json::to_string(&toml.physics).unwrap(), TWO_ENTRY_PHYSICS);
}

#[test]
#[ignore = "dataset: de440s"]
fn the_digest_text_differs_for_a_name_body_shadow_or_order_change() {
    let (a, b) = (eclipse("umbra", 399, "umbra"), eclipse("penumbra", 399, "penumbra"));
    let pair = |x: &str, y: &str| physics_text(&geo_with(&format!("detectors = [{x}, {y}]")));
    let base = pair(&a, &b);
    let texts = [
        pair(&eclipse("umbra2", 399, "umbra"), &b),
        pair(&eclipse("umbra", 301, "umbra"), &b),
        pair(&eclipse("umbra", 399, "penumbra"), &b),
        pair(&b, &a),
    ];
    for (i, text) in texts.iter().enumerate() {
        assert_ne!(text, &base, "variant {i}");
        assert!(
            texts[..i].iter().all(|earlier| earlier != text),
            "variant {i} repeats an earlier one"
        );
    }
}

fn record(s: &Scenario, detectors: &[Vec<Detector>]) -> (Vec<WorldState>, Vec<StateEvent>) {
    let mut run = Run::new(s.plan.clone(), &s.forces, detectors, &[]).expect("run starts");
    let (mut samples, mut events) = (vec![], vec![]);
    loop {
        let next = run.next_sample().expect("steps").cloned();
        events.extend_from_slice(run.events());
        match next {
            Some(world) => samples.push(world),
            None => return (samples, events),
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn scenario_detectors_deliver_the_events_of_hand_built_eclipses_bit_for_bit() {
    // geo-pair.toml in eclipse season for two days: geo-a crosses the shadow near +12 h and +36 h, geo-b starts
    // in it and re-enters near +23 h.
    let text = [
        ("2025-06-01T12:00:00Z", "2025-03-18T12:00:00Z"),
        ("2025-06-02T00:00:00Z", "2025-03-19T00:00:00Z"),
        ("2025-06-03T00:00:00Z", "2025-03-19T06:00:00Z"),
        ("duration_s = 604800.0", "duration_s = 172800.0"),
    ]
    .iter()
    .fold(geo_with(ADR), |t, (from, to)| replaced(&t, from, to));
    let (s, e) = (ok(&text), ephemeris());
    let hand = |id, shadow| Detector {
        id,
        function: Box::new(Eclipse::new(e.clone(), 399, shadow).unwrap()),
    };
    let by_hand: Vec<Vec<Detector>> =
        (0..2).map(|_| vec![hand(0, Shadow::Umbra), hand(1, Shadow::Penumbra)]).collect();
    let (samples, events) = record(&s, &s.detectors);
    let (hand_samples, hand_events) = record(&s, &by_hand);
    assert_eq!(events, hand_events);
    assert_eq!(samples, hand_samples);
    assert_eq!(samples, record(&s, &[]).0);
    for id in [0, 1] {
        for rising in [false, true] {
            assert!(events.iter().any(|v| v.detector == id && v.rising == rising), "{id} {rising}");
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn bad_detectors_are_refused_at_their_index_and_key() {
    let good = eclipse("umbra", 399, "umbra");
    let one = |entry: &str| leo_with(&[entry.to_owned()], &[]);
    let second = |entry: &str| leo_with(&[good.clone(), entry.to_owned()], &[]);
    refused_at(&one(&eclipse("u", 10, "umbra")), "detectors[0].eclipse.body");
    refused_at(&second(&eclipse("p", 3, "penumbra")), "detectors[1].eclipse.body");
    refused_at(&second(&good), "detectors[1].eclipse.name");
    for name in ["", "a b", "a/b", "é", "a.b"] {
        refused_at(&one(&eclipse(name, 399, "umbra")), "detectors[0].eclipse.name");
    }
    ok(&one(&eclipse("Az_09-x", 399, "umbra")));
    // Past the kernels at the end, and before them at the start.
    let past =
        leo_with(std::slice::from_ref(&good), &[("duration_s = 86400.0", "duration_s = 5.0e9")]);
    let start = [("2025-06-01T12", "1840-01-01T12"), ("2025-06-01T18", "1840-01-01T18")];
    refused_at(&past, "detectors[0].eclipse.body");
    refused_at(&leo_with(&[good], &start), "detectors[0].eclipse.body");
}

#[test]
#[ignore = "dataset: de440s"]
fn a_shadow_that_is_neither_umbra_nor_penumbra_is_refused_naming_its_key_or_value() {
    match refused(&leo_with(&[eclipse("u", 399, "twilight")], &[])) {
        ScenarioError::Invalid { key, .. } => assert_eq!(key, "detectors[0].eclipse.shadow"),
        ScenarioError::Toml(e) => assert!(e.to_string().contains("twilight"), "{e}"),
        other => panic!("{other:?}"),
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn an_unknown_eclipse_key_or_detector_kind_is_refused_naming_it() {
    let entry = eclipse("u", 399, "umbra").replace(" } }", ", colour = 1 } }");
    refused_naming(&leo_with(&[entry], &[]), "colour");
    refused_naming(
        &leo_with(&["{ transit = { name = \"u\", body = 399 } }".into()], &[]),
        "transit",
    );
}

#[test]
#[ignore = "dataset: de440s"]
fn a_spacecraft_named_events_is_refused_at_its_name_with_detectors() {
    let text = leo_with(&[eclipse("u", 399, "umbra")], &[("\"leo\"", "\"events\"")]);
    refused_at(&text, "spacecraft[0].name");
}
