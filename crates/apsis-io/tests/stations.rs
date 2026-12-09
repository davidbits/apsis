//! Ground stations and access detectors in the scenario file against ADR 0026: the parsed lists, the digest
//! terms, the events against detectors built by hand, and one edit per refusal.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::frame::Geodetic;
use apsis_io::dataset::locate;
use apsis_io::scenario::{DetectorKind, DetectorTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::{Detector, Run, StateEvent};
use std::sync::Arc;

const LEO: &str = include_str!("../../../scenarios/leo-24h.toml");
const GEO: &str = include_str!("../../../scenarios/geo-pair.toml");
const GEO_JSON: &str = include_str!("../../../scenarios/geo-pair.json");
const CENTRE: &str = "central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }";
const WITH_BPC: &str =
    "ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }";
const NO_BPC: &str =
    "ephemeris = { kernels = [\"de440s\"], gm = \"gm_de440\", pck = \"pck00011\" }";
const TURIN: [(&str, &str); 5] = [
    ("name", "\"turin\""),
    ("latitude_deg", "45.0"),
    ("longitude_deg", "7.5"),
    ("height_m", "300.0"),
    ("min_elevation_deg", "5.0"),
];
// ADR 0026's station as `serde_json` prints the derived `Serialize` of `DetectorTerm`, `Station` and
// `Geodetic`. Radians are degrees * (pi / 180) in f64, as Python `math.radians` gives for 45, 7.5 and 5 deg.
const TWO_ENTRIES: &str = concat!(
    r#"[{"name":"umbra","kind":{"Eclipse":{"body":399,"shadow":"Umbra"}}},"#,
    r#"{"name":"turin","kind":{"Access":{"location":{"latitude":0.7853981633974483,"#,
    r#""longitude":0.1308996938995747,"height":300.0},"min_elevation":0.08726646259971647}}}]"#
);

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

/// The text must be refused by the parser with a message containing `word`.
fn refused_naming(text: &str, word: &str) {
    let ScenarioError::Toml(e) = refused(text) else { panic!("not a TOML error\n{text}") };
    assert!(e.to_string().contains(word), "{e}");
}

fn replaced(text: &str, from: &str, to: &str) -> String {
    assert!(text.contains(from), "fixture lacks `{from}`");
    text.replacen(from, to, 1)
}

/// `TURIN` with each `(key, value)` of `edits` substituted; an empty value drops the key.
fn station(edits: &[(&str, &str)]) -> String {
    let field = |(k, v): &(&str, &str)| {
        let v = edits.iter().find(|(e, _)| e == k).map_or(*v, |(_, e)| *e);
        (!v.is_empty()).then(|| format!("{k} = {v}"))
    };
    format!("{{ {} }}", TURIN.iter().filter_map(field).collect::<Vec<_>>().join(", "))
}

fn access(name: &str) -> String {
    format!("{{ access = {{ station = \"{name}\" }} }}")
}

fn eclipse(name: &str) -> String {
    format!("{{ eclipse = {{ name = \"{name}\", body = 399, shadow = \"umbra\" }} }}")
}

/// `LEO` with `ephemeris` (none when empty), the `stations` and `detectors` lists, then `edits`.
fn leo(eph: &str, stations: &[String], detectors: &[String], edits: &[(&str, &str)]) -> String {
    let list = |k, v: &[String]| match v {
        [] => String::new(),
        _ => format!("{k} = [{}]\n", v.join(", ")),
    };
    let centre = if eph.is_empty() { CENTRE } else { "central_body = { naif_id = 399 }" };
    let (s, d) = (list("stations", stations), list("detectors", detectors));
    let head = format!("{centre}\n{eph}\n{s}{d}");
    edits.iter().fold(replaced(LEO, CENTRE, &head), |t, (from, to)| replaced(&t, from, to))
}

fn physics_text(text: &str) -> String {
    serde_json::to_string(&ok(text).physics).expect("serialises")
}

/// ADR 0026's station: 45 N, 7.5 E, 300 m, mask 5 deg.
fn turin() -> Station {
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    Station { location, min_elevation: 5.0_f64.to_radians() }
}

#[test]
fn without_stations_and_detectors_the_scenario_is_unchanged() {
    let s = ok(LEO);
    assert!(s.detectors.iter().all(Vec::is_empty));
    assert_eq!(s.physics.detectors, vec![]);
}

#[test]
fn a_station_no_detector_names_needs_no_ephemeris_and_is_absent_from_physics() {
    let two = [station(&[]), station(&[("name", "\"Az_09-x\"")])];
    assert_eq!(physics_text(&leo("", &two, &[], &[])), physics_text(LEO));
}

#[test]
fn the_bounds_are_accepted_and_each_value_beyond_them_is_refused_at_its_key() {
    let table: [(&str, [&str; 2], &[&str]); 5] = [
        ("name", ["\"Az_09-x\"", "\"a\""], &["\"\"", "\"a b\"", "\"a/b\"", "\"a.b\"", "\"é\""]),
        ("latitude_deg", ["-90.0", "90.0"], &["-90.5", "90.5", "nan", "inf"]),
        ("longitude_deg", ["-180.0", "180.0"], &["-180.5", "180.5", "nan", "-inf"]),
        ("height_m", ["-100.0", "1.0e7"], &["nan", "inf", "-inf"]),
        ("min_elevation_deg", ["-89.999", "89.999"], &["-90.0", "90.0", "-95.0", "95.0", "nan"]),
    ];
    let one = |key, value| leo("", &[station(&[(key, value)])], &[], &[]);
    for (key, good, bad) in table {
        good.iter().for_each(|v| drop(ok(&one(key, v))));
        bad.iter().for_each(|v| refused_at(&one(key, v), &format!("stations[0].{key}")));
    }
}

#[test]
fn a_second_station_with_a_taken_name_is_refused_at_its_name() {
    let twice = [station(&[]), station(&[("latitude_deg", "10.0")])];
    refused_at(&leo("", &twice, &[], &[]), "stations[1].name");
}

#[test]
fn a_missing_or_unknown_station_or_access_key_is_refused_naming_it() {
    for (key, _) in TURIN {
        refused_naming(&leo("", &[station(&[(key, "")])], &[], &[]), key);
    }
    let extra = replaced(&station(&[]), " }", ", colour = 1 }");
    refused_naming(&leo("", &[extra], &[], &[]), "colour");
    let entry = replaced(&access("turin"), " } }", ", colour = 1 } }");
    refused_naming(&leo("", &[station(&[])], &[entry], &[]), "colour");
}

#[test]
fn an_access_detector_without_an_ephemeris_table_is_refused_at_its_ephemeris_key() {
    let text = leo("", &[station(&[])], &[access("turin")], &[]);
    refused_at(&text, "detectors[0].access.ephemeris");
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn two_entries_give_ids_0_and_1_per_spacecraft_and_equal_physics_in_both_formats() {
    let lists = format!(
        "stations = [{}]\ndetectors = [{}, {}]\n[[spacecraft]]",
        station(&[]),
        eclipse("umbra"),
        access("turin")
    );
    let toml = replaced(&replaced(GEO, NO_BPC, WITH_BPC), "[[spacecraft]]", &lists);
    let json = concat!(
        r#"{"stations":[{"name":"turin","latitude_deg":45.0,"longitude_deg":7.5,"height_m":300.0,"#,
        r#""min_elevation_deg":5.0}],"detectors":[{"eclipse":{"name":"umbra","body":399,"shadow":"umbra"}},"#,
        r#"{"access":{"station":"turin"}}],"#
    );
    let json =
        replaced(&GEO_JSON.replacen('{', json, 1), "[\"de440s\"]", "[\"de440s\", \"earth_bpc\"]");
    let (toml, json) = (ok(&toml), parse(&json, Format::Json).unwrap());
    for s in [&toml, &json] {
        let ids = s.detectors.iter().map(|l| l.iter().map(|d| d.id).collect());
        assert_eq!(ids.collect::<Vec<Vec<u32>>>(), vec![vec![0, 1]; 2]);
    }
    let umbra = DetectorKind::Eclipse { body: 399, shadow: Shadow::Umbra };
    let terms = vec![
        DetectorTerm { name: "umbra".into(), kind: umbra },
        DetectorTerm { name: "turin".into(), kind: DetectorKind::Access(turin()) },
    ];
    assert_eq!(toml.physics.detectors, terms);
    assert_eq!(json.physics, toml.physics);
    assert_eq!(serde_json::to_string(&toml.physics.detectors).unwrap(), TWO_ENTRIES);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn the_digest_text_follows_each_station_field_of_a_named_station_and_the_detector_order() {
    let text = |edits: &[(&str, &str)], name: &str| {
        physics_text(&leo(WITH_BPC, &[station(edits)], &[eclipse("umbra"), access(name)], &[]))
    };
    let base = text(&[], "turin");
    let texts = [
        text(&[("name", "\"turin2\"")], "turin2"),
        text(&[("latitude_deg", "45.5")], "turin"),
        text(&[("longitude_deg", "7.6")], "turin"),
        text(&[("height_m", "301.0")], "turin"),
        text(&[("min_elevation_deg", "5.5")], "turin"),
        physics_text(&leo(WITH_BPC, &[station(&[])], &[access("turin"), eclipse("umbra")], &[])),
    ];
    for (i, text) in texts.iter().enumerate() {
        assert_ne!(text, &base, "variant {i}");
        assert!(
            texts[..i].iter().all(|earlier| earlier != text),
            "variant {i} repeats an earlier one"
        );
    }
    let stations = [station(&[]), station(&[("name", "\"other\"")])];
    let unnamed = leo(WITH_BPC, &stations, &[eclipse("umbra"), access("turin")], &[]);
    assert_eq!(physics_text(&unnamed), base);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn bad_access_detectors_are_refused_at_their_index_and_key() {
    let at = |eph, detectors: &[String], edits: &[(&str, &str)], key| {
        refused_at(&leo(eph, &[station(&[])], detectors, edits), key);
    };
    let one = [access("turin")];
    at(WITH_BPC, &[access("nowhere")], &[], "detectors[0].access.station");
    at(WITH_BPC, &[eclipse("turin"), access("turin")], &[], "detectors[1].access.station");
    at(WITH_BPC, &[access("turin"), access("turin")], &[], "detectors[1].access.station");
    at(WITH_BPC, &[access("turin"), eclipse("turin")], &[], "detectors[1].eclipse.name");
    at(NO_BPC, &one, &[], "detectors[0].access.ephemeris");
    let (a, b, d) = ("2025-06-01T12", "2025-06-01T18", "duration_s = 86400.0");
    let cases = [
        // Past the end of both kernels, and before both.
        vec![(d, "duration_s = 5.0e9")],
        vec![(a, "1840-01-01T12"), (b, "1840-01-01T18")],
        // Inside de440s but past the end of the Earth orientation kernel, 2126-11-03.
        vec![(a, "2126-01-01T12"), (b, "2126-01-01T18"), (d, "duration_s = 3.2e7")],
    ];
    for edits in cases {
        at(WITH_BPC, &one, &edits, "detectors[0].access.ephemeris");
    }
}

fn record(s: &Scenario, detectors: &[Vec<Detector>]) -> Vec<StateEvent> {
    let mut run = Run::new(s.plan.clone(), &s.forces, detectors).expect("run starts");
    let mut events = vec![];
    loop {
        let next = run.next_sample().expect("steps").is_some();
        events.extend_from_slice(run.events());
        if !next {
            return events;
        }
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn scenario_detectors_deliver_the_events_of_hand_built_eclipse_and_access_bit_for_bit() {
    let s = ok(&leo(WITH_BPC, &[station(&[])], &[eclipse("umbra"), access("turin")], &[]));
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let (spk, bpc) = (path("de440s"), path("earth_bpc"));
    let (gm, pck) = (path("gm_de440"), path("pck00011"));
    let e = Ephemeris::load(&[spk.as_path(), bpc.as_path()], &gm, &pck).expect("kernels load");
    let e = Arc::new(e);
    let by_hand = vec![vec![
        Detector {
            id: 0,
            function: Box::new(Eclipse::new(e.clone(), 399, Shadow::Umbra).unwrap()),
        },
        Detector { id: 1, function: Box::new(Access::new(e, turin())) },
    ]];
    let events = record(&s, &s.detectors);
    assert_eq!(events, record(&s, &by_hand));
    let passes: Vec<bool> = events.iter().filter(|v| v.detector == 1).map(|v| v.rising).collect();
    // ADR 0026's prototype saw 7 passes of this orbit in 24 h, so at least one full pass here.
    assert!(passes.len() >= 2, "{passes:?}");
    assert!(passes.windows(2).all(|w| w[0] != w[1]), "{passes:?}");
}
