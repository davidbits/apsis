//! Station masks and availability windows in the scenario file against ADR 0030: the parsed stations in both
//! formats, one edit per refusal, and the events against `Access` built by hand on the same `Station`.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::frame::Geodetic;
use apsis_io::dataset::locate;
use apsis_io::scenario::{DetectorKind, DetectorTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::{Detector, Run, StateEvent};
use hifitime::{Epoch, TimeScale};
use std::ops::Range;
use std::sync::Arc;

const GEO: &str = include_str!("../../../scenarios/geo-pair.toml");
const GEO_JSON: &str = include_str!("../../../scenarios/geo-pair.json");
const EPHEMERIS: &str =
    "ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }";
const PLACE: &str = "latitude_deg = 45.0, longitude_deg = 7.5, height_m = 300.0";
const MASK: &str = "mask_deg = [[20.0, 2.0], [185.0, 5.0], [220.0, 35.0], [255.0, 5.0]]";
/// ADR 0030's mask, (azimuth, elevation) deg, and its two availability windows as UTC texts.
const ALPS: [(f64, f64); 4] = [(20.0, 2.0), (185.0, 5.0), (220.0, 35.0), (255.0, 5.0)];
const WINDOWS: &str = r#"availability_utc = [["2025-06-01T12:00:00Z", "2025-06-01T18:00:00Z"], ["2025-06-02T00:00:00Z", "2025-06-02T06:00:00Z"]]"#;
/// `serde_json`'s text of that detector. Radians as Python `math.radians` gives them; the epochs as hifitime
/// prints `Epoch::from_gregorian_utc(2025, 6, 1, 12, 0, 0, 0)` and the three others in ET.
const ALPS_JSON: &str = concat!(
    r#"{"name":"alps","kind":{"Access":{"location":{"latitude":0.7853981633974483,"#,
    r#""longitude":0.1308996938995747,"height":300.0},"mask":[[0.3490658503988659,0.03490658503988659],"#,
    r#"[3.2288591161895095,0.08726646259971647],[3.839724354387525,0.6108652381980153],"#,
    r#"[4.4505895925855405,0.08726646259971647]],"availability":[{"start":"2025-06-01T12:01:09.184893304 ET","#,
    r#""end":"2025-06-01T18:01:09.184887379 ET"},{"start":"2025-06-02T00:01:09.184881438 ET","#,
    r#""end":"2025-06-02T06:01:09.184875481 ET"}]}}}"#
);
/// ADR 0026's orbit in J2000 axes at 2025-06-01T12:00:00 UTC, as `crates/apsis-core/tests/access.rs`.
const ORBIT: &str = "position_m = [5896957.499957076, 3404609.9999999995, 0.0], \
    velocity_m_s = [-2388.063276978523, 4136.246927416231, 6025.971999802136]";

fn list(key: &str, items: &[String]) -> String {
    if items.is_empty() { String::new() } else { format!("{key} = [{}]\n", items.join(", ")) }
}

/// A one-spacecraft scenario with `eph` (none: a gravitational parameter instead), the stations and detectors.
fn scenario(eph: &str, stations: &[String], detectors: &[String]) -> String {
    let centre = if eph.is_empty() { ", mu_m3_s2 = 3.986004418e14" } else { "" };
    format!(
        "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 86400.0\noutput_step_s = 60.0\n\
         frame_orientation = 1\ncentral_body = {{ naif_id = 399{centre} }}\nforces = [\"point_mass\"]\n\
         {eph}\nintegrator.dop853 = {{ rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }}\n\
         {}{}[[spacecraft]]\nname = \"leo\"\ndry_mass_kg = 500.0\n\
         propellant_mass_kg = 0.0\ninitial_state.cartesian = {{ {ORBIT} }}\n",
        list("stations", stations),
        list("detectors", detectors)
    )
}

fn station(name: &str, fields: &str) -> String {
    format!("{{ name = \"{name}\", {PLACE}{fields} }}")
}

/// A scenario whose second station, `alps`, has `fields` after its place (each starting with a comma).
fn second(fields: &str) -> String {
    scenario("", &[station("other", ", min_elevation_deg = 1.0"), station("alps", fields)], &[])
}

fn access(name: &str) -> String {
    format!("{{ access = {{ station = \"{name}\" }} }}")
}

/// `(variant, key, reason)` of the refusal of `text`; the reason is empty where the error carries none.
fn refusal(text: &str) -> (&'static str, String, &'static str) {
    match parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}")) {
        ScenarioError::Invalid { key, reason } => ("invalid", key, reason),
        ScenarioError::Time { key, .. } => ("time", key, ""),
        ScenarioError::Toml(_) => ("toml", String::new(), ""),
        other => panic!("{other:?}\n{text}"),
    }
}

fn utc(day: u8, hour: u8, minute: u8, second: u8) -> Epoch {
    Epoch::from_gregorian_utc(2025, 6, day, hour, minute, second, 0).to_time_scale(TimeScale::ET)
}

fn alps(availability: Option<Vec<Range<Epoch>>>) -> Station {
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    let mask = ALPS.iter().map(|&(a, e)| (a.to_radians(), e.to_radians())).collect();
    Station { location, mask, availability }
}

#[test]
fn a_station_gives_exactly_one_of_min_elevation_and_mask_at_min_elevation_key() {
    let both = second(", min_elevation_deg = 5.0, mask_deg = [[0.0, 5.0]]");
    let neither = second("");
    let reason = "give one of min_elevation_deg and mask_deg";
    for text in [both, neither] {
        assert_eq!(refusal(&text), ("invalid", "stations[1].min_elevation_deg".into(), reason));
    }
}

#[test]
fn a_mask_deg_list_is_accepted_at_its_bounds_and_each_beyond_them_is_refused_at_its_element() {
    let table: [(&str, &str); 19] = [
        ("[]", "stations[1].mask_deg"),
        ("[[-1.0, 5.0]]", "stations[1].mask_deg[0]"),
        ("[[360.0, 5.0]]", "stations[1].mask_deg[0]"),
        ("[[nan, 5.0]]", "stations[1].mask_deg[0]"),
        ("[[inf, 5.0]]", "stations[1].mask_deg[0]"),
        ("[[0.0, -90.0]]", "stations[1].mask_deg[0]"),
        ("[[0.0, 90.0]]", "stations[1].mask_deg[0]"),
        ("[[0.0, nan]]", "stations[1].mask_deg[0]"),
        ("[[0.0, inf]]", "stations[1].mask_deg[0]"),
        ("[[0.0, -95.0]]", "stations[1].mask_deg[0]"),
        ("[[0.0, 5.0], [0.0, 6.0]]", "stations[1].mask_deg[1]"),
        ("[[10.0, 5.0], [5.0, 5.0]]", "stations[1].mask_deg[1]"),
        ("[[10.0, 5.0], [20.0, 5.0], [15.0, 5.0]]", "stations[1].mask_deg[2]"),
        ("[[10.0, 5.0], [20.0, 5.0], [20.0, 5.0]]", "stations[1].mask_deg[2]"),
        ("[[10.0, 5.0], [20.0, 5.0], [360.0, 5.0]]", "stations[1].mask_deg[2]"),
        ("[[10.0, 5.0], [20.0, 91.0]]", "stations[1].mask_deg[1]"),
        ("[[10.0, 5.0], [-20.0, 5.0]]", "stations[1].mask_deg[1]"),
        ("[[10.0, 5.0], [20.0, -90.0]]", "stations[1].mask_deg[1]"),
        ("[[10.0, 5.0], [20.0, nan]]", "stations[1].mask_deg[1]"),
    ];
    for good in ["[[0.0, -89.999]]", "[[359.999, 89.999]]", "[[0.0, 5.0], [0.001, 5.0]]"] {
        parse(&second(&format!(", mask_deg = {good}")), Format::Toml).expect(good);
    }
    for (mask, key) in table {
        let (variant, got, _) = refusal(&second(&format!(", mask_deg = {mask}")));
        assert_eq!((variant, got.as_str()), ("invalid", key), "{mask}");
    }
}

#[test]
fn a_mask_pair_without_two_numbers_is_the_formats_own_error() {
    for mask in ["[[1.0]]", "[[1.0, 2.0, 3.0]]", "[[]]", "[1.0, 2.0]"] {
        assert_eq!(refusal(&second(&format!(", mask_deg = {mask}"))).0, "toml", "{mask}");
    }
}

#[test]
fn availability_windows_are_refused_at_their_index_by_the_kind_of_fault() {
    let w = |a: &str, b: &str| format!("[\"2025-06-0{a}:00Z\", \"2025-06-0{b}:00Z\"]");
    let table = [
        ("time", vec![w("1T12:00", "1T18:00"), "[\"soon\", \"2025-06-01T18:00:00Z\"]".into()], 1),
        ("time", vec!["[\"2025-06-01T12:00:00Z\", \"2025-06-01 18:00:00Z\"]".into()], 0),
        ("invalid", vec![w("1T12:00", "1T12:00")], 0),
        ("invalid", vec![w("1T18:00", "1T12:00")], 0),
        ("invalid", vec![w("1T12:00", "1T18:00"), w("1T17:59", "2T06:00")], 1),
        ("invalid", vec![w("1T12:00", "1T18:00"), w("1T18:00", "2T06:00")], 1),
        (
            "invalid",
            vec![w("1T12:00", "1T18:00"), w("2T00:00", "2T06:00"), w("2T05:00", "3T06:00")],
            2,
        ),
        ("invalid", vec![w("1T12:00", "1T18:00"), w("2T00:00", "2T00:00")], 1),
    ];
    let with = |list: &[String]| {
        second(&format!(", mask_deg = [[0.0, 5.0]], availability_utc = [{}]", list.join(", ")))
    };
    for (variant, list, j) in table {
        let want = (variant, format!("stations[1].availability_utc[{j}]"));
        let (got, key, _) = refusal(&with(&list));
        assert_eq!((got, key), want, "{list:?}");
    }
    // Outside the run, an empty list and windows apart by a second are accepted.
    let apart =
        [w("1T12:00", "1T18:00"), "[\"2025-06-01T18:00:01Z\", \"2025-06-02T06:00:00Z\"]".into()];
    for list in [
        vec![],
        vec!["[\"2020-01-01T00:00:00Z\", \"2020-01-02T00:00:00Z\"]".into()],
        apart.to_vec(),
    ] {
        parse(&with(&list), Format::Toml).unwrap_or_else(|e| panic!("{e}: {list:?}"));
    }
    assert_eq!(
        refusal(&second(
            ", mask_deg = [[0.0, 5.0]], availability_utc = [[\"2025-06-01T12:00:00Z\"]]"
        ))
        .0,
        "toml"
    );
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn adr_0030s_two_stations_parse_in_both_formats_to_equal_physics_and_the_expected_stations() {
    let stations = [
        station("turin", ", min_elevation_deg = 5.0"),
        station("alps", &format!(", {MASK}, {WINDOWS}")),
    ];
    let lists = format!(
        "{}detectors = [{}, {}]\n[[spacecraft]]",
        list("stations", &stations),
        access("turin"),
        access("alps")
    );
    let toml = GEO.replacen("[\"de440s\"]", "[\"de440s\", \"earth_bpc\"]", 1);
    let toml = toml.replacen("[[spacecraft]]", &lists, 1);
    let json = r#"{"stations":[{"name":"turin","latitude_deg":45.0,"longitude_deg":7.5,"height_m":300.0,"min_elevation_deg":5.0},
        {"name":"alps","latitude_deg":45.0,"longitude_deg":7.5,"height_m":300.0,
        "mask_deg":[[20.0,2.0],[185.0,5.0],[220.0,35.0],[255.0,5.0]],
        "availability_utc":[["2025-06-01T12:00:00Z","2025-06-01T18:00:00Z"],["2025-06-02T00:00:00Z","2025-06-02T06:00:00Z"]]}],
        "detectors":[{"access":{"station":"turin"}},{"access":{"station":"alps"}}],"#;
    let json =
        GEO_JSON.replacen('{', json, 1).replacen("[\"de440s\"]", "[\"de440s\", \"earth_bpc\"]", 1);
    let (toml, json) = (parse(&toml, Format::Toml).unwrap(), parse(&json, Format::Json).unwrap());
    let windows = vec![utc(1, 12, 0, 0)..utc(1, 18, 0, 0), utc(2, 0, 0, 0)..utc(2, 6, 0, 0)];
    let mut turin = alps(None);
    turin.mask = vec![(0.0, 5.0_f64.to_radians())];
    let terms = vec![
        DetectorTerm { name: "turin".into(), kind: DetectorKind::Access(turin) },
        DetectorTerm { name: "alps".into(), kind: DetectorKind::Access(alps(Some(windows))) },
    ];
    assert_eq!(toml.physics.detectors, terms);
    assert_eq!(json.physics, toml.physics);
    assert_eq!(serde_json::to_string(&toml.physics.detectors[1]).unwrap(), ALPS_JSON);
}

fn record(s: &Scenario, detectors: &[Vec<Detector>]) -> Vec<StateEvent> {
    let mut run = Run::new(s.plan.clone(), &s.forces, detectors, &[]).expect("run starts");
    let mut events = vec![];
    while run.next_sample().expect("steps").is_some() {
        events.extend_from_slice(run.events());
    }
    events.extend_from_slice(run.events());
    events
}

/// Events of the scenario's own access detector on `alps_toml` and of `Access` by hand on `station`.
fn both_ways(alps_toml: &str, by_hand: &Station) -> (Vec<StateEvent>, Vec<StateEvent>) {
    let text =
        scenario(EPHEMERIS, &[station("alps", &format!(", {alps_toml}"))], &[access("alps")]);
    let s = parse(&text, Format::Toml).expect("parses");
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let (spk, bpc) = (path("de440s"), path("earth_bpc"));
    let e = Ephemeris::load(&[spk.as_path(), bpc.as_path()], &path("gm_de440"), &path("pck00011"));
    let function = Box::new(Access::new(Arc::new(e.expect("kernels load")), by_hand.clone()));
    (record(&s, &s.detectors), record(&s, &[vec![Detector { id: 0, function }]]))
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn a_masked_station_gives_the_events_of_access_on_the_same_station_bit_for_bit() {
    let (got, want) = both_ways(MASK, &alps(None));
    assert_eq!(got, want);
    // ADR 0030: 15 contacts in 24 h from this epoch, one pass split in two by the 35 deg point.
    assert_eq!(got.len(), 15);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn windows_cutting_passes_give_the_events_of_access_with_the_same_windows_and_not_those_without() {
    // 1000 s to 9000 s and 12000 s to 12900 s after the start: ADR 0030's cuts of the first and third passes.
    let windows = vec![utc(1, 12, 16, 40)..utc(1, 14, 30, 0), utc(1, 15, 20, 0)..utc(1, 15, 35, 0)];
    let toml = format!(
        "{MASK}, availability_utc = [[\"2025-06-01T12:16:40Z\", \"2025-06-01T14:30:00Z\"], \
        [\"2025-06-01T15:20:00Z\", \"2025-06-01T15:35:00Z\"]]"
    );
    let (got, want) = both_ways(&toml, &alps(Some(windows)));
    assert_eq!(got, want);
    assert_eq!(got.len(), 6);
    assert_ne!(got, both_ways(MASK, &alps(None)).0);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn an_empty_availability_list_gives_no_access_event() {
    let (got, want) = both_ways(&format!("{MASK}, availability_utc = []"), &alps(Some(vec![])));
    assert_eq!((got, want), (vec![], vec![]));
}
