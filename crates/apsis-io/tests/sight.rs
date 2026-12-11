//! The `line_of_sight` detector in the scenario file against ADR 0033: one edit per refusal at its key path,
//! and the events of the loaded detector against the same `PairDetector` built by hand.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::{ephemeris::Ephemeris, sight::LineOfSight};
use apsis_io::dataset::locate;
use apsis_io::scenario::{DetectorKind, DetectorTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::{PairDetector, Run, StateEvent};
use apsis_sim::snapshot::{SnapshotError, read, write};
use apsis_sim::world::SpacecraftId;
use std::sync::Arc;

const TEXT: &str = include_str!("../../../scenarios/leo-crosslink.toml");
const DETECTOR: &str = "{ line_of_sight = { name = \"crosslink\", between = [\"relay\", \"leo\"], body = 399,\n  margin_m = 100000.0 } }";
const EPHEMERIS: &str =
    "ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }";

fn replaced(from: &str, to: &str) -> String {
    assert!(TEXT.contains(from), "fixture lacks `{from}`");
    TEXT.replacen(from, to, 1)
}

fn detector([name, between, body, margin]: [&str; 4]) -> String {
    let keys = format!("name = {name}, between = {between}, body = {body}, margin_m = {margin}");
    format!("{{ line_of_sight = {{ {keys} }} }}")
}

const GOOD: [&str; 4] = ["\"crosslink\"", "[\"relay\", \"leo\"]", "399", "100000.0"];

fn with(place: usize, value: &str) -> String {
    let mut values = GOOD;
    values[place] = value;
    replaced(DETECTOR, &detector(values))
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn every_refusal_is_at_its_key_path() {
    let taken = detector(["\"crosslink\"", GOOD[1], "399", "0.0"]);
    let central = "central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }";
    let no_ephemeris = replaced("central_body = { naif_id = 399 }", central).replace(EPHEMERIS, "");
    let moon = with(2, "301").replace(", \"earth_bpc\"", "");
    let cases = [
        (no_ephemeris, "ephemeris"),
        (replaced(", \"earth_bpc\"", ""), "ephemeris"),
        (moon.replace("duration_s = 86400.0", "duration_s = 5.0e9"), "body"),
        (replaced("duration_s = 86400.0", "duration_s = 5.0e9"), "ephemeris"),
        (with(1, "[\"relay\"]"), "between"),
        (with(1, "[\"relay\", \"leo\", \"relay\"]"), "between"),
        (with(1, "[\"relay\", \"relay\"]"), "between"),
        (with(1, "[\"relay\", \"ghost\"]"), "between"),
        (with(2, "999"), "body"),
        (with(2, "499"), "body"),
        (with(3, "-1.0"), "margin_m"),
        (with(3, "nan"), "margin_m"),
        (with(3, "inf"), "margin_m"),
        (with(0, "\"\""), "name"),
        (with(0, "\"a b\""), "name"),
        (replaced(DETECTOR, &format!("{DETECTOR}, {taken}")), "name"),
    ];
    for (text, key) in cases {
        let index = usize::from(text.contains(&taken));
        let want = format!("detectors[{index}].line_of_sight.{key}");
        let ScenarioError::Invalid { key: got, .. } =
            parse(&text, Format::Toml).err().expect("refused")
        else {
            panic!("not Invalid\n{text}")
        };
        assert_eq!(got, want, "{text}");
    }
}

fn record(s: &Scenario, pairs: &[PairDetector]) -> Vec<StateEvent> {
    let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors, pairs).expect("run starts");
    let mut events = vec![];
    while run.next_sample().expect("steps").is_some() {
        events.extend_from_slice(run.events());
    }
    events.extend_from_slice(run.events());
    events
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn the_loaded_detector_reports_the_events_of_the_same_detector_built_by_hand() {
    let s = parse(TEXT, Format::Toml).expect("loads");
    let pair = [SpacecraftId(0), SpacecraftId(1)];
    let (body, margin) = (399, 100_000.0);
    let kind = DetectorKind::LineOfSight { between: pair, body, margin };
    assert_eq!(s.physics.detectors, [DetectorTerm { name: "crosslink".into(), kind }]);
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let (spk, bpc) = (path("de440s"), path("earth_bpc"));
    let e = Ephemeris::load(&[spk.as_path(), bpc.as_path()], &path("gm_de440"), &path("pck00011"));
    let function = LineOfSight::new(Arc::new(e.expect("kernels load")), 399, 100_000.0);
    let by_hand = [PairDetector { id: 0, pair, function: function.expect("Earth has radii") }];
    let events = record(&s, &s.pairs);
    assert_eq!(events, record(&s, &by_hand));
    assert!(events.len() >= 2, "{} events", events.len());
    assert!(events.iter().all(|e| (e.detector, e.other) == (0, Some(SpacecraftId(1)))));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn a_moon_pair_loads_without_the_earth_axes() {
    let moon = with(2, "301").replace(", \"earth_bpc\"", "");
    assert!(parse(&moon, Format::Toml).is_ok());
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc"]
fn scenarios_that_differ_only_in_margin_refuse_each_others_checkpoint() {
    let wider = replaced("margin_m = 100000.0", "margin_m = 100001.0");
    let [a, b] = [TEXT, &wider].map(|t| parse(t, Format::Toml).expect("loads"));
    let run = Run::new(a.plan.clone(), &a.forces, &a.detectors, &a.pairs).expect("run starts");
    let mut bytes = vec![];
    write(&mut bytes, &a.plan, &a.physics, &run.checkpoint()).expect("writes to memory");
    assert!(read(&bytes[..], &a.plan, &a.physics).is_ok());
    let got = read(&bytes[..], &b.plan, &b.physics).expect_err("another margin");
    assert!(matches!(got, SnapshotError::PlanMismatch), "{got:?}");
}
