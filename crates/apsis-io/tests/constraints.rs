//! Constraints in the scenario file against ADR 0054: limits, terms, digests, refusals, and `leo-constraints.toml` run.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::access::{Access, Station};
use apsis_core::{ephemeris::Ephemeris, event::Shadow, force::Segment, frame::Geodetic};
use apsis_core::{kepler, propagator::EventFunction};
use apsis_io::dataset::locate;
use apsis_io::scenario::{ConstraintKind, Format, Scenario, ScenarioError, parse};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation};
use apsis_sim::{optimise::Element, run::Run, world::SpacecraftId, world::WorldState};
use hifitime::{Duration, Epoch, TimeScale};
use nalgebra::{Vector3, Vector6};
use std::sync::Arc;

const FILE: &str = include_str!("../../../scenarios/leo-constraints.toml");
const LEO: &str = include_str!("../../../scenarios/leo-24h.toml");
const MU: f64 = 3.986004418e14;
const INF: f64 = f64::INFINITY;
const TURIN: &str = "stations = [{ name = \"turin\", latitude_deg = 45.0, longitude_deg = 7.5, \
    height_m = 300.0, min_elevation_deg = 0.0 }]\n";

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn refusal(text: &str) -> ScenarioError {
    parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}"))
}

/// `FILE` with `entries` as its constraints, after the station Turin.
fn with(entries: &str) -> String {
    let (head, tail) = FILE.split_once("constraints = [").expect("key");
    let (_, spacecraft) = tail.split_once("\n[[spacecraft]]").expect("tables");
    format!("{head}{TURIN}constraints = [{entries}]\n[[spacecraft]]{spacecraft}")
}

fn band(s: &Scenario, i: usize) -> (Level, f64, f64) {
    let Limit::Band(level, lo, hi) = s.constraints[i].limit else { panic!("not a band") };
    (level, lo, hi)
}

#[test]
fn each_band_loads_to_its_limit_in_si_and_radians_and_its_term() {
    let (tilt, deg) = (Level::Element(Element::Inclination, MU), f64::to_radians);
    let sma = Level::Element(Element::SemiMajorAxis, MU);
    let ecc = Level::Element(Element::Eccentricity, MU);
    #[rustfmt::skip]
    let rows = [
        ("element", r#"quantity = "inclination_deg", at_least = 51.5, at_most = 51.7"#, tilt, deg(51.5), deg(51.7)),
        ("element", r#"quantity = "inclination_deg", at_most = 52.0"#, tilt, -INF, deg(52.0)),
        ("element", r#"quantity = "semi_major_axis_m", at_least = 7e6"#, sma, 7e6, INF),
        ("element", r#"quantity = "eccentricity", at_most = 0.1"#, ecc, -INF, 0.1),
        ("range", r#"to = "leo", at_least_m = 200.0"#, Level::Range(SpacecraftId(0)), 200.0, INF),
    ];
    for (kind, body, level, lo, hi) in rows {
        let entry = format!(r#"{{ {kind} = {{ name = "e", spacecraft = "chaser", {body} }} }}"#);
        let s = ok(&with(&entry));
        assert_eq!(band(&s, 0), (level, lo, hi), "{body}");
        assert_eq!(s.physics.constraints[0].kind, ConstraintKind::Band(level, lo, hi));
        assert_eq!(s.physics.constraints[0].spacecraft, SpacecraftId(1));
    }
}

#[test]
fn names_and_order_are_the_files() {
    let s = ok(FILE);
    let names: Vec<_> = s.physics.constraints.iter().map(|t| t.name.as_str()).collect();
    assert_eq!(names, ["tilt", "keepout"]);
    assert_eq!(s.constraints.iter().map(|c| c.spacecraft.0).collect::<Vec<_>>(), [0, 1]);
}

#[test]
fn a_file_without_the_key_has_none_and_a_constraint_changes_the_digest() {
    let none = ok(LEO);
    assert!(none.constraints.is_empty() && none.physics.constraints.is_empty());
    let text = |s: &Scenario| serde_json::to_string(&s.physics).expect("serialises");
    assert!(!text(&none).contains("constraints"));
    let loose = FILE.replace("at_least_m = 25000.0", "at_least_m = 26000.0");
    assert!(text(&ok(FILE)).contains("\"constraints\""));
    assert_ne!(text(&ok(FILE)), text(&ok(&loose)));
}

// Each row: its case, the entries, the key refused. `with` has the station "turin" and no ephemeris.
#[rustfmt::skip]
const REFUSALS: [(&str, &str, &str); 15] = [
    ("a repeated name", r#"{ range = { name = "k", spacecraft = "chaser", to = "leo", at_least_m = 1.0 } }, { range = { name = "k", spacecraft = "chaser", to = "leo", at_least_m = 1.0 } }"#, "constraints[1].range.name"),
    ("a name with a space", r#"{ range = { name = "a b", spacecraft = "chaser", to = "leo", at_least_m = 1.0 } }"#, "constraints[0].range.name"),
    ("an unknown spacecraft", r#"{ range = { name = "k", spacecraft = "x", to = "leo", at_least_m = 1.0 } }"#, "constraints[0].range.spacecraft"),
    ("an unknown range target", r#"{ range = { name = "k", spacecraft = "chaser", to = "x", at_least_m = 1.0 } }"#, "constraints[0].range.to"),
    ("a range with no bound", r#"{ range = { name = "k", spacecraft = "chaser", to = "leo" } }"#, "constraints[0].range.at_least_m"),
    ("an element with no bound", r#"{ element = { name = "k", spacecraft = "leo", quantity = "eccentricity" } }"#, "constraints[0].element.at_least"),
    ("an unknown quantity", r#"{ element = { name = "k", spacecraft = "leo", quantity = "raan_deg", at_most = 1.0 } }"#, "constraints[0].element.quantity"),
    ("an altitude without the radius", r#"{ altitude = { name = "k", spacecraft = "leo", at_least_m = 1.0 } }"#, "constraints[0].altitude.spacecraft"),
    ("no stations", r#"{ gap = { name = "k", spacecraft = "leo", stations = [], at_most_s = 1.0 } }"#, "constraints[0].gap.stations"),
    ("a repeated station", r#"{ contact = { name = "k", spacecraft = "leo", stations = ["turin", "turin"], at_least_s = 1.0 } }"#, "constraints[0].contact.stations"),
    ("an unknown station", r#"{ gap = { name = "k", spacecraft = "leo", stations = ["x"], at_most_s = 1.0 } }"#, "constraints[0].gap.stations"),
    ("a gap without the ephemeris", r#"{ gap = { name = "k", spacecraft = "leo", stations = ["turin"], at_most_s = 1.0 } }"#, "constraints[0].gap.ephemeris"),
    ("an eclipse without the ephemeris", r#"{ eclipse = { name = "k", spacecraft = "leo", body = 399, shadow = "umbra", at_most_s = 1.0 } }"#, "constraints[0].eclipse.ephemeris"),
    ("a subsystem level, refused by the run", r#"{ energy = { name = "k", spacecraft = "leo", at_least_wh = 1.0 } }"#, "constraints"),
    ("a range to itself, refused by the run", r#"{ range = { name = "k", spacecraft = "leo", to = "leo", at_least_m = 1.0 } }"#, "constraints"),
];

#[test]
fn each_refusal_is_at_its_key() {
    for (case, entries, key) in REFUSALS {
        let ScenarioError::Invalid { key: got, .. } = refusal(&with(entries)) else {
            panic!("{case}: not Invalid")
        };
        assert_eq!(got, key, "{case}");
    }
}

#[test]
fn an_element_without_a_gm_is_refused_at_its_quantity() {
    let orbit = "initial_state.cartesian = { position_m = [7e6, 0.0, 0.0], velocity_m_s = [0.0, 7000.0, 0.0] }";
    let entry = r#"{ element = { name = "k", spacecraft = "leo", quantity = "eccentricity", at_most = 0.1 } }"#;
    let text = with(entry).replace(
        "central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }",
        "central_body = { naif_id = 399 }",
    );
    let text = text.replace("forces = [\"point_mass\"]", "forces = []");
    let lines = text.lines().filter(|l| !l.contains("raan_deg"));
    let lines: Vec<_> = lines.map(|l| if l.contains("keplerian") { orbit } else { l }).collect();
    let cartesian = lines.join("\n");
    let ScenarioError::Invalid { key, .. } = refusal(&cartesian) else { panic!("not Invalid") };
    assert_eq!(key, "constraints[0].element.quantity");
}

#[test]
fn a_bound_in_the_wrong_unit_is_an_unknown_key() {
    #[rustfmt::skip]
    let rows = [
        (r#"{ gap = { name = "k", spacecraft = "leo", stations = ["turin"], at_least_s = 1.0 } }"#, "at_least_s"),
        (r#"{ eclipse = { name = "k", spacecraft = "leo", body = 399, shadow = "umbra", at_least_s = 1.0 } }"#, "at_least_s"),
        (r#"{ contact = { name = "k", spacecraft = "leo", stations = ["turin"], at_most_s = 1.0 } }"#, "at_most_s"),
    ];
    for (entry, key) in rows {
        let ScenarioError::Toml(e) = refusal(&with(entry)) else {
            panic!("{entry}: not a parse error")
        };
        assert!(e.to_string().contains(&format!("unknown field `{key}`")), "{e}");
    }
}

/// Violations, least margins and every sample of a run.
type Found = (Vec<Violation>, Vec<Option<(f64, Epoch)>>, Vec<WorldState>);

fn go(s: &Scenario, cs: &[Constraint]) -> Found {
    let mut run = Run::new(s.plan.clone(), &s.forces, &[], &[]).expect("valid plan");
    run.constrain(cs).expect("valid constraints");
    let (mut found, mut samples) = (vec![], vec![]);
    while let Some(w) = run.next_sample().expect("propagates") {
        samples.push(w.clone());
        found.extend_from_slice(run.violations());
    }
    found.extend_from_slice(run.violations());
    (found, run.least(), samples)
}

#[test]
fn the_files_constraints_run_as_the_same_limits_built_by_hand() {
    let (deg, s) = (f64::to_radians, ok(FILE));
    let tilt = Level::Element(Element::Inclination, MU);
    let by_hand = [
        Constraint { spacecraft: SpacecraftId(0), limit: Limit::Band(tilt, deg(51.5), deg(51.7)) },
        Constraint {
            spacecraft: SpacecraftId(1),
            limit: Limit::Band(Level::Range(SpacecraftId(0)), 25000.0, INF),
        },
    ];
    let (got, least, _) = go(&s, &s.constraints);
    let (want, want_least, _) = go(&s, &by_hand);
    assert!(want.iter().any(|v| v.constraint == 1), "the keep-out is broken");
    assert!(want_least.iter().all(Option::is_some));
    assert_eq!((got, least), (want, want_least));
}

#[test]
fn a_range_between_segments_starting_at_different_epochs_ends_where_the_samples_interpolate_to_it()
{
    // The burn gives the chaser a segment from 3600 s the leader does not have. Each 60 s interval of the samples is a
    // cubic Hermite curve of the relative position (error h^4/384 |x''''| = 7e-4 m): its crossings of 25 km, over a
    // range rate of about 6 m/s (1.5 n da, da = 2 a dv / v), are the ends to 2e-4 s, under the 1e-3 s bound.
    let s = ok(FILE);
    let (got, _, samples) = go(&s, &s.constraints);
    let d = |i: usize| {
        let (a, b) = (samples[i].spacecraft[1].orbit, samples[i].spacecraft[0].orbit);
        (a.epoch, a.position - b.position, a.velocity - b.velocity)
    };
    let g = |p: &Vector3<f64>| p.norm() - 25000.0;
    let (mut start, mut end) = (vec![], vec![]);
    for i in 1..samples.len() {
        let ((e0, p0, v0), (_, p1, v1)) = (d(i - 1), d(i));
        if (g(&p0) < 0.0) == (g(&p1) < 0.0) {
            continue;
        }
        let at = |u: f64| {
            let (u2, u3) = (u * u, u * u * u);
            p0 * (2.0 * u3 - 3.0 * u2 + 1.0)
                + v0 * (60.0 * (u3 - 2.0 * u2 + u))
                + p1 * (3.0 * u2 - 2.0 * u3)
                + v1 * (60.0 * (u3 - u2))
        };
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..60 {
            let m = f64::midpoint(lo, hi);
            if (g(&at(m)) < 0.0) == (g(&p0) < 0.0) { lo = m } else { hi = m }
        }
        let t = e0 + Duration::from_seconds(60.0 * lo);
        if g(&p0) < 0.0 { end.push(t) } else { start.push(t) }
    }
    let keepout: Vec<_> = got.iter().filter(|v| v.constraint == 1).collect();
    assert_eq!((keepout.len(), start.len()), (1, 1), "{keepout:?}");
    let near = |a: Option<Epoch>, b: Option<&Epoch>| {
        a.zip(b.copied()).is_some_and(|(a, b)| (a - b).to_seconds().abs() < 1e-3)
    };
    assert!(near(keepout[0].start, start.first()), "{keepout:?} {start:?}");
    assert!(near(keepout[0].end, end.first()), "{keepout:?} {end:?}");
}

/// Turin's passes in the first 172 800 s of `s`, (rise, set) s from its start, by bisection on `Access::value`.
fn passes(s: &Scenario) -> Vec<(f64, f64)> {
    let path = |name| locate(name).expect("cached");
    let spk = [path("de440s"), path("earth_bpc")];
    let e = Ephemeris::load(&[&spk[0], &spk[1]], &path("gm_de440"), &path("pck00011"));
    let e = Arc::new(e.expect("kernels"));
    let (latitude, longitude) = (45.0_f64.to_radians(), 7.5_f64.to_radians());
    let location = Geodetic { latitude, longitude, height: 300.0 };
    let station = Station { location, mask: vec![(0.0, 0.0)], availability: None };
    let access = Access::new(e.clone(), station);
    let orbit = s.plan.world.state().spacecraft[0].orbit;
    let (epoch, frame, mass, mu) =
        (orbit.epoch.to_time_scale(TimeScale::TT), orbit.frame, 500.0, e.gm(399).expect("GM"));
    #[rustfmt::skip]
    let segment = Segment { epoch, frame, mass, thrust: None, drag: None, radiation: None, inertia: None, flight: None };
    let g = |t: f64| {
        let x = kepler::propagate(&orbit, mu, t);
        let y = Vector6::from_iterator(x.position.iter().chain(x.velocity.iter()).copied());
        access.value(&segment, t, &y)
    };
    let root = |mut a: f64, mut b: f64| {
        for _ in 0..50 {
            let m = f64::midpoint(a, b);
            if (g(m) < 0.0) == (g(a) < 0.0) { a = m } else { b = m }
        }
        a
    };
    let mut passes = vec![];
    for k in 0..5760 {
        let t = f64::from(k) * 30.0;
        match (g(t) < 0.0, g(t + 30.0) < 0.0) {
            (true, false) => passes.push((root(t, t + 30.0), f64::NAN)),
            (false, true) => passes.last_mut().expect("open").1 = root(t, t + 30.0),
            _ => {}
        }
    }
    passes
}

/// `LEO` without its burn, on the ephemeris, with Turin and `entry` as its constraint, then the `edits`.
fn on_ephemeris(entry: &str, edits: &[(&str, &str)]) -> String {
    let eph = "central_body = { naif_id = 399 }\n\
        ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }";
    let text = LEO.replace("central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }", eph);
    let text = text.replace("maneuvers =", "# ");
    let text =
        text.replace("[[spacecraft]]", &format!("{TURIN}constraints = [{entry}]\n[[spacecraft]]"));
    edits.iter().fold(text, |t, (from, to)| t.replace(from, to))
}

// The orientation (earth_bpc) covers 1970 to 2120 here, the kernels (de440s) the Sun and Earth but not Jupiter.
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_ephemeris_must_cover_the_run_and_the_body_have_radii() {
    let gap =
        r#"{ gap = { name = "g", spacecraft = "leo", stations = ["turin"], at_most_s = 1.0 } }"#;
    let e = |b| {
        format!(
            r#"{{ eclipse = {{ name = "x", spacecraft = "leo", body = {b}, shadow = "umbra", at_most_s = 1.0 }} }}"#
        )
    };
    let long = [("duration_s = 86400.0", "duration_s = 3.5e9")];
    let early = [("2025-06-01", "1960-06-01"), ("duration_s = 86400.0", "duration_s = 8.64e8")];
    #[rustfmt::skip]
    let rows = [
        ("a gap the orientation covers", gap.to_string(), &[][..], None),
        ("an eclipse of the Earth", e(399), &[], None),
        ("an eclipse of the Sun", e(10), &[], Some("body")),
        ("an eclipse of a body without radii", e(5), &[], Some("body")),
        ("an eclipse of a body the kernels lack", e(599), &[], Some("body")),
        ("a gap to a run past the orientation", gap.to_string(), &long[..], Some("ephemeris")),
        ("a gap from a run before it", gap.to_string(), &early[..], Some("ephemeris")),
    ];
    for (case, entry, edits, key) in rows {
        let text = on_ephemeris(&entry, edits);
        let Some(key) = key else {
            ok(&text);
            continue;
        };
        let ScenarioError::Invalid { key: got, .. } = refusal(&text) else {
            panic!("{case}: not Invalid")
        };
        assert!(got.ends_with(key), "{case}: {got}");
    }
}

/// A limit's variant, its stations and its L, s.
fn shape(l: &Limit) -> (&'static str, usize, f64) {
    match l {
        Limit::LongestGap(a, l) => ("gap", a.len(), *l),
        Limit::LongestEclipse(_, l) => ("eclipse", 0, *l),
        Limit::LeastContactPerDay(a, l) => ("contact", a.len(), *l),
        Limit::Band(..) => ("band", 0, 0.0),
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn each_ephemeris_kind_loads_to_its_term_and_limit() {
    // pck00011: the Earth's equatorial radius is 6378.1366 km.
    #[rustfmt::skip]
    let entries = r#"{ altitude = { name = "a", spacecraft = "leo", at_least_m = 3e5, at_most_m = 1e6 } },
        { gap = { name = "g", spacecraft = "leo", stations = ["turin"], at_most_s = 600.0 } },
        { eclipse = { name = "e", spacecraft = "leo", body = 399, shadow = "penumbra", at_most_s = 900.0 } },
        { contact = { name = "c", spacecraft = "leo", stations = ["turin"], at_least_s = 1800.0 } }"#;
    let s = ok(&on_ephemeris(entries, &[]));
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    let turin = vec![Station { location, mask: vec![(0.0, 0.0)], availability: None }];
    let kinds: Vec<_> = s.physics.constraints.iter().map(|t| t.kind.clone()).collect();
    let Limit::Band(Level::Altitude(radius), lo, hi) = s.constraints[0].limit else {
        panic!("altitude is not a band of altitude")
    };
    assert!((radius - 6_378_136.6).abs() < 1e-6, "{radius}");
    assert_eq!(kinds[0], ConstraintKind::Band(Level::Altitude(radius), 3e5, 1e6));
    assert_eq!((lo, hi), (3e5, 1e6));
    assert_eq!(kinds[1], ConstraintKind::LongestGap(turin.clone(), 600.0));
    assert_eq!(shape(&s.constraints[1].limit), ("gap", 1, 600.0));
    assert_eq!(kinds[2], ConstraintKind::LongestEclipse(399, Shadow::Penumbra, 900.0));
    assert_eq!(shape(&s.constraints[2].limit), ("eclipse", 0, 900.0));
    assert_eq!(kinds[3], ConstraintKind::LeastContactPerDay(turin, 1800.0));
    assert_eq!(shape(&s.constraints[3].limit), ("contact", 1, 1800.0));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn contact_windows_run_from_the_plan_start_and_cut_a_pass_at_their_edge() {
    // The plan starts at 12:00 UTC, not a whole ET day, and runs 2.5 days: two windows. Passes cut by hand: 1e-5 s.
    let entry = r#"{ contact = { name = "d", spacecraft = "leo", stations = ["turin"], at_least_s = 86400.0 } }"#;
    let s = ok(&on_ephemeris(entry, &[("duration_s = 86400.0", "duration_s = 216000.0")]));
    let (day, passes) = (86_400.0, passes(&s));
    assert!(
        passes.iter().any(|p| p.0 < day && day < p.1),
        "a pass crosses the first edge: {passes:?}"
    );
    // A window is 86 400 ET s, which is 24 us more than TT s at its first edge: the hand cut moves with it.
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let edge = |k: f64| {
        let at = start.to_time_scale(TimeScale::ET) + Duration::from_seconds(k * day);
        (at.to_time_scale(TimeScale::TT) - start.to_time_scale(TimeScale::TT)).to_seconds()
    };
    let total = |k: f64| {
        let cut = |p: &(f64, f64)| (p.1.min(edge(k + 1.0)) - p.0.max(edge(k))).max(0.0);
        passes.iter().map(cut).sum::<f64>()
    };
    let (got, _, _) = go(&s, &s.constraints);
    assert_eq!(got.len(), 2, "{got:?}");
    for (k, v) in (0..).zip(&got) {
        let want = total(f64::from(k)) - day;
        assert!((v.worst - want).abs() < 1e-5, "day {k}: {v:?} against {want}");
    }
}
