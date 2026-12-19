//! Constraints with the Sun and stations in the run (ADR 0054) against CSPICE `gfoclt` and `gfposc` tables and a closed form.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::event::{Discs, Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{kepler, state::CartesianState as State};
use apsis_sim::constraint::{Constraint, Limit, Violation};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::Schedule;
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::{env, f64::consts::PI, path::Path, sync::Arc};

const EARTH: FrameId = FrameId::EARTH_J2000;
const DAY: f64 = 86_400.0;
/// The core tests' bounds: gfoclt is trusted to 1e-5 s (ADR 0018), gfposc to 1e-6 s (ADR 0026, 0054).
const ECLIPSE_TOL: f64 = 1e-5;
const PASS_TOL: f64 = 1e-6;
const LEO: [f64; 6] = [6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389];
const TURIN: [f64; 6] = [
    5896957.499957076,
    3404609.9999999995,
    0.0,
    -2388.063276978523,
    4136.246927416231,
    6025.971999802136,
];

fn ephemeris(kernels: &[&str]) -> Arc<Ephemeris> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let spk: Vec<_> = kernels.iter().map(|k| var(k)).collect();
    let paths: Vec<_> = spk.iter().map(Path::new).collect();
    let loaded = Ephemeris::load(&paths, Path::new(&var("GM_DE440")), Path::new(&var("PCK00011")));
    Arc::new(loaded.expect("kernels load"))
}

fn state(et: f64, y: [f64; 6]) -> State {
    let v = |r: std::ops::Range<usize>| Vector3::from_column_slice(&y[r]);
    State { epoch: Epoch::from_et_seconds(et), frame: EARTH, position: v(0..3), velocity: v(3..6) }
}

/// One spacecraft, `end` s, 60 s output, DOP853 at rtol = atol = 1e-13.
fn plan(s: State, end: f64) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method, max_steps: 1_000_000 },
        mass_properties: None,
        subsystems: None,
    };
    let sc = SpacecraftState {
        orbit: s,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: None,
    };
    let world = World::new([config].into(), WorldState { spacecraft: vec![sc] });
    let (end, output) = (s.epoch + Duration::from_seconds(end), Duration::from_seconds(60.0));
    Plan { world: world.expect("lengths"), end, output, schedule: Schedule::new(vec![]) }
}

/// Every violation of `cs` over the run and each constraint's least margin at its end.
fn go(e: &Ephemeris, p: Plan, cs: &[Constraint]) -> (Vec<Violation>, Vec<Option<(f64, Epoch)>>) {
    let f: Vec<Vec<Box<dyn ForceModel>>> =
        vec![vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })]];
    let mut run = Run::new(p, &f, &[], &[]).expect("valid plan");
    run.constrain(cs).expect("valid constraints");
    let mut found = vec![];
    loop {
        let more = run.next_sample().expect("propagates").is_some();
        found.extend_from_slice(run.violations());
        if !more {
            break;
        }
    }
    (found, run.least())
}

fn within(got: Option<Epoch>, want: Option<Epoch>, tol: f64) -> bool {
    got.zip(want).is_some_and(|(g, w)| (g - w).to_seconds().abs() < tol)
        || got.is_none() && want.is_none()
}

fn et(t: f64) -> Epoch {
    Epoch::from_et_seconds(t)
}

/// The Sun from the Earth's centre, apparent as in `apsis_core::event`: its direction one light time ago.
fn sun(e: &Ephemeris, epoch: Epoch) -> Vector3<f64> {
    let at = |back: f64| {
        e.state(10, EARTH, epoch - Duration::from_seconds(back)).expect("covered").position
    };
    let d = at(0.0).norm();
    at(d / 299_792_458.0).normalize() * d
}

#[test]
#[ignore = "dataset: de440s"]
fn longest_eclipse_at_zero_beta() {
    // A circular 6878 km orbit through the Sun's direction at the start, with the velocity along the J2000 pole crossed with it, so the plane contains the Sun's direction and beta is 0
    // (to 0.04 deg in the 5677 s). ADR 0018's umbra edge is c = b - a (`Discs::umbra` = 0); its roots by bisection on
    // the Kepler orbit and the apparent Sun give ingress and egress. Violation: start ingress + L, end egress,
    // worst L - length, at egress; 1e-3 s (ADR 0054).
    let (e, l) = (ephemeris(&["DE440S"]), 1000.0);
    let (mu, t0) = (e.gm(399).expect("GM"), et(795_700_800.0));
    let (s, z) = (sun(&e, t0).normalize(), Vector3::z());
    let speed = (mu / LEO[0]).sqrt();
    let orbit = State {
        position: s * LEO[0],
        velocity: z.cross(&s).normalize() * speed,
        ..state(795_700_800.0, LEO)
    };
    let period = 2.0 * PI * (LEO[0].powi(3) / mu).sqrt();
    let at = |t: f64| Epoch::from_tt_duration(t0.to_tt_duration() + Duration::from_seconds(t));
    let g = |t: f64| {
        let r = kepler::propagate(&orbit, mu, t).position;
        Discs::new(
            &r,
            &sun(&e, at(t)),
            e.radius(399).expect("radius"),
            e.radius(10).expect("radius"),
        )
        .umbra()
    };
    let root = |mut a: f64, mut b: f64| {
        for _ in 0..60 {
            let m = f64::midpoint(a, b);
            if (g(m) < 0.0) == (g(a) < 0.0) { a = m } else { b = m }
        }
        a
    };
    let (ingress, egress) = (root(0.0, period / 2.0), root(period / 2.0, period));
    let umbra = Eclipse::new(e.clone(), 399, Shadow::Umbra).expect("radius known");
    let cs = [Constraint { spacecraft: SpacecraftId(0), limit: Limit::LongestEclipse(umbra, l) }];
    let (got, _) = go(&e, plan(orbit, period), &cs);
    assert_eq!(got.len(), 1);
    let (v, length) = (got[0], egress - ingress);
    assert!(
        within(v.start, Some(at(ingress + l)), 1e-3) && within(v.end, Some(at(egress)), 1e-3),
        "{v:?}"
    );
    assert!((v.worst - (l - length)).abs() < 1e-3 && within(Some(v.at), v.end, 1e-3), "{v:?}");
}

const EVENTS: &str = include_str!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../apsis-core/tests/data/eclipse_events.csv"
));
const PASSES: &str = include_str!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../apsis-core/tests/data/access_passes.csv"
));

/// The pairs of numbers after `key` in the lines of `csv` that begin with it.
fn table(csv: &str, key: &str) -> Vec<(String, f64)> {
    let rows = csv.lines().filter_map(|l| l.strip_prefix(key)?.split_once(','));
    rows.map(|(a, b)| (a.to_string(), b.parse().expect("number"))).collect()
}

#[test]
#[ignore = "dataset: de440s"]
fn eclipse_matches_gfoclt() {
    // The table's LEO umbra entries and exits; each eclipse lasts over 2137 s, so L = 1000 s is under all: violation
    // from entry + L to exit, worst L - (exit - entry) at exit, least the longest. Bound 1e-5 s (gfoclt's trust), twice
    // that for a length.
    let (e, l, t0) = (ephemeris(&["DE440S"]), 1000.0, 795_700_800.0);
    let times: Vec<_> = table(EVENTS, "leo,apparent,umbra,").into_iter().map(|r| r.1).collect();
    let umbra = Eclipse::new(e.clone(), 399, Shadow::Umbra).expect("radius known");
    let cs = [Constraint { spacecraft: SpacecraftId(0), limit: Limit::LongestEclipse(umbra, l) }];
    let (got, least) = go(&e, plan(state(t0, LEO), DAY), &cs);
    assert_eq!(got.len(), times.len() / 2);
    for (v, w) in got.iter().zip(times.chunks(2)) {
        assert!(
            within(v.start, Some(et(t0 + w[0] + l)), ECLIPSE_TOL)
                && within(v.end, Some(et(t0 + w[1])), ECLIPSE_TOL),
            "{v:?} {w:?}"
        );
        assert!(
            (v.worst - (l - (w[1] - w[0]))).abs() < 2.0 * ECLIPSE_TOL
                && within(Some(v.at), v.end, ECLIPSE_TOL),
            "{v:?}"
        );
    }
    let longest = got.iter().min_by(|a, b| a.worst.total_cmp(&b.worst)).expect("violations");
    let (value, epoch) = least[0].expect("runs ended");
    assert!(
        (value - longest.worst).abs() < 1e-9 && Some(epoch) == longest.end,
        "{value} at {epoch}"
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn gap_and_contact_match_gfposc() {
    // A pass split by an interior window edge is not run here (the table is 24 h); the tally's tests cover the split.
    // Turin's mask-0 passes over the table's 24 h. Gaps run between them from the start to the end: those over L = 500 s
    // violate, from their start + L (`None` for the first, open at the first epoch) to the next pass, worst L - length at
    // its start. The one window is the whole run, so its edge is the plan's end: contact is the passes' total, under
    // 6000 s, worst total - 6000. 1e-6 s an edge (gfposc, ADR 0026), so 2e-6 s a gap and 16 edges for the total.
    let (e, t0, gap, least_contact) =
        (ephemeris(&["DE440S", "EARTH_BPC"]), 802_048_000.0, 500.0, 6000.0);
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    let access =
        || Access::new(e.clone(), Station { location, mask: vec![(0.0, 0.0)], availability: None });
    let limits = [
        Limit::LongestGap(vec![access()], gap),
        Limit::LeastContactPerDay(vec![access()], least_contact),
    ];
    let cs = limits.map(|limit| Constraint { spacecraft: SpacecraftId(0), limit });
    let (got, least) = go(&e, plan(state(t0, TURIN), DAY), &cs);
    let passes: Vec<_> = table(PASSES, "399901.0,0.0,")
        .iter()
        .map(|r| (r.0.parse().expect("number"), r.1))
        .collect();
    let edges: Vec<f64> =
        [0.0].into_iter().chain(passes.iter().flat_map(|p| [p.0, p.1])).chain([DAY]).collect();
    let want: Vec<_> = (edges.chunks(2).filter(|g| g[1] - g[0] > gap))
        .map(|g| {
            let end = (g[1] < DAY).then(|| et(t0 + g[1]));
            ((g[0] > 0.0).then(|| et(t0 + g[0] + gap)), end, gap - (g[1] - g[0]))
        })
        .collect();
    let worst = want.iter().map(|w| w.2).fold(f64::MAX, f64::min);
    let gaps: Vec<_> = got.iter().filter(|v| v.constraint == 0).collect();
    assert_eq!(gaps.len(), want.len());
    for (v, (start, end, w)) in gaps.iter().zip(&want) {
        assert!(within(v.start, *start, PASS_TOL) && within(v.end, *end, PASS_TOL), "{v:?}");
        assert!((v.worst - w).abs() < 2.0 * PASS_TOL, "{v:?}");
    }
    let total: f64 = passes.iter().map(|p| p.1 - p.0).sum();
    let day: Vec<_> = got.iter().filter(|v| v.constraint == 1).collect();
    assert_eq!(day.len(), 1);
    assert!(
        within(day[0].start, Some(et(t0)), PASS_TOL)
            && within(day[0].end, Some(et(t0 + DAY)), PASS_TOL),
        "{day:?}"
    );
    assert!((day[0].worst - (total - least_contact)).abs() < 16.0 * PASS_TOL, "{day:?}");
    // `least`: the longest gap's margin at its end, and the day's.
    assert!(
        (least[0].expect("gaps").0 - worst).abs() < 2.0 * PASS_TOL
            && (least[1].expect("a day").0 - day[0].worst).abs() < 1e-9
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn constrain_refuses_lengths_it_cannot_judge() {
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let location = Geodetic { latitude: 0.7, longitude: 0.1, height: 300.0 };
    let access =
        || Access::new(e.clone(), Station { location, mask: vec![(0.0, 0.0)], availability: None });
    let limit = |kind: &str, l: f64| match kind {
        "gap" => Limit::LongestGap(vec![access()], l),
        "contact" => Limit::LeastContactPerDay(vec![access()], l),
        _ => Limit::LongestEclipse(
            Eclipse::new(e.clone(), 399, Shadow::Umbra).expect("radius known"),
            l,
        ),
    };
    let (nan, inf) = (f64::NAN, f64::INFINITY);
    let rows = [
        ("gap", 100.0, DAY, true),
        ("contact", DAY, DAY, true),
        ("eclipse", 100.0, DAY, true),
        ("gap", 0.0, DAY, false),
        ("gap", -1.0, DAY, false),
        ("gap", nan, DAY, false),
        ("gap", inf, DAY, false),
        ("eclipse", 0.0, DAY, false),
        ("eclipse", inf, DAY, false),
        ("contact", 0.0, DAY, false),
        ("contact", nan, DAY, false),
        ("contact", DAY + 1.0, DAY, false),
        ("contact", 100.0, DAY - 1.0, false),
    ];
    for (kind, l, end, ok) in rows {
        let cs = [Constraint { spacecraft: SpacecraftId(0), limit: limit(kind, l) }];
        let f: Vec<Vec<Box<dyn ForceModel>>> = vec![vec![Box::new(PointMass { mu: 1e14 })]];
        let mut run =
            Run::new(plan(state(802_048_000.0, TURIN), end), &f, &[], &[]).expect("valid plan");
        let want = if ok { Ok(()) } else { Err(RunError::InvalidPlan) };
        assert_eq!(run.constrain(&cs), want, "{kind} with L {l} over {end} s");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn least_is_none_until_a_run_ends_or_a_window_is_judged_and_where_no_margin_exists() {
    // Amendment items 4 to 6: sample 0 folds no piece; `LongestEclipse` has a least once its first run has ended (the
    // table's first exit; a call folds whole steps up to its point, so none before); `LeastContactPerDay` once its
    // window is judged, at the plan's end. Outside the kernels' coverage the margin is NaN: no run, no least.
    let (e, t0) = (ephemeris(&["DE440S", "EARTH_BPC"]), 795_700_800.0);
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    let access =
        || Access::new(e.clone(), Station { location, mask: vec![(0.0, 0.0)], availability: None });
    let umbra = Eclipse::new(e.clone(), 399, Shadow::Umbra).expect("radius known");
    let limits = [
        Limit::LongestGap(vec![access()], 500.0),
        Limit::LongestEclipse(umbra, 1000.0),
        Limit::LeastContactPerDay(vec![access()], 6000.0),
    ];
    let cs = limits.map(|limit| Constraint { spacecraft: SpacecraftId(0), limit });
    let exit = et(t0 + table(EVENTS, "leo,apparent,umbra,")[1].1);
    let f: Vec<Vec<Box<dyn ForceModel>>> =
        vec![vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })]];
    let mut run = Run::new(plan(state(t0, LEO), DAY), &f, &[], &[]).expect("valid plan");
    run.constrain(&cs).expect("valid constraints");
    assert_eq!(run.least(), [None, None, None], "before any call");
    let mut rows = vec![];
    loop {
        let point = run.next_sample().expect("propagates").map(|w| w.spacecraft[0].orbit.epoch);
        rows.push((point, run.least()));
        if point.is_none() {
            break;
        }
    }
    assert_eq!(rows[0].1, [None, None, None], "after sample 0");
    for (point, least) in &rows[..rows.len() - 1] {
        let point = point.expect("samples");
        assert!(point >= exit || least[1].is_none(), "eclipse least at {point}");
        assert!(point >= et(t0 + DAY) || least[2].is_none(), "contact least at {point}");
    }
    assert!(rows.last().expect("calls").1[1..].iter().all(Option::is_some));
    let (got, least) = go(&e, plan(state(1e10, LEO), 3600.0), &cs[1..2]);
    assert!(got.is_empty() && least == [None], "{got:?} {least:?}");
}
