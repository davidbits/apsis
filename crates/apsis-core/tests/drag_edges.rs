//! NRLMSISE-00's density jumps as integrator edges (ADR 0034, with ADR 0028's mechanism). Needs the Earth kernels and
//! the pinned space-weather file, so every test is ignored without the datasets.

use apsis_core::atmosphere::{
    Activity, Atmosphere, Drag, DragArea, Exponential, Jump, Nrlmsise00, Weather,
};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::propagator::{
    Checkpoint, EventFunction, Integrator, Method, Propagator, propagate,
};
use apsis_core::space_weather::SpaceWeather;
use apsis_core::state::CartesianState;
use apsis_core::time::{parse_utc, utc_day};
use hifitime::{Epoch, TimeUnits};
use nalgebra::{Rotation3, Vector3, Vector6};
use std::{env, fs::File, io::BufReader, path::Path, sync::Arc, sync::LazyLock};

/// ADR 0028's `EDGE_MARGIN`, s.
const MARGIN: f64 = 1e-3;
const SPAN: f64 = 6.0 * 3600.0;
const MASS: f64 = 500.0;
/// The header's activity of `orekit_arc_drag.csv`: F10.7 and its mean 150, every ap 15.
const ACTIVITY: Activity = Activity { f107: 150.0, f107_average: 150.0, ap: 15.0 };
const HEIGHT: f64 = 300e3;

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

static EPHEMERIS: LazyLock<Arc<Ephemeris>> = LazyLock::new(|| {
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels =
        Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck));
    Arc::new(kernels.expect("kernels load"))
});

static RECORD: LazyLock<Arc<SpaceWeather>> = LazyLock::new(|| {
    let file = File::open(var("SPACE_WEATHER")).expect("opens");
    Arc::new(SpaceWeather::read_cssi(BufReader::new(file)).expect("pinned file reads"))
});

fn utc(label: &str) -> Epoch {
    parse_utc(&format!("{label}Z")).expect("UTC label")
}

fn constant() -> Arc<dyn Atmosphere> {
    Arc::new(Nrlmsise00::new(Weather::Constant(ACTIVITY)))
}

fn record() -> Arc<dyn Atmosphere> {
    Arc::new(Nrlmsise00::new(Weather::Record(RECORD.clone())))
}

fn drag(atmosphere: Arc<dyn Atmosphere>) -> Drag {
    Drag::new(atmosphere, EPHEMERIS.clone(), DragArea { coefficient: 2.2, area: 4.0 })
}

fn segment(epoch: Epoch) -> Segment {
    Segment { epoch, frame: FrameId::EARTH_J2000, mass: MASS, thrust: None }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn jumps_are_the_seven_heights_the_antimeridian_and_the_day_or_slot_boundaries() {
    let heights = [160e3, 200e3, 240e3, 250e3, 300e3, 320e3, 450e3].map(Jump::Height);
    let with = |last| [&heights[..], &[Jump::Antimeridian, last]].concat();
    let cases = [
        (constant(), with(Jump::Midnight)),
        (record(), with(Jump::ThreeHourly)),
        (Arc::new(Exponential) as Arc<dyn Atmosphere>, vec![]),
    ];
    for (atmosphere, want) in cases {
        let got = atmosphere.jumps();
        assert_eq!(got.len(), want.len(), "{got:?}");
        assert!(want.iter().all(|j| got.contains(j)), "{got:?}");
        assert_eq!(drag(atmosphere).edges().len(), want.len());
    }
}

/// The edge of `jump` of a `Drag` on the atmosphere that has it: its edges follow its jumps in order.
struct Edge(Drag, usize);

impl Edge {
    fn new(jump: Jump) -> Self {
        let atmosphere = if jump == Jump::ThreeHourly { record() } else { constant() };
        Self(
            drag(atmosphere.clone()),
            atmosphere.jumps().iter().position(|j| *j == jump).expect("the jump is listed"),
        )
    }

    fn value(&self, epoch: Epoch, y: &Vector6<f64>) -> f64 {
        self.0.edges()[self.1].value(&segment(epoch), 0.0, y)
    }

    /// Whether the value changes sign between one second before and one second after `epoch`.
    fn flips(&self, epoch: Epoch) -> bool {
        let at = |e| self.value(e, &Vector6::zeros());
        at(epoch - 1.seconds()) * at(epoch + 1.seconds()) < 0.0
    }
}

/// The J2000 state at a geodetic point (deg, deg, m) at `epoch`, at rest in ITRF93 axes.
fn at_point(epoch: Epoch, (lat, lon, height): (f64, f64, f64)) -> Vector6<f64> {
    let g = Geodetic { latitude: lat.to_radians(), longitude: lon.to_radians(), height };
    let (rotation, _) =
        EPHEMERIS.rotation(FrameId::EARTH_ITRF93.orientation, epoch).expect("rotation");
    let r = rotation.transpose() * g.itrf93();
    Vector6::new(r.x, r.y, r.z, 0.0, 0.0, 0.0)
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn the_height_edge_changes_sign_at_300_km_of_geodetic_height_only() {
    let (edge, epoch) = (Edge::new(Jump::Height(HEIGHT)), utc("2024-05-10T12:00:00"));
    // 45 deg: a geocentric height is 10.7 km off the geodetic one. Heights 1e5 m and 1 mm from the jump.
    for below in [1e5, 1e3, 10.0, 1e-3] {
        for (sign, h) in [(-1.0, HEIGHT - below), (1.0, HEIGHT + below)] {
            let got = edge.value(epoch, &at_point(epoch, (45.0, 10.0, h)));
            assert_eq!(got.signum(), sign, "height {h}: {got}");
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn the_antimeridian_edge_changes_sign_at_longitude_180_only() {
    let (edge, epoch) = (Edge::new(Jump::Antimeridian), utc("2024-05-10T12:00:00"));
    let y = |lon| edge.value(epoch, &at_point(epoch, (10.0, lon, 4e5)));
    let flips = |a, b| y(a) * y(b) < 0.0;
    // ADR 0034: the y of ITRF93 where x < 0, else NaN: none at 0 deg (NaN), none on one side of 180.
    assert!(flips(179.999, -179.999) && flips(170.0, -170.0));
    assert!(!flips(0.001, -0.001) && !flips(170.0, 179.999) && !flips(-170.0, -179.999));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn midnight_and_slot_edges_change_sign_one_second_each_side_of_their_boundaries_only() {
    let (midnight, three_hourly) = (Edge::new(Jump::Midnight), Edge::new(Jump::ThreeHourly));
    let day = utc("2024-05-10T00:00:00");
    for k in 0..=8 {
        let boundary = day + (3 * k).hours();
        assert!(three_hourly.flips(boundary), "{k} slots");
        assert_eq!(midnight.flips(boundary), k % 8 == 0, "{k} slots");
    }
    for edge in [&midnight, &three_hourly] {
        assert!(!edge.flips(day + 90.minutes()));
        assert!(!edge.flips(day + 22.hours() + 30.minutes()));
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn the_day_ends_after_the_leap_second_of_2016_12_31() {
    // 23:59:60 starts 86400 s after that day's midnight and belongs to it (`time::utc_day`): the day ends at 00:00:00.
    let end = utc("2017-01-01T00:00:00");
    for edge in [Edge::new(Jump::Midnight), Edge::new(Jump::ThreeHourly)] {
        let at = |e| edge.value(e, &Vector6::zeros());
        let [before, leap, after] =
            [end - 1500.milliseconds(), end - 500.milliseconds(), end + 500.milliseconds()].map(at);
        assert!(before * leap > 0.0, "{before} {leap}");
        assert!(before * after < 0.0, "{before} {leap} {after}");
    }
}

/// A near-circular orbit at 300 km, `orekit_arc_drag.csv`'s: a 6678 km, e 0.001, i 51.6, node 30, argument of
/// periapsis 0 and true anomaly 0 deg, in J2000 axes, by Vallado Algorithm 10 (perifocal to inertial).
fn orbit(epoch: Epoch, mu: f64) -> CartesianState {
    let (a, e) = (6.678e6, 0.001);
    let to_inertial = Rotation3::from_axis_angle(&Vector3::z_axis(), 30.0_f64.to_radians())
        * Rotation3::from_axis_angle(&Vector3::x_axis(), 51.6_f64.to_radians());
    let speed = (mu / (a * (1.0 - e * e))).sqrt() * (1.0 + e);
    CartesianState {
        epoch,
        frame: FrameId::EARTH_J2000,
        position: to_inertial * (Vector3::x() * a * (1.0 - e)),
        velocity: to_inertial * (Vector3::y() * speed),
    }
}

fn setup(
    start: &str,
    atmosphere: Arc<dyn Atmosphere>,
) -> (CartesianState, Vec<Box<dyn ForceModel>>) {
    let mu = EPHEMERIS.gm(399).expect("gm");
    let forces: Vec<Box<dyn ForceModel>> =
        vec![Box::new(PointMass { mu }), Box::new(drag(atmosphere))];
    (orbit(utc(start), mu), forces)
}

fn integrator(tolerance: f64) -> Integrator {
    Integrator { method: Method::Dop853 { rtol: tolerance, atol: tolerance }, max_steps: 1_000_000 }
}

/// The record from 11:00 UTC (slots at 12:00 and 15:00) and the constants from 22:00 (midnight), 6 h each.
fn runs() -> [(&'static str, Arc<dyn Atmosphere>, usize); 2] {
    [("2024-05-10T11:00:00", record(), 2), ("2024-05-10T22:00:00", constant(), 1)]
}

fn finish(mut p: Propagator<'_>) -> Vec<Checkpoint> {
    let mut steps = Vec::new();
    while !p.step().expect("within max_steps") {
        steps.push(p.checkpoint());
    }
    [steps, vec![p.checkpoint()]].concat()
}

/// How far a step ending at `c` is from `jump`, and ADR 0034's bound: 1 mm of height or y, 1 us of slot or midnight.
fn miss(jump: Jump, g: &dyn EventFunction, s: &Segment, c: &Checkpoint) -> (f64, f64) {
    let seconds = utc_day(s.epoch + c.t.seconds()).2;
    match jump {
        Jump::Height(_) | Jump::Antimeridian => (g.value(s, c.t, &c.y).abs(), 1e-3),
        Jump::Midnight => (seconds.min(86400.0 - seconds), 1e-6),
        Jump::ThreeHourly => (((seconds + 5400.0) % 10800.0 - 5400.0).abs(), 1e-6),
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn steps_end_on_each_edge_the_orbit_meets_hold_none_and_every_checkpoint_resumes_bit_for_bit() {
    for (start, atmosphere, boundaries) in runs() {
        let (state, forces) = setup(start, atmosphere.clone());
        let (jumps, s) = (atmosphere.jumps(), segment(state.epoch));
        let edges: Vec<_> = forces.iter().flat_map(|f| f.edges()).collect();
        let mut p = Propagator::new(&state, MASS, None, &forces, &integrator(1e-12), SPAN).unwrap();
        let (mut steps, mut ended, mut cut) = (Vec::new(), vec![0; jumps.len()], Vec::new());
        loop {
            let before = p.checkpoint();
            let done = p.step().unwrap();
            let c = p.checkpoint();
            for (k, g) in edges.iter().enumerate() {
                for (t, _) in p.locate(g.as_ref()).unwrap() {
                    // A step ends within an ulp of its root, either side: the root is at its end or the next one's start.
                    let case = format!("{start}: {:?} at {t} in ({}, {})", jumps[k], before.t, c.t);
                    let on = [&before, &c].into_iter().find(|e| (e.t - t).abs() < MARGIN);
                    let (miss, bound) = miss(jumps[k], g.as_ref(), &s, on.expect(&case));
                    assert!(miss < bound, "{case}: ends {miss} from it");
                    ended[k] += 1;
                    cut.push(steps.len());
                }
            }
            steps.push(c);
            if done {
                break;
            }
        }
        let count = |j: Jump| ended[jumps.iter().position(|x| *x == j).unwrap()];
        let time = if boundaries == 2 { Jump::ThreeHourly } else { Jump::Midnight };
        assert!(
            count(Jump::Height(HEIGHT)) > 0 && count(Jump::Antimeridian) > 0,
            "{start}: {ended:?}"
        );
        assert_eq!(count(time), boundaries, "{start}: {ended:?}");
        // Every tenth checkpoint and each at a cut: all of them take 170 s a run unoptimised.
        for taken in (0..steps.len() - 1).filter(|k| k % 10 == 0 || cut.contains(k)) {
            let at = steps[taken];
            let resumed = Propagator::restore(s, &forces, &integrator(1e-12), SPAN, at).unwrap();
            assert_eq!(finish(resumed), steps[taken + 1..], "{start}: after {taken} steps");
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, space_weather"]
fn the_end_position_converges_as_the_tolerance_tightens() {
    for (start, atmosphere, _) in runs() {
        let (state, forces) = setup(start, atmosphere);
        let end = |tolerance| {
            propagate(&state, MASS, None, &forces, &integrator(tolerance), SPAN).unwrap().position
        };
        let reference = end(1e-15);
        let [d11, d12, d13] =
            [1e-11, 1e-12, 1e-13].map(|tolerance| (end(tolerance) - reference).norm());
        // ADR 0034: decreasing, and 1e-12 within 0.01 m.
        assert!(d11 > d12 && d12 > d13 && d12 < 0.01, "{start}: {d11} {d12} {d13} m");
    }
}
