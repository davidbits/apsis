//! Ground-station access (ADR 0026) against CSPICE `georec` and `gfposc`; data from `data/access_reference.py`.

use approx::assert_abs_diff_eq;
use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::{FrameId, Geodetic, geodetic};
use apsis_core::propagator::{EventFunction, Integrator, Method, Propagator};
use apsis_core::{kepler, state::CartesianState};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use std::{env, f64::consts::PI, ops::Range, path::Path, sync::Arc};

const ET0: f64 = 802048000.0;
const EARTH: FrameId = FrameId::EARTH_J2000;
/// Earth-centred J2000 at `ET0`, m and m/s: the reference's orbit (`access_reference.py`, `INIT`).
const INIT: [f64; 6] = [
    5896957.499957076,
    3404609.9999999995,
    0.0,
    -2388.063276978523,
    4136.246927416231,
    6025.971999802136,
];
/// The Earth orientation kernel ends 2126-11-03 (ADR 0023), s past J2000 ET.
const BPC_END: f64 = 4002609669.1825094;
/// `(NAIF id of the station in the fixtures, latitude deg, longitude deg, height m)`: the ADR's and a high-latitude south one.
const TURIN: (f64, f64, f64, f64) = (399901.0, 45.0, 7.5, 300.0);
const ANTARCTIC: (f64, f64, f64, f64) = (399902.0, -65.0, -120.5, 20.0);
/// Window times: ADR 0026 measured 9.7e-8 s at starts and 1.1e-7 s at ends against `gfposc`, whose own limit is one
/// ulp of ET seconds in 2025, 1.2e-7 s; a smaller bound would test the reference. A light time error is 7e-3 s.
const TIME_TOL: f64 = 1e-6;
/// Elevation: the reference orbit (SPK, 2.4e-7 m from exact two-body at the fixture epochs), Apsis's `kepler`
/// (about 1e-8 m) and the rotation (1.6e-6 m, ADR 0023) differ by under 2e-6 m, 4e-12 rad over the 5e5 m minimum
/// range. 1e-9 rad is 250 times that, and a light time error is 7e-6 rad.
const ELEVATION_TOL: f64 = 1e-9;
/// 2025-06-01T12:00:00 UTC as ET, s past J2000: the epoch of `data/access_mask_passes.csv`.
const ET_MASK: f64 = 802051269.1848934;
/// ADR 0030's mask, (azimuth, elevation) deg: one pass is masked behind the 35 deg point.
const ALPS: [(f64, f64); 4] = [(20.0, 2.0), (185.0, 5.0), (220.0, 35.0), (255.0, 5.0)];

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

fn ephemeris() -> Arc<Ephemeris> {
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels =
        Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck));
    Arc::new(kernels.expect("kernels load"))
}

/// ET exactly, to a nanosecond: `Epoch::from_et_seconds` can land 60 ns off.
fn epoch(et: f64) -> Epoch {
    Epoch::from_et_duration(Duration::from_seconds(et.trunc()) + Duration::from_seconds(et.fract()))
}

fn segment(et: f64, frame: FrameId) -> Segment {
    Segment {
        epoch: epoch(et),
        frame,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    }
}

fn station((_, lat, lon, height): (f64, f64, f64, f64), mask_deg: f64) -> Station {
    let location = Geodetic { latitude: lat.to_radians(), longitude: lon.to_radians(), height };
    Station { location, mask: vec![(0.0, mask_deg.to_radians())], availability: None }
}

/// Numbers of the data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().expect("number")).collect();
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(line).collect()
}

fn leo(et: f64) -> CartesianState {
    CartesianState {
        epoch: epoch(et),
        frame: EARTH,
        position: Vector3::new(INIT[0], INIT[1], INIT[2]),
        velocity: Vector3::new(INIT[3], INIT[4], INIT[5]),
    }
}

/// The reference orbit at `dt` ET s after `ET0`, from the Earth's centre in J2000 axes: it advances in TT (ADR 0043).
fn orbit(e: &Ephemeris, dt: f64) -> CartesianState {
    let (start, end) = (epoch(ET0), epoch(ET0 + dt));
    let tt = (end.to_tt_duration() - start.to_tt_duration()).to_seconds();
    CartesianState { epoch: end, ..kepler::propagate(&leo(ET0), e.gm(399).expect("GM"), tt) }
}

/// `(dt, elevation)` of each elevation fixture row of the station with NAIF id `id`.
fn elevations(id: f64) -> Vec<(f64, f64)> {
    let all = rows(include_str!("data/access_elevation.csv"));
    all.iter().filter(|r| r[0].to_bits() == id.to_bits()).map(|r| (r[1], r[2])).collect()
}

/// Calls `f` after every accepted step of 24 h of point-mass Earth gravity from `INIT` at `et`.
fn walk(e: &Ephemeris, et: f64, mut f: impl FnMut(&mut Propagator<'_>)) {
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })];
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 100000 };
    let mut p = Propagator::new(&leo(et), 1.0, None, &forces, &integrator, 86400.0).expect("valid");
    while !p.step().expect("valid") {
        f(&mut p);
    }
}

#[test]
fn itrf93_matches_georec() {
    let data = rows(include_str!("data/access_geodetic.csv"));
    assert!(data.len() >= 30);
    for r in &data {
        let g = Geodetic { latitude: r[0], longitude: r[1], height: r[2] };
        let got = g.itrf93();
        // The closed form is georec's; ADR 0026's prototype measured 1.3e-9 m at 45 N. 5e-8 m is 38 times that
        // and 7 ulp at GEO (4.2e7 m); a flattening to 9 digits is 4e-5 m off.
        assert!(
            (got - Vector3::new(r[3], r[4], r[5])).norm() <= 5e-8,
            "{g:?}: {got:?}, georec {r:?}"
        );
    }
}

#[test]
fn geodetic_of_itrf93_returns_the_point_with_longitude_modulo_two_pi_and_free_at_the_poles() {
    for r in rows(include_str!("data/access_geodetic.csv")) {
        let g = Geodetic { latitude: r[0], longitude: r[1], height: r[2] };
        let back = geodetic(&g.itrf93());
        // The bounds of `geodetic` against `recgeo` in tests/earth.rs: 1e-13 rad, 1e-7 m.
        assert!((back.latitude - g.latitude).abs() <= 1e-13, "{g:?} came back {back:?}");
        assert!((back.height - g.height).abs() <= 1e-7, "{g:?} came back {back:?}");
        if g.latitude.abs() < PI / 2.0 {
            let d = (back.longitude - g.longitude + PI).rem_euclid(2.0 * PI) - PI;
            assert!(d.abs() <= 1e-13, "{g:?} came back {back:?}");
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn value_is_the_geometric_elevation_minus_the_mask_and_positive_while_visible() {
    let e = ephemeris();
    for place in [TURIN, ANTARCTIC] {
        let table = elevations(place.0);
        assert!(table.len() >= 20);
        for mask in [5.0, 0.0] {
            let access = Access::new(e.clone(), station(place, mask));
            let (mut up, mut down) = (0, 0);
            for &(dt, elevation) in &table {
                let y = orbit(&e, dt).to_vector();
                let got = access.value(&segment(ET0, EARTH), dt, &y);
                let want = elevation - mask.to_radians();
                assert!(
                    (got - want).abs() <= ELEVATION_TOL,
                    "{place:?} mask {mask} at {dt}: {got}, {want}"
                );
                assert_eq!(got > 0.0, want > 0.0, "sign at {dt}");
                (up, down) = (up + usize::from(want > 0.0), down + usize::from(want <= 0.0));
            }
            assert!(up > 0 && down > 0, "{place:?} mask {mask}: {up} visible, {down} not");
        }
    }
}

/// The `(start, end)` times, s after `ET0`, of the passes over Turin at `mask` deg in the fixture.
fn windows(mask: f64) -> Vec<(f64, f64)> {
    let all = rows(include_str!("data/access_passes.csv"));
    all.iter().filter(|r| r[1].to_bits() == mask.to_bits()).map(|r| (r[2], r[3])).collect()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn passes_over_turin_match_gfposc_at_three_masks() {
    let e = ephemeris();
    let masks = [5.0, 0.0, 20.0];
    let detectors = masks.map(|m| Access::new(e.clone(), station(TURIN, m)));
    let mut found: [Vec<(f64, bool)>; 3] = Default::default();
    walk(&e, ET0, |p| {
        for (g, out) in detectors.iter().zip(&mut found) {
            out.extend(p.locate(g).expect("valid"));
        }
    });
    let counts = masks.map(|m| windows(m).len());
    assert!(
        counts[1] > counts[0] && counts[0] > counts[2],
        "the fixture's counts {counts:?} must differ"
    );
    for ((mask, got), want) in masks.iter().zip(&found).zip(masks.map(windows)) {
        assert_eq!(got.len(), 2 * want.len(), "mask {mask}: located {got:?}, gfposc {want:?}");
        for (pair, (start, end)) in got.chunks(2).zip(&want) {
            assert_eq!([pair[0].1, pair[1].1], [true, false], "mask {mask}: rising is acquisition");
            assert!(
                (pair[0].0 - start).abs() <= TIME_TOL,
                "mask {mask}: start {} against {start}",
                pair[0].0
            );
            assert!(
                (pair[1].0 - end).abs() <= TIME_TOL,
                "mask {mask}: end {} against {end}",
                pair[1].0
            );
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn max_check_is_sixty_seconds_and_sampling_at_it_sees_every_pass() {
    let e = ephemeris();
    let shortest =
        [0.0, 5.0, 20.0].into_iter().flat_map(windows).map(|(a, b)| b - a).fold(f64::MAX, f64::min);
    assert!(shortest >= 60.0, "the shortest pass is {shortest} s");
    for mask in [0.0, 5.0, 20.0] {
        let g = Access::new(e.clone(), station(TURIN, mask));
        assert_eq!(g.max_check().to_bits(), 60.0_f64.to_bits());
        let sample =
            |k: f64| g.value(&segment(ET0, EARTH), 60.0 * k, &orbit(&e, 60.0 * k).to_vector());
        let seen = (0..1440)
            .filter(|&k| sample(f64::from(k)) < 0.0 && sample(f64::from(k + 1)) > 0.0)
            .count();
        assert_eq!(seen, windows(mask).len(), "mask {mask}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn outside_the_kernel_coverage_or_at_a_non_finite_time_the_value_is_nan_and_no_event_located() {
    let e = ephemeris();
    let g = Access::new(e.clone(), station(TURIN, 5.0));
    let y = Vector6::from(INIT);
    // One day past the BPC (de440s reaches 2150), and 1e10 s after J2000: the year 2317.
    for et in [BPC_END + 86400.0, 1e10] {
        assert!(g.value(&segment(et, EARTH), 0.0, &y).is_nan(), "at {et}");
        walk(&e, et, |p| assert_eq!(p.locate(&g).expect("valid"), []));
    }
    for t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(g.value(&segment(ET0, EARTH), t, &y).is_nan(), "at {t}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn values_in_a_frame_centred_off_the_earth_equal_the_earth_centred_ones() {
    let e = ephemeris();
    let g = Access::new(e.clone(), station(TURIN, 5.0));
    for (dt, _) in elevations(TURIN.0) {
        let from = orbit(&e, dt);
        let want = g.value(&segment(ET0, EARTH), dt, &from.to_vector());
        for centre in [301, 0] {
            let frame = FrameId { centre, orientation: 1 };
            let moved = e.transform(&from, frame).expect("covered");
            let got = g.value(&segment(ET0, frame), dt, &moved.to_vector());
            // Each of the two moves is a round trip at 4 eps of the centre-relative distance (1.5e11 m from the
            // barycentre): 1.3e-4 m, 2.7e-4 m in all, 5.4e-10 rad over 5e5 m. 2e-9 is 4 times that.
            assert!((got - want).abs() <= 2e-9, "centre {centre}, dt {dt}: {got}, {want}");
        }
    }
}

#[test]
fn station_and_geodetic_implement_serialize() {
    fn serialize<T: serde::Serialize>() {}
    serialize::<Station>();
    serialize::<Geodetic>();
}

/// Turin behind `mask_deg`, (azimuth, elevation) deg, and `availability`.
fn masked(mask_deg: &[(f64, f64)], availability: Option<Vec<Range<Epoch>>>) -> Station {
    let mask = mask_deg.iter().map(|&(a, e)| (a.to_radians(), e.to_radians())).collect();
    Station { mask, availability, ..station(TURIN, 0.0) }
}

/// The window from `a` to `b` s after `ET_MASK`.
fn window(a: f64, b: f64) -> Range<Epoch> {
    let at = |t| epoch(ET_MASK) + Duration::from_seconds(t);
    at(a)..at(b)
}

/// The `(t, rising)` events over 24 h from `ET_MASK` of `Access` at each of `stations`.
fn contacts(e: &Arc<Ephemeris>, stations: Vec<Station>) -> Vec<Vec<(f64, bool)>> {
    let detectors: Vec<_> = stations.into_iter().map(|s| Access::new(e.clone(), s)).collect();
    let mut found = vec![vec![]; detectors.len()];
    walk(e, ET_MASK, |p| {
        for (g, out) in detectors.iter().zip(&mut found) {
            out.extend(p.locate(g).expect("valid"));
        }
    });
    found
}

#[test]
fn min_elevation_is_linear_in_azimuth_between_points_and_wraps_through_two_pi() {
    let s = masked(&ALPS, None);
    // Hand interpolation between the points of ADR 0030's mask (Orekit 13.1.9 `ElevationMask` gives 2.48 at 0).
    let table: [(f64, f64); 10] = [
        (20.0, 2.0),
        (185.0, 5.0),
        (220.0, 35.0),
        (255.0, 5.0),
        (102.5, 3.5),
        (202.5, 20.0),
        (237.5, 20.0),
        (0.0, 2.48),
        (330.0, 3.2),
        (10.0, 2.24),
    ];
    for (az, want) in table {
        // The degree-to-radian conversions of the table and the points are a few ulp.
        assert_abs_diff_eq!(s.min_elevation(az.to_radians()), want.to_radians(), epsilon = 1e-14);
    }
}

#[test]
fn min_elevation_of_one_point_is_its_elevation_at_any_azimuth_and_of_none_is_nan() {
    let one = masked(&[(0.0, 5.0)], None);
    for az in [0.0, 1.0, PI, 6.0] {
        assert_eq!(one.min_elevation(az).to_bits(), 5.0_f64.to_radians().to_bits(), "at {az}");
    }
    assert!(masked(&[], None).min_elevation(1.0).is_nan());
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn masked_passes_match_gfuds_with_the_pass_behind_the_35_degree_point_split_in_two() {
    let e = ephemeris();
    let fixture = rows(include_str!("data/access_mask_passes.csv"));
    let mut want = vec![];
    for r in &fixture {
        want.push((r[0], true));
        // An end at the span's is the fixture's edge, not a crossing.
        want.extend((r[1] < 86400.0).then_some((r[1], false)));
    }
    assert_eq!(want.len(), 15);
    let masked_gap = fixture.windows(2).filter(|w| w[1][0] - w[0][1] < 200.0).count();
    assert_eq!(masked_gap, 1, "one pass is masked for 103.7 s: four crossings");
    let got = &contacts(&e, vec![masked(&ALPS, None)])[0];
    assert_eq!(got.len(), want.len(), "located {got:?}, gfuds {want:?}");
    // TIME_TOL: gfuds stops at one ulp of ET seconds, 1.2e-7 s; the largest difference measured in ADR 0030's
    // prototype was 1.1e-7 s.
    for ((t, rising), (w, up)) in got.iter().zip(&want) {
        assert_eq!(rising, up, "direction at {w}");
        assert_abs_diff_eq!(t, w, epsilon = TIME_TOL);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn azimuth_runs_from_north_clockwise_so_east_is_ninety_degrees() {
    let e = ephemeris();
    let high_east = [(0.0, 5.0), (90.0, 60.0), (180.0, 5.0), (270.0, 5.0)];
    let high_west = [(0.0, 5.0), (90.0, 5.0), (180.0, 5.0), (270.0, 60.0)];
    // A spacecraft 1e6 m from Turin at 10 deg elevation, due east (90) or west (270): the value, deg.
    let cases = [
        (high_east, 90.0, -50.0),
        (high_east, 270.0, 5.0),
        (high_west, 90.0, 5.0),
        (high_west, 270.0, -50.0),
    ];
    let (lat, lon) = (TURIN.1.to_radians(), TURIN.2.to_radians());
    let up = Vector3::new(lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin());
    let north = Vector3::new(-lat.sin() * lon.cos(), -lat.sin() * lon.sin(), lat.cos());
    let east = Vector3::new(-lon.sin(), lon.cos(), 0.0);
    let (rot, _) = e.rotation(3000, epoch(ET0)).expect("covered");
    for (mask, az, want) in cases {
        let az = f64::to_radians(az);
        let (sin_el, cos_el) = 10.0_f64.to_radians().sin_cos();
        let rho = 1e6 * (cos_el * (az.sin() * east + az.cos() * north) + sin_el * up);
        let position = rot.transpose() * (station(TURIN, 0.0).location.itrf93() + rho);
        let y = Vector6::new(position.x, position.y, position.z, 0.0, 0.0, 0.0);
        let got = Access::new(e.clone(), masked(&mask, None)).value(&segment(ET0, EARTH), 0.0, &y);
        assert_abs_diff_eq!(got, f64::to_radians(want), epsilon = ELEVATION_TOL);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_window_edge_inside_a_pass_is_the_contacts_edge_and_other_events_are_unchanged() {
    let e = ephemeris();
    // The first window starts inside the first pass (841-1308 s) and ends after the second (6651-7237 s); the
    // second starts before the third (12593-13196 s) and ends inside it. No other pass is inside a window.
    let windows = vec![window(1000.0, 9000.0), window(12000.0, 12900.0)];
    let found = contacts(
        &e,
        vec![
            masked(&ALPS, None),
            masked(&ALPS, Some(windows)),
            masked(&ALPS, Some(vec![])),
            masked(&ALPS, Some(vec![window(-3600.0, 90000.0)])),
        ],
    );
    let [none, got, never, wide] = &found[..] else { unreachable!() };
    assert_eq!(none.len(), 15);
    assert_eq!(got.len(), 6, "{got:?}");
    // TIME_TOL again: the window edges are exact, the root is to adjacent f64 (ADR 0021).
    assert_abs_diff_eq!(got[0].0, 1000.0, epsilon = TIME_TOL);
    assert_abs_diff_eq!(got[5].0, 12900.0, epsilon = TIME_TOL);
    assert_eq!([got[0].1, got[5].1], [true, false]);
    assert_eq!(
        got[1..5],
        none[1..5],
        "events away from an edge are bit for bit those without windows"
    );
    assert_eq!(never.as_slice(), []);
    assert_eq!(wide, none);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn value_is_the_smaller_of_the_mask_term_and_the_seconds_to_the_nearest_window_edge() {
    let e = ephemeris();
    let windows = vec![window(1000.0, 3000.0), window(5000.0, 5500.0)];
    let without = Access::new(e.clone(), masked(&ALPS, None));
    let with = Access::new(e.clone(), masked(&ALPS, Some(windows)));
    let s = segment(ET_MASK, EARTH);
    // (t, w, w is the smaller): w is the larger of the two windows' smaller distances to an edge, by hand.
    let table = [
        (1000.01, 0.01, true),
        (1200.0, 200.0, false),
        (4000.0, -1000.0, true),
        (4900.0, -100.0, true),
        (5250.0, 250.0, false),
    ];
    for (t, w, below) in table {
        let y = orbit(&e, t).to_vector();
        let m = without.value(&s, t, &y);
        assert_eq!(w < m, below, "the case at {t} must pick the term it names: m is {m}");
        assert_abs_diff_eq!(with.value(&s, t, &y), m.min(w), epsilon = 1e-9);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn inside_a_window_a_nan_mask_term_or_a_nan_position_keeps_the_value_nan() {
    let e = ephemeris();
    let s = segment(ET_MASK, EARTH);
    let nan_position = Vector6::from_element(f64::NAN);
    // m is NaN for an empty mask, and for a NaN position; w is 1000 s inside the window. `f64::min` would drop the NaN.
    let cases = [
        (masked(&[], Some(vec![window(0.0, 2000.0)])), orbit(&e, 1000.0).to_vector()),
        (masked(&ALPS, Some(vec![window(0.0, 2000.0)])), nan_position),
    ];
    for (station, y) in cases {
        assert!(Access::new(e.clone(), station).value(&s, 1000.0, &y).is_nan());
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn with_windows_a_non_finite_time_or_a_missing_orientation_is_nan_and_no_windows_is_minus_infinity()
{
    let e = ephemeris();
    let y = Vector6::from(INIT);
    for availability in [vec![window(0.0, 86400.0)], vec![]] {
        let g = Access::new(e.clone(), masked(&ALPS, Some(availability.clone())));
        for t in [f64::NAN, f64::INFINITY] {
            assert!(g.value(&segment(ET_MASK, EARTH), t, &y).is_nan(), "at {t}");
        }
        assert!(g.value(&segment(BPC_END + 86400.0, EARTH), 0.0, &y).is_nan());
        let inside = g.value(&segment(ET_MASK, EARTH), 1000.0, &orbit(&e, 1000.0).to_vector());
        assert_eq!(inside == f64::NEG_INFINITY, availability.is_empty(), "{inside}");
    }
}
