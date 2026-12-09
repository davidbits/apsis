//! Ground-station access (ADR 0026) against CSPICE `georec` and `gfposc`; data from `data/access_reference.py`.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::{FrameId, Geodetic, geodetic};
use apsis_core::propagator::{EventFunction, Integrator, Method, Propagator};
use apsis_core::{kepler, state::CartesianState};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use std::{env, f64::consts::PI, path::Path, sync::Arc};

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
    Segment { epoch: epoch(et), frame, mass: 1.0, thrust: None }
}

fn station((_, lat, lon, height): (f64, f64, f64, f64), mask_deg: f64) -> Station {
    let location = Geodetic { latitude: lat.to_radians(), longitude: lon.to_radians(), height };
    Station { location, min_elevation: mask_deg.to_radians() }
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

/// The reference orbit `dt` s after `ET0`, from the Earth's centre in J2000 axes.
fn orbit(e: &Ephemeris, dt: f64) -> CartesianState {
    kepler::propagate(&leo(ET0), e.gm(399).expect("GM"), dt)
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
