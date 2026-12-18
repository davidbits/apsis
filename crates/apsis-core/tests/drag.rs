//! Exponential atmosphere and drag (ADR 0027): the table of Vallado's Table 8-4 and Orekit's `DragForce`; data from
//! `data/drag_reference.py`. Tests that need the Earth kernels are ignored without the datasets.

use apsis_core::atmosphere::{Atmosphere, Drag, DragArea, Exponential};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::{FrameId, WGS84_INVERSE_FLATTENING, WGS84_RADIUS};
use apsis_core::maneuver::{Axes, Thrust};
use apsis_core::propagator::{
    Checkpoint, Integrator, Method, PropagationError, Propagator, propagate,
};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, de::value::MapDeserializer};
use std::{env, f64::consts::E, path::Path, sync::Arc};

const TABLE: &str = include_str!("data/drag_table.csv");
const ACCEL: &str = include_str!("data/drag_accel.csv");
const ARC: &str = include_str!("data/drag_arc.csv");
/// An epoch for the density tests, which do not use it: 2025-06-01T12:00 TDB, s past J2000 ET.
const ET0: f64 = 802051200.0;
/// The Earth orientation kernel's coverage, s past J2000 ET (ADR 0023): 1962-01-20 and 2126-11-03.
const BPC_FROM: f64 = -1197547158.8155186;
const BPC_END: f64 = 4002609669.1825094;
/// WGS 84 polar radius, m: the ellipsoid of the table's heights.
const POLAR_RADIUS: f64 = WGS84_RADIUS * (1.0 - 1.0 / WGS84_INVERSE_FLATTENING);
/// Density: the geodetic height is good to 1e-7 m (`frame` tests) and the lowest scale height is 5.4e3 m, so 2e-11
/// of density; 1e-9 leaves 50 times that and a sphere's height (21 km at the pole, a factor 1.4 at 400 km) far outside.
const DENSITY_TOL: f64 = 1e-9;
/// Acceleration against Orekit, ADR 0027's bound: its prototype, whose code T-0119 follows, measured 2.9e-10 to 1.4e-8
/// over five states and 1.6e-8 at most over these 16, ITRF93 and IERS 2010 being up to 0.9 mm apart in height; 5e-8
/// is 3.2 times the largest. No height is within 1 m of a base, where the table jumps by up to 5e-6.
const ACCEL_TOL: f64 = 5e-8;
/// Scaling by factors of two is exact in binary and a product of a few doubles is a few ulp (2.2e-16 each): 1e-15.
const SCALE_TOL: f64 = 1e-15;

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

/// Numbers of the data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().expect("number")).collect();
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(line).collect()
}

/// A reference state: `(ET, [r; v] in J2000, mass, Cd, area, Orekit's acceleration, Orekit's with the atmosphere at rest)`.
type Case = (f64, Vector6<f64>, f64, f64, f64, Vector3<f64>, Vector3<f64>);

fn cases() -> Vec<Case> {
    let case = |r: Vec<f64>| {
        let y = Vector6::from_row_slice(&r[1..7]);
        (
            r[0],
            y,
            r[7],
            r[8],
            r[9],
            Vector3::from_row_slice(&r[12..15]),
            Vector3::from_row_slice(&r[15..18]),
        )
    };
    rows(ACCEL).into_iter().map(case).collect()
}

fn segment(et: f64, mass: f64) -> Segment {
    Segment {
        epoch: epoch(et),
        frame: FrameId::EARTH_J2000,
        mass,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    }
}

fn drag(e: &Arc<Ephemeris>) -> Drag {
    Drag::new(Arc::new(Exponential), Arc::clone(e))
}

/// `s` presenting `area` m^2 at drag coefficient `coefficient`.
fn presenting(s: &Segment, coefficient: f64, area: f64) -> Segment {
    Segment { drag: Some(DragArea { coefficient, area }), ..*s }
}

/// `force` on `y` at `t` s into `s`, from a zero accumulator.
fn acceleration(force: &Drag, s: &Segment, t: f64, y: &Vector6<f64>) -> Vector3<f64> {
    let mut a = Vector3::zeros();
    force.accelerate(s, t, y, &mut a);
    a
}

fn relative(got: &Vector3<f64>, want: &Vector3<f64>) -> f64 {
    (got - want).norm() / want.norm()
}

/// Density, kg/m^3, at geodetic height `h` m over the equator at longitude `lon` rad.
fn at_height(h: f64, lon: f64) -> f64 {
    let r = WGS84_RADIUS + h;
    Exponential.density(&Vector3::new(r * f64::cos(lon), r * f64::sin(lon), 0.0), epoch(ET0))
}

/// `(base km, rho0 kg/m^3, scale height km)` of the 28 bands of Vallado's Table 8-4, from 0 to 1000 km.
fn bands() -> Vec<(f64, f64, f64)> {
    let bands: Vec<_> = rows(TABLE).into_iter().map(|r| (r[0], r[1], r[2])).collect();
    assert_eq!((bands.len(), bands[0].0, bands[27].0), (28, 0.0, 1000.0));
    bands
}

#[test]
fn density_one_metre_either_side_of_each_base_is_that_bands_exponential() {
    // The exponential is the table's definition. 1 m keeps the height off the base whatever the rounding of
    // `geodetic`; the neighbouring bands' densities differ by 6.9e-7 or more at a base, far outside the tolerance.
    let bands = bands();
    for (i, &(base, _, _)) in bands.iter().enumerate() {
        for (band, metres) in [(i, 1.0), (i.saturating_sub(1), -1.0)] {
            let (h0, rho0, scale) = bands[band];
            let want = rho0 * (-(base - h0 + metres / 1e3) / scale).exp();
            let got = at_height(base * 1e3 + metres, 0.3);
            assert!(
                (got - want).abs() <= DENSITY_TOL * want,
                "{base} km {metres:+} m: {got} against {want}"
            );
        }
    }
}

#[test]
fn density_falls_by_e_one_scale_height_above_a_point_in_the_same_band() {
    let bands = bands();
    let mut tested = 0;
    for (i, &(base, _, scale)) in bands.iter().enumerate().take(27) {
        if base + 1e-3 + scale >= bands[i + 1].0 {
            continue;
        }
        let low = at_height(base * 1e3 + 1.0, 1.0);
        let high = at_height((base + scale) * 1e3 + 1.0, 1.0);
        assert!((low / high - E).abs() <= DENSITY_TOL * E, "{base} km: {}", low / high);
        tested += 1;
    }
    assert_eq!(tested, 17, "bands wider than their scale height");
}

#[test]
fn density_continues_the_first_band_below_0_km_and_the_last_above_1000_km() {
    let (first, last) = (bands()[0], bands()[27]);
    // One scale height from each base, on the side the continuation covers.
    for (h, want) in [(-first.2 * 1e3, first.1 * E), ((last.0 + last.2) * 1e3, last.1 / E)] {
        let got = at_height(h, -2.0);
        assert!((got - want).abs() <= DENSITY_TOL * want, "{h} m: {got} against {want}");
    }
    let higher = at_height(2e6, 0.0);
    let want = last.1 * (-(2e3 - last.0) / last.2).exp();
    assert!((higher - want).abs() <= DENSITY_TOL * want, "{higher} against {want}");
}

#[test]
fn density_at_a_height_over_the_pole_and_the_equator_is_the_same() {
    // A spherical height differs by 21 km between the two: a factor 1.4 at 400 km.
    for h in [165e3, 420e3, 870e3] {
        let pole = Exponential.density(&Vector3::new(0.0, 0.0, POLAR_RADIUS + h), epoch(ET0));
        let south = Exponential.density(&Vector3::new(0.0, 0.0, -POLAR_RADIUS - h), epoch(ET0));
        let equator = at_height(h, 0.0);
        assert!(
            (pole - equator).abs() <= DENSITY_TOL * equator,
            "{h} m: pole {pole}, equator {equator}"
        );
        assert!(
            (south - equator).abs() <= DENSITY_TOL * equator,
            "{h} m: south {south}, equator {equator}"
        );
    }
}

#[test]
fn density_is_the_same_at_every_longitude_and_epoch() {
    let r = Vector3::new(-3.1e6, 4.2e6, 5.0e6);
    let at = |et: f64| Exponential.density(&r, epoch(et));
    assert_eq!(at(ET0).to_bits(), at(ET0 + 4e8).to_bits());
    assert_eq!(at(ET0).to_bits(), at(-1e9).to_bits());
    let turned = Vector3::new(r.y, -r.x, r.z);
    let (a, b) = (Exponential.density(&r, epoch(ET0)), Exponential.density(&turned, epoch(ET0)));
    assert!((a - b).abs() <= DENSITY_TOL * a, "{a} against {b}");
}

#[test]
fn drag_area_deserializes_from_its_two_fields_and_serializes() {
    fn serializable<T: serde::Serialize>() {}
    serializable::<DragArea>();
    let map = MapDeserializer::<_, serde::de::value::Error>::new(
        [("coefficient", 2.2), ("area", 10.0)].into_iter(),
    );
    assert_eq!(
        DragArea::deserialize(map).expect("reads"),
        DragArea { coefficient: 2.2, area: 10.0 }
    );
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn acceleration_matches_orekit_drag_force_at_16_states_from_200_to_900_km() {
    let (e, cases) = (ephemeris(), cases());
    assert_eq!(cases.len(), 16);
    for (et, y, mass, cd, area, want, _) in cases {
        let got = acceleration(&drag(&e), &presenting(&segment(et, mass), cd, area), 0.0, &y);
        let rel = relative(&got, &want);
        assert!(rel < ACCEL_TOL, "ET {et}, r {:?}: {rel}", y.fixed_rows::<3>(0));
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn acceleration_opposes_the_velocity_relative_to_the_rotating_atmosphere_not_the_inertial_velocity()
{
    let e = ephemeris();
    for (et, y, mass, cd, area, orekit, inertial) in cases() {
        // Orekit with the atmosphere at rest is 2.2e-2 to 1.3e-1 from it turning, at least 4e5 times ACCEL_TOL.
        let gap = relative(&inertial, &orekit);
        assert!(gap > 2e-2, "ET {et}: the two Orekit accelerations differ by {gap}");
        let got = acceleration(&drag(&e), &presenting(&segment(et, mass), cd, area), 0.0, &y);
        assert!(relative(&got, &inertial) > gap / 2.0, "ET {et}: along -v");
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn acceleration_scales_as_the_drag_coefficient_times_area_over_mass() {
    let e = ephemeris();
    let (et, y, mass, cd, area, _, _) = cases().remove(1);
    let accelerate =
        |m, cd, area| acceleration(&drag(&e), &presenting(&segment(et, m), cd, area), 0.0, &y);
    let base = accelerate(mass, cd, area);
    let cases = [
        ("area", accelerate(mass, cd, 2.0 * area), 2.0),
        ("Cd", accelerate(mass, 2.0 * cd, area), 2.0),
        ("mass", accelerate(mass / 2.0, cd, area), 2.0),
        ("Cd and mass", accelerate(2.0 * mass, 2.0 * cd, area), 1.0),
    ];
    for (what, got, factor) in cases {
        let rel = relative(&got, &(factor * base));
        assert!(rel < SCALE_TOL, "{what}: {rel}");
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn during_a_burn_the_mass_is_the_segments_mass_at_the_time() {
    let e = ephemeris();
    let (et, y, mass, cd, area, _, _) = cases().remove(0);
    let thrust = Thrust { force: Vector3::new(300.0, 0.0, 0.0), isp: 300.0, axes: Axes::Inertial };
    let burning = Segment { thrust: Some(thrust), ..presenting(&segment(et, mass), cd, area) };
    let t = 600.0;
    // 0.102 kg/s for 600 s: 6% of the mass, so a mass left at the segment start would be 6% out.
    let coast = Segment { mass: burning.mass_at(t), ..presenting(&segment(et, 0.0), cd, area) };
    let later = Segment { epoch: coast.epoch + Duration::from_seconds(t), ..coast };
    let force = drag(&e);
    let got = acceleration(&force, &burning, t, &y);
    assert!(relative(&got, &acceleration(&force, &later, 0.0, &y)) < SCALE_TOL);
    assert!(relative(&got, &acceleration(&force, &Segment { mass, ..later }, 0.0, &y)) > 0.05);
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn drag_adds_to_the_acceleration_it_is_given() {
    let e = ephemeris();
    let (et, y, mass, cd, area, _, _) = cases().remove(0);
    let (s, force) = (presenting(&segment(et, mass), cd, area), drag(&e));
    let drag_only = acceleration(&force, &s, 0.0, &y);
    let given = Vector3::new(1e-5, -2e-5, 3e-5);
    let mut a = given;
    force.accelerate(&s, 0.0, &y, &mut a);
    // The sum's rounding is 1e-16 of the larger part, 1e-21 m/s^2: 1e-12 of the drag.
    assert!((a - given - drag_only).norm() <= 1e-12 * drag_only.norm(), "{a:?}");
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn drag_is_nan_outside_the_earth_kernels_coverage() {
    let e = ephemeris();
    let (et, y, mass, cd, area, _, _) = cases().remove(0);
    for outside in [BPC_FROM - 86400.0, BPC_END + 86400.0] {
        let mut a = Vector3::new(1e-5, 0.0, 0.0);
        drag(&e).accelerate(&presenting(&segment(outside, mass), cd, area), 0.0, &y, &mut a);
        assert!(a.iter().all(|c| c.is_nan()), "{outside}: {a:?}");
    }
    assert!(
        acceleration(&drag(&e), &presenting(&segment(et, mass), cd, area), 0.0, &y)
            .iter()
            .all(|c| c.is_finite())
    );
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn drag_is_nan_without_panicking_at_a_non_finite_time() {
    let e = ephemeris();
    let (et, y, mass, cd, area, _, _) = cases().remove(0);
    for t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut a = Vector3::new(1e-5, 0.0, 0.0);
        drag(&e).accelerate(&presenting(&segment(et, mass), cd, area), t, &y, &mut a);
        assert!(a.iter().all(|c| c.is_nan()), "t {t}: {a:?}");
    }
}

/// Semi-major axis, m, from the vis-viva energy.
fn semi_major_axis(y: &Vector6<f64>, gm: f64) -> f64 {
    1.0 / (2.0 / y.fixed_rows::<3>(0).norm() - y.fixed_rows::<3>(3).norm_squared() / gm)
}

/// One day from a 300 km circle (51.6 deg, DOP853), ADR 0027's bounds: 1 cm on the decay of the semi-major axis (1981 m
/// in the day) and 0.5 m on the position (147.7 km moved by drag). The prototype was at most 2.4 mm and 0.135 m from
/// Orekit in the ADR, and 0.5 mm and 0.03 m at any of the 144 states against this fixture.
#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn one_day_decay_from_300_km_matches_orekit() {
    let e = ephemeris();
    let gm = e.gm(399).expect("GM");
    let arc = rows(ARC);
    let state = |r: &[f64]| Vector6::from_row_slice(&r[1..7]);
    let centred = |y: &Vector6<f64>| CartesianState {
        epoch: epoch(arc[0][0]),
        frame: FrameId::EARTH_J2000,
        position: y.fixed_rows::<3>(0).into_owned(),
        velocity: y.fixed_rows::<3>(3).into_owned(),
    };
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: gm }), Box::new(drag(&e))];
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-9 }, max_steps: 1_000_000 };
    let a0 = semi_major_axis(&state(&arc[0]), gm);
    let mut now = centred(&state(&arc[0]));
    for (k, row) in arc.iter().enumerate().skip(1) {
        let segment = Segment { epoch: now.epoch, ..presenting(&segment(0.0, 1000.0), 2.2, 10.0) };
        let at = Checkpoint { t: 0.0, y: now.to_vector(), h: 0.0, phi: None, attitude: None };
        let mut p = Propagator::restore(segment, &forces, &integrator, row[0] - arc[k - 1][0], at)
            .expect("valid");
        while !p.step().expect("propagates") {}
        now = p.state();
        let got = Vector6::from_iterator(now.position.iter().chain(&now.velocity).copied());
        let (decay, want) = (semi_major_axis(&got, gm) - a0, semi_major_axis(&state(row), gm) - a0);
        assert!((decay - want).abs() < 1e-2, "state {k}: decay {decay} against {want}");
        let miss = (got.fixed_rows::<3>(0) - state(row).fixed_rows::<3>(0)).norm();
        assert!(miss < 0.5, "state {k}: {miss} m");
    }
    assert_eq!(arc.len(), 145);
    assert!(semi_major_axis(&state(&arc[144]), gm) - a0 < -1900.0, "the fixture decays");
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn a_segment_without_a_drag_area_fails_the_propagation_instead_of_panicking() {
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(drag(&ephemeris()))];
    let start = CartesianState {
        epoch: epoch(ET0),
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(6.8e6, 0.0, 0.0),
        velocity: Vector3::new(0.0, 7.6e3, 0.0),
    };
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-9, atol: 1e-9 }, max_steps: 1000 };
    let got = propagate(&start, 1000.0, None, &forces, &integrator, 60.0);
    assert_eq!(got, Err(PropagationError::StepSizeUnderflow));
}
