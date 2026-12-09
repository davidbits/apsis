//! Exponential atmosphere and drag (ADR 0027): the table of Vallado's Table 8-4 and Orekit's `DragForce`; data from
//! `data/drag_reference.py`. Tests that need the Earth kernels are ignored without the datasets.

use apsis_core::atmosphere::{Atmosphere, DragArea, Exponential};
use apsis_core::frame::{WGS84_INVERSE_FLATTENING, WGS84_RADIUS};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use serde::{Deserialize, de::value::MapDeserializer};
use std::f64::consts::E;

const TABLE: &str = include_str!("data/drag_table.csv");
/// An epoch for the density tests, which do not use it: 2025-06-01T12:00 TDB, s past J2000 ET.
const ET0: f64 = 802051200.0;
/// WGS 84 polar radius, m: the ellipsoid of the table's heights.
const POLAR_RADIUS: f64 = WGS84_RADIUS * (1.0 - 1.0 / WGS84_INVERSE_FLATTENING);
/// Density: the geodetic height is good to 1e-7 m (`frame` tests) and the lowest scale height is 5.4e3 m, so 2e-11
/// of density; 1e-9 leaves 50 times that and a sphere's height (21 km at the pole, a factor 1.4 at 400 km) far outside.
const DENSITY_TOL: f64 = 1e-9;
/// ET exactly, to a nanosecond: `Epoch::from_et_seconds` can land 60 ns off.
fn epoch(et: f64) -> Epoch {
    Epoch::from_et_duration(Duration::from_seconds(et.trunc()) + Duration::from_seconds(et.fract()))
}

/// Numbers of the data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().expect("number")).collect();
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(line).collect()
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
