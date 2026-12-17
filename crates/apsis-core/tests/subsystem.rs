//! Instantaneous subsystem models (ADR 0050): hand-worked closed forms, and the Sun's vector and lit fraction
//! against CSPICE and mpmath from `data/subsystem_reference.py`.

use approx::assert_relative_eq;
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::Segment;
use apsis_core::frame::FrameId;
use apsis_core::propagator::EventFunction;
use apsis_core::radiation::SOLAR_LUMINOSITY;
use apsis_core::subsystem::{Array, Battery, Sunlight, Thermal};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::{env, f64::consts::PI, path::Path, sync::Arc};

const AU: f64 = 149_597_870_700.0;
const SIGMA: f64 = 5.670374419e-8; // CODATA 2018, exact
const EARTH: FrameId = FrameId { centre: 399, orientation: 1 };
/// Closed forms are a few operations on f64: 1e-12 is a thousand ulps.
const TIGHT: f64 = 1e-12;

fn x(length: f64) -> Vector3<f64> {
    Vector3::new(length, 0.0, 0.0)
}

/// The flux at `distance`, W/m^2, from the luminosity: 1361 W/m^2 at 1 au (IAU 2015 B3 nominal).
fn flux(distance: f64) -> f64 {
    SOLAR_LUMINOSITY / (4.0 * PI * distance * distance)
}

#[test]
fn the_flux_at_one_au_is_the_nominal_1361_watts() {
    // 3.828e26 / (4 pi au^2) = 1360.8; the resolution rounds to 1361: 2e-4 relative.
    assert_relative_eq!(flux(AU), 1361.0, max_relative = 2e-4);
}

#[test]
fn array_face_on_gives_efficiency_area_flux() {
    let a = Array { area: 2.0, efficiency: 0.3 };
    assert_relative_eq!(a.power(&x(1.0), &x(AU), 1.0), 0.3 * 2.0 * flux(AU), max_relative = TIGHT);
}

#[test]
fn array_power_falls_as_the_inverse_square_of_the_sun_distance_and_the_cosine_of_the_incidence() {
    let a = Array { area: 2.0, efficiency: 0.3 };
    let face = a.power(&x(1.0), &x(AU), 1.0);
    let oblique = Vector3::new(60f64.to_radians().cos(), 60f64.to_radians().sin(), 0.0) * AU;
    for (got, ratio, what) in [
        (a.power(&x(1.0), &x(2.0 * AU), 1.0), 0.25, "2 au"),
        (a.power(&x(1.0), &oblique, 1.0), 0.5, "60 degrees"),
        (a.power(&x(1.0), &x(AU), 0.25), 0.25, "lit 0.25"),
        (a.power(&x(1.0), &x(AU), 0.0), 0.0, "lit 0"),
    ] {
        assert_relative_eq!(got, ratio * face, max_relative = TIGHT, epsilon = 0.0);
        assert!(got.is_sign_positive(), "{what}");
    }
}

#[test]
fn array_from_behind_or_edge_on_gives_zero_not_a_negative_power() {
    let a = Array { area: 2.0, efficiency: 0.3 };
    assert_eq!(a.power(&x(-1.0), &x(AU), 1.0), 0.0);
    assert_eq!(a.power(&Vector3::y(), &x(AU), 1.0), 0.0);
}

#[test]
fn battery_rate_scales_charge_up_by_charge_efficiency_and_discharge_up_by_the_inverse() {
    for (c, d) in [(0.9, 0.8), (1.0, 0.5), (0.5, 1.0)] {
        let b = Battery { capacity: 1e6, charge: c, discharge: d };
        assert_relative_eq!(b.rate(100.0), 100.0 * c, max_relative = TIGHT);
        assert_relative_eq!(b.rate(-100.0), -100.0 / d, max_relative = TIGHT);
        assert_eq!(b.rate(0.0), 0.0);
        // Charged 100 W for a second and drawn at the power it gives back: the product c d returns.
        let stored = b.rate(100.0);
        assert_relative_eq!(b.rate(-stored * d), -stored, max_relative = TIGHT);
        assert_relative_eq!(stored * d / 100.0, c * d, max_relative = TIGHT);
    }
}

fn thermal() -> Thermal {
    Thermal { capacity: 1e4, absorptance: 0.3, emissivity: 0.8, sun_area: 1.5, area: 2.0 }
}

#[test]
fn thermal_rate_is_zero_at_the_equilibrium_temperature() {
    let t = thermal();
    for (distance, lit, heat) in
        [(AU, 1.0, 0.0), (AU, 0.5, 30.0), (2.0 * AU, 1.0, 10.0), (AU, 0.0, 50.0)]
    {
        let absorbed = t.absorptance * t.sun_area * flux(distance) * lit + heat;
        let equilibrium = (absorbed / (t.emissivity * SIGMA * t.area)).powf(0.25);
        let rate = t.rate(&x(distance), lit, heat, equilibrium);
        // The root and the power 4 are rounded to a few ulps of the absorbed term.
        assert!(rate.abs() < TIGHT * absorbed / t.capacity, "{distance} {lit} {heat}: {rate}");
    }
}

#[test]
fn thermal_unlit_and_unheated_radiates_with_emissivity_area_and_t_to_the_fourth() {
    let t = thermal();
    let want = -0.8 * SIGMA * 2.0 * 300f64.powi(4) / 1e4;
    assert_relative_eq!(t.rate(&x(AU), 0.0, 0.0, 300.0), want, max_relative = TIGHT);
}

#[test]
fn thermal_at_zero_kelvin_absorbs_the_sun_and_the_heat_over_the_capacity() {
    let t = thermal();
    let sun = t.absorptance * t.sun_area * flux(AU) / t.capacity;
    assert_relative_eq!(t.rate(&x(AU), 1.0, 0.0, 0.0), sun, max_relative = TIGHT);
    assert_relative_eq!(
        t.rate(&x(AU), 1.0, 40.0, 0.0),
        sun + 40.0 / t.capacity,
        max_relative = TIGHT
    );
    assert_relative_eq!(t.rate(&x(AU), 0.5, 0.0, 0.0), sun / 2.0, max_relative = TIGHT);
}

#[test]
fn thermal_ignores_the_suns_direction_and_follows_its_distance() {
    let t = thermal();
    let sun = t.rate(&x(AU), 1.0, 0.0, 0.0);
    let turned = Vector3::new(1.0, -2.0, 2.0).normalize() * AU;
    assert_relative_eq!(t.rate(&turned, 1.0, 0.0, 0.0), sun, max_relative = TIGHT);
    assert_relative_eq!(t.rate(&x(2.0 * AU), 1.0, 0.0, 0.0), sun / 4.0, max_relative = TIGHT);
}

/// Rows of `subsystem_sunlight.csv`: epoch (ET s), region, position and Sun vector from the spacecraft (m), lit.
fn rows() -> Vec<(f64, String, Vector6<f64>, f64)> {
    let csv = include_str!("data/subsystem_sunlight.csv");
    let lines = csv.lines().filter(|l| !l.starts_with('#')).skip(1);
    let n = |f: &str| f.parse::<f64>().expect("number");
    lines
        .map(|l| {
            let f: Vec<_> = l.split(',').collect();
            let v = Vector6::from_iterator([2, 3, 4, 5, 6, 7].map(|i| n(f[i])));
            (n(f[0]), f[1].to_string(), v, n(f[8]))
        })
        .collect()
}

fn sunlight() -> Sunlight {
    let var =
        |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate");
    let [spk, gm, pck] = ["DE440S", "GM_DE440", "PCK00011"].map(var);
    let e = Arc::new(
        Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), Path::new(&pck)).expect("kernels"),
    );
    Sunlight::new(e, 399).expect("radii")
}

/// A segment `back` s before `et`, so that `t = back` reads the row's epoch.
fn segment(et: f64, back: f64) -> Segment {
    Segment {
        epoch: Epoch::from_et_seconds(et - back),
        frame: EARTH,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
    }
}

/// The state [r; 0] of a row: the velocity is not part of the Sun's geometry.
fn state(v: &Vector6<f64>) -> Vector6<f64> {
    Vector6::new(v[0], v[1], v[2], 0.0, 0.0, 0.0)
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_sun_from_the_spacecraft_matches_cspice_lt_s_less_the_position() {
    let light = sunlight();
    for (et, region, v, _) in rows() {
        let (sun, _) = light.at(&segment(et, 1000.0), 1000.0, &state(&v)).expect("covered");
        let want = Vector3::new(v[3], v[4], v[5]);
        // ADR 0018 measured 1.7e-10 rad (this reference) of the apparent Sun; 1e-9 relative keeps six times that
        // and sits 1e5 below the 1e-4 rad of a geometric Sun.
        assert!((sun - want).norm() < 1e-9 * want.norm(), "{region} at {et}: {sun} against {want}");
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn lit_is_one_in_light_zero_in_the_umbra_and_one_minus_the_disc_fraction_between() {
    let light = sunlight();
    for (et, region, v, want) in rows() {
        let (_, lit) = light.at(&segment(et, 0.0), 0.0, &state(&v)).expect("covered");
        match region.as_str() {
            "penumbra" => {
                // 1e-9 rad of the Sun's direction moves the fraction by at most 1.4e-7 (reference script); the
                // apparent Sun is good to 1.7e-10 rad, so 3e-7 holds twice the bound and a geometric Sun (1e-4 rad) fails.
                assert!((lit - want).abs() < 3e-7, "{et}: {lit} against {want}");
            }
            _ => assert_eq!(lit.to_bits(), want.to_bits(), "{region} at {et}"),
        }
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_edges_are_the_umbra_then_the_penumbra_and_change_sign_where_lit_leaves_zero_and_one() {
    let light = sunlight();
    let [umbra, penumbra] = light.edges() else { panic!("{} edges", light.edges().len()) };
    for (et, region, v, _) in rows() {
        let (s, y) = (segment(et, 0.0), state(&v));
        assert_eq!(umbra.value(&s, 0.0, &y) < 0.0, region == "umbra", "umbra, {region} at {et}");
        assert_eq!(
            penumbra.value(&s, 0.0, &y) < 0.0,
            region != "light",
            "penumbra, {region} at {et}"
        );
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn there_is_no_sun_without_coverage_or_for_a_t_that_is_not_finite() {
    let light = sunlight();
    let (_, _, v, _) = rows().remove(0);
    // 1e10 s after J2000 is 2317; de440s ends in 2150.
    assert_eq!(light.at(&segment(1e10, 0.0), 0.0, &state(&v)), None);
    for t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(light.at(&segment(rows()[0].0, 0.0), t, &state(&v)), None);
    }
}
