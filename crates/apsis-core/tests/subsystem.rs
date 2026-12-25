//! Subsystem models (ADR 0050): closed forms, and the Sun and lit fraction against `data/subsystem_reference.py`.

use approx::assert_relative_eq;
use apsis_core::{ephemeris::Ephemeris, force::Segment, frame::FrameId, propagator::EventFunction};
use apsis_core::{
    radiation::SOLAR_LUMINOSITY,
    subsystem::{Array, Battery, Sunlight, Thermal},
};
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

fn flux(distance: f64) -> f64 {
    SOLAR_LUMINOSITY / (4.0 * PI * distance * distance)
}

// A unit `normal` is a precondition of `Array::power`: a non-unit normal is not tested.
const ARRAY: Array = Array { normal_body: None, area: 2.0, efficiency: 0.3 };

/// Rows of (normal, Sun from the spacecraft, lit, power over the face-on power at 1 au).
fn assert_power(rows: &[(Vector3<f64>, Vector3<f64>, f64, f64)]) {
    let face = 0.3 * 2.0 * flux(AU);
    for (normal, sun, lit, ratio) in rows {
        let got = ARRAY.power(normal, sun, *lit);
        assert_relative_eq!(got, ratio * face, max_relative = TIGHT, epsilon = 0.0);
        assert!(got.is_sign_positive(), "{normal} {sun} {lit}: {got}");
    }
}

#[test]
fn array_power_face_on_at_one_au_is_efficiency_area_flux() {
    assert_power(&[(x(1.0), x(AU), 1.0, 1.0)]);
}

#[test]
fn array_power_follows_the_cosine_of_the_incidence_angle() {
    assert_power(&[
        (x(1.0), Vector3::new(0.5, 3f64.sqrt() / 2.0, 0.0) * AU, 1.0, 0.5),
        // n = (1, 2, 2) / 3, sun along (2, 3, 6) / 7: cos = (2 + 6 + 12) / 21.
        (
            Vector3::new(1.0, 2.0, 2.0) / 3.0,
            Vector3::new(2.0, 3.0, 6.0) * AU / 7.0,
            1.0,
            20.0 / 21.0,
        ),
    ]);
}

#[test]
fn array_power_falls_as_the_inverse_square_of_the_sun_length() {
    let oblique = Vector3::new(2.0, 3.0, 6.0) / 7.0;
    assert_power(&[
        (x(1.0), x(2.0 * AU), 1.0, 0.25),
        (Vector3::new(1.0, 2.0, 2.0) / 3.0, oblique * 0.5 * AU, 1.0, 4.0 * 20.0 / 21.0),
    ]);
}

#[test]
fn array_power_scales_with_the_lit_fraction() {
    assert_power(&[(x(1.0), x(AU), 0.25, 0.25), (x(1.0), x(AU), 0.0, 0.0)]);
}

#[test]
fn array_power_is_zero_and_not_negative_from_behind() {
    assert_power(&[(-x(1.0), x(AU), 1.0, 0.0)]);
}

#[test]
fn array_power_is_nan_for_a_nan_input() {
    let (n, s) = (x(1.0), x(AU));
    let nan = Vector3::new(1.0, f64::NAN, 0.0);
    // Controls: the same inputs without the NaN, face on and from behind.
    assert_power(&[(n, s, 1.0, 1.0), (-n, s, 1.0, 0.0)]);
    for (normal, sun, lit) in [(nan, s, 1.0), (n, nan * AU, 1.0), (n, s, f64::NAN)] {
        let got = ARRAY.power(&normal, &sun, lit);
        assert!(got.is_nan(), "{normal} {sun} {lit}: {got}");
    }
}

#[test]
fn battery_rate_scales_charge_by_the_charge_efficiency_and_discharge_by_the_inverse_discharge() {
    let b = Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 };
    // Hand-worked: 100 W in stores 90 W; 100 W out costs 100 / 0.8 = 125 W; a net of -72 W draws 72 / 0.8 = 90 W,
    // so 72 of the 100 W come back (0.9 * 0.8).
    for (net, want) in [(100.0, 90.0), (-100.0, -125.0), (-72.0, -90.0), (0.0, 0.0)] {
        assert_relative_eq!(b.rate(net), want, max_relative = TIGHT, epsilon = 0.0);
    }
}

#[test]
fn battery_round_trip_loses_the_product_of_the_efficiencies() {
    let b = Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 };
    // 100 W in stores `stored` W; delivering `stored` W costs `drawn` W of the store. Of each watt put in, the
    // fraction returned is stored/100 * stored/drawn = 0.9 * 0.8. A few f64 operations: TIGHT.
    let stored = b.rate(100.0);
    let drawn = -b.rate(-stored);
    assert_relative_eq!(stored / 100.0 * (stored / drawn), 0.72, max_relative = TIGHT);
}

const THERMAL: Thermal =
    Thermal { capacity: 1e4, absorptance: 0.3, emissivity: 0.8, sun_area: 1.5, area: 2.0 };

#[test]
fn thermal_rate_is_zero_at_the_equilibrium_temperature() {
    let t = THERMAL;
    for (distance, lit, heat) in [(AU, 0.5, 30.0), (2.0 * AU, 1.0, 10.0), (AU, 0.0, 50.0)] {
        let absorbed = t.absorptance * t.sun_area * flux(distance) * lit + heat;
        let equilibrium = (absorbed / (t.emissivity * SIGMA * t.area)).powf(0.25);
        // The root and the fourth power are rounded to a few ulps of the absorbed term.
        let rate = t.rate(&x(distance), lit, heat, equilibrium);
        assert!(rate.abs() < TIGHT * absorbed / t.capacity, "{distance} {lit} {heat}: {rate}");
    }
}

/// Rows of (Sun from the spacecraft, lit, heat, temperature, expected rate of the fixture, K/s).
fn assert_rates(rows: &[(Vector3<f64>, f64, f64, f64, f64)]) {
    for (s, lit, heat, temperature, want) in rows {
        assert_relative_eq!(THERMAL.rate(s, *lit, *heat, *temperature), want, max_relative = TIGHT);
    }
}

/// Absorbed solar term over the heat capacity at 1 au, lit: 0.3 * 1.5 m^2 * flux / 1e4 J/K.
fn sun() -> f64 {
    0.3 * 1.5 * flux(AU) / 1e4
}

#[test]
fn thermal_absorbs_the_sun_over_the_heat_capacity() {
    assert_rates(&[(x(AU), 1.0, 0.0, 0.0, sun())]);
}

#[test]
fn thermal_absorption_does_not_depend_on_the_sun_direction() {
    assert_rates(&[(Vector3::new(1.0, -2.0, 2.0).normalize() * AU, 1.0, 0.0, 0.0, sun())]);
}

#[test]
fn thermal_absorption_falls_as_the_inverse_square_of_the_distance() {
    assert_rates(&[(x(2.0 * AU), 1.0, 0.0, 0.0, sun() / 4.0)]);
}

#[test]
fn thermal_absorption_scales_with_the_lit_fraction() {
    assert_rates(&[(x(AU), 0.5, 0.0, 0.0, sun() / 2.0)]);
}

#[test]
fn thermal_heat_adds_heat_over_the_capacity() {
    assert_rates(&[(x(AU), 1.0, 40.0, 0.0, sun() + 40.0 / 1e4)]);
}

#[test]
fn thermal_unlit_and_unheated_radiates_the_fourth_power_of_the_temperature() {
    assert_rates(&[(x(AU), 0.0, 0.0, 300.0, -0.8 * SIGMA * 2.0 * 300f64.powi(4) / 1e4)]);
}

/// Rows of `subsystem_sunlight.csv`: ET s, region (0 umbra, 1 penumbra, 2 light), position, Sun from it (m), lit.
fn rows() -> Vec<Vec<f64>> {
    let lines = include_str!("data/subsystem_sunlight.csv").lines().filter(|l| !l.starts_with('#'));
    lines.skip(1).map(|l| l.split(',').map(|f| f.parse().expect("number")).collect()).collect()
}

/// The segment at `r[0]` less `back` s and the row's position at rest (velocity is not part of the geometry).
fn setup(r: &[f64], back: f64) -> (Segment, Vector6<f64>) {
    let epoch = Epoch::from_et_seconds(r[0] - back);
    let s = Segment {
        epoch,
        frame: EARTH,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    (s, Vector6::new(r[2], r[3], r[4], 0.0, 0.0, 0.0))
}

fn sunlight() -> Sunlight {
    sunlight_for(399)
}

fn sunlight_for(centre: i32) -> Sunlight {
    let var =
        |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate");
    let [spk, gm, pck] = ["DE440S", "GM_DE440", "PCK00011"].map(var);
    let kernels = Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), Path::new(&pck));
    Sunlight::new(Arc::new(kernels.expect("kernels")), centre).expect("radii")
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_sun_from_the_spacecraft_matches_cspice_lt_s_less_the_position() {
    let light = sunlight();
    for r in rows() {
        // Read through `t`: the epoch is the segment's plus 1000 s.
        let (s, y) = setup(&r, 1000.0);
        let sun = light.at(&s, 1000.0, &y).expect("covered").0;
        let want = Vector3::new(r[5], r[6], r[7]);
        // The apparent Sun is good to 1.7e-10 rad (reference script, ADR 0018); 1e-9 relative is six times that
        // and 1e5 below the 1e-4 rad of a geometric Sun.
        assert!((sun - want).norm() < 1e-9 * want.norm(), "at {}: {sun} against {want}", r[0]);
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn lit_is_one_in_light_zero_in_the_umbra_and_one_minus_the_disc_fraction_between() {
    let light = sunlight();
    for r in rows() {
        let (s, y) = setup(&r, 0.0);
        let lit = light.at(&s, 0.0, &y).expect("covered").1;
        // 1e-9 rad of the Sun moves the fraction by at most 1.4e-7 (reference script), so the Sun's 1.7e-10 rad
        // moves it by 1.4e-7 * 0.17 = 2.4e-8: 5e-8 is twice that. A geometric Sun (1e-4 rad) is 1e4 times
        // outside. Light and umbra are exact: the fraction is 1 or 0 there.
        let tolerance = if (0.5..1.5).contains(&r[1]) { 5e-8 } else { 0.0 };
        assert!((lit - r[8]).abs() <= tolerance, "region {} at {}: {lit} vs {}", r[1], r[0], r[8]);
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_umbra_edge_changes_sign_where_lit_leaves_zero() {
    let light = sunlight();
    for r in rows() {
        let (s, y) = setup(&r, 0.0);
        assert_eq!(light.edges()[0].value(&s, 0.0, &y) < 0.0, r[1] < 0.5, "at {}", r[0]);
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_penumbra_edge_changes_sign_where_lit_leaves_one() {
    let light = sunlight();
    for r in rows() {
        let (s, y) = setup(&r, 0.0);
        assert_eq!(light.edges()[1].value(&s, 0.0, &y) < 0.0, r[1] < 1.5, "at {}", r[0]);
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn there_is_no_sun_without_coverage_or_for_a_t_that_is_not_finite() {
    let (light, row) = (sunlight(), rows().remove(0));
    // 1e10 s after J2000 is 2317; de440s ends in 2150.
    let (s, y) = setup(&row, 0.0);
    for t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(light.at(&s, t, &y), None);
    }
    let (far, y) = setup(&[1e10, 0.0, row[2], row[3], row[4]], 0.0);
    assert_eq!(light.at(&far, 0.0, &y), None);
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn there_is_no_sun_in_a_frame_centred_off_the_shadowing_body() {
    let (light, row) = (sunlight(), rows().remove(0));
    let (s, y) = setup(&row, 0.0);
    for centre in [10, 301] {
        let s = Segment { frame: FrameId { centre, orientation: 1 }, ..s };
        assert_eq!(light.at(&s, 0.0, &y), None, "centre {centre}");
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_sun_shadows_nothing_so_it_is_minus_the_position_fully_lit_with_no_edges() {
    let light = sunlight_for(10);
    let (s, y) = setup(&rows().remove(0), 0.0);
    let s = Segment { frame: FrameId { centre: 10, orientation: 1 }, ..s };
    // From the Sun's centre the Sun is at the origin: from the spacecraft it is -r, with no lookup error.
    let (sun, lit) = light.at(&s, 0.0, &y).expect("covered");
    assert_eq!((sun, lit), (-y.fixed_rows::<3>(0).into_owned(), 1.0));
    assert!(light.edges().is_empty());
}
