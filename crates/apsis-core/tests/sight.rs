//! Line of sight past a body (ADR 0033): the sign of its value at hand-built geometry, the Earth's radii and the
//! root search it shares with `Propagator::locate`; the datasets are the gate's.

use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::frame::FrameId;
use apsis_core::propagator::roots;
use apsis_core::{sight::LineOfSight, state::CartesianState as State};
use hifitime::Epoch;
use nalgebra::Vector3;
use std::{env, f64::consts::PI, path::Path, sync::Arc};

const MARGIN: f64 = 100_000.0;
const EARTH_RADII: [f64; 3] = [6_378_136.6, 6_378_136.6, 6_356_751.9]; // pck00011, m

fn ephemeris() -> Arc<Ephemeris> {
    let var =
        |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels = [Path::new(&spk), Path::new(&bpc)];
    Arc::new(Ephemeris::load(&kernels, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_value_is_negative_exactly_when_the_segment_meets_the_grown_ellipsoid() {
    let e = ephemeris();
    let sight = LineOfSight::new(e.clone(), 399, MARGIN).expect("radii known");
    let [a, c] = [EARTH_RADII[0] + MARGIN, EARTH_RADII[2] + MARGIN];
    // Points in ITRF93 axes. A line through the pole at height `c` is 21.4 km below the sphere of radius `a`; the
    // equatorial one is 21.4 km above the sphere of radius `c`. 1 m is 1.5e-7 of g, far above the rotation's 3.9e-14.
    #[rustfmt::skip]
    let cases = [
        ("Earth between", [9e6, 0.0, 0.0], [-9e6, 0.0, 0.0], true),
        ("clear", [9e6, 0.0, 0.0], [9e6, 5e6, 0.0], false),
        ("the line meets it, the segment ends short", [9e6, 0.0, 0.0], [8e6, 0.0, 0.0], false),
        ("grazing 1 m inside at the equator", [a - 1.0, -1e7, 0.0], [a - 1.0, 1e7, 0.0], true),
        ("grazing 1 m outside at the equator", [a + 1.0, -1e7, 0.0], [a + 1.0, 1e7, 0.0], false),
        ("grazing 1 m inside over the pole", [-1e7, 0.0, c - 1.0], [1e7, 0.0, c - 1.0], true),
        ("grazing 1 m outside over the pole", [-1e7, 0.0, c + 1.0], [1e7, 0.0, c + 1.0], false),
    ];
    let j2000 = |p: [f64; 3]| {
        let (epoch, frame) = (Epoch::from_et_seconds(795_700_800.0), FrameId::EARTH_ITRF93);
        let fixed = State { epoch, frame, position: p.into(), velocity: Vector3::zeros() };
        e.transform(&fixed, FrameId::EARTH_J2000).expect("covered")
    };
    for (name, from, to, meets) in cases {
        let g = sight.value(&j2000(from), &j2000(to));
        assert_eq!(g < 0.0, meets, "{name}: {g}");
    }
    // Equal positions: d = 0 and `max` drops the NaN, so g = |q| - 1 = 9e6 / a - 1 for a point on the x axis
    // (ITRF93 to J2000 is good to 3.9e-14 relative, ADR 0023: 1e-12 holds).
    let g = sight.value(&j2000([9e6, 0.0, 0.0]), &j2000([9e6, 0.0, 0.0]));
    approx::assert_relative_eq!(g, 9e6 / a - 1.0, max_relative = 1e-12);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn new_needs_radii_and_fixed_axes_for_unequal_radii_off_the_earth() {
    let e = ephemeris();
    let new = |body| LineOfSight::new(e.clone(), body, 0.0).err();
    assert!(matches!(new(3), Some(EphemerisError::NoRadius(3))));
    assert!(matches!(new(499), Some(EphemerisError::NoAxes(499))), "Mars has unequal radii");
    assert!(new(301).is_none() && new(399).is_none());
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn earth_radii_are_pck00011s_three_values_and_radius_is_the_first() {
    let e = ephemeris();
    let got = e.radii(399).expect("known");
    // The kernel's km text times 1000: a rounding or two of 1.1e-16.
    approx::assert_relative_eq!(got, Vector3::from(EARTH_RADII), max_relative = 1e-15);
    assert_eq!(e.radius(399).expect("known").to_bits(), got.x.to_bits());
}

#[test]
fn roots_of_a_sine_are_the_multiples_of_pi_to_an_adjacent_f64_with_their_direction() {
    // max_check 1 s is under half a period (pi), so each part holds at most one root.
    let found = roots(1.0, 20.0, 1.0, |t| Ok(t.sin())).expect("finite");
    assert_eq!(found.len(), 6, "{found:?}");
    for (k, (t, rising)) in (1_i32..).zip(found) {
        // k pi to a rounding of 1e-32: k PI + k (pi - PI), PI being the f64 nearest pi, with the product's own error.
        let (kf, pi_error) = (f64::from(k), 1.224_646_799_147_353_2e-16);
        let hi = kf * PI;
        let miss = (hi - t) + (kf.mul_add(PI, -hi) + kf * pi_error);
        assert!(miss.abs() <= t.next_up() - t, "root {t} is {miss} from {k} pi");
        assert_eq!(rising, k % 2 == 0, "direction at {k} pi");
    }
}

#[test]
fn a_touch_without_a_sign_change_is_no_root() {
    // No sample (1, 2, 3, 4, 5) reaches pi, so the function has one sign at every sample: no sign change, no root.
    for sign in [1.0, -1.0] {
        assert_eq!(roots(1.0, 5.0, 1.0, |t| Ok(sign * (t - PI).powi(2))).expect("finite"), []);
    }
}
