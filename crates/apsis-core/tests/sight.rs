//! Line of sight past a body, the Earth's radii and the root search (ADR 0033), at hand-built geometry.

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
    let var = |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: use the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels = [Path::new(&spk), Path::new(&bpc)];
    Arc::new(Ephemeris::load(&kernels, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

fn at(frame: FrameId, p: Vector3<f64>) -> State {
    let epoch = Epoch::from_et_seconds(795_700_800.0);
    State { epoch, frame, position: p, velocity: Vector3::zeros() }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_value_is_negative_exactly_when_the_segment_meets_the_grown_ellipsoid() {
    let e = ephemeris();
    let sight = LineOfSight::new(e.clone(), 399, MARGIN).expect("radii known");
    let [a, c] = [EARTH_RADII[0] + MARGIN, EARTH_RADII[2] + MARGIN];
    // Points in ITRF93 axes: a line over the pole at height `c` is 21.4 km inside the sphere of radius `a`, so that
    // sphere fails it. 1 m is 1.5e-7 of g, far above the rotation's 3.9e-14.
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
        let fixed = at(FrameId::EARTH_ITRF93, p.into());
        e.transform(&fixed, FrameId::EARTH_J2000).expect("covered")
    };
    for (name, from, to, meets) in cases {
        let g = sight.value(&j2000(from), &j2000(to));
        assert_eq!(g < 0.0, meets, "{name}: {g}");
    }
    // Equal positions: `max` drops the 0/0 NaN, so g = 9e6 / a - 1 on the x axis; ADR 0023's 3.9e-14 allows 1e-12.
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
        // k pi = k PI + k (pi - PI), PI being the f64 nearest pi, to 1e-32.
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

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn states_centred_on_the_earth_give_the_value_of_the_same_geometry_centred_on_the_moon() {
    let e = ephemeris();
    let sight = LineOfSight::new(e.clone(), 301, MARGIN).expect("radii known");
    let j2000 = FrameId::EARTH_J2000;
    let moon = e.state(301, j2000, at(j2000, Vector3::zeros()).epoch).expect("covered").position;
    let value = |frame, origin, [a, b]: [[f64; 3]; 2]| {
        sight.value(&at(frame, Vector3::from(a) + origin), &at(frame, Vector3::from(b) + origin))
    };
    // Either side of the Moon, then both on one side and clear: g is -0.6 and 0.5 or so, away from zero.
    #[rustfmt::skip]
    let cases = [([[3e6, 0.0, 0.0], [-3e6, 0.0, 0.0]], true), ([[3e6, 0.0, 0.0], [3e6, 2e6, 0.0]], false)];
    for (pair, meets) in cases {
        let want = value(FrameId { centre: 301, orientation: 1 }, Vector3::zeros(), pair);
        assert_eq!(want < 0.0, meets, "{want}");
        // Sums with a 3.8e8 m position round by 1e-7 m, 6e-14 of the 1.84e6 m radius; 1e-10 is a thousand times that.
        approx::assert_relative_eq!(value(j2000, moon, pair), want, max_relative = 1e-10);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_window_a_little_longer_than_max_check_is_found_whole_at_that_spacing() {
    let c = LineOfSight::new(ephemeris(), 399, MARGIN).expect("radii known").max_check();
    // Negative on (4.2 c, 5.3 c) and positive at the ends of every part of 10 c: a single part would see an even
    // number of crossings. The roots are exact to the bisection's adjacent f64; 1e-12 covers the product's rounding.
    let (a, b) = (4.2 * c, 5.3 * c);
    let found = roots(0.0, 10.0 * c, c, |t| Ok((t - a) * (t - b))).expect("finite");
    assert_eq!(found.iter().map(|r| r.1).collect::<Vec<_>>(), [false, true]);
    for ((t, _), want) in found.iter().zip([a, b]) {
        approx::assert_relative_eq!(*t, want, max_relative = 1e-12);
    }
}

#[test]
fn a_root_at_the_shared_end_of_two_intervals_belongs_to_the_first_only() {
    // `Propagator::locate`: a zero at a part's end is its root, and a part with a zero at its start has none.
    for sign in [1.0, -1.0] {
        let g = |t: f64| Ok(sign * (t - 1.0));
        assert_eq!(roots(0.0, 1.0, 1.0, g).expect("finite"), [(1.0, sign > 0.0)]);
        assert_eq!(roots(1.0, 2.0, 1.0, g).expect("finite"), []);
    }
}
