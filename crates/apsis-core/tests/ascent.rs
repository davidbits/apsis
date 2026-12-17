//! Engine pieces and aerodynamic tables by hand, US Standard Atmosphere 1976 against `data/us76.csv` (ADR 0051).

use approx::{assert_abs_diff_eq, assert_relative_eq};
use apsis_core::ascent::{Aero, Engine, air};
use apsis_core::maneuver::G0;
use proptest::prelude::*;

const US76: &str = include_str!("data/us76.csv");
/// US76 effective Earth radius, m (geopotential height H = r0 Z / (r0 + Z)).
const R0: f64 = 6_356_766.0;
/// A few multiplications and a division of exact inputs: 1e-12 is far above rounding (1e-15).
const TOL: f64 = 1e-12;
type Case<'a> = (&'a [(f64, f64)], f64, f64, &'a [f64]);

fn engine(throttle: &[(f64, f64)]) -> Engine {
    Engine { thrust: 1000.0, isp: 100.0, exit_area: 0.3, throttle: throttle.to_vec() }
}

#[test]
fn air_matches_the_us76_tables() {
    for line in US76.lines().filter(|l| !l.starts_with('#')).skip(1) {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().expect("number")).collect();
        let a = air(r[0]).expect("below 86 km");
        // One unit of the last printed digit (the tolerance columns): the table is rounded to it. At 80 and 85 km
        // the table prints molecular-scale and kinetic temperature equal: no allowance for their difference.
        for (got, col) in [(a.pressure, 1), (a.density, 2), (a.sound_speed, 3)] {
            assert_abs_diff_eq!(got, r[col], epsilon = r[col + 5]);
        }
    }
    assert!(air(86_000.0).is_some() && air(86_000.001).is_none());
}

#[test]
fn air_is_continuous_across_every_layer_boundary() {
    // Geopotential bases 11, 20, 32, 47, 51, 71 km (US76 Table 4), as geometric heights.
    for h in [11e3, 20e3, 32e3, 47e3, 51e3, 71e3] {
        let z = R0 * h / (R0 - h);
        let (lo, hi) = (air(z - 1e-6).expect("in range"), air(z + 1e-6).expect("in range"));
        // The real change over 2e-6 m is ~1e-10 relative (scale height over 5e3 m); 1e-6 is the contract's bound.
        assert_relative_eq!(lo.density, hi.density, max_relative = 1e-6);
        assert_relative_eq!(lo.pressure, hi.pressure, max_relative = 1e-6);
        assert_relative_eq!(lo.sound_speed, hi.sound_speed, max_relative = 1e-6);
    }
}

/// Hand-worked pieces as start, thrust, slope; the end as end, 0, 0. Ramp: 1000 -> 500 N over 10 s (slope -50
/// N/s), then 500 N held; on it consumed(t) = (1000 t - 25 t^2) / (100 G0), 7500 / (100 G0) kg by the knot.
#[test]
fn firings_follow_the_throttle_to_cutoff_or_depletion() {
    let ramp: &[(f64, f64)] = &[(0.0, 1.0), (10.0, 0.5)];
    // 5 kg inside the ramp: 25 t^2 - 1000 t + 5 * 100 G0 = 0, the smaller root.
    let inside = (1000.0 - (1e6 - 100.0 * 5.0 * 100.0 * G0).sqrt()) / 50.0;
    // 10 kg: 7500 / (100 G0) kg on the ramp, the rest at 500 N.
    let after = 10.0 + (10.0 * 100.0 * G0 - 7500.0) / 500.0;
    let cases: [Case; 8] = [
        (&[(0.0, 0.5)], 100.0, 5.0, &[0.0, 500.0, 0.0, 5.0, 0.0, 0.0]),
        (&[], 100.0, 5.0, &[0.0, 1000.0, 0.0, 5.0, 0.0, 0.0]),
        (&[(0.0, 1.0)], 100.0, 5.0, &[0.0, 1000.0, 0.0, 5.0, 0.0, 0.0]),
        (&[], 10.0, 100.0, &[0.0, 1000.0, 0.0, 9.80665, 0.0, 0.0]), // 10 * 100 G0 / 1000 s
        (&[(0.0, 0.8), (4.0, 0.4)], 1e6, 20.0, &[0., 800., -100., 4., 400., 0., 20., 0., 0.]),
        (&[(0.0, 1.0), (10.0, 0.5), (20.0, 0.2)], 1e4, 10.0, &[0.0, 1000.0, -50.0, 10.0, 0.0, 0.0]),
        (ramp, 5.0, 100.0, &[0.0, 1000.0, -50.0, inside, 0.0, 0.0]),
        (ramp, 10.0, 100.0, &[0.0, 1000.0, -50.0, 10.0, 500.0, 0.0, after, 0.0, 0.0]),
    ];
    for (throttle, propellant, cutoff, want) in cases {
        let got = engine(throttle).firings(propellant, cutoff);
        let flat: Vec<f64> = got
            .iter()
            .flat_map(|&(t, f)| f.map_or([t, 0.0, 0.0], |f| [t, f.thrust, f.slope]))
            .collect();
        assert_eq!(flat.len(), want.len(), "{flat:?}");
        assert_relative_eq!(flat[..], want[..], epsilon = 1e-9, max_relative = TOL);
        assert!(
            got.iter()
                .filter_map(|p| p.1)
                .all(|f| (f.isp - 100.0).abs() + (f.exit_area - 0.3).abs() < 1e-15)
        );
    }
}

fn aero(mach: &[f64], alpha: &[f64], drag: &[f64], lift: &[f64]) -> Aero {
    Aero { area: 1.0, mach: mach.into(), alpha: alpha.into(), drag: drag.into(), lift: lift.into() }
}

/// Mach [0, 1, 3] x alpha [0, 0.5], row-major, not square so a transposed index reads other nodes.
fn table() -> Aero {
    let drag = [10.0, 20.0, 30.0, 50.0, 70.0, 110.0];
    aero(&[0.0, 1.0, 3.0], &[0.0, 0.5], &drag, &[0.5, 0.4, 0.3, 0.2, 0.1, 0.0])
}

#[test]
fn coefficients_follow_bilinear_interpolation_clamped_to_the_table() {
    // (mach, alpha, drag, lift): nodes, cell centres (mean of four), a 1/4 weight, the four clamped sides.
    let cases = [
        (3.0, 0.5, 110.0, 0.0),
        (1.0, 0.0, 30.0, 0.3),
        (0.0, 0.5, 20.0, 0.4),
        (0.5, 0.25, 27.5, 0.35),
        (2.0, 0.25, 65.0, 0.15),
        (1.5, 0.125, 46.25, 0.225),
        (-1.0, 0.25, 15.0, 0.45),
        (9.0, 0.25, 90.0, 0.05),
        (2.0, -1.0, 50.0, 0.2),
        (2.0, 9.0, 80.0, 0.1),
    ];
    for (mach, alpha, drag, lift) in cases {
        let (d, l) = table().coefficients(mach, alpha);
        assert_relative_eq!(d, drag, max_relative = TOL);
        assert_relative_eq!(l, lift, max_relative = TOL);
    }
}

#[test]
fn a_one_point_axis_interpolates_the_other() {
    let by_mach = aero(&[0.0, 2.0], &[0.3], &[0.2, 0.6], &[]);
    assert_relative_eq!(by_mach.coefficients(1.0, 5.0).0, 0.4, max_relative = TOL);
    let by_alpha = aero(&[1.0], &[0.0, 1.0], &[0.1, 0.5], &[]);
    assert_relative_eq!(by_alpha.coefficients(7.0, 0.5).0, 0.3, max_relative = TOL);
}

#[test]
fn an_empty_lift_is_zero() {
    assert_abs_diff_eq!(
        Aero { lift: vec![], ..table() }.coefficients(2.0, 0.25).1,
        0.0,
        epsilon = 0.0
    );
}

proptest! {
    #[test]
    fn consumed_mass_is_continuous_across_pieces_and_within_the_propellant(
        knots in prop::collection::btree_set(1..400u32, 0..5),
        fractions in prop::collection::vec(0.05..=1.0f64, 5),
        thrust in 1e3..1e6f64,
        isp in 100.0..450.0f64,
        propellant in 1.0..2e4f64,
        cutoff in prop_oneof![1.0..300.0f64, Just(f64::INFINITY)],
    ) {
        // Knots rising from 0, 0.05 s apart at least, with fractions in [0.05, 1].
        let times = std::iter::once(0).chain(knots).map(|k| f64::from(k) * 0.05);
        let throttle = times.zip(fractions).collect();
        let pieces = Engine { thrust, isp, exit_area: 0.0, throttle }.firings(propellant, cutoff);
        let end = pieces.last().expect("an end").0;
        let used = |t: f64| {
            let mut before = 0.0;
            for w in pieces.windows(2) {
                let f = w[0].1.expect("a firing");
                if t < w[1].0 { return before + f.consumed(t - w[0].0); }
                before += f.consumed(w[1].0 - w[0].0);
            }
            before
        };
        for w in pieces.windows(3) {
            let (a, b) = (w[0].1.expect("a firing"), w[1].1.expect("a firing"));
            // Thrust is continuous at a knot, so the flow has no step...
            prop_assert!((a.thrust + a.slope * (w[1].0 - w[0].0) - b.thrust).abs() <= 1e-9 * thrust);
            // ...and the consumed mass moves by at most flow * 2 eps across it.
            let eps = 1e-6;
            let step = (used(w[1].0 + eps) - used(w[1].0 - eps)).abs();
            prop_assert!(step <= 2.0 * eps * thrust / (isp * G0) * (1.0 + 1e-9));
        }
        for k in 0..=50 {
            prop_assert!(used(end * f64::from(k) / 50.0) <= propellant * (1.0 + 1e-12));
        }
        if end < cutoff {
            prop_assert!((used(end) - propellant).abs() <= 1e-12 * propellant);
        }
    }
}
