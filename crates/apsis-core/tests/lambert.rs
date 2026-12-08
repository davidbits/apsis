//! Lambert targeting against published cases, the round trip through `kepler::propagate`, and ADR 0014's rules.

use approx::{abs_diff_eq, assert_abs_diff_eq, assert_relative_eq};
use apsis_core::lambert::{LambertError, Motion, Revolutions, Transfer, solve};
use apsis_core::{frame::FrameId, kepler::propagate, state::CartesianState};
use hifitime::Epoch;
use nalgebra::Vector3;
use proptest::prelude::*;
use std::f64::consts::{PI, TAU};
use std::num::NonZeroU32;

const MU: f64 = 3.986004418e14;
const MU_KM: f64 = 3.986004418e5;
const FRAME: FrameId = FrameId { centre: 10, orientation: 1 };
const M0: Revolutions = Revolutions::Zero;
const PRO: Motion = Motion::Prograde;
const RETRO: Motion = Motion::Retrograde;

const LP1: Revolutions = Revolutions::LongPeriod(NonZeroU32::MIN);
const SP1: Revolutions = Revolutions::ShortPeriod(NonZeroU32::MIN);
const LP2: Revolutions = Revolutions::LongPeriod(NonZeroU32::new(2).unwrap());
const SP2: Revolutions = Revolutions::ShortPeriod(NonZeroU32::new(2).unwrap());

fn v3(a: [f64; 3]) -> Vector3<f64> {
    a.into()
}

fn near(name: &str, got: Vector3<f64>, want: Vector3<f64>, tol: f64) {
    let miss = (got - want).norm() / want.norm();
    assert!(abs_diff_eq!(miss, 0.0, epsilon = tol), "{name}: {miss} > {tol}");
}

fn der_1() -> (Vector3<f64>, Vector3<f64>) {
    (v3(DER_1.0) * 1e3, v3(DER_1.1) * 1e3)
}

/// Solves, then flies `v1` through `kepler::propagate`. Position must reach `r2` within `position_tol` |r2|,
/// `v2` within 100 times that (a position miss moves the arrival speed by about v/r times the miss, and the
/// radius ratio in range is at most 6.4; the published rows pin `v2` independently). Prograde has
/// (r1 x v1).z >= 0, retrograde < 0.
fn round_trip(
    r1: Vector3<f64>,
    r2: Vector3<f64>,
    tof: f64,
    (mu, motion, revolutions): (f64, Motion, Revolutions),
    position_tol: f64,
) -> Transfer {
    let t = solve(r1, r2, tof, mu, motion, revolutions).expect("a transfer");
    let start = CartesianState {
        epoch: Epoch::from_et_seconds(1e8),
        frame: FRAME,
        position: r1,
        velocity: t.v1,
    };
    let end = propagate(&start, mu, tof);
    assert_eq!(r1.cross(&t.v1).z >= 0.0, motion == PRO, "{motion:?}");
    near("position", end.position, r2, position_tol);
    near("velocity", end.velocity, t.v2, 100.0 * position_tol);
    t
}

type Case = (&'static str, Motion, Revolutions, [f64; 3], Option<[f64; 3]>, (f64, f64));

/// One published geometry in source units: (metres per length unit, seconds per time unit), mu, [r1, r2], tof.
type Group = ((f64, f64), f64, [[f64; 3]; 2], f64, Vec<Case>);

const DER_1: ([f64; 3], [f64; 3]) =
    ([22592.145603, -1599.915239, -19783.950506], [1922.067697, 4054.157051, -8925.727465]);

/// Velocities as printed in the source; the tolerance pair is relative to |v1| and |v2|. Der: 1e-8, ADR 0014's
/// bound for 8 to 9 printed digits, and 2e-6 for the two velocities it names (Der 102 II M0 retrograde v2, Der
/// 2011 Example 1 M1 long-period v2), where the printed value is that far from the orbit through the printed
/// positions. Textbooks: a few units of the last printed digit over |v|. "high" in lamberthub is the
/// lower-energy branch, `ShortPeriod`.
#[rustfmt::skip]
fn groups() -> Vec<Group> {
    let (der, der_long) = ((1e-8, 1e-8), (1e-8, 2e-6));
    vec![
        // Vallado 4e Example 7-5: 6 printed decimals, |v| about 3.6 km/s.
        ((1e3, 1.0), MU_KM, [[15945.34, 0.0, 0.0], [12214.83899, 10249.46731, 0.0]], 76.0 * 60.0,
          vec![("Vallado 7-5", PRO, M0, [2.058913, 2.915965, 0.0], Some([-3.451565, 0.910315, 0.0]), (1e-6, 1e-6))]),
        // Curtis 3e Example 5.2: 4 to 5 printed decimals, |v| about 6 km/s.
        ((1e3, 1.0), MU_KM, [[5000.0, 10000.0, 2100.0], [-14600.0, 2500.0, 7000.0]], 3600.0,
          vec![("Curtis 5.2", PRO, M0, [-5.9925, 1.9254, 3.2456], Some([-3.3125, -4.1966, -0.38529]), (3e-5, 3e-5))]),
        // Battin 7.12 in AU and years, v1 only; printed mu, r and tof carry 8 to 10 digits, so 1e-5.
        ((1.495978707e11, 365.25 * 86400.0), 39.47692641, [[0.159321004, 0.579266185, 0.052359607], [0.057594337, 0.605750797, 0.068345246]], 0.010794065,
          vec![("Battin 7.12", PRO, M0, [-9.303603251, 3.018641330, 1.536362143], None, (1e-5, 0.0))]),
        // GMAT hyperbola, retrograde only (ADR 0014: the prograde case is inconsistent); 4 printed decimals, |v| 6 to 12 km/s.
        ((1e3, 1.0), MU_KM, [[7100.0, 200.0, 1300.0], [-47332.7499, -54840.2027, -37100.17067]], 12000.0,
          vec![("GMAT hyperbolic", RETRO, M0, [0.0, -10.35, -5.5], Some([-4.3016, -3.4314, -2.5467]), (3e-5, 3e-5))]),
        ((1e3, 1.0), MU_KM, [[2249.171260, 1898.007100, 5639.599193], [1744.495443, -4601.556054, 4043.864391]], 1618.50, vec![
            ("Der 102 I M0 prograde", PRO, M0, [-2.09572809, 3.92602196, -4.94516810], Some([2.46309613, 0.84490197, 6.10890863]), der),
            ("Der 102 I M0 retrograde", RETRO, M0, [1.94312182, -4.35300015, 4.54630439], Some([-2.38885563, -1.42519647, -5.95772225]), der)]),
        // Der 102 II (M = 0) and Der 2011 Example 1.
        ((1e3, 1.0), MU_KM, [DER_1.0, DER_1.1], 36000.0, vec![
            ("Der 102 II M0 prograde", PRO, M0, [2.000652697, 0.387688615, -2.666947760], Some([-3.79246619, -1.77707641, 6.856814395]), der),
            ("Der 102 II M0 retrograde", RETRO, M0, [2.96616042, -1.27577231, -0.75545632], Some([5.8437455, -0.20047673, -5.48615883]), der_long),
            ("Der 1 M1 prograde short", PRO, SP1, [0.50335770, 0.61869408, -1.57176904], Some([-4.18334626, -1.13262727, 6.13307091]), der),
            ("Der 1 M1 prograde long", PRO, LP1, [-2.45759553, 1.16945801, 0.43161258], Some([-5.53841370, 0.01822220, 5.49641054]), der_long),
            ("Der 1 M1 retrograde short", RETRO, SP1, [1.33645655, -0.94654565, 0.30211211], Some([4.93628678, 0.39863416, -5.61593092]), der),
            ("Der 1 M1 retrograde long", RETRO, LP1, [-1.38861608, -0.47836611, 2.21280154], Some([3.92901545, 1.50871943, -6.52926969]), der_long)]),
        // Der 2011 Example 2a, prograde.
        ((1e3, 1.0), MU_KM, [[7231.58074563487, 218.02523761425, 11.79251215952], [7357.06485698842, 253.55724281562, 38.81222241557]], 12300.0, vec![
            ("Der 2a M0", PRO, M0, [8.79257809, 0.27867677, 0.02581527], Some([-8.68383320, -0.28592643, -0.03453010]), der),
            ("Der 2a M1 short", PRO, SP1, [7.63353091, 0.24582764, 0.02569470], Some([-7.50840227, -0.24335652, -0.02658981]), der),
            ("Der 2a M1 long", PRO, LP1, [8.19519089, 2.30595215, 1.75229388], Some([8.07984345, 2.30222567, 1.75189559]), der),
            ("Der 2a M2 short", PRO, SP2, [6.51890385, 0.21496104, 0.02618989], Some([-6.37230007, -0.20150975, -0.01832295]), der),
            ("Der 2a M2 long", PRO, LP2, [7.00660748, 1.96687296, 1.49423471], Some([6.87133644, 1.96250281, 1.49376762]), der)]),
    ]
}

#[test]
fn published_cases_match_their_sources_and_round_trip() {
    for ((length, time), mu, [r1, r2], tof, cases) in groups() {
        let (mu, speed) = (mu * length.powi(3) / time.powi(2), length / time);
        for (name, motion, revolutions, v1, v2, (tol1, tol2)) in cases {
            let t = round_trip(
                v3(r1) * length,
                v3(r2) * length,
                tof * time,
                (mu, motion, revolutions),
                if revolutions == M0 { 1e-8 } else { 1e-11 },
            );
            near(name, t.v1, v3(v1) * speed, tol1);
            if let Some(v2) = v2 {
                near(name, t.v2, v3(v2) * speed, tol2);
            }
        }
    }
}

#[test]
fn long_period_has_the_larger_departure_speed_and_both_branches_round_trip() {
    let (r1, r2) = der_1();
    for motion in [PRO, RETRO] {
        let [long, short] = [LP1, SP1].map(|n| round_trip(r1, r2, 36000.0, (MU, motion, n), 1e-11));
        assert!(long.v1.norm() > short.v1.norm(), "{motion:?}");
    }
}

/// `r1` on +x at 7000 km; `r2` at `ratio` times that radius, angle `theta` from `r1` in a plane inclined by `incl`.
fn pair(theta: f64, ratio: f64, incl: f64) -> (Vector3<f64>, Vector3<f64>) {
    let r2 = Vector3::new(theta.cos(), theta.sin() * incl.cos(), theta.sin() * incl.sin());
    (Vector3::new(7e6, 0.0, 0.0), 7e6 * ratio * r2)
}

/// Mean-radius circular period, s: a time scale for choosing a time of flight, not a reference value.
fn period(r1: Vector3<f64>, r2: Vector3<f64>) -> f64 {
    TAU * (r1.norm().midpoint(r2.norm()).powi(3) / MU).sqrt()
}

/// Parabolic time of flight, Euler's equation `sqrt(2/mu) (s^1.5 -+ (s - c)^1.5) / 3` for chord `c` and
/// semi-perimeter `s`: minus on the short way, plus on the long way.
fn parabolic_time(r1: Vector3<f64>, r2: Vector3<f64>, long: bool) -> f64 {
    let c = (r2 - r1).norm();
    let s = (r1.norm() + r2.norm() + c) / 2.0;
    (2.0 / MU).sqrt() / 3.0 * (s.powf(1.5) - if long { -1.0 } else { 1.0 } * (s - c).powf(1.5))
}

#[test]
fn hard_regions_round_trip() {
    let go = |(r1, r2): (Vector3<f64>, Vector3<f64>), f: f64, motion, tol| {
        round_trip(r1, r2, f * period(r1, r2), (MU, motion, M0), tol);
    };
    // Within 1e-3, 1e-8, 1e-12 rad of 0 and 180 degrees: ADR 0014 measured 2.6e-12 |r2| there.
    for d in [1e-3, 1e-8, 1e-12] {
        for theta in [d, PI - d] {
            go(pair(theta, 1.5, 0.5), 0.25, PRO, 1e-11);
        }
    }
    let (r1, r2) = pair(PI / 3.0, 40.0 / 7.0, 0.5);
    let tp = parabolic_time(r1, r2, false);
    // Hyperbolic, near-parabolic on both sides, then radii ratio 6.4, then retrograde the long and the short way.
    for f in [0.5, 1.0 - 1e-6, 1.0 + 1e-6] {
        round_trip(r1, r2, f * tp, (MU, PRO, M0), 1e-8);
    }
    go(pair(PI / 2.0, 42.0 / 6.6, 0.5), 0.3, PRO, 1e-8);
    for incl in [0.5, -0.5] {
        go(pair(2.0, 1.5, incl), 0.5, RETRO, 1e-8);
    }
    // 3200 periods at r1: T = 0.5 n tof = 1e4 at lambda near 0 (angle 0.01 rad under 180 degrees, s = 2 r).
    go(pair(PI - 0.01, 1.0, 0.5), 3200.0, PRO, 1e-8);
}

#[test]
fn parabolic_time_gives_zero_energy_and_shorter_is_hyperbolic() {
    let (r1, r2) = pair(PI / 3.0, 40.0 / 7.0, 0.5);
    let tp = parabolic_time(r1, r2, false);
    let energy = |tof: f64| {
        solve(r1, r2, tof, MU, PRO, M0).unwrap().v1.norm_squared() / 2.0 - MU / r1.norm()
    };
    // ADR 0014: |energy| <= 6e-8 m^2/s^2 at the parabolic time.
    assert_abs_diff_eq!(energy(tp), 0.0, epsilon = 6e-8);
    assert!(energy(0.5 * tp) > 0.0 && energy(1.5 * tp) < 0.0);
    // ADR 0017 rule 3: the long way (retrograde on a positive-z plane, 300 degrees), same bound.
    let long = solve(r1, r2, parabolic_time(r1, r2, true), MU, RETRO, M0).unwrap().v1;
    assert_abs_diff_eq!(long.norm_squared() / 2.0 - MU / r1.norm(), 0.0, epsilon = 6e-8);
}

#[test]
fn bad_input_gives_its_error() {
    let (r1, r2, nan) = (v3([7e6, 0.0, 0.0]), v3([0.0, 1.05e7, 0.0]), f64::NAN);
    let tilt = |a: f64| v3([1.05e7, 1.05e7 * a, 0.0]);
    for tof in [0.0, -1.0, nan] {
        let got = solve(r1, r2, tof, MU, PRO, M0);
        assert!(matches!(got, Err(LambertError::NonPositiveTime(_))), "tof {tof}");
    }
    // |r1 x r2| <= 1e-15 |r1| |r2| is collinear, within a factor of two of the threshold either side of 0 and 180 degrees.
    let positions = [
        (r1, 2.0 * r1),
        (r1, -2.0 * r1),
        (Vector3::zeros(), r2),
        (r1, Vector3::zeros()),
        (v3([nan, 0.0, 0.0]), r2),
        (r1, v3([0.0, nan, 0.0])),
        (r1, tilt(5e-16)),
        (r1, -tilt(5e-16)),
    ];
    for (a, b) in positions {
        assert_eq!(solve(a, b, 3000.0, MU, PRO, M0), Err(LambertError::Collinear), "{a:?} {b:?}");
    }
    for a in [2e-15, -2e-15] {
        round_trip(r1, tilt(a), 2000.0, (MU, PRO, M0), 1e-11);
    }
}

#[test]
fn below_the_minimum_time_reports_it() {
    let (r1, r2) = der_1();
    for n in [LP1, SP1] {
        let Err(LambertError::BelowMinimumTime { minimum }) =
            solve(r1, r2, 5.0 * 3600.0, MU, PRO, n)
        else {
            panic!("{n:?} at 5 h did not report the minimum");
        };
        // Der 2011 example 1 geometry, M = 1: 28755.16 s, printed to 0.01 s.
        assert_abs_diff_eq!(minimum, 28755.16, epsilon = 0.01);
    }
}

#[test]
fn the_same_call_twice_is_identical() {
    let (r1, r2) = der_1();
    let call = || solve(r1, r2, 36000.0, MU, RETRO, LP1);
    assert_eq!(call(), call());
}

fn direction() -> impl Strategy<Value = Vector3<f64>> {
    (0.0..TAU, -1.0..1.0_f64).prop_map(|(lon, z)| {
        let rho = (1.0 - z * z).sqrt();
        Vector3::new(rho * lon.cos(), rho * lon.sin(), z)
    })
}

proptest! {
    #[test]
    fn random_zero_revolution_transfers_round_trip(
        (a, b) in (6.6e6..4.2e7, 6.6e6..4.2e7),
        (u, w) in (direction(), direction()),
        f in 0.01..1.0,
        motion in prop_oneof![Just(PRO), Just(RETRO)],
    ) {
        let (r1, r2) = (a * u, b * w);
        round_trip(r1, r2, f * period(r1, r2), (MU, motion, M0), 1e-8);
    }
}

/// `r2` `degrees` behind `r1` at equal radii 7000 km: prograde is the long way, lambda near -1.
fn behind(degrees: f64) -> (Vector3<f64>, Vector3<f64>) {
    let d = degrees.to_radians();
    (v3([7e6, 0.0, 0.0]), 7e6 * v3([d.cos(), -d.sin(), 0.0]))
}

#[rustfmt::skip]
fn minimum(r1: Vector3<f64>, r2: Vector3<f64>, revolutions: Revolutions) -> f64 {
    let Err(LambertError::BelowMinimumTime { minimum }) = solve(r1, r2, 1.0, MU, PRO, revolutions) else { panic!("{revolutions:?}") };
    minimum
}

fn branches(m: u32) -> [Revolutions; 2] {
    let m = NonZeroU32::new(m).expect("m >= 1");
    [Revolutions::LongPeriod(m), Revolutions::ShortPeriod(m)]
}

/// ADR 0017 rule 1. Tmin from `tmin.py` (M = 2 at 0.2 degrees is the validator's 5991.22 s), 1e-7 relative.
#[test]
fn co_orbital_phasing_keeps_each_branch_on_its_side() {
    for (m, degrees, reference) in
        [(1, 0.05, 3822.5524913189447), (2, 0.2, 5991.2218288866425), (3, 0.05, 8101.329094015001)]
    {
        let (r1, r2) = behind(degrees);
        let [long, short] = branches(m);
        let tmin = minimum(r1, r2, long);
        assert_eq!(tmin, minimum(r1, r2, short));
        assert_relative_eq!(tmin, reference, max_relative = 1e-7);
        let [l, s] = [long, short].map(|n| round_trip(r1, r2, 1.005 * tmin, (MU, PRO, n), 1e-11));
        assert!(l != s && l.v1.norm() > s.v1.norm(), "M = {m}");
    }
}

/// ADR 0017 rule 2. Tmin from `tmin.py` in the scratch dir apsis-T-0051: golden-section search on Lancaster's
/// T(x) (Izzo 2015 eq. 17-18); the validator's 3824.6 s agrees. Tolerance 1e-7 relative: the search is limited
/// by `acos` near +-1, sqrt(eps) = 1.5e-8. Below is 0.9 Tmin, solvable 1.01 Tmin.
#[test]
#[rustfmt::skip]
fn minimum_time_is_right_across_the_failing_band() {
    let rows = [
        (1, 1.0, 3824.6179227245093), (1, 0.3, 3822.7348387952757), (1, 0.05, 3822.5524913189447),
        (2, 1.0, 5998.624429476307), (2, 0.3, 5991.621027853197), (2, 0.05, 5990.9213268493095),
        (3, 1.0, 8119.085964547872), (3, 0.3, 8103.044167821507), (3, 0.05, 8101.329094015001),
        (5, 1.0, 12319.825230038603), (5, 0.3, 12276.546788847349), (5, 0.05, 12270.859515753014),
    ];
    for (m, degrees, tmin) in rows {
        let (r1, r2) = behind(degrees);
        for n in branches(m) {
            assert_relative_eq!(minimum(r1, r2, n), tmin, max_relative = 1e-7);
            assert!(matches!(solve(r1, r2, 0.9 * tmin, MU, PRO, n), Err(LambertError::BelowMinimumTime { .. })));
            round_trip(r1, r2, 1.01 * tmin, (MU, PRO, n), 1e-11);
        }
    }
    let (r1, r2) = behind(1.0);
    assert!(branches(1).iter().all(|&n| matches!(solve(r1, r2, 3442.0, MU, PRO, n), Err(LambertError::BelowMinimumTime { .. }))));
}

/// ADR 0017 rule 2: a call at the reported minimum solves and arrives, since T is flat at the minimum. The 0.01 degree
/// short-period rows need 16 and 17 iterations (validator), so they catch an iteration cap of 15.
#[test]
fn time_equal_to_the_minimum_solves() {
    let (r1, r2) = behind(0.01);
    let rows = [
        (der_1(), branches(1)),
        (behind(1.0), branches(1)),
        ((r1, r2), [branches(1)[1], branches(3)[1]]),
    ];
    for ((r1, r2), ns) in rows {
        for n in ns {
            round_trip(r1, r2, minimum(r1, r2, n), (MU, PRO, n), 1e-11);
        }
    }
}
