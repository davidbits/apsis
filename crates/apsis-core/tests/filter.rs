//! ADR 0045 (a): the EKF update, the two-way range and `Station::inertial` against `data/filter_linear.py` (mpmath),
//! `data/filter_station.py` (CSPICE) and values worked by hand.

use approx::assert_relative_eq;
use apsis_core::access::Station;
use apsis_core::ephemeris::Ephemeris;
use apsis_core::estimate::CovarianceError;
use apsis_core::filter::{Measurement, Update, UpdateError, process_noise, range, update};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix6, Vector6};
use std::{env, path::Path};

/// Numbers of the line `key,...` of `data/filter_linear.csv`.
fn get(key: &str) -> Vec<f64> {
    let csv = include_str!("data/filter_linear.csv");
    let line = csv.lines().find_map(|l| l.strip_prefix(key)?.strip_prefix(',')).expect("key");
    line.split(',').map(|v| v.parse().expect("number")).collect()
}

fn state(x: &[f64]) -> CartesianState {
    let v = Vector6::from_column_slice(x);
    CartesianState {
        epoch: Epoch::from_et_seconds(0.0),
        frame: FrameId::EARTH_J2000,
        position: v.fixed_rows::<3>(0).into_owned(),
        velocity: v.fixed_rows::<3>(3).into_owned(),
    }
}

fn fix(r: [f64; 3], sigma: f64) -> Measurement {
    Measurement::Position { r: r.into(), sigma }
}

/// Posterior of `update` on the prior `x` and `p` against the CSV's `key.xp`, `key.pp`, `key.nis`.
fn assert_matches_information_form(x: &str, m: &Measurement, key: &str) {
    let p = Matrix6::from_row_slice(&get("p"));
    let got = update(&state(&get(x)), &p, m).expect("taken");
    let (xp, pp) = (get(&format!("{key}.xp")), Matrix6::from_row_slice(&get(&format!("{key}.pp"))));
    // 1e-12 of the prior sigma (2e3): 2e-9, above the rounding of a coordinate of 4.2e6 to 9.3e6 m (4.7e-10 to 9.3e-10 m).
    for (i, (g, w)) in got.state.to_vector().iter().zip(&xp).enumerate() {
        assert!((g - w).abs() <= 1e-12 * p[(i, i)].sqrt(), "{key} state {i}: {g} against {w}");
    }
    // 1e-12 of sqrt(P_ii P_jj): Joseph form rounding is a few 1e-16 of the 4e6 prior, 1e-12 of 100 m^2 for the positions.
    let q = got.covariance.matrix();
    for (i, j) in (0..36).map(|k| (k / 6, k % 6)) {
        let scale = (pp[(i, i)] * pp[(j, j)]).sqrt();
        assert!((q[(i, j)] - pp[(i, j)]).abs() <= 1e-12 * scale, "{key} P ({i}, {j})");
    }
    assert_relative_eq!(got.nis, get(&format!("{key}.nis"))[0], max_relative = 1e-12);
}

#[test]
fn position_fix_matches_the_information_form() {
    let z = get("fix.z");
    assert_matches_information_form("fix.x", &fix([z[0], z[1], z[2]], 10.0), "fix");
}

#[test]
fn range_matches_the_information_form_with_the_adrs_three_step_h() {
    // The CSV's h and H are the ADR's three fixed-point steps in mpmath, what `range` is specified to compute.
    let m = Measurement::Range {
        station: Vector6::from_column_slice(&get("rng.station")),
        range: get("rng.z")[0],
        sigma: 5.0,
    };
    assert_matches_information_form("rng.x", &m, "rng");
}

/// Bisects the doubles from `taken` to `refused` (positive, so ordered by bits) for the last `x` that `f` takes:
/// the NIS taken there and the NIS of the next double, which is refused.
fn gate_edge(
    taken: f64,
    refused: f64,
    f: impl Fn(f64) -> Result<Update, UpdateError>,
) -> (f64, f64) {
    let (mut lo, mut hi) = (taken.to_bits(), refused.to_bits());
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        if f(f64::from_bits(mid)).is_ok() { lo = mid } else { hi = mid }
    }
    let nis = match f(f64::from_bits(hi)) {
        Err(UpdateError::Outlier { nis }) => nis,
        other => panic!("expected an outlier, got {other:?}"),
    };
    (f(f64::from_bits(lo)).expect("taken").nis, nis)
}

#[test]
fn fix_gate_is_14_156_to_the_ulp() {
    // S = diag(12) + 2^2 = 16 I exactly, L = 4 I: nis = (15 / 4)^2 + (e / 4)^2 with the first term 14.0625 exact. The
    // second grows by under 2e-17 per double of e, an eighth of an ulp of 14, so every double near the gate is reached
    // and the last taken is exactly 14.156, the first refused one ulp above. A gate of 14.156 +- one ulp moves the pair.
    let p = Matrix6::from_diagonal(&Vector6::new(12.0, 12.0, 12.0, 1.0, 1.0, 1.0));
    let prior = state(&[0.0, 0.0, 0.0, 0.0, 7500.0, 0.0]);
    let f = |e: f64| update(&prior, &p, &fix([15.0, e, 0.0], 2.0));
    assert_eq!(gate_edge(0.0, 4.0, f), (14.156, 14.156_f64.next_up()));
}

#[test]
fn range_gate_is_9_to_the_ulp_as_far_as_a_scalar_innovation_reaches() {
    // P = 1e-20 I makes S = 4 + 1.5e-20 = 4 exactly, so nis = (nu / 2)^2 with nu = fl(z - h) the double that
    // `update` forms; z = h - t with h = 7.3 m, z under 4 m, so nu reaches every double near 6 (nu = 6 gives 9 exactly).
    // Doubles of nu near 6 give nis 9 - 1 ulp, 9, 9 + 2 ulp. 9 + 1 ulp is unreachable: nu / sqrt(S) is a double near 3,
    // squares of those step 1.5 ulp, and no sigma (S moved by single ulps, scales 0.1 to 10) lands on it.
    // The last taken is exactly 9, the first refused is at most 2 ulp above; a gate of 9 - 1 ulp or 9 + 2 ulp moves it.
    let p = Matrix6::identity() * 1e-20;
    let station = Vector6::new(7.0e6, 0.0, 0.0, 0.0, 500.0, 0.0);
    let y = Vector6::new(7.0e6 + 5.0, 4.0, 3.5, 0.0, 7500.0, 0.0);
    let h = range(&y, &station).0;
    let f = |t: f64| {
        update(&state(y.as_slice()), &p, &Measurement::Range { station, range: h - t, sigma: 2.0 })
    };
    let (taken, refused) = gate_edge(5.0, 7.0, f);
    assert_eq!(taken, 9.0);
    assert!(refused > 9.0 && refused <= 9.0 + 16.0 * f64::EPSILON, "refused at {refused}");
}

#[test]
fn range_matches_converged_light_time_and_central_differences() {
    // h: 1e-3 m is the contract's bound (the ADR's a tau^2 / 2 < 2.1e-4 m); one fixed-point step short is 45 m, two 1.4e-3 m.
    // H: the neglected d tau / dx is 1.3e-5 to 2.3e-5 of each block in these geometries, under 1e-4 relative.
    for key in ["leo", "geo", "zenith", "horizon", "moving", "receding"] {
        let row = get(&format!("geo.{key}"));
        let (h, hh) =
            range(&Vector6::from_column_slice(&row[..6]), &Vector6::from_column_slice(&row[6..12]));
        assert!((h - row[12]).abs() <= 1e-3, "{key}: h {h} against {}", row[12]);
        let reference = Vector6::from_column_slice(&row[13..]);
        for block in [0, 3] {
            let (got, want) =
                (hh.fixed_columns::<3>(block).transpose(), reference.fixed_rows::<3>(block));
            assert!(
                (got - want).norm() <= 1e-4 * want.norm(),
                "{key} H block {block}: {got} against {want}"
            );
        }
    }
}

#[test]
fn posterior_covariance_is_symmetric_in_its_bits_for_strongly_correlated_prior() {
    // Compound symmetry, correlation 0.9 between every pair: positive definite, off-diagonals of 9e5.
    let p = Matrix6::from_fn(|i, j| if i == j { 1e6 } else { 9e5 });
    let u = update(&state(&get("fix.x")), &p, &fix([3.0e6, 2.5e6, -3.2e6], 10.0)).expect("taken");
    let q = u.covariance.matrix();
    assert!(q.iter().zip(q.transpose().iter()).all(|(a, b)| a.to_bits() == b.to_bits()));
}

/// Sigma zero or negative and an asymmetric `p` are preconditions of `update` (ADR 0045): untested.
#[test]
fn update_refuses_a_prior_that_is_not_positive_definite_where_measured_or_after() {
    // A negative position variance fails the Cholesky of S; a negative velocity variance survives a position fix to
    // the posterior, which `Covariance::new` refuses.
    let refused = Some(UpdateError::Covariance(CovarianceError::NotPositiveDefinite));
    for diagonal in [[-1e6, 1e6, 1e6, 1e6, 1e6, 1e6], [1e6, 1e6, 1e6, 1e6, 1e6, -1.0]] {
        let p = Matrix6::from_diagonal(&Vector6::from_column_slice(&diagonal));
        let r = update(&state(&get("fix.x")), &p, &fix([3.0e6, 2.5e6, -3.2e6], 10.0));
        assert_eq!(r.err(), refused, "{diagonal:?}");
    }
}

#[test]
fn update_refuses_a_sigma_that_is_not_finite_as_not_positive_definite() {
    let p = Matrix6::identity() * 1e6;
    for sigma in [f64::NAN, f64::INFINITY] {
        let r = update(&state(&get("fix.x")), &p, &fix([3.0e6, 2.5e6, -3.2e6], sigma));
        let refused = Some(UpdateError::Covariance(CovarianceError::NotPositiveDefinite));
        assert_eq!(r.err(), refused, "{sigma}");
    }
}

#[test]
fn update_refuses_a_measurement_that_is_not_finite_as_an_outlier_with_the_computed_nis() {
    // S is finite, so the gate must see the NIS: NaN for a NaN innovation, NaN or inf for an infinite one (which, by the
    // order of the substitutions in the Cholesky solve, meets 0 * inf). `NaN > gate` is false, so match on the variant.
    let p = Matrix6::identity() * 1e6;
    let station = Vector6::from_column_slice(&get("rng.station"));
    let range = |range| Measurement::Range { station, range, sigma: 5.0 };
    let cases = [
        ("fix nan", fix([f64::NAN, 2.5e6, -3.2e6], 10.0), "fix.x"),
        ("fix infinite", fix([3.0e6, 2.5e6, f64::INFINITY], 10.0), "fix.x"),
        ("range nan", range(f64::NAN), "rng.x"),
        ("range infinite", range(f64::INFINITY), "rng.x"),
    ];
    for (name, m, x) in cases {
        let r = update(&state(&get(x)), &p, &m);
        assert!(
            matches!(r, Err(UpdateError::Outlier { nis }) if !nis.is_finite()),
            "{name}: {r:?}"
        );
    }
}

#[test]
fn process_noise_is_the_white_acceleration_blocks_of_the_adr() {
    // q = 2 m^2/s^3, h = 3 s: q h^3 / 3 = 18, q h^2 / 2 = 9, q h = 6, all exact in binary.
    #[rustfmt::skip]
    let expected = Matrix6::from_row_slice(&[
        18., 0., 0., 9., 0., 0.,
        0., 18., 0., 0., 9., 0.,
        0., 0., 18., 0., 0., 9.,
        9., 0., 0., 6., 0., 0.,
        0., 9., 0., 0., 6., 0.,
        0., 0., 9., 0., 0., 6.,
    ]);
    assert_eq!(process_noise(2.0, 3.0), expected);
}

#[test]
fn process_noise_is_symmetric_in_its_bits() {
    let q = process_noise(1e-8, 30.0);
    assert!(q.iter().zip(q.transpose().iter()).all(|(a, b)| a.to_bits() == b.to_bits()));
}

#[test]
fn process_noise_is_zero_for_zero_density() {
    assert_eq!(process_noise(0.0, 3.0), Matrix6::zeros());
}

fn ephemeris() -> Ephemeris {
    let var = |name: &str| {
        env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
    };
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck))
        .expect("kernels load")
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn station_inertial_state_matches_sxform_and_adds_the_earth_for_a_sun_centred_frame() {
    // CSPICE `sxform` ITRF93 -> J2000 of [p; 0] (data/filter_station.py). Earth-centred: 1e-6 m is 4 times the 2.4e-7 m
    // that tests/earth.rs's 3.8e-14 rotation agreement makes of 6.4e6 m; 1e-9 m/s is 200 times the rate error
    // (7.7e-19 rad/s, 5e-12 m/s). Sun-centred: the position is 1.5e11 m, one ulp 3e-5 m, so 1e-4 m.
    let e = ephemeris();
    let csv = include_str!("data/filter_station.csv");
    for row in csv.lines().filter(|l| !l.starts_with('#')).skip(1) {
        let r: Vec<f64> = row.split(',').map(|v| v.parse().expect("number")).collect();
        let location =
            Geodetic { latitude: r[2].to_radians(), longitude: r[3].to_radians(), height: r[4] };
        let station = Station { location, mask: vec![(0.0, 0.0)], availability: None };
        // ET to the nanosecond: `Epoch::from_et_seconds` can land 60 ns off.
        let et = Epoch::from_et_duration(
            Duration::from_seconds(r[1].trunc()) + Duration::from_seconds(r[1].fract()),
        );
        let earth = r[0] > 100.0;
        let frame = FrameId { centre: if earth { 399 } else { 10 }, ..FrameId::EARTH_J2000 };
        let got = station.inertial(&e, frame, et).expect("covered");
        let (position, velocity) = (if earth { 1e-6 } else { 1e-4 }, 1e-9);
        let want = Vector6::from_column_slice(&r[5..]);
        assert!((got - want).fixed_rows::<3>(0).amax() <= position, "{row}: {got:?}");
        assert!((got - want).fixed_rows::<3>(3).amax() <= velocity, "{row}: {got:?}");
    }
}
