//! Campaign statistics (ADR 0039) against numpy and 40-digit mpmath (`data/summary_reference.py`).

use approx::{assert_abs_diff_eq, assert_relative_eq};
use apsis_sim::campaign::{Outcome, Statistics, Summary, summarize};

/// 1e-13: the ADR's bound; float64 two-pass sums on the fixture measure 2e-16 against the reference.
const TOL: f64 = 1e-13;
/// z of the Wilson interval, ADR 0039.
const Z: f64 = 1.959963985;
const INPUTS: usize = 3;

fn numbers(line: &str) -> Vec<f64> {
    line.split(',').map(|v| v.parse().expect("number")).collect()
}

fn outcomes() -> Vec<Outcome> {
    let csv = include_str!("data/summary_outcomes.csv");
    let rows = csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(numbers);
    rows.map(|r| Outcome { inputs: r[..INPUTS].to_vec(), outputs: r[INPUTS..].to_vec() }).collect()
}

/// The expected file: per output column (valid, mean, sd, quantiles, fraction, r), and the covariances `[s][i][j]`.
fn expected() -> (Vec<Vec<f64>>, Vec<Vec<Vec<f64>>>) {
    let (mut columns, mut cov) = (vec![], vec![vec![vec![0.0; 6]; 6]; 2]);
    let lines = include_str!("data/summary_expected.csv").lines().filter(|l| !l.starts_with('#'));
    for fields in lines.map(|l| l.split(',').collect::<Vec<_>>()) {
        let at = |i: usize| fields[i].parse::<usize>().expect("index");
        match (fields.len(), fields[1].parse::<usize>()) {
            (20, Ok(_)) => columns.push(numbers(&fields[2..].join(","))),
            (5, Ok(s)) => cov[s][at(2)][at(3)] = fields[4].parse().expect("number"),
            _ => {}
        }
    }
    (columns, cov)
}

/// NaN where the reference has none, else within `rel` relative and `abs` absolute.
fn same(got: f64, want: f64, rel: f64, abs: f64) {
    if want.is_nan() {
        assert!(got.is_nan(), "{got} for NaN");
    } else {
        assert_relative_eq!(got, want, max_relative = rel, epsilon = abs);
    }
}

/// n outcomes whose propellant (output 6 of spacecraft 0) is `values` and whose inputs are k and a constant 2.
fn one_column(values: &[f64]) -> Statistics {
    let outcome = |(k, &v): (usize, &f64)| Outcome {
        inputs: vec![k as f64, 2.0],
        outputs: [[0.0; 6].as_slice(), &[v]].concat(),
    };
    summarize(&values.iter().enumerate().map(outcome).collect::<Vec<_>>(), 1).columns.remove(6)
}

#[test]
fn every_statistic_matches_numpy_and_mpmath_to_1e_13() {
    let (columns, cov) = expected();
    let summary = summarize(&outcomes(), 2);
    assert_eq!(summary.columns.len(), columns.len());
    for (got, want) in summary.columns.iter().zip(&columns) {
        assert_eq!(got.valid as f64, want[0]);
        same(got.mean, want[1], TOL, 0.0);
        same(got.sd, want[2], TOL, 0.0);
        for (g, w) in got.quantiles.iter().zip(&want[3..12]) {
            same(*g, *w, TOL, 0.0);
        }
        for (g, w) in got.fraction.iter().zip(&want[12..15]) {
            same(*g, *w, 0.0, TOL);
        }
        for (g, w) in got.correlation.iter().zip(&want[15..]) {
            same(*g, *w, 0.0, TOL);
        }
    }
    for (s, rows) in cov.iter().enumerate() {
        for (i, row) in rows.iter().enumerate() {
            for (j, want) in row.iter().enumerate() {
                same(summary.covariance[s][(i, j)], *want, TOL, 0.0);
            }
        }
    }
}

#[test]
fn type_7_quantiles_match_the_hand_case_and_the_ends_are_exact() {
    // Sorted 1 4 7 9 16 (the NaN is dropped), v = 5, h = 4 p: p = 0.01 gives h = 0.04, 1 + 0.04 3; 0.05: h = 0.2, 1 + 0.2 3;
    // 0.25: h = 1, 4; 0.5: h = 2, 7; 0.75: h = 3, 9; 0.95: h = 3.8, 9 + 0.8 7; 0.99: h = 3.96, 9 + 0.96 7.
    let stats = one_column(&[7.0, 1.0, f64::NAN, 4.0, 16.0, 9.0]);
    assert_eq!(stats.valid, 5);
    let want = [1.0, 1.12, 1.6, 4.0, 7.0, 9.0, 14.6, 15.72, 16.0];
    for (got, want) in stats.quantiles.iter().zip(want) {
        assert_relative_eq!(*got, want, max_relative = TOL);
    }
    assert_eq!((stats.quantiles[0], stats.quantiles[8]), (1.0, 16.0));
}

#[test]
fn all_nan_column_has_no_statistics_and_a_wilson_bound_for_zero_of_n() {
    let stats = &summarize(&outcomes(), 2).columns[15];
    assert_eq!(stats.valid, 0);
    assert!(
        [stats.mean, stats.sd]
            .iter()
            .chain(&stats.quantiles)
            .chain(&stats.correlation)
            .all(|v| v.is_nan())
    );
    // p = 0 in the ADR's formula: low = (z^2/2n - z^2/2n) / (1 + z^2/n) = 0, high = (z^2/n) / (1 + z^2/n) = z^2 / (n + z^2).
    assert_eq!(stats.fraction[0], 0.0);
    assert_abs_diff_eq!(stats.fraction[1], 0.0, epsilon = TOL);
    assert_abs_diff_eq!(stats.fraction[2], Z * Z / (1000.0 + Z * Z), epsilon = TOL);
}

#[test]
fn one_valid_value_has_its_mean_and_no_sd_and_a_constant_has_zero_sd_and_no_r() {
    let one = one_column(&[f64::NAN, 42.5, f64::NAN]);
    assert_eq!((one.valid, one.mean), (1, 42.5));
    assert!(one.sd.is_nan() && one.correlation.iter().all(|r| r.is_nan()));
    let constant = one_column(&[5.5; 4]);
    assert_eq!((constant.mean, constant.sd), (5.5, 0.0));
    assert!(constant.correlation[0].is_nan());
}

#[test]
fn correlation_of_a_rising_column_matches_the_hand_value_and_a_constant_input_gives_nan() {
    // x = k = 0..3 against y = 1, 2, 4, 8: sxy = 11.5, sxx = 5, syy = 28.75; the second input is constant.
    let rising = one_column(&[1.0, 2.0, 4.0, 8.0]);
    assert_abs_diff_eq!(rising.correlation[0], 11.5 / (5.0_f64 * 28.75).sqrt(), epsilon = TOL);
    assert!(rising.correlation[1].is_nan());
}

#[test]
fn mean_is_summed_in_branch_order() {
    let all = outcomes();
    let mean = |c: usize| {
        let x: Vec<f64> = all.iter().map(|o| o.outputs[c]).filter(|v| !v.is_nan()).collect();
        x[0] + x.iter().fold(0.0, |s, v| s + (v - x[0])) / x.len() as f64
    };
    let forward = summarize(&all, 2);
    let reversed = summarize(&all.iter().rev().cloned().collect::<Vec<_>>(), 2);
    for (c, stats) in forward.columns.iter().enumerate().take(15) {
        assert_eq!(stats.mean.to_bits(), mean(c).to_bits(), "column {c}");
    }
    // The event column's terms make its sum depend on the order.
    assert!(
        (0..15).any(|c| forward.columns[c].mean.to_bits() != reversed.columns[c].mean.to_bits())
    );
}

#[test]
fn shapes_follow_the_outcomes_and_an_empty_slice_gives_an_empty_summary() {
    let summary = summarize(&outcomes(), 2);
    assert_eq!((summary.columns.len(), summary.covariance.len()), (16, 2));
    assert!(summary.columns.iter().all(|c| c.correlation.len() == INPUTS));
    assert_eq!(summarize(&[], 0), Summary { columns: vec![], covariance: vec![] });
}
