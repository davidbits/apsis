//! Monte Carlo campaigns: per-branch outcomes and their statistics (ADR 0039).

use nalgebra::Matrix6;

/// One branch: the sampled inputs and the recorded outputs, in the campaign's column order.
#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    /// The values drawn for this branch, one per input column.
    pub inputs: Vec<f64>,
    /// Per spacecraft i, outputs 7i..7i+6 are its end state (m, m/s) and 7i+6 its propellant (kg);
    /// after them, one first-event time (s after the fork) per event column, NaN if none.
    pub outputs: Vec<f64>,
}

/// Probabilities of `Statistics::quantiles`.
pub const QUANTILES: [f64; 9] = [0.0, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99, 1.0];

/// Statistics of one output column over its v values that are not NaN, of n branches.
#[derive(Clone, Debug, PartialEq)]
pub struct Statistics {
    /// v, the number of branches whose value is not NaN.
    pub valid: u64,
    /// `x_0 + sum(x_k - x_0) / v` in branch order, `x_0` the first valid value; NaN if v = 0.
    pub mean: f64,
    /// Sample standard deviation about the mean over v - 1; NaN if v < 2.
    pub sd: f64,
    /// Hyndman-Fan type 7 quantiles at `QUANTILES` on a `total_cmp` sort; NaN if v = 0.
    pub quantiles: [f64; 9],
    /// v / n and its Wilson 95 % interval, low then high (z = 1.959963985).
    pub fraction: [f64; 3],
    /// Pearson r with each input column over the valid branches; NaN if v < 2 or either is constant.
    pub correlation: Vec<f64>,
}

/// Statistics of a campaign.
#[derive(Clone, Debug, PartialEq)]
pub struct Summary {
    /// One per output column, in order.
    pub columns: Vec<Statistics>,
    /// Sample covariance (over n - 1) of each spacecraft's end state, `[i]` for `SpacecraftId(i)`.
    pub covariance: Vec<Matrix6<f64>>,
}

/// z of the Wilson 95 % interval.
const Z: f64 = 1.959963985;

/// Shifted mean of the slice, NaN if empty.
#[allow(clippy::cast_precision_loss)]
fn mean(x: &[f64]) -> f64 {
    x.first().map_or(f64::NAN, |x0| x0 + x.iter().fold(0.0, |s, v| s + (v - x0)) / x.len() as f64)
}

/// Sum of (a - mean a)(b - mean b).
fn cross(a: &[f64], b: &[f64]) -> f64 {
    let (ma, mb) = (mean(a), mean(b));
    a.iter().zip(b).map(|(a, b)| (a - ma) * (b - mb)).sum()
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)] // h is in [0, v - 1]
fn statistics(x: &[f64], inputs: &[Vec<f64>], n: usize) -> Statistics {
    let valid =
        |i: usize| (0..n).filter(|&k| !x[k].is_nan()).map(|k| inputs[k][i]).collect::<Vec<_>>();
    let mut y: Vec<f64> = x.iter().copied().filter(|v| !v.is_nan()).collect();
    let (v, nf) = (y.len() as f64, n as f64);
    let correlation = (0..inputs.first().map_or(0, Vec::len))
        .map(|i| {
            let u = valid(i);
            let (sxx, syy) = (cross(&u, &u), cross(&y, &y));
            if v < 2.0 || sxx == 0.0 || syy == 0.0 {
                f64::NAN
            } else {
                cross(&u, &y) / (sxx * syy).sqrt()
            }
        })
        .collect();
    let mean = mean(&y);
    let sd = if v < 2.0 { f64::NAN } else { (cross(&y, &y) / (v - 1.0)).sqrt() };
    y.sort_by(f64::total_cmp);
    let quantiles = QUANTILES.map(|p| {
        let h = (v - 1.0) * p;
        let (lo, hi) =
            (h.floor() as usize, (h.floor() as usize + 1).min(y.len().saturating_sub(1)));
        y.get(lo).map_or(f64::NAN, |l| l + (h - h.floor()) * (y[hi] - l))
    });
    let (p, z2) = (v / nf, Z * Z);
    let half = Z * (p * (1.0 - p) / nf + z2 / (4.0 * nf * nf)).sqrt();
    let wilson = |s: f64| (p + z2 / (2.0 * nf) + s * half) / (1.0 + z2 / nf);
    Statistics {
        valid: y.len() as u64,
        mean,
        sd,
        quantiles,
        fraction: [p, wilson(-1.0), wilson(1.0)],
        correlation,
    }
}

/// The statistics of `outcomes` (one per branch, in branch order) for `spacecraft` spacecraft.
#[must_use]
#[allow(clippy::cast_precision_loss)]
pub fn summarize(outcomes: &[Outcome], spacecraft: usize) -> Summary {
    let n = outcomes.len();
    let inputs: Vec<Vec<f64>> = outcomes.iter().map(|o| o.inputs.clone()).collect();
    let column = |c: usize| outcomes.iter().map(|o| o.outputs[c]).collect::<Vec<_>>();
    let columns = (0..outcomes.first().map_or(0, |o| o.outputs.len()))
        .map(|c| statistics(&column(c), &inputs, n))
        .collect();
    let covariance = (0..spacecraft)
        .map(|s| {
            let state: Vec<_> = (0..6).map(|i| column(7 * s + i)).collect();
            Matrix6::from_fn(|i, j| cross(&state[i], &state[j]) / (n as f64 - 1.0))
        })
        .collect();
    Summary { columns, covariance }
}
