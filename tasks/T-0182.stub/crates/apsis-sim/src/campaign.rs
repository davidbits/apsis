//! Monte Carlo campaigns: per-branch outcomes and their statistics (ADR 0039).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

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
    /// x_0 + sum(x_k - x_0) / v in branch order, x_0 the first valid value; NaN if v = 0.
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

/// The statistics of `outcomes` (one per branch, in branch order) for `spacecraft` spacecraft.
pub fn summarize(outcomes: &[Outcome], spacecraft: usize) -> Summary {
    unimplemented!()
}
