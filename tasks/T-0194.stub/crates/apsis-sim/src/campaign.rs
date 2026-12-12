//! Monte Carlo campaigns: per-branch outcomes and their statistics (ADR 0039).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use nalgebra::Matrix6;
use crate::branch::{Branch, BranchError};
use crate::run::{Run, RunError};
use crate::schedule::Schedule;
use crate::world::{SpacecraftId, World};
use apsis_core::estimate::Covariance;
use serde::{Deserialize, Serialize};

/// A quantity of a spacecraft scaled by a log-normal factor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Scale {
    /// Drag coefficient.
    Cd,
    /// Radiation pressure coefficient.
    Cr,
    /// Dry mass.
    DryMass,
    /// Propellant mass at the fork.
    Propellant,
}

/// One sampled input (ADR 0039). An event index is the global index in the nominal `Schedule::events()`.
/// Each `f64` is a sigma, finite and positive.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Variation {
    /// The state at the fork plus L z, L the covariance's Cholesky factor (m, m/s): 6 normals, 6 inputs.
    State(SpacecraftId, Covariance),
    /// The quantity times exp(sigma z): 1 normal, 1 input (the factor).
    Scale(SpacecraftId, Scale, f64),
    /// A maneuver's delta-v or a burn's thrust, its magnitude times exp(sigma z): 1 normal, 1 input.
    Magnitude(usize, f64),
    /// Its direction turned by sigma z about two axes, rad: 2 normals, 2 inputs (a and b).
    Pointing(usize, f64),
    /// A burn's start plus sigma z, s, to the nanosecond: 1 normal, 1 input.
    Start(usize, f64),
}

/// A Monte Carlo campaign: branch k draws its variations, in order, from `Draws::branch(seed, k)`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Campaign {
    /// The campaign seed.
    pub seed: u64,
    /// The sampled inputs, in draw order.
    pub variations: Vec<Variation>,
}

/// Why a campaign stopped: the first failing branch k and its failure.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum CampaignError {
    /// A sampled change was refused.
    #[error("branch {0}: {1}")]
    Branch(u64, BranchError),
    /// The branch's run failed.
    #[error("branch {0}: {1}")]
    Run(u64, RunError),
    /// An output is not finite.
    #[error("branch {0}: an output is not finite")]
    NotFinite(u64),
}

impl Campaign {
    /// Draws branch `k`'s inputs, all of them and in order, then applies them to `b`, forked at `at` from
    /// the run of the nominal schedule `s`: `displace`, `configure`, `cancel` and `schedule`. Returns the
    /// inputs, one column per drawn value.
    pub fn apply(&self, k: u64, s: &Schedule, at: &World, b: &mut Branch<'_>) -> Result<Vec<f64>, BranchError> {
        unimplemented!()
    }
}

/// Drains `run` and returns its outputs: per spacecraft the end state (m, m/s) and propellant (kg), then
/// for each of `events` (a spacecraft and a detector id) the first such event in s after the run's
/// first sample, NaN if none.
pub fn record(run: Run<'_>, events: &[(SpacecraftId, u32)]) -> Result<Vec<f64>, RunError> {
    unimplemented!()
}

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
fn statistics(x: &[f64], outcomes: &[Outcome]) -> Statistics {
    let valid = |i: usize| {
        (0..x.len()).filter(|&k| !x[k].is_nan()).map(|k| outcomes[k].inputs[i]).collect::<Vec<_>>()
    };
    let mut y: Vec<f64> = x.iter().copied().filter(|v| !v.is_nan()).collect();
    let (v, nf) = (y.len() as f64, x.len() as f64);
    let correlation = (0..outcomes.first().map_or(0, |o| o.inputs.len()))
        .map(|i| {
            let u = valid(i);
            cross(&u, &y) / (cross(&u, &u) * cross(&y, &y)).sqrt()
        })
        .collect();
    let mean = mean(&y);
    let sd = if y.is_empty() { f64::NAN } else { (cross(&y, &y) / (v - 1.0)).sqrt() };
    y.sort_by(f64::total_cmp);
    let quantiles = QUANTILES.map(|p| {
        let h = (v - 1.0) * p;
        let lo = h.floor();
        y.get(lo as usize)
            .map_or(f64::NAN, |l| l + (h - lo) * (y[(lo as usize + 1).min(y.len() - 1)] - l))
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
    let column = |c: usize| outcomes.iter().map(|o| o.outputs[c]).collect::<Vec<_>>();
    let columns = (0..outcomes.first().map_or(0, |o| o.outputs.len()))
        .map(|c| statistics(&column(c), outcomes))
        .collect();
    let covariance = (0..spacecraft)
        .map(|s| {
            let state: Vec<_> = (0..6).map(|i| column(7 * s + i)).collect();
            Matrix6::from_fn(|i, j| cross(&state[i], &state[j]) / (n as f64 - 1.0))
        })
        .collect();
    Summary { columns, covariance }
}
