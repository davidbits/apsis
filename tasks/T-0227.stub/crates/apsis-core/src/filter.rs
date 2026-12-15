//! Stub of `apsis_core::filter` for T-0226's tests (ADR 0045); T-0227 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::estimate::{Covariance, CovarianceError};
use crate::frame::FrameId;
use crate::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Matrix6, RowVector6, Vector3, Vector6};
use serde::{Deserialize, Serialize};

/// sigma: standard deviation, m, > 0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Measurement {
    /// A position fix in the observation's frame: r m, sigma per axis.
    Position { r: Vector3<f64>, sigma: f64 },
    /// A two-way range received at the epoch, m; station [s; w] m, m/s at reception.
    Range { station: Vector6<f64>, range: f64, sigma: f64 },
}

/// epoch: reception.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Observation {
    pub epoch: Epoch,
    pub frame: FrameId,
    pub measurement: Measurement,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Update {
    pub state: CartesianState,
    pub covariance: Covariance,
    pub nis: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum UpdateError {
    #[error("outlier: normalised innovation squared {nis}")]
    Outlier { nis: f64 },
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
}

/// (h m, H): the two-way range with light time of orbit `y` from `station`, and its partials.
pub fn range(y: &Vector6<f64>, station: &Vector6<f64>) -> (f64, RowVector6<f64>) {
    unimplemented!()
}

/// Q(h), SI: white acceleration of density `q` m^2/s^3 over `h` s of free motion.
pub fn process_noise(q: f64, h: f64) -> Matrix6<f64> {
    unimplemented!()
}

/// The EKF update of `prior` with covariance `p` by `m`.
pub fn update(prior: &CartesianState, p: &Matrix6<f64>, m: &Measurement) -> Result<Update, UpdateError> {
    unimplemented!()
}
