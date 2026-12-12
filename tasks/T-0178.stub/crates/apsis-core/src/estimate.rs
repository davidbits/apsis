//! Estimated state: a Cartesian state with its covariance and provenance (ADR 0036).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::state::CartesianState;
use hifitime::Epoch;
use nalgebra::Matrix6;
use serde::{Deserialize, Serialize};

/// A symmetric positive-definite 6 x 6 covariance of [r; v], SI units, in the state's frame: the
/// upper triangle by rows. Deserialising goes through `new`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Matrix6<f64>", into = "Matrix6<f64>")]
pub struct Covariance([f64; 21]);

/// Why a matrix is not a covariance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum CovarianceError {
    /// Some p[(i, j)] differs from p[(j, i)] in its bits, or is not finite.
    #[error("the covariance is not symmetric")]
    NotSymmetric,
    /// The Cholesky factorisation fails.
    #[error("the covariance is not positive definite")]
    NotPositiveDefinite,
}

impl Covariance {
    /// Checks `p`: symmetric bit for bit, then positive definite by Cholesky.
    pub fn new(p: &Matrix6<f64>) -> Result<Self, CovarianceError> {
        unimplemented!()
    }

    /// The full symmetric matrix.
    pub fn matrix(&self) -> Matrix6<f64> {
        unimplemented!()
    }

    /// The upper triangle of (phi P) phi^T: the covariance carried by the transition matrix `phi`.
    pub fn propagate(&self, phi: &Matrix6<f64>) -> Self {
        unimplemented!()
    }
}

impl TryFrom<Matrix6<f64>> for Covariance {
    type Error = CovarianceError;
    fn try_from(p: Matrix6<f64>) -> Result<Self, CovarianceError> {
        Self::new(&p)
    }
}

impl From<Covariance> for Matrix6<f64> {
    fn from(c: Covariance) -> Self {
        c.matrix()
    }
}

/// Where an estimate comes from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Provenance {
    /// Supplied from outside.
    Given,
    /// Propagated without process noise from the estimate given at `from`.
    Predicted {
        /// Epoch of the first `Given` estimate.
        from: Epoch,
    },
}

/// A state with its uncertainty.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct EstimatedState {
    /// The state; its epoch and frame are the estimate's.
    pub state: CartesianState,
    /// Covariance of [r; v] in the state's frame.
    pub covariance: Covariance,
    /// Where the estimate comes from.
    pub provenance: Provenance,
}

impl EstimatedState {
    /// The estimate at `to`, reached from this one by the transition matrix `phi`: covariance
    /// propagated, provenance `Predicted` from this estimate's `Given` epoch.
    pub fn predict(&self, to: CartesianState, phi: &Matrix6<f64>) -> Self {
        unimplemented!()
    }
}
