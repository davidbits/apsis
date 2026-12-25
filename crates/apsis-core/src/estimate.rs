//! Estimated state: a Cartesian state with its covariance and provenance (ADR 0036).

use crate::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Cholesky, Matrix6};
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

/// (row, column) of each stored entry: the upper triangle by rows.
fn upper() -> impl Iterator<Item = (usize, usize)> {
    (0..6).flat_map(|i| (i..6).map(move |j| (i, j)))
}

impl Covariance {
    /// Checks `p`: symmetric bit for bit, then positive definite by Cholesky.
    pub fn new(p: &Matrix6<f64>) -> Result<Self, CovarianceError> {
        if !upper()
            .all(|(i, j)| p[(i, j)].is_finite() && p[(i, j)].to_bits() == p[(j, i)].to_bits())
        {
            return Err(CovarianceError::NotSymmetric);
        }
        Cholesky::new(*p).ok_or(CovarianceError::NotPositiveDefinite)?;
        Ok(Self::pack(p))
    }

    /// The upper triangle of `p`, unchecked: for a propagated covariance, which rounding may have made
    /// indefinite so that [`Covariance::new`] would refuse it.
    #[must_use]
    pub fn pack(p: &Matrix6<f64>) -> Self {
        Self(std::array::from_fn(|k| p[upper().nth(k).unwrap_or_default()]))
    }

    /// The full symmetric matrix.
    #[must_use]
    pub fn matrix(&self) -> Matrix6<f64> {
        let mut p = Matrix6::zeros();
        for ((i, j), &x) in upper().zip(&self.0) {
            p[(i, j)] = x;
            p[(j, i)] = x;
        }
        p
    }

    /// The upper triangle of (phi P) phi^T: the covariance carried by the transition matrix `phi`.
    #[must_use]
    pub fn propagate(&self, phi: &Matrix6<f64>) -> Self {
        Self::pack(&((phi * self.matrix()) * phi.transpose()))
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
    #[must_use]
    pub fn predict(&self, to: CartesianState, phi: &Matrix6<f64>) -> Self {
        let from = match self.provenance {
            Provenance::Given => self.state.epoch,
            Provenance::Predicted { from } => from,
        };
        Self {
            state: to,
            covariance: self.covariance.propagate(phi),
            provenance: Provenance::Predicted { from },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversion_gives_the_full_matrix() {
        let p = Matrix6::from_diagonal_element(2.0);
        assert_eq!(Matrix6::from(Covariance::new(&p).unwrap()), p);
    }
}
