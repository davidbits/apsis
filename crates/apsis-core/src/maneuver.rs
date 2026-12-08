//! Impulsive maneuver: an instantaneous velocity change, in inertial or RTN axes.

use crate::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};
use serde::{Deserialize, Serialize};

/// The axes a delta-v is expressed in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axes {
    /// The axes of the state's frame.
    Inertial,
    /// Radial (along r), transverse (N x R, along-track on a circular orbit), normal (along r x v).
    Rtn,
}

/// A constant thrust over a whole segment.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thrust {
    /// Thrust force, N, in `axes`.
    pub force: Vector3<f64>,
    /// Specific impulse, s.
    pub isp: f64,
    /// The axes of `force`.
    pub axes: Axes,
}

/// An instantaneous change of velocity at one epoch. Mass is not modelled yet.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImpulsiveManeuver {
    /// When the burn happens; `apply` accepts only a state at exactly this epoch.
    pub epoch: Epoch,
    /// Velocity change, m/s, in `axes`.
    pub delta_v: Vector3<f64>,
    /// The axes of `delta_v`.
    pub axes: Axes,
}

/// Why a maneuver cannot be applied.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum ManeuverError {
    /// The state is not at the maneuver epoch.
    #[error("the state is not at the maneuver epoch")]
    EpochMismatch,
    /// r x v is zero, so the RTN axes are undefined.
    #[error("the RTN axes are undefined on a rectilinear orbit")]
    DegenerateOrbit,
}

/// The rotation whose columns are the R, T and N unit vectors of `state`, in the state's frame.
pub fn rtn_to_inertial(state: &CartesianState) -> Result<Matrix3<f64>, ManeuverError> {
    let h = state.position.cross(&state.velocity);
    if h == Vector3::zeros() {
        return Err(ManeuverError::DegenerateOrbit);
    }
    let r = state.position.normalize();
    let n = h.normalize();
    Ok(Matrix3::from_columns(&[r, n.cross(&r), n]))
}

impl ImpulsiveManeuver {
    /// The state just after the burn: same epoch, frame and position, velocity plus the delta-v.
    pub fn apply(&self, state: &CartesianState) -> Result<CartesianState, ManeuverError> {
        if state.epoch != self.epoch {
            return Err(ManeuverError::EpochMismatch);
        }
        let delta_v = match self.axes {
            Axes::Inertial => self.delta_v,
            Axes::Rtn => rtn_to_inertial(state)? * self.delta_v,
        };
        Ok(CartesianState { velocity: state.velocity + delta_v, ..*state })
    }
}
