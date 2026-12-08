//! Stub of the impulsive maneuver API: the signatures T-0019 implements and T-0018 tests.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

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
    unimplemented!()
}

impl ImpulsiveManeuver {
    /// The state just after the burn: same epoch, frame and position, velocity plus the delta-v.
    pub fn apply(&self, state: &CartesianState) -> Result<CartesianState, ManeuverError> {
        unimplemented!()
    }
}
