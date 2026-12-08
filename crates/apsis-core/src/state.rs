//! Cartesian state vectors.

use crate::frame::FrameId;
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};

/// Position and velocity of a body in a named frame at an epoch.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CartesianState {
    /// Epoch of the state.
    pub epoch: Epoch,
    /// Frame the vectors are expressed in.
    pub frame: FrameId,
    /// Position, m.
    pub position: Vector3<f64>,
    /// Velocity, m/s.
    pub velocity: Vector3<f64>,
}

impl CartesianState {
    /// Stacked `[position; velocity]`, m and m/s.
    #[must_use]
    pub fn to_vector(&self) -> Vector6<f64> {
        Vector6::new(
            self.position.x,
            self.position.y,
            self.position.z,
            self.velocity.x,
            self.velocity.y,
            self.velocity.z,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn to_vector_stacks_position_then_velocity() {
        let state = CartesianState {
            epoch: Epoch::from_et_seconds(0.0),
            frame: FrameId::EARTH_J2000,
            position: Vector3::new(1.0, 2.0, 3.0),
            velocity: Vector3::new(4.0, 5.0, 6.0),
        };
        assert_eq!(state.to_vector(), Vector6::new(1.0, 2.0, 3.0, 4.0, 5.0, 6.0));
    }
}
