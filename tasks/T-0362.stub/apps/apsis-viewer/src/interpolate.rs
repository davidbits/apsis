//! The world between two samples, for display only (ADR 0057).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use apsis_core::subsystem::SubsystemState;
use apsis_sim::{run::Plan, world::WorldState};
use hifitime::Epoch;
use nalgebra::{Matrix6, UnitQuaternion, Vector3};

/// One spacecraft as drawn at the cursor: no epoch and no frame, so it cannot become an input to the engine.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawn {
    /// Position, m, in the frame of the spacecraft's orbit.
    pub position: Vector3<f64>,
    /// Velocity, m/s.
    pub velocity: Vector3<f64>,
    /// Body to frame; `None` without mass properties.
    pub attitude: Option<UnitQuaternion<f64>>,
    /// Covariance of position and velocity; `None` when the spacecraft carries none.
    pub covariance: Option<Matrix6<f64>>,
    /// Propellant mass, kg.
    pub propellant: f64,
    /// Mode and levels; `None` without subsystems.
    pub subsystems: Option<SubsystemState>,
}

/// Every spacecraft of the plan at `at`, in id order: `plan.world` is sample 0 at the plan's start and `samples[k]`
/// is at the start plus `(k + 1) * plan.output`; `at` is clamped to the span they cover.
#[must_use]
pub fn world_at(plan: &Plan, samples: &[WorldState], at: Epoch) -> Vec<Drawn> {
    unimplemented!()
}
