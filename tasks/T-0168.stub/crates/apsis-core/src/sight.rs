//! Line of sight between two spacecraft past a body grown by a margin (ADR 0033).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::state::CartesianState;
use nalgebra::Vector3;
use std::sync::Arc;

/// Whether the segment between two spacecraft clears a body's ellipsoid, each semi-axis grown by a margin.
pub struct LineOfSight {
    ephemeris: Arc<Ephemeris>,
    body: i32,
    axes: Option<i32>,
    scale: Vector3<f64>,
}

impl LineOfSight {
    /// Line of sight past NAIF `body` with its `RADII` each grown by `margin`, m. `NoRadius` without `RADII`;
    /// `NoAxes` for unequal radii on a body other than the Earth.
    pub fn new(ephemeris: Arc<Ephemeris>, body: i32, margin: f64) -> Result<Self, EphemerisError> {
        unimplemented!()
    }

    /// Dimensionless: negative exactly when the segment from `a` to `b`, both at one epoch, meets the grown
    /// ellipsoid; NaN if a lookup fails. Equal positions give the point's own value, finite.
    pub fn value(&self, a: &CartesianState, b: &CartesianState) -> f64 {
        unimplemented!()
    }

    /// The longest interval, s, searched for one sign change.
    pub fn max_check(&self) -> f64 {
        60.0
    }
}
