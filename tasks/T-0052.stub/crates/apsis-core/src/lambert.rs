//! Lambert targeting by Izzo's method (ADR 0014).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use std::num::NonZeroU32;

/// Sense of the transfer's angular momentum about the frame's +z axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Motion {
    /// Angular momentum with a non-negative z component.
    Prograde,
    /// Angular momentum with a negative z component.
    Retrograde,
}

/// Complete revolutions before arrival, and the branch when there are any.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Revolutions {
    /// Less than one revolution; the only choice for parabolic and hyperbolic transfers.
    Zero,
    /// That many revolutions on the higher-energy branch (larger departure speed).
    LongPeriod(NonZeroU32),
    /// That many revolutions on the lower-energy branch.
    ShortPeriod(NonZeroU32),
}

/// Velocities of the transfer orbit, m/s in the frame of the positions.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Transfer {
    /// Velocity at `r1`.
    pub v1: Vector3<f64>,
    /// Velocity at `r2`.
    pub v2: Vector3<f64>,
}

/// Why no transfer was found.
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum LambertError {
    /// The time of flight, s, is not positive, or is NaN.
    #[error("time of flight {0} s is not positive")]
    NonPositiveTime(f64),
    /// The positions are parallel, antiparallel, zero or NaN, so the plane is undefined.
    #[error("positions are collinear")]
    Collinear,
    /// The time of flight is below the least for the requested revolutions.
    #[error("time of flight below the minimum {minimum} s for the requested revolutions")]
    BelowMinimumTime {
        /// Least time of flight for that revolution count, s.
        minimum: f64,
    },
    /// The iteration did not converge.
    #[error("no convergence")]
    NoConvergence,
}

/// Velocities at `r1` and `r2`, m, of the orbit about a point mass `mu`, m^3/s^2, at the origin that joins
/// them in `tof` seconds.
pub fn solve(
    r1: Vector3<f64>,
    r2: Vector3<f64>,
    tof: f64,
    mu: f64,
    motion: Motion,
    revolutions: Revolutions,
) -> Result<Transfer, LambertError> {
    unimplemented!()
}
