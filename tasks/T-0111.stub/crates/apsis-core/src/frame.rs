//! Reference frames and geodetic coordinates (ADR 0023, 0026).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

/// A reference frame as a pair of NAIF ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct FrameId {
    /// NAIF id of the frame origin.
    pub centre: i32,
    /// NAIF id of the frame orientation.
    pub orientation: i32,
}

impl FrameId {
    /// Earth-centred J2000.
    pub const EARTH_J2000: Self = Self { centre: 399, orientation: 1 };
    /// Earth-centred, Earth-fixed ITRF93, from the Earth orientation kernel.
    pub const EARTH_ITRF93: Self = Self { centre: 399, orientation: 3000 };
}

/// WGS 84 semi-major axis, m (NGA.STND.0036_1.0.0_WGS84).
pub const WGS84_RADIUS: f64 = 6_378_137.0;
/// WGS 84 inverse flattening.
pub const WGS84_INVERSE_FLATTENING: f64 = 298.257_223_563;

/// A position relative to the WGS 84 ellipsoid.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Geodetic {
    /// Geodetic latitude, rad.
    pub latitude: f64,
    /// Longitude east of Greenwich, rad, in (-pi, pi].
    pub longitude: f64,
    /// Height above the ellipsoid, m.
    pub height: f64,
}

/// Geodetic coordinates of a position from the Earth's centre in ITRF93 axes, m.
#[must_use]
pub fn geodetic(itrf93: &Vector3<f64>) -> Geodetic {
    unimplemented!()
}

impl Geodetic {
    /// The position from the Earth's centre in ITRF93 axes, m: the inverse of [`geodetic`].
    #[must_use]
    pub fn itrf93(&self) -> Vector3<f64> {
        unimplemented!()
    }
}
