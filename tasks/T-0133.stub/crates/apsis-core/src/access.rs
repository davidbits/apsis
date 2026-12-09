//! Ground stations and when a spacecraft is visible from one (ADR 0026, 0030).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::propagator::EventFunction;
use crate::{ephemeris::Ephemeris, force::Segment, frame::FrameId, frame::Geodetic};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use serde::Serialize;
use std::ops::Range;
use std::sync::Arc;

/// A point on the Earth that sees spacecraft above its mask, while it is available.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Station {
    /// Where the station is on WGS 84.
    pub location: Geodetic,
    /// The mask: (azimuth, smallest geometric elevation at which a spacecraft is visible) points, rad,
    /// azimuth from north clockwise towards east, strictly increasing in [0, 2 pi), elevation in
    /// (-pi/2, pi/2); linear in azimuth between points and wrapping at 2 pi. One point is a uniform mask.
    /// No refraction: a refracted mask is a lower geometric one.
    pub mask: Vec<(f64, f64)>,
    /// When the station can be used: windows `start..end`, in order and apart. `None`: always; empty:
    /// never.
    pub availability: Option<Vec<Range<Epoch>>>,
}

impl Station {
    /// The mask at `azimuth`, rad in [0, 2 pi): the smallest visible elevation, rad. NaN for an empty
    /// mask.
    #[must_use]
    pub fn min_elevation(&self, azimuth: f64) -> f64 {
        unimplemented!()
    }
}

/// Event function positive during a contact: the smaller of m, the geometric elevation above the plane
/// normal to the ellipsoid at the station minus the mask at the spacecraft's azimuth, rad, with no light
/// time, and w, the seconds to the nearest edge of an availability window, positive inside one (absent
/// without windows, -inf with none). Rising is acquisition. NaN, so no event, when the Earth orientation
/// is not available.
pub struct Access {
    ephemeris: Arc<Ephemeris>,
    station: Station,
}

impl Access {
    /// For `station`, with the Earth's orientation and position from `ephemeris`.
    #[must_use]
    pub fn new(ephemeris: Arc<Ephemeris>, station: Station) -> Self {
        unimplemented!()
    }
}

impl EventFunction for Access {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        unimplemented!()
    }

    /// 60 s: every visible or masked interval of 60 s or more is seen (ADR 0026, 0030).
    fn max_check(&self) -> f64 {
        60.0
    }
}
