//! Ground stations and when a spacecraft is visible from one (ADR 0026).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ephemeris::Ephemeris;
use crate::force::Segment;
use crate::frame::Geodetic;
use crate::propagator::EventFunction;
use nalgebra::Vector6;
use serde::Serialize;
use std::sync::Arc;

/// A point on the Earth that sees spacecraft above a minimum elevation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Station {
    /// Where the station is on WGS 84.
    pub location: Geodetic,
    /// Smallest geometric elevation above the ellipsoid's horizon at which a spacecraft is visible, rad, in
    /// (-pi/2, pi/2). No refraction: a refracted mask is a lower geometric one.
    pub min_elevation: f64,
}

/// Event function positive while the spacecraft is above the station's mask: geometric elevation above
/// the plane normal to the ellipsoid at the station, minus the mask, rad, with no light time. Rising is
/// acquisition. NaN, so no event, when the Earth orientation is not available.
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

    fn max_check(&self) -> f64 {
        unimplemented!()
    }
}
