//! Solar radiation pressure on a spacecraft (ADR 0028).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::propagator::EventFunction;
use crate::force::{ForceModel, Segment};
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Nominal solar luminosity, W (IAU 2015 Resolution B3).
pub const SOLAR_LUMINOSITY: f64 = 3.828e26;

/// What a spacecraft presents to sunlight.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RadiationArea {
    /// Radiation pressure coefficient Cr, dimensionless, positive: 1 absorbs, 2 mirrors.
    pub coefficient: f64,
    /// Area facing the Sun, m^2, positive.
    pub area: f64,
}

/// Cannonball solar radiation pressure: nu L / (4 pi c) Cr A / m d / |d|^3 with d from the Sun to the
/// spacecraft, the Sun being the apparent Sun seen from the segment's centre (light time and first-order
/// aberration, as [`crate::event::Eclipse`]) and nu the lit fraction of the Sun's disc behind the central
/// body, 1 when the centre is the Sun. The mass is [`Segment::mass_at`]. Adds NaN when the Sun or the
/// central body's radius is not available. Its edges are the penumbra and umbra values of
/// [`crate::event::Eclipse`] about the segment's centre (NaN about the Sun, which cuts nothing), so a step
/// ends on each shadow edge.
pub struct SolarRadiation {
    ephemeris: Arc<Ephemeris>,
    cr_area: f64,
    sun_radius: f64,
    edges: [Box<dyn EventFunction>; 2],
}

impl SolarRadiation {
    /// Radiation pressure on a spacecraft presenting `area`, with the Sun and the radii from `ephemeris`.
    ///
    /// # Errors
    /// `NoRadius(10)` when the ephemeris has no radius for the Sun.
    pub fn new(ephemeris: Arc<Ephemeris>, area: RadiationArea) -> Result<Self, EphemerisError> {
        unimplemented!()
    }
}

impl ForceModel for SolarRadiation {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        unimplemented!()
    }

    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}
