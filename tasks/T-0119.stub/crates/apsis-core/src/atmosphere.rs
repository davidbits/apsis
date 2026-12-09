//! Atmospheric density and drag on an Earth orbit (ADR 0027).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ephemeris::Ephemeris;
use crate::force::{ForceModel, Segment};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// A model of the Earth's atmospheric mass density.
pub trait Atmosphere: Send + Sync {
    /// Mass density, kg/m^3, at `itrf93` m from the Earth's centre in ITRF93 axes at `epoch`; NaN if unknown.
    fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64;
}

/// The static exponential atmosphere of Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed.
/// (2013), Table 8-4: 28 bands with bases from 0 to 1000 km, rho = rho0 exp(-(h - h0) / H) with h the height
/// above the WGS 84 ellipsoid. The band is the last whose base is at or below h: the first continues below
/// 0 km and the last above 1000 km. The epoch is not used.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Exponential;

impl Atmosphere for Exponential {
    fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64 {
        unimplemented!()
    }
}

/// What a spacecraft presents to the atmosphere.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DragArea {
    /// Drag coefficient Cd, dimensionless, positive.
    pub coefficient: f64,
    /// Area facing the flow, m^2, positive.
    pub area: f64,
}

/// Drag of an atmosphere that turns with the Earth, without winds: -1/2 rho Cd A / m |v_rel| v_rel with
/// v_rel = v - w x r, for a segment centred on the Earth in J2000 axes. The rotation into ITRF93 and w are
/// those of [`Ephemeris::rotation`] at the time of the call, the mass is [`Segment::mass_at`]. Adds NaN when
/// the rotation or the density is not available.
pub struct Drag {
    atmosphere: Arc<dyn Atmosphere>,
    ephemeris: Arc<Ephemeris>,
    cd_area: f64,
}

impl Drag {
    /// Drag on a spacecraft presenting `area` to `atmosphere`, with the Earth's orientation from `ephemeris`.
    #[must_use]
    pub fn new(atmosphere: Arc<dyn Atmosphere>, ephemeris: Arc<Ephemeris>, area: DragArea) -> Self {
        unimplemented!()
    }
}

impl ForceModel for Drag {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        unimplemented!()
    }
}
