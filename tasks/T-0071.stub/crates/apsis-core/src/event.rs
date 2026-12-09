//! Eclipse detection: conical umbra and penumbra as state events, and the shadow fraction (ADR 0018).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::force::Segment;
use crate::propagator::EventFunction;
use nalgebra::{Vector3, Vector6};
use std::sync::Arc;

/// The Sun and an occulting body as discs seen from a spacecraft (Montenbruck and Gill 2000, 3.4.2), rad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Discs {
    /// Apparent radius of the Sun, a.
    pub sun: f64,
    /// Apparent radius of the body, b.
    pub body: f64,
    /// Apparent separation of their centres, c.
    pub separation: f64,
}

impl Discs {
    /// From the spacecraft position `r` and the Sun position `sun`, both from the body centre, m, and the
    /// radii of the body and the Sun, m.
    pub fn new(r: &Vector3<f64>, sun: &Vector3<f64>, body_radius: f64, sun_radius: f64) -> Self {
        unimplemented!()
    }

    /// c - (a + b), rad: negative inside the penumbra cone (penumbra and umbra).
    pub fn penumbra(&self) -> f64 {
        unimplemented!()
    }

    /// c - (b - a), rad: negative inside the umbra.
    pub fn umbra(&self) -> f64 {
        unimplemented!()
    }

    /// Fraction of the Sun's disc that is covered, in [0, 1]: 0 in full light, 1 in the umbra (their
    /// eq. 3.87 with atan2 angles).
    pub fn shadow_fraction(&self) -> f64 {
        unimplemented!()
    }
}

/// Which shadow boundary an [`Eclipse`] watches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shadow {
    /// The umbra: the Sun fully covered.
    Umbra,
    /// The penumbra cone: the Sun partly or fully covered.
    Penumbra,
}

/// Event function negative while the spacecraft is inside a body's shadow, with the Sun's apparent
/// direction from the body (light time and first-order aberration). NaN, so no event, when the ephemeris
/// does not cover the Sun, the body or the frame centre at the time asked.
pub struct Eclipse {
    ephemeris: Arc<Ephemeris>,
    body: i32,
    shadow: Shadow,
    body_radius: f64,
    sun_radius: f64,
}

impl Eclipse {
    /// For the shadow of NAIF `body`, with its radius and the Sun's from the ephemeris.
    pub fn new(ephemeris: Arc<Ephemeris>, body: i32, shadow: Shadow) -> Result<Self, EphemerisError> {
        unimplemented!()
    }
}

impl EventFunction for Eclipse {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        unimplemented!()
    }

    /// 60 s: every shadow pass of at least 60 s is seen.
    fn max_check(&self) -> f64 {
        unimplemented!()
    }
}
