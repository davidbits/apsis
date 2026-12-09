//! Solar radiation pressure on a spacecraft (ADR 0028).
//!
//! The cannonball model: a = nu L / (4 pi c |d|^2) Cr A / m along d = r - s, from the Sun to the spacecraft,
//! with L the IAU 2015 B3 nominal solar luminosity (4.5404e-6 N/m^2 at 1 au). The Sun s is the apparent Sun
//! [`crate::event::Eclipse`] uses, and nu = 1 - [`Discs::shadow_fraction`] of the central body only
//! (Montenbruck and Gill 2000, 3.4.2). Checked against Orekit 13.1.9 `SolarRadiationPressure`.

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::event::{C, Discs, SUN, Shadow, apparent_sun};
use crate::force::{ForceModel, Segment};
use crate::propagator::EventFunction;
use hifitime::Duration;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::{f64::consts::PI, sync::Arc};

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
        let sun_radius = ephemeris.radius(SUN)?;
        let edges = [Shadow::Penumbra, Shadow::Umbra].map(|shadow| {
            Box::new(Edge { ephemeris: ephemeris.clone(), sun_radius, shadow })
                as Box<dyn EventFunction>
        });
        Ok(Self { ephemeris, cr_area: area.coefficient * area.area, sun_radius, edges })
    }
}

impl ForceModel for SolarRadiation {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let r = y.fixed_rows::<3>(0).into_owned();
        let (nu, d) = if s.frame.centre == SUN {
            (1.0, r)
        } else {
            shadow(&self.ephemeris, self.sun_radius, s, t, &r)
                .map_or((f64::NAN, r), |(sun, discs)| (1.0 - discs.shadow_fraction(), r - sun))
        };
        *a += d
            * (nu * SOLAR_LUMINOSITY / (4.0 * PI * C) * self.cr_area
                / s.mass_at(t)
                / d.norm().powi(3));
    }

    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &self.edges
    }
}

/// The apparent Sun from the segment's centre, m, and the centre's shadow at `s.epoch + t` s for the
/// position `r`, m, the centre not being the Sun; `None` when a lookup fails.
fn shadow(
    e: &Ephemeris,
    sun_radius: f64,
    s: &Segment,
    t: f64,
    r: &Vector3<f64>,
) -> Option<(Vector3<f64>, Discs)> {
    // `Duration::from_seconds` panics on a non-finite `t`, which an adaptive step reaches after a NaN.
    let epoch = s.epoch + t.is_finite().then(|| Duration::from_seconds(t))?;
    let sun = apparent_sun(e, s.frame, epoch)?;
    Some((sun, Discs::new(r, &sun, e.radius(s.frame.centre).ok()?, sun_radius)))
}

/// One boundary of the segment centre's shadow, as [`crate::event::Eclipse`] about that centre.
struct Edge {
    ephemeris: Arc<Ephemeris>,
    sun_radius: f64,
    shadow: Shadow,
}

impl EventFunction for Edge {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        if s.frame.centre == SUN {
            return f64::NAN;
        }
        let r = y.fixed_rows::<3>(0).into_owned();
        shadow(&self.ephemeris, self.sun_radius, s, t, &r).map_or(f64::NAN, |(_, d)| {
            match self.shadow {
                Shadow::Penumbra => d.penumbra(),
                Shadow::Umbra => d.umbra(),
            }
        })
    }

    /// 60 s, as [`crate::event::Eclipse`]: every shadow pass of at least 60 s is seen.
    fn max_check(&self) -> f64 {
        60.0
    }
}
