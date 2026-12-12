//! Solar radiation pressure on a spacecraft (ADR 0028).

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::event::{C, Discs, SUN, Shadow, shadow};
use crate::force::{ForceModel, Segment, difference};
use crate::propagator::EventFunction;
use nalgebra::{Matrix3x6, Vector3, Vector6};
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
            centre_shadow(&self.ephemeris, self.sun_radius, s, t, y)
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

    fn partials(&self, s: &Segment, t: f64, y: &Vector6<f64>, jac: &mut Matrix3x6<f64>) {
        difference(self, s, t, y, false, jac);
    }
}

/// [`shadow`] of the segment's centre, which is not the Sun.
fn centre_shadow(
    e: &Ephemeris,
    sun_radius: f64,
    s: &Segment,
    t: f64,
    y: &Vector6<f64>,
) -> Option<(Vector3<f64>, Discs)> {
    shadow(e, s.frame.centre, [e.radius(s.frame.centre).ok()?, sun_radius], s, t, y)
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
        centre_shadow(&self.ephemeris, self.sun_radius, s, t, y)
            .map_or(f64::NAN, |(_, d)| self.shadow.of(&d))
    }

    /// 60 s, as [`crate::event::Eclipse`]: every shadow pass of at least 60 s is seen.
    fn max_check(&self) -> f64 {
        60.0
    }
}
