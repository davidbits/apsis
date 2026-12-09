//! Eclipse detection: conical umbra and penumbra as state events, and the shadow fraction (ADR 0018).

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::{force::Segment, frame::FrameId, propagator::EventFunction};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use serde::Serialize;
use std::sync::Arc;

/// Speed of light, m/s.
pub(crate) const C: f64 = 299_792_458.0;
pub(crate) const SUN: i32 = 10;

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
    #[must_use]
    pub fn new(r: &Vector3<f64>, sun: &Vector3<f64>, body_radius: f64, sun_radius: f64) -> Self {
        let d = sun - r;
        let [sun, body] = [sun_radius / d.norm(), body_radius / r.norm()].map(f64::asin);
        Self { sun, body, separation: r.cross(&d).norm().atan2(-r.dot(&d)) }
    }

    /// c - (a + b), rad: negative inside the penumbra cone (penumbra and umbra).
    #[must_use]
    pub fn penumbra(&self) -> f64 {
        self.separation - (self.sun + self.body)
    }

    /// c - (b - a), rad: negative inside the umbra.
    #[must_use]
    pub fn umbra(&self) -> f64 {
        self.separation - (self.body - self.sun)
    }

    /// Fraction of the Sun's disc that is covered, in [0, 1]: 0 in full light, 1 in the umbra (their
    /// eq. 3.87 with atan2 angles).
    #[must_use]
    pub fn shadow_fraction(&self) -> f64 {
        let (a, b, c) = (self.sun, self.body, self.separation);
        if self.penumbra() >= 0.0 {
            0.0
        } else if self.umbra() <= 0.0 {
            1.0
        } else {
            // a - x as (a + b - c)(b + c - a) / 2c keeps 1.8e-4 at the edge (ADR 0018); annular, y = 0.
            let x = (c * c + a * a - b * b) / (2.0 * c);
            let y = ((a + b - c) * (b + c - a) / (2.0 * c) * (a + x)).max(0.0).sqrt();
            (a * a * y.atan2(x) + b * b * y.atan2(c - x) - c * y) / (std::f64::consts::PI * a * a)
        }
    }
}

/// Which shadow boundary an [`Eclipse`] watches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Shadow {
    /// The umbra: the Sun fully covered.
    Umbra,
    /// The penumbra cone: the Sun partly or fully covered.
    Penumbra,
}

impl Shadow {
    /// This boundary's value of `d`, rad: negative inside.
    pub(crate) fn of(self, d: &Discs) -> f64 {
        match self {
            Self::Umbra => d.umbra(),
            Self::Penumbra => d.penumbra(),
        }
    }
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
    pub fn new(
        ephemeris: Arc<Ephemeris>,
        body: i32,
        shadow: Shadow,
    ) -> Result<Self, EphemerisError> {
        let (body_radius, sun_radius) = (ephemeris.radius(body)?, ephemeris.radius(SUN)?);
        Ok(Self { ephemeris, body, shadow, body_radius, sun_radius })
    }
}

/// The apparent Sun from `body`, m, and the Sun and `body` (radii [body, Sun], m) as [`Discs`] at
/// `s.epoch + t` s for y = [r; v] in `s.frame`; `None` when `t` is not finite or a lookup fails.
pub(crate) fn shadow(
    e: &Ephemeris,
    body: i32,
    [body_radius, sun_radius]: [f64; 2],
    s: &Segment,
    t: f64,
    y: &Vector6<f64>,
) -> Option<(Vector3<f64>, Discs)> {
    // `Duration::from_seconds` panics on a non-finite `t`, which an adaptive step reaches after a NaN.
    let epoch = s.epoch + t.is_finite().then(|| Duration::from_seconds(t))?;
    let mut r = y.fixed_rows::<3>(0).into_owned();
    if s.frame.centre != body {
        r -= e.state(body, s.frame, epoch).ok()?.position;
    }
    let sun = apparent_sun(e, FrameId { centre: body, orientation: s.frame.orientation }, epoch)?;
    Some((sun, Discs::new(&r, &sun, body_radius, sun_radius)))
}

/// The Sun from `from`'s centre, m: its direction at `epoch` less the light time, its distance at `epoch`.
pub(crate) fn apparent_sun(e: &Ephemeris, from: FrameId, epoch: Epoch) -> Option<Vector3<f64>> {
    let at = |back| Some(e.state(SUN, from, epoch - back).ok()?.position);
    let distance = at(Duration::ZERO)?.norm();
    Some(at(Duration::from_seconds(distance / C))?.normalize() * distance)
}

impl EventFunction for Eclipse {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        let radii = [self.body_radius, self.sun_radius];
        shadow(&self.ephemeris, self.body, radii, s, t, y)
            .map_or(f64::NAN, |(_, d)| self.shadow.of(&d))
    }

    /// 60 s: every shadow pass of at least 60 s is seen.
    fn max_check(&self) -> f64 {
        60.0
    }
}
