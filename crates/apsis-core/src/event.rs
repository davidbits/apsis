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
    /// radii of the body and the Sun, m. A body whose radius exceeds |r| has the apparent radius pi/2.
    #[must_use]
    pub fn new(r: &Vector3<f64>, sun: &Vector3<f64>, body_radius: f64, sun_radius: f64) -> Self {
        let d = sun - r;
        // At or below the body's radius it fills half the sky; `clamp`, unlike `min`, keeps a NaN.
        let [sun, body] =
            [sun_radius / d.norm(), body_radius / r.norm()].map(|s| s.clamp(0.0, 1.0).asin());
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::WGS84_RADIUS as R;
    use std::f64::consts::FRAC_PI_2;

    const AU: f64 = 149_597_870_700.0;
    const SUN_RADIUS: f64 = 695_700e3;
    const POLE: f64 = 6_356_752.314; // WGS 84 polar radius, m

    fn discs(r: &Vector3<f64>, altitude: f64) -> Discs {
        let up = r.normalize();
        let sun = r + (up * altitude.sin() + up.cross(&Vector3::y()) * altitude.cos()) * AU;
        Discs::new(r, &sun, R, SUN_RADIUS)
    }

    /// Fraction of the Sun seen from `r`, m, its centre 1 au away and `altitude` rad above the plane normal to `r`.
    fn lit(r: Vector3<f64>, altitude: f64) -> f64 {
        1.0 - discs(&r, altitude).shadow_fraction()
    }

    #[test]
    fn at_and_below_the_equatorial_radius_the_earth_hides_half_the_sky() {
        // At altitude 0, c = b = pi/2: half the Sun, and the sliver a^3 / 3b between the limb of radius b and its
        // tangent, over pi a^2: 1/2 + a / (3 pi b), a = 4.650484e-3 rad. 3e-7: the next order, (a/b)^3 = 2.6e-8, and
        // the digits. Up and down the discs are apart, or one inside the other: exact.
        let (x, z) = (Vector3::x(), Vector3::z());
        for r in [x * R, x * (R - 1e3), z * (POLE + 100.0), z * POLE, z * (POLE - 1e3)] {
            let [noon, set, night] = [1.0, 0.0, -1.0].map(|k| lit(r, k * FRAC_PI_2));
            assert_eq!([noon, night].map(f64::to_bits), [1.0, 0.0].map(f64::to_bits), "{r}");
            approx::assert_abs_diff_eq!(set, 0.500_314_1, epsilon = 3e-7);
        }
    }

    #[test]
    fn sunlight_is_continuous_across_the_equatorial_radius() {
        // 1 m up the horizon dips by d = sqrt(2 / R) = 5.59974e-4 rad, u = d / a = 0.120412 of the Sun's radius: lit
        // 1 - (acos u - u sqrt(1 - u^2)) / pi + a (1 - u^2)^1.5 / (3 pi b) = 0.5767785; 3e-7 as above.
        approx::assert_abs_diff_eq!(
            lit(Vector3::x() * (R + 1.0), 0.0),
            0.576_778_5,
            epsilon = 3e-7
        );
        // One f64 up, 9.3e-10 m, d = 1.7e-8 rad: 2 d / (pi a) = 2.4e-6 more is lit; one down, nothing.
        let [below, on, above] =
            [R.next_down(), R, R.next_up()].map(|r| lit(Vector3::x() * r, 0.0));
        assert_eq!(below.to_bits(), on.to_bits());
        assert!((0.0..3e-6).contains(&(above - on)), "{on} to {above}");
    }

    #[test]
    fn above_the_equatorial_radius_the_discs_keep_their_bits() {
        // Radii as the plain arcsines, no operation added that rounds.
        for h in [0.0, 1e-3, 1.0, 21e3, 400e3, 35_786e3, 384_400e3] {
            let d = discs(&(Vector3::x() * (R + h)), 0.0);
            let want = [R / (R + h), SUN_RADIUS / AU].map(|s| s.asin().to_bits());
            assert_eq!([d.body, d.sun].map(f64::to_bits), want, "{h} m");
        }
    }

    #[test]
    fn an_unknown_position_or_sun_stays_unknown() {
        let (r, nan) = (Vector3::x() * R, Vector3::repeat(f64::NAN));
        for (r, sun) in [(nan, r * 2e4), (r, nan)] {
            let d = Discs::new(&r, &sun, R, SUN_RADIUS);
            assert!(d.sun.is_nan() && d.shadow_fraction().is_nan(), "{d:?}");
        }
    }
}
