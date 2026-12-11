//! Line of sight between two spacecraft past a body grown by a margin (ADR 0033).
//!
//! The body is the ellipsoid of its pck00011 `RADII` (a, b, c), each grown by the margin h, in its fixed axes (the
//! Earth's: ITRF93); equal radii make a sphere, which needs no axes. With `R` from J2000 to those axes and
//! `D = diag(1/(a+h), 1/(b+h), 1/(c+h))`, each spacecraft maps to `q = D R (r - body)`, both at one epoch and with no
//! light time, which turns the ellipsoid into the unit sphere. The segment from `q_a` to `q_b`, `d = q_b - q_a`,
//! is nearest the centre at `s = -q_a.d / d.d` clamped to [0, 1], and `g = |q_a + s d| - 1`: negative exactly
//! when the segment meets the grown ellipsoid, rising at acquisition. Checked against CSPICE `gfoclt` with the
//! Earth's ellipsoid in ITRF93 and a closed form for two coplanar circular orbits about the Moon (`apsis-sim`).

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::frame::FrameId;
use crate::state::CartesianState;
use nalgebra::{Matrix3, Vector3};
use std::sync::Arc;

/// Whether the segment between two spacecraft clears a body's ellipsoid, each semi-axis grown by a margin.
pub struct LineOfSight {
    ephemeris: Arc<Ephemeris>,
    body: i32,
    /// The orientation id of the body's fixed axes; `None` for a sphere.
    axes: Option<i32>,
    /// 1 / (radius + margin) along each fixed axis, 1/m.
    scale: Vector3<f64>,
}

impl LineOfSight {
    /// Line of sight past NAIF `body` with its `RADII` each grown by `margin`, m. `NoRadius` without `RADII`;
    /// `NoAxes` for unequal radii on a body other than the Earth.
    #[expect(clippy::float_cmp, reason = "a sphere is equal radii, bit for bit")]
    pub fn new(ephemeris: Arc<Ephemeris>, body: i32, margin: f64) -> Result<Self, EphemerisError> {
        let r = ephemeris.radii(body)?;
        let axes = if r.x == r.y && r.y == r.z {
            None
        } else if body == FrameId::EARTH_ITRF93.centre {
            Some(FrameId::EARTH_ITRF93.orientation)
        } else {
            return Err(EphemerisError::NoAxes(body));
        };
        let scale = r.map(|r| 1.0 / (r + margin));
        Ok(Self { ephemeris, body, axes, scale })
    }

    /// Dimensionless: negative exactly when the segment from `a` to `b`, both at one epoch, meets the grown
    /// ellipsoid; NaN if a lookup fails. Equal positions give the point's own value, finite.
    #[must_use]
    #[expect(clippy::manual_clamp, reason = "equal positions give NaN, which `max` drops")]
    pub fn value(&self, a: &CartesianState, b: &CartesianState) -> f64 {
        self.scaled([a, b]).map_or(f64::NAN, |[qa, qb]| {
            let d = qb - qa;
            // Equal positions give 0 / 0, which `max` drops and `clamp` would keep.
            let s = (-qa.dot(&d) / d.dot(&d)).max(0.0).min(1.0);
            (qa + d * s).norm() - 1.0
        })
    }

    /// The longest interval, s, searched for one sign change.
    #[must_use]
    pub fn max_check(&self) -> f64 {
        60.0
    }

    /// D R (r - body) of each state, at the first's epoch.
    fn scaled(&self, s: [&CartesianState; 2]) -> Result<[Vector3<f64>; 2], EphemerisError> {
        let centred = FrameId { centre: self.body, ..FrameId::EARTH_J2000 };
        let rotation = match self.axes {
            Some(axes) => self.ephemeris.rotation(axes, s[0].epoch)?.0,
            None => Matrix3::identity(),
        };
        let q = |s: &CartesianState| {
            // Already body-centred J2000 is the common case: skip the lookup.
            let r = if s.frame == centred {
                s.position
            } else {
                self.ephemeris.transform(s, centred)?.position
            };
            Ok(self.scale.component_mul(&(rotation * r)))
        };
        Ok([q(s[0])?, q(s[1])?])
    }
}
