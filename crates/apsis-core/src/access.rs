//! Ground stations and when a spacecraft is visible from one (ADR 0026).
//!
//! With p the station in ITRF93, R the rotation from J2000 to ITRF93 and r the spacecraft from the Earth's
//! centre in J2000, all at t: rho = R r - p, elevation asin(up . rho / |rho|). Checked against CSPICE `gfposc`.

use crate::propagator::EventFunction;
use crate::{ephemeris::Ephemeris, force::Segment, frame::FrameId, frame::Geodetic};
use hifitime::Duration;
use nalgebra::{Vector3, Vector6};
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
    /// The station from the Earth's centre, m, and its unit ellipsoid normal, both in ITRF93 axes.
    position: Vector3<f64>,
    up: Vector3<f64>,
}

impl Access {
    /// For `station`, with the Earth's orientation and position from `ephemeris`.
    #[must_use]
    pub fn new(ephemeris: Arc<Ephemeris>, station: Station) -> Self {
        let (sin_lat, cos_lat) = station.location.latitude.sin_cos();
        let (sin_lon, cos_lon) = station.location.longitude.sin_cos();
        let up = Vector3::new(cos_lat * cos_lon, cos_lat * sin_lon, sin_lat);
        Self { ephemeris, station, position: station.location.itrf93(), up }
    }

    fn elevation(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> Option<f64> {
        // `Duration::from_seconds` panics on a non-finite `t`, which an adaptive step reaches after a NaN.
        let epoch = s.epoch + t.is_finite().then(|| Duration::from_seconds(t))?;
        let FrameId { centre: earth, orientation: itrf93 } = FrameId::EARTH_ITRF93;
        let mut r = y.fixed_rows::<3>(0).into_owned();
        if s.frame.centre != earth {
            r -= self.ephemeris.state(earth, s.frame, epoch).ok()?.position;
        }
        let rho = self.ephemeris.rotation(itrf93, epoch).ok()?.0 * r - self.position;
        Some((self.up.dot(&rho) / rho.norm()).asin())
    }
}

impl EventFunction for Access {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        self.elevation(s, t, y).map_or(f64::NAN, |e| e - self.station.min_elevation)
    }

    /// 60 s: every pass of 60 s or more is seen (ADR 0026).
    fn max_check(&self) -> f64 {
        60.0
    }
}
