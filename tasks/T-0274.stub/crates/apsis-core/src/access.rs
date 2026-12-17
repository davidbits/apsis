//! Ground stations and when a spacecraft is visible from one (ADR 0026, 0030).
//!
//! With p the station in ITRF93, R the rotation from J2000 to ITRF93 and r the spacecraft from the Earth's
//! centre in J2000, all at t: rho = R r - p, elevation asin(up . rho / |rho|), azimuth atan2(e . rho, n . rho)
//! with n and e the local north and east. Checked against CSPICE `gfposc`, behind a mask against `gfuds`.

use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::propagator::EventFunction;
use crate::{force::Segment, frame::FrameId, frame::Geodetic};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;
use std::ops::Range;
use std::sync::Arc;

/// A point on the Earth that sees spacecraft above its mask, while it is available.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Station {
    /// Where the station is on WGS 84.
    pub location: Geodetic,
    /// The mask: (azimuth, smallest geometric elevation at which a spacecraft is visible) points, rad,
    /// azimuth from north clockwise towards east, strictly increasing in [0, 2 pi), elevation in
    /// (-pi/2, pi/2); linear in azimuth between points and wrapping at 2 pi. One point is a uniform mask.
    /// No refraction: a refracted mask is a lower geometric one.
    pub mask: Vec<(f64, f64)>,
    /// When the station can be used: windows `start..end`, in order and apart. `None`: always; empty:
    /// never.
    pub availability: Option<Vec<Range<Epoch>>>,
}

impl Station {
    /// The mask at `azimuth`, rad in [0, 2 pi): the smallest visible elevation, rad. NaN for an empty
    /// mask.
    #[must_use]
    pub fn min_elevation(&self, azimuth: f64) -> f64 {
        match self.mask[..] {
            [] => f64::NAN,
            // Not interpolated: the span to itself is 0, and 0/0 is NaN.
            [(_, elevation)] => elevation,
            ref mask => {
                let (n, i) = (mask.len(), mask.partition_point(|p| p.0 <= azimuth));
                let ((a, low), (b, high)) = (mask[(i + n - 1) % n], mask[i % n]);
                low + (high - low) * (azimuth - a).rem_euclid(TAU) / (b - a).rem_euclid(TAU)
            }
        }
    }

    /// [s; w], m and m/s: the station at `epoch` in `frame`, whose axes must be J2000 (ADR 0045). With R
    /// from J2000 to ITRF93 and omega from [`Ephemeris::rotation`] and p the station in ITRF93, s = R^T p
    /// (ITRF93 to J2000) and w = omega x s, plus the Earth's state when `frame` is not Earth-centred.
    pub fn inertial(
        &self,
        ephemeris: &Ephemeris,
        frame: FrameId,
        epoch: Epoch,
    ) -> Result<Vector6<f64>, EphemerisError> {
        let FrameId { centre: earth, orientation: itrf93 } = FrameId::EARTH_ITRF93;
        let (r, omega) = ephemeris.rotation(itrf93, epoch)?;
        let s = r.transpose() * self.location.itrf93();
        let mut station = Vector6::from_iterator(s.iter().chain(&omega.cross(&s)).copied());
        if frame.centre != earth {
            station += ephemeris.state(earth, frame, epoch)?.to_vector();
        }
        Ok(station)
    }
}

/// Event function positive during a contact: the smaller of m, the geometric elevation above the plane
/// normal to the ellipsoid at the station minus the mask at the spacecraft's azimuth, rad, with no light
/// time, and w, the seconds to the nearest edge of an availability window, positive inside one (absent
/// without windows, -inf with none). Rising is acquisition. NaN, so no event, when the Earth orientation
/// is not available.
pub struct Access {
    ephemeris: Arc<Ephemeris>,
    station: Station,
    /// The station from the Earth's centre, m, and its unit ellipsoid normal, north and east, in ITRF93 axes.
    position: Vector3<f64>,
    up: Vector3<f64>,
    north: Vector3<f64>,
    east: Vector3<f64>,
}

impl Access {
    /// For `station`, with the Earth's orientation and position from `ephemeris`.
    #[must_use]
    pub fn new(ephemeris: Arc<Ephemeris>, station: Station) -> Self {
        let (sin_lat, cos_lat) = station.location.latitude.sin_cos();
        let (sin_lon, cos_lon) = station.location.longitude.sin_cos();
        let up = Vector3::new(cos_lat * cos_lon, cos_lat * sin_lon, sin_lat);
        let north = Vector3::new(-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat);
        let east = Vector3::new(-sin_lon, cos_lon, 0.0);
        Self { ephemeris, position: station.location.itrf93(), station, up, north, east }
    }

    /// The spacecraft from the station, m, in ITRF93 axes.
    fn rho(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> Option<Vector3<f64>> {
        // `Duration::from_seconds` panics on a non-finite `t`, which an adaptive step reaches after a NaN.
        let epoch = s.epoch + t.is_finite().then(|| Duration::from_seconds(t))?;
        let FrameId { centre: earth, orientation: itrf93 } = FrameId::EARTH_ITRF93;
        let mut r = y.fixed_rows::<3>(0).into_owned();
        if s.frame.centre != earth {
            r -= self.ephemeris.state(earth, s.frame, epoch).ok()?.position;
        }
        Some(self.ephemeris.rotation(itrf93, epoch).ok()?.0 * r - self.position)
    }
}

impl EventFunction for Access {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        let Some(rho) = self.rho(s, t, y) else { return f64::NAN };
        let azimuth = self.east.dot(&rho).atan2(self.north.dot(&rho)).rem_euclid(TAU);
        let m = (self.up.dot(&rho) / rho.norm()).asin() - self.station.min_elevation(azimuth);
        let Some(windows) = &self.station.availability else { return m };
        let seconds = |at: Epoch| (at - s.epoch).to_seconds();
        let w = windows
            .iter()
            .map(|r| (t - seconds(r.start)).min(seconds(r.end) - t))
            .fold(f64::NEG_INFINITY, f64::max);
        // Not `f64::min`, which drops a NaN m.
        if w < m { w } else { m }
    }

    /// 60 s: every visible or masked interval of 60 s or more is seen (ADR 0026, 0030).
    fn max_check(&self) -> f64 {
        60.0
    }
}
