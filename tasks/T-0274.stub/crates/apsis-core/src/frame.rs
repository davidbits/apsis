//! Reference frames and geodetic coordinates (ADR 0023, 0026).

use anise::math::cartesian::CartesianState as AniseState;
use anise::prelude::Frame;
use anise::structure::planetocentric::ellipsoid::Ellipsoid;
use hifitime::Epoch;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// A reference frame as a pair of NAIF ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct FrameId {
    /// NAIF id of the frame origin.
    pub centre: i32,
    /// NAIF id of the frame orientation.
    pub orientation: i32,
}

impl FrameId {
    /// Earth-centred J2000.
    pub const EARTH_J2000: Self = Self { centre: 399, orientation: 1 };
    /// Earth-centred, Earth-fixed ITRF93, from the Earth orientation kernel.
    pub const EARTH_ITRF93: Self = Self { centre: 399, orientation: 3000 };
    /// Earth-centred true equator, mean equinox of date (IAU-76/80), the frame of SGP4 (ADR 0042).
    pub const EARTH_TEME: Self =
        Self { centre: 399, orientation: anise::constants::orientations::EARTH_TEME_LEGACY };
}

/// WGS 84 semi-major axis, m (`NGA.STND.0036_1.0.0_WGS84`).
pub const WGS84_RADIUS: f64 = 6_378_137.0;
/// WGS 84 inverse flattening.
pub const WGS84_INVERSE_FLATTENING: f64 = 298.257_223_563;

/// A position relative to the WGS 84 ellipsoid.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Geodetic {
    /// Geodetic latitude, rad.
    pub latitude: f64,
    /// Longitude east of Greenwich, rad, in (-pi, pi].
    pub longitude: f64,
    /// Height above the ellipsoid, m.
    pub height: f64,
}

/// Geodetic coordinates of a position from the Earth's centre in ITRF93 axes, m.
#[must_use]
pub fn geodetic(itrf93: &Vector3<f64>) -> Geodetic {
    // anise works in km, degrees, longitude in [0, 360).
    let at = AniseState { radius_km: itrf93 / 1e3, ..AniseState::zero(wgs84()) };
    // latlongalt fails only on a frame without a shape.
    let Ok((latitude, longitude, height)) = at.latlongalt() else { unreachable!() };
    let longitude = longitude.to_radians();
    let longitude = if longitude > PI { longitude - TAU } else { longitude };
    if height.is_nan() {
        // Heikkinen's square root rounds below zero within a metre of the polar axis, growing with height.
        // There, at p from the axis, h = |z| - b and the latitude is pi/2 - p / (a^2/b + h), a^2/b the
        // meridian's radius at the pole: errors of order p^2 / b, under 1e-8 m there.
        let b = WGS84_RADIUS * (1.0 - 1.0 / WGS84_INVERSE_FLATTENING);
        let height = itrf93.z.abs() - b;
        let off = itrf93.xy().norm() / (WGS84_RADIUS * WGS84_RADIUS / b + height);
        return Geodetic { latitude: (PI / 2.0 - off).copysign(itrf93.z), longitude, height };
    }
    Geodetic { latitude: latitude.to_radians(), longitude, height: height * 1e3 }
}

impl Geodetic {
    /// The position from the Earth's centre in ITRF93 axes, m: the inverse of [`geodetic`].
    #[must_use]
    pub fn itrf93(&self) -> Vector3<f64> {
        let (lat, lon, h) =
            (self.latitude.to_degrees(), self.longitude.to_degrees(), self.height / 1e3);
        // try_latlongalt fails only on a frame without a shape; the epoch sets no position.
        let at = AniseState::try_latlongalt(lat, lon, h, Epoch::from_et_seconds(0.0), wgs84());
        at.map_or_else(|_| unreachable!(), |at| at.radius_km * 1e3)
    }
}

/// ITRF93 with the WGS 84 ellipsoid, km.
fn wgs84() -> Frame {
    let a = WGS84_RADIUS / 1e3;
    let ellipsoid = Ellipsoid::from_spheroid(a, a * (1.0 - 1.0 / WGS84_INVERSE_FLATTENING));
    Frame::new(FrameId::EARTH_ITRF93.centre, FrameId::EARTH_ITRF93.orientation)
        .with_ellipsoid(ellipsoid)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geodetic_inverts_itrf93_within_centimetres_of_the_polar_axis() {
        // 4 to 14 cm from the axis, where Heikkinen's form can be NaN; the bounds are those of `geodetic`
        // against `recgeo` in tests/earth.rs, and `itrf93` is checked against `georec` in tests/access.rs.
        let pole = PI / 2.0;
        for (latitude, height) in
            [(pole - 1e-8, 0.0), (2e-8 - pole, 4e5), (pole - 1e-9, 3.5786e7), (1e-8 - pole, -400.0)]
        {
            let g = Geodetic { latitude, longitude: 1.0, height };
            let back = geodetic(&g.itrf93());
            assert!((back.latitude - g.latitude).abs() <= 1e-13, "{g:?} came back {back:?}");
            assert!((back.height - height).abs() <= 1e-7, "{g:?} came back {back:?}");
        }
    }
}
