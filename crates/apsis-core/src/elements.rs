//! Keplerian elements and conversions: Vallado 4e, algorithms 9 (RV2COE) and 10 (COE2RV).
//!
//! Singular cases follow Vallado: an equatorial orbit has `raan` 0 and `arg_periapsis` measured from the
//! x axis; a circular orbit has `arg_periapsis` 0 and `true_anomaly` measured from the node (x axis if
//! also equatorial). Parabolas (eccentricity exactly 1) are not supported.

use crate::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// Relative threshold below which the node vector or eccentricity counts as zero.
const SINGULAR: f64 = 1e-11;

/// Classical orbital elements.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct KeplerianElements {
    /// Semi-major axis, m; negative on a hyperbola.
    pub semi_major_axis: f64,
    /// Eccentricity.
    pub eccentricity: f64,
    /// Inclination, rad, 0 to pi.
    pub inclination: f64,
    /// Right ascension of the ascending node, rad, 0 to 2 pi.
    pub raan: f64,
    /// Argument of periapsis, rad, 0 to 2 pi.
    pub arg_periapsis: f64,
    /// True anomaly, rad, 0 to 2 pi.
    pub true_anomaly: f64,
}

/// Converts a Cartesian state to elements; `mu` is the gravitational parameter, m^3/s^2.
#[must_use]
pub fn to_keplerian(state: &CartesianState, mu: f64) -> KeplerianElements {
    let (r, v) = (state.position, state.velocity);
    let h = r.cross(&v);
    let node = Vector3::z().cross(&h);
    let ecc = ((v.norm_squared() - mu / r.norm()) * r - r.dot(&v) * v) / mu;
    let eccentricity = ecc.norm();
    let equatorial = node.norm() < SINGULAR * h.norm();
    let circular = eccentricity < SINGULAR;
    // Angle from `a` to `b` about the angular momentum, rad, 0 to 2 pi.
    let angle = |a: Vector3<f64>, b: Vector3<f64>| {
        (a.cross(&b).dot(&h) / h.norm()).atan2(a.dot(&b)).rem_euclid(TAU)
    };
    let node = if equatorial { Vector3::x() } else { node };
    let periapsis = if circular { node } else { ecc };
    KeplerianElements {
        semi_major_axis: -mu / (v.norm_squared() - 2.0 * mu / r.norm()),
        eccentricity,
        inclination: (h.z / h.norm()).acos(),
        raan: if equatorial { 0.0 } else { node.y.atan2(node.x).rem_euclid(TAU) },
        arg_periapsis: if circular { 0.0 } else { angle(node, ecc) },
        true_anomaly: angle(periapsis, r),
    }
}

/// Converts elements to a Cartesian state in `frame` at `epoch`; `mu` is the gravitational parameter, m^3/s^2.
#[must_use]
pub fn to_cartesian(
    elements: &KeplerianElements,
    mu: f64,
    epoch: Epoch,
    frame: FrameId,
) -> CartesianState {
    let KeplerianElements { semi_major_axis: a, eccentricity: e, true_anomaly: nu, .. } = *elements;
    let p = a * (1.0 - e * e);
    let about = |axis, angle| UnitQuaternion::from_axis_angle(&axis, angle);
    let rotation = about(Vector3::z_axis(), elements.raan)
        * about(Vector3::x_axis(), elements.inclination)
        * about(Vector3::z_axis(), elements.arg_periapsis);
    let (sin, cos) = nu.sin_cos();
    CartesianState {
        epoch,
        frame,
        position: rotation * (Vector3::new(cos, sin, 0.0) * (p / (1.0 + e * cos))),
        velocity: rotation * (Vector3::new(-sin, e + cos, 0.0) * (mu / p).sqrt()),
    }
}
