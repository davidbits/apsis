//! Launch vehicles and ascent (ADR 0051).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]
use crate::maneuver::G0;
use hifitime::Epoch;
use serde::{Deserialize, Serialize};
use standard_atmosphere as sa;

/// Thrust over one piece of a burn, linear in time from the piece's start.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Firing {
    /// Vacuum thrust at the piece's start, N.
    pub thrust: f64,
    /// Rate of the vacuum thrust, N/s.
    pub slope: f64,
    /// Vacuum specific impulse, s.
    pub isp: f64,
    /// Nozzle exit area, m^2.
    pub exit_area: f64,
}

impl Firing {
    /// Propellant consumed over [0, t] s from the piece's start, kg: (thrust t + slope t^2 / 2) / (isp G0).
    #[must_use]
    pub fn consumed(&self, t: f64) -> f64 {
        (self.thrust * t + 0.5 * self.slope * t * t) / (self.isp * G0)
    }
}

/// An engine, or a cluster firing as one.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Engine {
    /// Vacuum thrust at full throttle, N.
    pub thrust: f64,
    /// Vacuum specific impulse, s.
    pub isp: f64,
    /// Nozzle exit area, m^2.
    pub exit_area: f64,
    /// (s after ignition, fraction in (0, 1]), times rising from 0, linear between knots, the last held.
    /// Empty: full throttle.
    pub throttle: Vec<(f64, f64)>,
}

impl Engine {
    /// The burn as pieces (start in s after ignition, firing), one per throttle knot reached, until `cutoff` s
    /// or until `propellant` kg is gone, whichever is first; the last entry is (end, None). `cutoff` may be
    /// infinite. No piece is empty: a knot at the end starts none. Assumes a valid engine and
    /// `propellant` > 0, `cutoff` > 0.
    #[must_use]
    pub fn firings(&self, propellant: f64, cutoff: f64) -> Vec<(f64, Option<Firing>)> {
        let knots = if self.throttle.is_empty() { &[(0.0, 1.0)] } else { &self.throttle[..] };
        let mut pieces = Vec::new();
        let mut left = propellant;
        for (i, &(start, fraction)) in knots.iter().enumerate() {
            if start >= cutoff {
                break;
            }
            let next = knots.get(i + 1).copied();
            let slope = next.map_or(0.0, |(t, f)| self.thrust * (f - fraction) / (t - start));
            let firing = Firing {
                thrust: self.thrust * fraction,
                slope,
                isp: self.isp,
                exit_area: self.exit_area,
            };
            let span = next.map_or(cutoff, |(t, _)| t.min(cutoff)) - start;
            pieces.push((start, Some(firing)));
            if span.is_infinite() || firing.consumed(span) >= left {
                // Smallest positive root of thrust t + slope t^2 / 2 = isp G0 left, in the cancellation-free form.
                let c = self.isp * G0 * left;
                let t =
                    2.0 * c / (firing.thrust + (firing.thrust.powi(2) + 2.0 * slope * c).sqrt());
                pieces.push((start + t, None));
                return pieces;
            }
            left -= firing.consumed(span);
        }
        pieces.push((cutoff, None));
        pieces
    }
}

/// Aerodynamic coefficients of one configuration over Mach number and angle of attack.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Aero {
    /// Reference area, m^2.
    pub area: f64,
    /// Mach numbers, rising.
    pub mach: Vec<f64>,
    /// Angles of attack, rad, rising.
    pub alpha: Vec<f64>,
    /// Drag coefficients, row-major: `drag[i * alpha.len() + j]` at `mach[i]`, `alpha[j]`.
    pub drag: Vec<f64>,
    /// Lift coefficients, as `drag`; empty: zero.
    pub lift: Vec<f64>,
}

impl Aero {
    /// (drag, lift) coefficients, bilinear between nodes and clamped to the table's edges.
    #[must_use]
    pub fn coefficients(&self, mach: f64, alpha: f64) -> (f64, f64) {
        let (i, i1, u) = bracket(&self.mach, mach);
        let (j, j1, v) = bracket(&self.alpha, alpha);
        let n = self.alpha.len();
        let blend = |table: &[f64]| {
            if table.is_empty() {
                return 0.0;
            }
            let row = |k: usize| table[k * n + j] * (1.0 - v) + table[k * n + j1] * v;
            row(i) * (1.0 - u) + row(i1) * u
        };
        (blend(&self.drag), blend(&self.lift))
    }
}

/// Cell of a rising `axis` holding `x` clamped to it: the node below, the node above and the weight of the latter.
fn bracket(axis: &[f64], x: f64) -> (usize, usize, f64) {
    let last = axis.len() - 1;
    let lo = axis.partition_point(|&a| a <= x).saturating_sub(1).min(last.saturating_sub(1));
    let hi = (lo + 1).min(last);
    if hi == lo {
        (lo, hi, 0.0)
    } else {
        (lo, hi, ((x - axis[lo]) / (axis[hi] - axis[lo])).clamp(0.0, 1.0))
    }
}

/// One guidance programme.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Steering {
    /// (s after liftoff, rad above the horizontal), linear between knots, held at both ends.
    Pitch(Vec<(f64, f64)>),
    /// Thrust along the air-relative velocity.
    GravityTurn,
}

/// What a stack flies by; on the stack's configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Vehicle {
    /// When the vehicle leaves the pad.
    pub liftoff: Epoch,
    /// Azimuth of the pitch plane at the pad, rad from local north towards east.
    pub azimuth: f64,
    /// Guidance programmes; a command selects one by index, the first from liftoff.
    pub steering: Vec<Steering>,
    /// Coefficients of the whole stack, then after each separation.
    pub aero: Vec<Aero>,
}

/// The vehicle's discrete state over a segment.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Flight {
    /// The engine firing, if one is.
    pub firing: Option<Firing>,
    /// Index into [`Vehicle::steering`].
    pub steering: u32,
    /// Index into [`Vehicle::aero`]: the separations so far.
    pub aero: u32,
}

/// Still air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Air {
    /// Density, kg/m^3.
    pub density: f64,
    /// Pressure, Pa.
    pub pressure: f64,
    /// Speed of sound, m/s.
    pub sound_speed: f64,
}

/// U.S. Standard Atmosphere 1976 at a geometric `height`, m; `None` above 86 km. Below zero the lowest layer
/// continues.
#[must_use]
pub fn air(height: f64) -> Option<Air> {
    (height <= 86e3).then(|| {
        let h = sa::geopotential_from_geometric(height);
        let temperature = sa::temperature_k_from_geopotential_m(h);
        Air {
            density: sa::density_kg_m3_from_geopotential_m(h),
            pressure: sa::pressure_pa_from_geopotential_m(h),
            sound_speed: (1.4 * sa::R_AIR * temperature).sqrt(),
        }
    })
}

/// Thrust, drag and lift of a launch vehicle on `Segment::flight` (ADR 0051, "Amendment: the force").
pub struct Ascent {
    ephemeris: std::sync::Arc<crate::ephemeris::Ephemeris>,
    vehicle: Vehicle,
}

impl Ascent {
    /// The force of `vehicle`, with the Earth's orientation from `ephemeris`.
    pub fn new(ephemeris: std::sync::Arc<crate::ephemeris::Ephemeris>, vehicle: Vehicle) -> Self {
        unimplemented!()
    }
}

impl crate::force::ForceModel for Ascent {
    fn accelerate(
        &self,
        s: &crate::force::Segment,
        t: f64,
        y: &nalgebra::Vector6<f64>,
        a: &mut nalgebra::Vector3<f64>,
    ) {
        unimplemented!()
    }

    fn edges(&self) -> &[Box<dyn crate::propagator::EventFunction>] {
        unimplemented!()
    }
}

/// The WGS 84 height, m: its falling root is a part's impact (ADR 0051).
pub struct Impact {
    ephemeris: std::sync::Arc<crate::ephemeris::Ephemeris>,
}

impl Impact {
    /// The height with the Earth's orientation from `ephemeris`.
    pub fn new(ephemeris: std::sync::Arc<crate::ephemeris::Ephemeris>) -> Self {
        unimplemented!()
    }
}

impl crate::propagator::EventFunction for Impact {
    fn value(&self, s: &crate::force::Segment, t: f64, y: &nalgebra::Vector6<f64>) -> f64 {
        unimplemented!()
    }

    fn max_check(&self) -> f64 {
        unimplemented!()
    }
}

#[cfg(test)]
mod tests {
    use super::Aero;

    #[test]
    fn the_second_alpha_cell_reads_its_own_columns() {
        // Row 0 nodes 1 and 2 are 20 and 30: 25 at alpha 1.5. 1e-12: one blend of exact inputs, rounding 1e-15.
        let aero = Aero {
            area: 1.0,
            mach: vec![0.0, 1.0],
            alpha: vec![0.0, 1.0, 2.0],
            drag: vec![10.0, 20.0, 30.0, 40.0, 50.0, 60.0],
            lift: vec![],
        };
        approx::assert_relative_eq!(aero.coefficients(0.0, 1.5).0, 25.0, max_relative = 1e-12);
    }
}
