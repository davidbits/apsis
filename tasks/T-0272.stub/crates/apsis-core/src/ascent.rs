//! Launch vehicles and ascent (ADR 0051).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use hifitime::Epoch;
use serde::{Deserialize, Serialize};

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
        unimplemented!()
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
        unimplemented!()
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
        unimplemented!()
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
    unimplemented!()
}
