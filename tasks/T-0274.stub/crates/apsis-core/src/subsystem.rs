//! Spacecraft subsystems: power, storage, thermal and modes (ADR 0050).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::access::{Access, Station};
use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::event::Eclipse;
use crate::force::Segment;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// A flat solar array.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Array {
    /// Area, m^2.
    pub area: f64,
    /// Sunlight to electrical power, in (0, 1].
    pub efficiency: f64,
}

impl Array {
    /// Power, W, for the unit `normal` and the Sun from the spacecraft, m, in the same axes, with the fraction
    /// `lit` of the Sun's disc visible; zero from behind.
    #[must_use]
    pub fn power(&self, normal: &Vector3<f64>, sun: &Vector3<f64>, lit: f64) -> f64 {
        unimplemented!()
    }
}

/// An energy store.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Battery {
    /// Capacity, J.
    pub capacity: f64,
    /// Charge efficiency, in (0, 1].
    pub charge: f64,
    /// Discharge efficiency, in (0, 1].
    pub discharge: f64,
}

impl Battery {
    /// Rate of the stored energy, W, for the net power `net`, W: `net` times the charge efficiency, or divided by
    /// the discharge efficiency when negative.
    #[must_use]
    pub fn rate(&self, net: f64) -> f64 {
        unimplemented!()
    }
}

/// A data store with a transmitter.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Storage {
    /// Capacity, bit.
    pub capacity: f64,
    /// Downlink rate during a contact, bit/s.
    pub rate: f64,
    /// Transmitter power during a contact, W.
    pub power: f64,
    /// Stations it downlinks to.
    pub stations: Vec<Station>,
}

/// One thermal node.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thermal {
    /// Heat capacity, J/K.
    pub capacity: f64,
    /// Solar absorptance, in (0, 1].
    pub absorptance: f64,
    /// Infrared emissivity, in (0, 1].
    pub emissivity: f64,
    /// Area facing the Sun, m^2, whatever its direction.
    pub sun_area: f64,
    /// Radiating area, m^2.
    pub area: f64,
}

impl Thermal {
    /// Rate of the temperature, K/s, at `temperature`, K, for the Sun from the spacecraft, m, the fraction `lit`
    /// of its disc visible, and `heat`, W, dissipated inside.
    #[must_use]
    pub fn rate(&self, sun: &Vector3<f64>, lit: f64, heat: f64, temperature: f64) -> f64 {
        unimplemented!()
    }
}

/// What the flight software runs in one mode.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mode {
    /// Display name.
    pub name: String,
    /// Load, W.
    pub load: f64,
    /// Data produced, bit/s.
    pub data: f64,
    /// Unit array normal in RTN axes; `None` tracks the Sun.
    pub pointing: Option<Vector3<f64>>,
    /// Whether maneuvers and burns start.
    pub thrust: bool,
    /// Whether the transmitter downlinks.
    pub transmit: bool,
}

/// A permanent failure.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Failure {
    /// The array gives this fraction, in [0, 1), of its power.
    Array(f64),
    /// The battery keeps this fraction, in [0, 1), of its capacity.
    Battery(f64),
    /// No more downlink.
    Transmitter,
    /// No more maneuvers or burns.
    Thruster,
}

/// A subsystem state a [`Rule`] watches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Quantity {
    /// Stored energy, J.
    Energy,
    /// Stored data, bit.
    Data,
    /// Temperature, K.
    Temperature,
}

/// A level that changes the mode, or is only reported, when crossed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Rule {
    /// Display name.
    pub name: String,
    /// What is watched.
    pub quantity: Quantity,
    /// The level, in the quantity's unit.
    pub level: f64,
    /// Whether it fires on rising through the level, or on falling.
    pub rising: bool,
    /// The mode to enter, an index into [`Subsystems::modes`]; `None` reports only.
    pub mode: Option<u16>,
}

/// The subsystems a spacecraft declares.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Subsystems {
    /// Solar array.
    pub array: Option<Array>,
    /// Battery.
    pub battery: Option<Battery>,
    /// Data storage and transmitter.
    pub storage: Option<Storage>,
    /// Thermal node.
    pub thermal: Option<Thermal>,
    /// Modes, at least one; the first is the initial one.
    pub modes: Vec<Mode>,
    /// Automatic mode changes and reported levels.
    pub rules: Vec<Rule>,
}

/// The changing state of [`Subsystems`]: `Some` where the part is declared.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SubsystemState {
    /// Current mode, an index into [`Subsystems::modes`].
    pub mode: u16,
    /// Stored energy, J.
    pub energy: Option<f64>,
    /// Stored data, bit.
    pub data: Option<f64>,
    /// Temperature, K.
    pub temperature: Option<f64>,
}

/// The Sun seen from a spacecraft around one body.
pub struct Sunlight {
    ephemeris: Arc<Ephemeris>,
    edges: Vec<Eclipse>,
}

impl Sunlight {
    /// Shadowed by NAIF `centre`, the centre of the segments it is asked about; nothing shadows the Sun (10).
    pub fn new(ephemeris: Arc<Ephemeris>, centre: i32) -> Result<Self, EphemerisError> {
        unimplemented!()
    }

    /// The apparent Sun from the spacecraft, m in `s.frame`, and the visible fraction of its disc, at
    /// `s.epoch + t` s for y = [r; v]; `None` when `t` is not finite, a lookup fails or `s` has another centre.
    #[must_use]
    pub fn at(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> Option<(Vector3<f64>, f64)> {
        unimplemented!()
    }

    /// The boundaries of the umbra and the penumbra, in that order; empty for the Sun.
    #[must_use]
    pub fn edges(&self) -> &[Eclipse] {
        unimplemented!()
    }
}

/// What a spacecraft's subsystems see.
pub struct Environment {
    /// The Sun.
    pub sunlight: Sunlight,
    /// The contacts of [`Storage::stations`], in order.
    pub stations: Vec<Access>,
}
