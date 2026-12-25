//! Spacecraft subsystems: power, storage, thermal and modes (ADR 0050).

use crate::access::{Access, Station};
use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::event::{Eclipse, SUN, Shadow, shadow};
use crate::force::Segment;
use crate::radiation::SOLAR_LUMINOSITY;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::{f64::consts::PI, sync::Arc};

/// Stefan-Boltzmann constant, W/m^2/K^4 (CODATA 2018).
const SIGMA: f64 = 5.670374419e-8;

/// Solar flux at the Sun vector `sun`, m: W/m^2.
fn flux(sun: &Vector3<f64>) -> f64 {
    SOLAR_LUMINOSITY / (4.0 * PI * sun.norm_squared())
}

/// A flat solar array.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Array {
    /// Area, m^2.
    pub area: f64,
    /// Sunlight to electrical power, in (0, 1].
    pub efficiency: f64,
    /// Unit normal in body axes, whatever the mode's `pointing`, of a craft with a control; `None` follows the mode.
    pub normal_body: Option<Vector3<f64>>,
}

impl Array {
    /// Power, W, for the unit `normal` and the Sun from the spacecraft, m, in the same axes, with the fraction
    /// `lit` of the Sun's disc visible; zero from behind, NaN for a NaN input.
    #[must_use]
    pub fn power(&self, normal: &Vector3<f64>, sun: &Vector3<f64>, lit: f64) -> f64 {
        let cos = normal.dot(&sun.normalize());
        // Not `cos.max(0.0)`, which turns NaN into darkness.
        self.efficiency * self.area * flux(sun) * lit * if cos <= 0.0 { 0.0 } else { cos }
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
        if net < 0.0 { net / self.discharge } else { net * self.charge }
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
        let absorbed = self.absorptance * self.sun_area * flux(sun) * lit + heat;
        (absorbed - self.emissivity * SIGMA * self.area * temperature.powi(4)) / self.capacity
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
    /// The reaction wheel at this index of the control's wheels is out (ADR 0053).
    Wheel(u8),
    /// The thruster couple at this index of the control's couples is out (ADR 0053).
    Couple(u8),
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
    body: i32,
    radii: [f64; 2],
    edges: Vec<Eclipse>,
}

impl Sunlight {
    /// Shadowed by NAIF `centre`; the Sun, which shadows nothing, has no edges.
    pub fn new(ephemeris: Arc<Ephemeris>, centre: i32) -> Result<Self, EphemerisError> {
        let radii = [ephemeris.radius(centre)?, ephemeris.radius(SUN)?];
        let shadows = if centre == SUN { vec![] } else { vec![Shadow::Umbra, Shadow::Penumbra] };
        let edges = shadows.into_iter().map(|s| Eclipse::new(ephemeris.clone(), centre, s));
        let edges = edges.collect::<Result<_, _>>()?;
        Ok(Self { ephemeris, body: centre, radii, edges })
    }

    /// The ephemeris given to [`Sunlight::new`].
    #[must_use]
    pub fn ephemeris(&self) -> &Arc<Ephemeris> {
        &self.ephemeris
    }

    /// The apparent Sun from the spacecraft, m in `s.frame`, and the visible fraction of its disc, at
    /// `s.epoch + t` s for y = [r; v]; `None` when `s.frame` is not centred on the body given to
    /// [`Sunlight::new`], `t` is not finite or a lookup fails. From the Sun it is (-r, 1).
    #[must_use]
    pub fn at(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> Option<(Vector3<f64>, f64)> {
        let r = y.fixed_rows::<3>(0);
        if s.frame.centre != self.body {
            return None;
        }
        if self.body == SUN {
            return Some((-r, 1.0));
        }
        let (sun, discs) = shadow(&self.ephemeris, self.body, self.radii, s, t, y)?;
        Some((sun - r, 1.0 - discs.shadow_fraction()))
    }

    /// The boundaries of the umbra and the penumbra, in that order.
    #[must_use]
    pub fn edges(&self) -> &[Eclipse] {
        &self.edges
    }

    /// Radii of the body and the Sun, m, that shape the shadow; 0 around the Sun, which shadows nothing.
    #[must_use]
    pub fn radii(&self) -> [f64; 2] {
        if self.body == SUN { [0.0; 2] } else { self.radii }
    }
}

/// What a spacecraft's subsystems see.
pub struct Environment {
    /// The Sun.
    pub sunlight: Sunlight,
    /// The contacts of [`Storage::stations`], in order.
    pub stations: Vec<Access>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn the_radii_are_pck00011s_equatorial_and_zero_around_the_sun() {
        // pck00011.tpc, BODY399_RADII and BODY10_RADII, km: 6378.1366 and 695700. The Earth's in m is good to one rounding.
        let paths = ["DE440S", "GM_DE440", "PCK00011"]
            .map(|n| std::env::var(format!("APSIS_DATASET_{n}")).expect("dataset"));
        let [spk, gm, pck] = paths.each_ref().map(Path::new);
        let e = Arc::new(Ephemeris::load(&[spk], gm, pck).expect("kernels load"));
        let [earth, sun] = [399, 10].map(|c| Sunlight::new(e.clone(), c).expect("known").radii());
        approx::assert_relative_eq!(earth[0], 6_378_136.6, max_relative = 1e-15);
        approx::assert_relative_eq!(earth[1], 6.957e8, max_relative = 1e-15);
        assert_eq!(sun, [0.0; 2]);
    }
}
