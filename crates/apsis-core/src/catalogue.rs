//! SGP4 propagation of catalogue elements (ADR 0042).
//!
//! Vallado's improved mode with WGS 72, the geopotential GP elements are fitted with (Vallado et al.,
//! AIAA 2006-6753). States are in TEME of date, [`FrameId::EARTH_TEME`]; `Ephemeris::transform` takes them to J2000.

use crate::{frame::FrameId, state::CartesianState, time};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use sgp4::{ElementsError, MinutesSinceEpoch};

/// Radius of the Earth in WGS 72, km: below it SGP4's orbit has decayed (Vallado's error 6).
const DECAY_RADIUS_KM: f64 = 6378.135;
const DEG: f64 = std::f64::consts::PI / 180.0;

/// SGP4 initialised from one set of mean elements.
#[derive(Clone, Debug)]
pub struct Sgp4 {
    constants: sgp4::Constants,
    epoch: Epoch,
    max_age: Duration,
}

/// A catalogue state with the epoch of the elements that produced it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Catalogue {
    /// Position, m, and velocity, m/s, in [`FrameId::EARTH_TEME`], at the asked epoch.
    pub state: CartesianState,
    /// Epoch of the mean elements.
    pub elements: Epoch,
}

/// Why SGP4 gave no state.
#[derive(Debug, thiserror::Error)]
pub enum CatalogueError {
    /// Eccentricity outside [0, 1) or a non-positive mean motion at the element epoch.
    #[error("elements: {0}")]
    Elements(#[from] ElementsError),
    /// Propagated eccentricity outside [0, 1), or a negative semi-latus rectum.
    #[error("diverged: {0}")]
    Diverged(#[from] sgp4::Error),
    /// The orbit is below the Earth's radius at the epoch.
    #[error("decayed at {epoch}")]
    Decayed {
        /// The asked epoch.
        epoch: Epoch,
    },
    /// The epoch is further than `max_age` from the elements.
    #[error("stale at {epoch}")]
    Stale {
        /// The asked epoch.
        epoch: Epoch,
    },
}

impl Sgp4 {
    /// Initialises SGP4 from mean elements, valid within `max_age` either side of their epoch.
    pub fn new(elements: &sgp4::Elements, max_age: Duration) -> Result<Self, CatalogueError> {
        let orbit = sgp4::Orbit::from_kozai_elements(
            &sgp4::WGS72,
            elements.inclination * DEG,
            elements.right_ascension * DEG,
            elements.eccentricity,
            elements.argument_of_perigee * DEG,
            elements.mean_anomaly * DEG,
            elements.mean_motion * (DEG / 4.0),
        )
        .map_err(ElementsError::from)?;
        let constants = sgp4::Constants::new(
            sgp4::WGS72,
            sgp4::iau_epoch_to_sidereal_time,
            elements.epoch(),
            elements.drag_term,
            orbit,
        )
        .map_err(ElementsError::from)?;
        let utc = elements.datetime.format("%Y-%m-%dT%H:%M:%S%.9fZ").to_string();
        // The text is well formed: chrono wrote it.
        let epoch = time::parse_utc(&utc).unwrap_or_else(|_| unreachable!());
        Ok(Self { constants, epoch, max_age })
    }

    /// Epoch of the mean elements.
    #[must_use]
    pub fn epoch(&self) -> Epoch {
        self.epoch
    }

    /// The TEME state at `epoch`, m and m/s.
    pub fn teme(&self, epoch: Epoch) -> Result<Catalogue, CatalogueError> {
        // TAI, not ET: hifitime subtracts in the left operand's scale and ET carries a periodic term (ADR 0042).
        let since = epoch.to_tai_duration() - self.epoch.to_tai_duration();
        if since.abs() > self.max_age {
            return Err(CatalogueError::Stale { epoch });
        }
        let p = self.constants.propagate(MinutesSinceEpoch(since.to_seconds() / 60.0))?;
        let [position, velocity] = [p.position, p.velocity].map(|v| Vector3::from(v) * 1e3);
        if position.norm() < DECAY_RADIUS_KM * 1e3 {
            return Err(CatalogueError::Decayed { epoch });
        }
        let state = CartesianState { epoch, frame: FrameId::EARTH_TEME, position, velocity };
        Ok(Catalogue { state, elements: self.epoch })
    }
}
