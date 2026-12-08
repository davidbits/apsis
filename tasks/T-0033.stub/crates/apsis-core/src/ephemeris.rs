//! Stub of the ephemeris API (ADR 0008): the signatures T-0033 implements and T-0032 tests.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::{frame::FrameId, state::CartesianState};
use anise::almanac::Almanac;
use anise::errors::AlmanacError;
use anise::structure::dataset::DataSetError;
use hifitime::Epoch;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Planetary ephemerides and gravitational parameters from pinned kernels; share it as `Arc<Ephemeris>`.
pub struct Ephemeris {
    almanac: Almanac,
    /// NAIF id to gravitational parameter, m^3/s^2.
    gm: BTreeMap<i32, f64>,
}

/// Why an ephemeris cannot be loaded or queried.
#[derive(Debug, thiserror::Error)]
pub enum EphemerisError {
    /// A kernel could not be loaded.
    #[error("kernel {path}")]
    Kernel {
        /// The kernel file.
        path: PathBuf,
        /// The loader's error.
        source: Box<AlmanacError>,
    },
    /// The GM kernel could not be parsed.
    #[error("GM kernel {path}")]
    GmKernel {
        /// The GM kernel file.
        path: PathBuf,
        /// The parser's error.
        source: Box<DataSetError>,
    },
    /// The GM kernel has no value for this body.
    #[error("no GM for NAIF body {0}")]
    NoGm(i32),
    /// The kernels do not cover the body, centre or epoch, or the axes need a kernel not loaded.
    #[error("ephemeris lookup")]
    Lookup(#[source] Box<AlmanacError>),
}

impl Ephemeris {
    /// Loads the SPK `kernels` and the text GM kernel `gm` (NAIF `gm_de440.tpc`).
    pub fn load(kernels: &[&Path], gm: &Path) -> Result<Self, EphemerisError> {
        unimplemented!()
    }

    /// Gravitational parameter of NAIF `body`, m^3/s^2.
    pub fn gm(&self, body: i32) -> Result<f64, EphemerisError> {
        unimplemented!()
    }

    /// Geometric state of NAIF `body` relative to `frame.centre` in `frame.orientation` axes, m and m/s.
    pub fn state(
        &self,
        body: i32,
        frame: FrameId,
        epoch: Epoch,
    ) -> Result<CartesianState, EphemerisError> {
        unimplemented!()
    }

    /// The same state expressed in the frame `to`: another centre, J2000 axes in Phase 1.
    pub fn transform(
        &self,
        state: &CartesianState,
        to: FrameId,
    ) -> Result<CartesianState, EphemerisError> {
        unimplemented!()
    }
}
