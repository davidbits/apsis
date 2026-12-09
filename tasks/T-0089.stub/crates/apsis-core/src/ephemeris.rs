//! Planetary ephemerides, gravitational parameters, body radii and Earth orientation through `anise`
//! (ADR 0008, 0018, 0023).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::{frame::FrameId, state::CartesianState};
use anise::almanac::Almanac;
use anise::errors::AlmanacError;
use anise::math::cartesian::CartesianState as AniseState;
use anise::naif::kpl::{KPLValue, Parameter, parser::parse_file, tpc::TPCItem};
use anise::prelude::Frame;
use anise::structure::dataset::DataSetError;
use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};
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
    /// The planetary constants kernel could not be parsed.
    #[error("planetary constants kernel {path}")]
    PckKernel {
        /// The planetary constants kernel file.
        path: PathBuf,
        /// The parser's error.
        source: Box<DataSetError>,
    },
    /// The planetary constants kernel has no radii for this body.
    #[error("no radius for NAIF body {0}")]
    NoRadius(i32),
    /// The GM kernel has no value for this body.
    #[error("no GM for NAIF body {0}")]
    NoGm(i32),
    /// The kernels do not cover the body, centre or epoch, or the axes need a kernel not loaded.
    #[error("ephemeris lookup")]
    Lookup(#[source] Box<AlmanacError>),
}

/// anise works in km and km/s.
const KM: f64 = 1e3;

fn anise_frame(frame: FrameId) -> Frame {
    Frame::new(frame.centre, frame.orientation)
}

impl Ephemeris {
    /// Loads the `kernels` (SPKs and binary PCKs such as the Earth orientation kernel, in any order), the
    /// text GM kernel `gm` (NAIF `gm_de440.tpc`) and the text planetary
    /// constants kernel `pck` (NAIF `pck00011.tpc`), of which only the radii are read.
    pub fn load(kernels: &[&Path], gm: &Path, pck: &Path) -> Result<Self, EphemerisError> {
        unimplemented!()
    }

    /// Gravitational parameter of NAIF `body`, m^3/s^2.
    pub fn gm(&self, body: i32) -> Result<f64, EphemerisError> {
        unimplemented!()
    }

    /// Equatorial radius of NAIF `body`, m: the first value of its `RADII` in the planetary constants kernel.
    pub fn radius(&self, body: i32) -> Result<f64, EphemerisError> {
        unimplemented!()
    }

    /// The rotation from J2000 to `orientation` axes at `epoch`, and the angular velocity of those axes
    /// relative to J2000, in J2000 axes, rad/s. `Lookup` outside the coverage of the kernel that defines
    /// the axes.
    pub fn rotation(
        &self,
        orientation: i32,
        epoch: Epoch,
    ) -> Result<(Matrix3<f64>, Vector3<f64>), EphemerisError> {
        unimplemented!()
    }

    /// Geometric state of NAIF `body` relative to `frame.centre` in `frame.orientation` axes, m and m/s;
    /// in rotating axes the velocity is relative to those axes.
    pub fn state(
        &self,
        body: i32,
        frame: FrameId,
        epoch: Epoch,
    ) -> Result<CartesianState, EphemerisError> {
        unimplemented!()
    }

    /// The same state expressed in the frame `to`: another centre, other axes or both; into rotating axes
    /// the velocity becomes relative to those axes (R v + (dR/dt) r).
    pub fn transform(
        &self,
        state: &CartesianState,
        to: FrameId,
    ) -> Result<CartesianState, EphemerisError> {
        unimplemented!()
    }
}
