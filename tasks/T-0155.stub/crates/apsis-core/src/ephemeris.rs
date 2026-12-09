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
    /// NAIF id to equatorial radius, m.
    radii: BTreeMap<i32, f64>,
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
    /// An SPK segment `load` cannot use: not in J2000 (frame 1), or of a type anise does not evaluate.
    #[error("body {body} w.r.t. {centre}: SPK type {data_type} in frame {frame}")]
    Segment { body: i32, centre: i32, frame: i32, data_type: i32 },
}

/// A GM or radius the GM and constants kernels lack for a body (ADR 0032), m^3/s^2 and m.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct Body {
    pub naif_id: i32,
    pub gm: Option<f64>,
    pub radius: Option<f64>,
}

/// anise works in km and km/s.
const KM: f64 = 1e3;

fn anise_frame(frame: FrameId) -> Frame {
    Frame::new(frame.centre, frame.orientation)
}

impl Ephemeris {
    /// The same ephemeris with each body's given GM and radius added to those of the kernels.
    #[must_use]
    pub fn with_bodies(self, bodies: &[Body]) -> Self {
        unimplemented!()
    }

    /// Loads the `kernels` (SPKs and binary PCKs such as the Earth orientation kernel, in any order), the
    /// text GM kernel `gm` (NAIF `gm_de440.tpc`) and the text planetary
    /// constants kernel `pck` (NAIF `pck00011.tpc`), of which only the radii are read.
    pub fn load(kernels: &[&Path], gm: &Path, pck: &Path) -> Result<Self, EphemerisError> {
        let almanac = kernels.iter().try_fold(Almanac::default(), |almanac, path| {
            almanac.load(&path.to_string_lossy()).map_err(|e| EphemerisError::Kernel {
                path: path.to_path_buf(),
                source: Box::new(e),
            })
        })?;
        let items = parse_file::<_, TPCItem>(gm, false).map_err(|e| EphemerisError::GmKernel {
            path: gm.to_path_buf(),
            source: Box::new(e),
        })?;
        let gm = items
            .into_iter()
            .filter_map(|(id, item)| match item.data.get(&Parameter::GravitationalParameter) {
                Some(KPLValue::Float(mu)) => Some((id, mu * 1e9)),
                _ => None,
            })
            .collect();
        let radii: BTreeMap<_, _> = parse_file::<_, TPCItem>(pck, false)
            .map_err(|e| EphemerisError::PckKernel {
                path: pck.to_path_buf(),
                source: Box::new(e),
            })?
            .into_iter()
            .filter_map(|(id, item)| match item.data.get(&Parameter::Radii) {
                Some(KPLValue::Matrix(km)) => Some((id, km.first()? * KM)),
                _ => None,
            })
            .collect();
        // anise reads a binary kernel as an empty text one.
        if radii.is_empty() {
            let action = "no radii".into();
            let source = Box::new(DataSetError::Conversion { action });
            return Err(EphemerisError::PckKernel { path: pck.to_path_buf(), source });
        }
        Ok(Self { almanac, gm, radii })
    }

    /// Gravitational parameter of NAIF `body`, m^3/s^2.
    pub fn gm(&self, body: i32) -> Result<f64, EphemerisError> {
        self.gm.get(&body).copied().ok_or(EphemerisError::NoGm(body))
    }

    /// Equatorial radius of NAIF `body`, m: the first value of its `RADII` in the planetary constants kernel.
    pub fn radius(&self, body: i32) -> Result<f64, EphemerisError> {
        self.radii.get(&body).copied().ok_or(EphemerisError::NoRadius(body))
    }

    /// The rotation from J2000 to `orientation` axes at `epoch`, and the angular velocity of those axes
    /// relative to J2000, in J2000 axes, rad/s. `Lookup` outside the coverage of the kernel that defines
    /// the axes.
    pub fn rotation(
        &self,
        orientation: i32,
        epoch: Epoch,
    ) -> Result<(Matrix3<f64>, Vector3<f64>), EphemerisError> {
        let j2000 = FrameId::EARTH_J2000;
        let to = FrameId { orientation, ..j2000 };
        let dcm = self.almanac.rotate(anise_frame(j2000), anise_frame(to), epoch).map_err(|e| {
            EphemerisError::Lookup(Box::new(AlmanacError::Orientation {
                action: "rotation",
                source: Box::new(e),
            }))
        })?;
        // anise gives dR/dt R^T = -[R w]x, so R w; inertial axes carry no derivative.
        let w = dcm.angular_velocity_rad_s().unwrap_or_default();
        Ok((dcm.rot_mat, dcm.rot_mat.transpose() * w))
    }

    /// Geometric state of NAIF `body` relative to `frame.centre` in `frame.orientation` axes, m and m/s;
    /// in rotating axes the velocity is relative to those axes.
    pub fn state(
        &self,
        body: i32,
        frame: FrameId,
        epoch: Epoch,
    ) -> Result<CartesianState, EphemerisError> {
        // SPK segments are in J2000 axes; the observer's axes make anise rotate, or refuse.
        let target = Frame::new(body, FrameId::EARTH_J2000.orientation);
        let state = self
            .almanac
            .transform(target, anise_frame(frame), epoch, None)
            .map_err(|e| EphemerisError::Lookup(Box::new(e)))?;
        Ok(CartesianState {
            epoch,
            frame,
            position: state.radius_km * KM,
            velocity: state.velocity_km_s * KM,
        })
    }

    /// The same state expressed in the frame `to`: another centre, other axes or both; into rotating axes
    /// the velocity becomes relative to those axes (R v + (dR/dt) r).
    pub fn transform(
        &self,
        state: &CartesianState,
        to: FrameId,
    ) -> Result<CartesianState, EphemerisError> {
        let [r, v] = [state.position / KM, state.velocity / KM];
        let from =
            AniseState::new(r.x, r.y, r.z, v.x, v.y, v.z, state.epoch, anise_frame(state.frame));
        let out = self
            .almanac
            .transform_to(from, anise_frame(to), None)
            .map_err(|e| EphemerisError::Lookup(Box::new(e)))?;
        Ok(CartesianState {
            epoch: state.epoch,
            frame: to,
            position: out.radius_km * KM,
            velocity: out.velocity_km_s * KM,
        })
    }
}
