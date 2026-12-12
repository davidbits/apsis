//! Stub of `apsis_io::ccsds` for T-0215's tests (ADR 0041, OPM part); T-0216 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use apsis_core::estimate::{Covariance, CovarianceError};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::ImpulsiveManeuver;
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch};
use std::io::{self, Read, Write};

#[derive(Clone, Debug, PartialEq)]
pub struct Header {
    pub originator: String,
    pub created: Epoch,
    pub object_name: String,
    pub object_id: String,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OpmManeuver {
    pub burn: ImpulsiveManeuver,
    pub duration: Duration,
    pub delta_mass: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Opm {
    pub header: Header,
    pub state: CartesianState,
    pub covariance: Option<Covariance>,
    pub maneuvers: Vec<OpmManeuver>,
}

#[derive(Debug, thiserror::Error)]
pub enum CcsdsError {
    #[error("io: {0}")]
    Io(#[from] io::Error),
    #[error("xml")]
    Xml,
    #[error("version {0}")]
    Version(String),
    #[error("line {line}: {text}")]
    Kvn { line: usize, text: String },
    #[error("missing {0}")]
    Missing(&'static str),
    #[error("leap second at line {line}")]
    LeapSecond { line: usize },
    #[error("time system {0}")]
    TimeSystem(String),
    #[error("frame {0}")]
    Frame(String),
    #[error("covariance frame {0}")]
    CovarianceFrame(String),
    #[error("maneuver frame {0}")]
    ManeuverFrame(String),
    #[error("centre {0}")]
    Centre(String),
    #[error("theory {0}")]
    Theory(String),
    #[error("covariance: {0}")]
    Covariance(#[from] CovarianceError),
    #[error("unwritable frame {0:?}")]
    Unwritable(FrameId),
    #[error("non-finite value")]
    NonFinite,
}

pub fn read_opm(input: impl Read) -> Result<Opm, CcsdsError> {
    unimplemented!()
}

pub fn write_opm(out: impl Write, m: &Opm) -> Result<(), CcsdsError> {
    unimplemented!()
}
