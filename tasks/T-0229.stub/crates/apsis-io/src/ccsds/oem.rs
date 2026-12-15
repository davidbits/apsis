//! Stub of the CCSDS OEM for T-0228's tests (ADR 0041, OEM part); T-0229 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use super::{CcsdsError, Header};
use apsis_core::estimate::Covariance;
use apsis_core::state::CartesianState;
use hifitime::Epoch;
use std::io::{Read, Write};

/// One segment: its states in file order, all in one frame, and its covariances with their epochs.
#[derive(Clone, Debug, PartialEq)]
pub struct OemSegment {
    pub states: Vec<CartesianState>,
    pub covariances: Vec<(Epoch, Covariance)>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Oem {
    pub header: Header,
    pub segments: Vec<OemSegment>,
}

pub fn read_oem(input: impl Read) -> Result<Oem, CcsdsError> {
    unimplemented!()
}

pub fn write_oem(out: impl Write, m: &Oem) -> Result<(), CcsdsError> {
    unimplemented!()
}
