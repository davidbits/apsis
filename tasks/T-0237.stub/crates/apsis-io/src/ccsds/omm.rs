//! Stub of the CCSDS OMM for T-0236's tests (ADR 0041, OMM part); T-0237 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use super::{CcsdsError, Header};
use hifitime::Epoch;
use std::io::{Read, Write};

/// SGP4 mean elements in TEME, in the file's units, as SGP4 takes them (ADR 0042).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeanElements {
    pub epoch: Epoch,
    pub norad_cat_id: u32,
    pub mean_motion_rev_per_day: f64,
    pub eccentricity: f64,
    pub inclination_deg: f64,
    pub raan_deg: f64,
    pub arg_of_pericenter_deg: f64,
    pub mean_anomaly_deg: f64,
    pub bstar_per_earth_radius: f64,
    pub mean_motion_dot_rev_per_day2: f64,
    pub mean_motion_ddot_rev_per_day3: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Omm {
    pub header: Header,
    pub elements: MeanElements,
}

pub fn read_omm(input: impl Read) -> Result<Omm, CcsdsError> {
    unimplemented!()
}

pub fn write_omm(out: impl Write, m: &Omm) -> Result<(), CcsdsError> {
    unimplemented!()
}
