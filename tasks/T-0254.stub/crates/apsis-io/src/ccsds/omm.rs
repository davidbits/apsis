//! Stub of the OMM with `ELEMENT_SET_NO` and `REV_AT_EPOCH` for T-0253's tests; T-0254 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use super::{
    CcsdsError, Header, Line, SCALES, header, header_lines, kv, label, lines, need, numbers, sci,
};
use apsis_core::time::{format_utc, parse_utc};
use hifitime::{Epoch, TimeScale, Unit};
use std::io::{Read, Write};

/// SGP4 mean elements in TEME, in the file's units, as SGP4 takes them (ADR 0042).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeanElements {
    /// `EPOCH` as an ET epoch (ADR 0003), read in the file's time system.
    pub epoch: Epoch,
    /// `NORAD_CAT_ID`.
    pub norad_cat_id: u32,
    pub element_set_no: Option<u32>,
    pub rev_at_epoch: Option<u32>,
    /// `MEAN_MOTION`, rev/day.
    pub mean_motion_rev_per_day: f64,
    /// `ECCENTRICITY`.
    pub eccentricity: f64,
    /// `INCLINATION`, deg.
    pub inclination_deg: f64,
    /// `RA_OF_ASC_NODE`, deg.
    pub raan_deg: f64,
    /// `ARG_OF_PERICENTER`, deg.
    pub arg_of_pericenter_deg: f64,
    /// `MEAN_ANOMALY`, deg.
    pub mean_anomaly_deg: f64,
    /// `BSTAR`, 1/Earth radii.
    pub bstar_per_earth_radius: f64,
    /// `MEAN_MOTION_DOT` as written, rev/day^2. The standard's 4.2.4.7 note 2 says 2 times the TLE's field,
    /// `CelesTrak`'s practice the TLE's field: the file's value is kept, and SGP4 uses neither this nor the next.
    pub mean_motion_dot_rev_per_day2: f64,
    /// `MEAN_MOTION_DDOT` as written, rev/day^3. The standard's 4.2.4.7 note 2 says 6 times the TLE's field,
    /// `CelesTrak`'s practice the TLE's field: the file's value is kept.
    pub mean_motion_ddot_rev_per_day3: f64,
}
/// An OMM: the elements of one object in TEME about the Earth.
#[derive(Clone, Debug, PartialEq)]
pub struct Omm {
    /// Originator, creation date and object.
    pub header: Header,
    /// The mean elements.
    pub elements: MeanElements,
}
type Refuse = fn(String) -> CcsdsError;
pub fn read_omm(input: impl Read) -> Result<Omm, CcsdsError> {
    unimplemented!()
}
pub fn write_omm(mut out: impl Write, m: &Omm) -> Result<(), CcsdsError> {
    unimplemented!()
}
