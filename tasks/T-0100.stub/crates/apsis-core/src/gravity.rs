//! Non-spherical gravity from fully normalised spherical harmonics (ADR 0025).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ephemeris::Ephemeris;
use crate::force::{ForceModel, Segment};
use nalgebra::{Vector3, Vector6};
use std::io::{self, BufRead};
use std::sync::Arc;

/// A gravity field truncated to a degree and order, ready to evaluate.
#[derive(Clone, Debug, PartialEq)]
pub struct Harmonics {
    /// Gravitational parameter the coefficients are scaled by, m^3/s^2, from the file's header.
    pub gm: f64,
    /// Reference radius of the coefficients, m, from the file's header.
    pub radius: f64,
    degree: usize,
    order: usize,
    terms: Vec<[f64; 8]>,
}

/// Why a gravity field cannot be read.
#[derive(Debug, thiserror::Error)]
pub enum GravityError {
    /// The reader failed.
    #[error(transparent)]
    Io(#[from] io::Error),
    /// A header key is missing or unusable: the key.
    #[error("gravity field header: {0}")]
    Header(&'static str),
    /// A coefficient record is malformed or out of order: its line number, from 1.
    #[error("gravity field record at line {0}")]
    Record(usize),
    /// The truncation is not 2 <= degree <= max with order <= degree.
    #[error("degree {degree} and order {order} are outside 2..={max} with order <= degree")]
    Truncation {
        /// The degree asked for.
        degree: usize,
        /// The order asked for.
        order: usize,
        /// The file's largest degree.
        max: usize,
    },
}

impl Harmonics {
    /// Reads an ICGEM `.gfc` field with `norm fully_normalized`, up to `degree` and `order`, stopping at the
    /// first record above `degree`.
    pub fn read_gfc(gfc: impl BufRead, degree: usize, order: usize) -> Result<Self, GravityError> {
        unimplemented!()
    }

    /// Acceleration of degrees 2 to `degree`, m/s^2, at the body-fixed position `r`, m: no central term.
    #[must_use]
    pub fn acceleration(&self, r: &Vector3<f64>) -> Vector3<f64> {
        unimplemented!()
    }
}

/// The non-spherical gravity of the frame's central body: R^T field(R r) with R from the ephemeris. Adds
/// NaN when the rotation fails or `t` is not finite.
pub struct GravityField {
    harmonics: Arc<Harmonics>,
    ephemeris: Arc<Ephemeris>,
    orientation: i32,
}

impl GravityField {
    /// The field `harmonics` fixed to the NAIF `orientation` axes (3000 for the Earth's ITRF93).
    #[must_use]
    pub fn new(harmonics: Arc<Harmonics>, ephemeris: Arc<Ephemeris>, orientation: i32) -> Self {
        unimplemented!()
    }
}

impl ForceModel for GravityField {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        unimplemented!()
    }
}
