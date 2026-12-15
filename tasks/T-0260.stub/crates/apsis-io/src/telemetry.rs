//! Stub of the telemetry line parser and gate for T-0259's tests (ADR 0044); T-0260 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::ccsds::CcsdsError;
use apsis_core::estimate::CovarianceError;
use apsis_sim::twin::Input;
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    pub source: String,
    pub sequence: Option<u64>,
    pub received: u64,
    pub input: Input,
}

#[derive(Debug, thiserror::Error)]
pub enum TelemetryError {
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error(transparent)]
    Ccsds(#[from] CcsdsError),
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
    #[error("sigma_m is not positive: {0}")]
    Sigma(f64),
}

pub fn parse(line: &[u8], received: u64) -> Result<Record, TelemetryError> {
    unimplemented!()
}

pub const WINDOW: u64 = 128;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub lines: u64,
    pub delivered: u64,
    pub late: u64,
    pub duplicate: u64,
    pub expired: u64,
    pub missing: u64,
    pub invalid: u64,
}

#[derive(Default)]
pub struct Gate {
    windows: BTreeMap<String, (u64, u64, u128)>,
    pub counts: Counts,
}

impl Gate {
    pub fn admit(&mut self, line: &[u8]) -> Option<Record> {
        unimplemented!()
    }
}
