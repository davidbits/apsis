//! Telemetry lines and the per-source sequence gate (ADR 0044).
//!
//! A line is one JSON object whose labels pass ADR 0041's OPM readers and whose covariance is the OPM's lower
//! triangle by rows. The gate admits lines in arrival order and counts gaps, repeats and late arrivals with RFC 4303's
//! anti-replay window (section 3.4.3), one `u128` per source.

use crate::ccsds::{CcsdsError, Line, meta, opm::lower};
use apsis_core::{
    estimate::{CovarianceError, EstimatedState, Provenance},
    state::CartesianState,
};
use apsis_sim::{twin::Input, world::SpacecraftId};
use nalgebra::Matrix6;
use serde::Deserialize;
use std::collections::{BTreeMap, btree_map::Entry};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Wire {
    source: String,
    sequence: Option<u64>,
    time_system: String,
    epoch: String,
    input: WireInput,
}
#[derive(Deserialize)]
#[serde(rename_all = "lowercase")]
enum WireInput {
    Estimate(WireEstimate),
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WireEstimate {
    spacecraft: u32,
    ref_frame: String,
    center_name: String,
    r_m: [f64; 3],
    v_m_s: [f64; 3],
    covariance: [f64; 21],
}

/// One admitted line.
#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    /// The producer's name; sequence numbers are per source.
    pub source: String,
    /// The producer's sequence number, if it numbers its lines.
    pub sequence: Option<u64>,
    /// The line's 0-based index among its gate's lines, invalid ones included.
    pub received: u64,
    /// What the line says, to feed the twin.
    pub input: Input,
}

/// Why a line was refused.
#[derive(Debug, thiserror::Error)]
pub enum TelemetryError {
    /// Not a JSON object of the wire: syntax, a missing, unknown or mistyped field, a wrong array length.
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    /// A label or epoch an OPM would refuse.
    #[error(transparent)]
    Ccsds(#[from] CcsdsError),
    /// The matrix is not a covariance.
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
}

/// Parses one line: an estimate in SI, epoch in ET, given, as `read_opm` reads the same state.
pub fn parse(line: &[u8], received: u64) -> Result<Record, TelemetryError> {
    let Wire { source, sequence, time_system, epoch, input: WireInput::Estimate(e) } =
        serde_json::from_slice(line)?;
    let label = |key: &str, value| Line { n: 0, key: key.into(), value, unit: None };
    let labels = [
        label("TIME_SYSTEM", time_system),
        label("CENTER_NAME", e.center_name),
        label("REF_FRAME", e.ref_frame),
    ];
    let meta = meta(&labels)?;
    let mut p = Matrix6::zeros();
    for ((i, j), x) in lower().zip(e.covariance) {
        p[(i, j)] = x;
        p[(j, i)] = x;
    }
    let state = CartesianState {
        epoch: label("EPOCH", epoch).epoch(meta.scale)?,
        frame: meta.frame,
        position: meta.rotate(e.r_m.into()),
        velocity: meta.rotate(e.v_m_s.into()),
    };
    let estimate =
        EstimatedState { state, covariance: meta.covariance(&p)?, provenance: Provenance::Given };
    let input = Input::Estimate(SpacecraftId(e.spacecraft), estimate);
    Ok(Record { source, sequence, received, input })
}

/// Sequence numbers a source's window holds: the high mark and the 127 below it.
pub const WINDOW: u64 = 128;

/// What a gate has seen. `lines = delivered + duplicate + expired + invalid`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Every line given to the gate.
    pub lines: u64,
    /// Lines passed on, `late` ones included.
    pub delivered: u64,
    /// Delivered lines that filled a gap below their source's high mark.
    pub late: u64,
    /// Lines whose sequence number was already delivered.
    pub duplicate: u64,
    /// Lines [`WINDOW`] or more below their source's high mark.
    pub expired: u64,
    /// Numbers skipped by a jump and not yet filled by a late line.
    pub missing: u64,
    /// Lines [`parse`] refused.
    pub invalid: u64,
}

/// Admits lines in arrival order, per source: the high mark and a bitmap of the seen (bit `k`: `high - k`).
#[derive(Default)]
pub struct Gate {
    windows: BTreeMap<String, (u64, u128)>,
    /// What the gate has counted so far.
    pub counts: Counts,
}

impl Gate {
    /// The line's record, or `None` if it is invalid, a duplicate or expired; every case is counted.
    pub fn admit(&mut self, line: &[u8]) -> Option<Record> {
        let c = &mut self.counts;
        c.lines += 1;
        let Ok(record) = parse(line, c.lines - 1) else {
            c.invalid += 1;
            return None;
        };
        if let Some(n) = record.sequence {
            match self.windows.entry(record.source.clone()) {
                Entry::Vacant(v) => {
                    v.insert((n, 1));
                }
                Entry::Occupied(o) => {
                    let (high, seen) = o.into_mut();
                    if n > *high {
                        let jump = n - *high;
                        c.missing = c.missing.saturating_add(jump - 1);
                        *seen = if jump >= WINDOW { 1 } else { *seen << jump | 1 };
                        *high = n;
                    } else if *high - n >= WINDOW {
                        c.expired += 1;
                        return None;
                    } else if *seen >> (*high - n) & 1 == 1 {
                        c.duplicate += 1;
                        return None;
                    } else {
                        *seen |= 1 << (*high - n);
                        c.late += 1;
                        c.missing = c.missing.saturating_sub(1);
                    }
                }
            }
        }
        c.delivered += 1;
        Some(record)
    }
}
