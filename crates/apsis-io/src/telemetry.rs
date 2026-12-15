//! Telemetry lines and the per-source sequence gate (ADR 0044).
//!
//! A line is one JSON object whose labels pass ADR 0041's OPM readers and whose covariance is the OPM's lower
//! triangle by rows. The gate admits lines in arrival order and counts gaps, repeats and late arrivals with RFC 4303's
//! anti-replay window (section 3.4.3), one `u128` per source.

use crate::ccsds::{CcsdsError, Line, Meta, meta, opm::lower};
use apsis_core::{
    estimate::{CovarianceError, EstimatedState, Provenance},
    filter::{Measurement, Observation},
    state::CartesianState,
};
use apsis_sim::{twin::Input, world::SpacecraftId};
use hifitime::Epoch;
use nalgebra::{Matrix6, Vector6};
use serde::{Deserialize, de::Error as _};
use std::{
    collections::{BTreeMap, btree_map::Entry},
    mem::take,
};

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
    Observe(WireObserve),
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

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WireObserve {
    spacecraft: u32,
    ref_frame: String,
    center_name: String,
    sigma_m: f64,
    position: Option<WirePosition>,
    range: Option<WireRange>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WirePosition {
    r_m: [f64; 3],
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WireRange {
    station_r_m: [f64; 3],
    station_v_m_s: [f64; 3],
    range_m: f64,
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
    /// An observation's `sigma_m` is zero or negative.
    #[error("sigma_m is not positive: {0}")]
    Sigma(f64),
}

fn estimate(e: &WireEstimate, meta: &Meta, epoch: Epoch) -> Result<Input, TelemetryError> {
    let mut p = Matrix6::zeros();
    for ((i, j), x) in lower().zip(e.covariance) {
        p[(i, j)] = x;
        p[(j, i)] = x;
    }
    let state = CartesianState {
        epoch,
        frame: meta.frame,
        position: meta.rotate(e.r_m.into()),
        velocity: meta.rotate(e.v_m_s.into()),
    };
    let covariance = meta.covariance(&p)?;
    let estimate = EstimatedState { state, covariance, provenance: Provenance::Given };
    Ok(Input::Estimate(SpacecraftId(e.spacecraft), estimate))
}

/// Parses one line: an estimate or an observation in SI, epoch in ET, as `read_opm` reads the same labels and vectors.
pub fn parse(line: &[u8], received: u64) -> Result<Record, TelemetryError> {
    let Wire { source, sequence, time_system, epoch, mut input } = serde_json::from_slice(line)?;
    let (centre, frame) = match &mut input {
        WireInput::Estimate(e) => (take(&mut e.center_name), take(&mut e.ref_frame)),
        WireInput::Observe(o) => (take(&mut o.center_name), take(&mut o.ref_frame)),
    };
    let label = |key: &str, value| Line { n: 0, key: key.into(), value, unit: None };
    let meta = meta(&[
        label("TIME_SYSTEM", time_system),
        label("CENTER_NAME", centre),
        label("REF_FRAME", frame),
    ])?;
    let epoch = label("EPOCH", epoch).epoch(meta.scale)?;
    let input = match input {
        WireInput::Estimate(e) => estimate(&e, &meta, epoch)?,
        WireInput::Observe(o) => {
            let sigma = o.sigma_m;
            if sigma <= 0.0 {
                return Err(TelemetryError::Sigma(sigma));
            }
            let measurement = match (o.position, o.range) {
                (Some(p), None) => Measurement::Position { r: meta.rotate(p.r_m.into()), sigma },
                (None, Some(r)) => {
                    let (s, w) =
                        (meta.rotate(r.station_r_m.into()), meta.rotate(r.station_v_m_s.into()));
                    let station = Vector6::new(s.x, s.y, s.z, w.x, w.y, w.z);
                    Measurement::Range { station, range: r.range_m, sigma }
                }
                _ => {
                    return Err(
                        serde_json::Error::custom("exactly one of position and range").into()
                    );
                }
            };
            let observation = Observation { epoch, frame: meta.frame, measurement };
            Input::Observe(SpacecraftId(o.spacecraft), observation)
        }
    };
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
    /// Numbers above a source's first and below its high mark, not delivered.
    pub missing: u64,
    /// Lines [`parse`] refused.
    pub invalid: u64,
}

/// Admits lines in arrival order, per source: the high mark, the first number and a bitmap of the seen (bit `k`: `high - k`).
#[derive(Default)]
pub struct Gate {
    windows: BTreeMap<String, (u64, u64, u128)>,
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
                    v.insert((n, n, 1));
                }
                Entry::Occupied(o) => {
                    let (high, first, seen) = o.into_mut();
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
                        // Every subtraction is for a number an earlier jump counted, and marks it seen; a saturated sum
                        // would take more than u64::MAX further lines to reach zero.
                        c.missing -= u64::from(n > *first);
                    }
                }
            }
        }
        c.delivered += 1;
        Some(record)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_saturates_over_sources_and_a_late_number_still_subtracts() {
        let line = |source: &str, n: u64| {
            format!(
                r#"{{"source":"{source}","sequence":{n},"time_system":"UTC","epoch":"2022-12-18T14:28:15","input":{{"observe":{{"spacecraft":0,"ref_frame":"GCRF","center_name":"EARTH","sigma_m":1.0,"position":{{"r_m":[1,2,3]}}}}}}}}"#
            )
        };
        let mut gate = Gate::default();
        for (source, n) in
            [("a", 0), ("b", 0), ("a", u64::MAX), ("b", u64::MAX), ("a", u64::MAX - 1)]
        {
            gate.admit(line(source, n).as_bytes());
        }
        assert_eq!((gate.counts.late, gate.counts.missing), (1, u64::MAX - 1));
    }
}
