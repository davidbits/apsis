//! The Orbit Ephemeris Message: segments of states and covariances (502.0-B-3 §5).

use super::{
    CcsdsError, Header, Line, Meta, header, header_lines, lines, meta, meta_lines, need, sci,
    tai_label,
};
use apsis_core::estimate::Covariance;
use apsis_core::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Matrix6, Vector3};
use std::io::{Read, Write};

/// One segment: its states in file order, all in one frame, and its covariances with their epochs.
#[derive(Clone, Debug, PartialEq)]
pub struct OemSegment {
    /// Position m and velocity m/s in the centre named by the segment and orientation 1 (ADR 0008).
    pub states: Vec<CartesianState>,
    /// Covariances of the segment's frame in SI (m^2, m^2/s, m^2/s^2), epochs as given.
    pub covariances: Vec<(Epoch, Covariance)>,
}

/// An OEM: one object, its segments in file order.
#[derive(Clone, Debug, PartialEq)]
pub struct Oem {
    /// Originator, creation date and object, shared by all segments.
    pub header: Header,
    /// Segments, which may overlap in time and differ in time system and frame.
    pub segments: Vec<OemSegment>,
}

/// The keys of the header, before the first `META_START`.
const HEAD: &str = "CCSDS_OEM_VERS CREATION_DATE ORIGINATOR MESSAGE_ID";
/// The keys of a metadata block; the skipped ones are `USEABLE_*` and `INTERPOLATION*`.
const META: &str = "OBJECT_NAME OBJECT_ID CENTER_NAME REF_FRAME TIME_SYSTEM START_TIME USEABLE_START_TIME \
    USEABLE_STOP_TIME STOP_TIME INTERPOLATION INTERPOLATION_DEGREE";

fn is(l: &Line, word: &str) -> bool {
    l.key.is_empty() && l.value == word
}
/// Refuses the first line whose key is not in `keys` or repeats an earlier one; a keyless line never is in `keys`.
fn only(l: &[Line], keys: &str) -> Result<(), CcsdsError> {
    let stray = l.iter().enumerate().find(|(i, x)| {
        !keys.split_whitespace().any(|k| k == x.key) || l[..*i].iter().any(|y| y.key == x.key)
    });
    stray.map_or(Ok(()), |(_, x)| Err(x.err()))
}
/// The numbers of the words of one data or covariance line (`Line::numbers` reads one value per key).
fn words(l: &Line, shift: i32) -> Result<Vec<f64>, CcsdsError> {
    l.value.split_whitespace().map(|w| l.word(w).number("", shift)).collect()
}
/// SI values as space-separated numbers with the exponent lowered by `shift` (3 for km, 6 for km^2).
fn row(v: impl Iterator<Item = f64>, shift: i32) -> Result<String, CcsdsError> {
    Ok(v.map(|x| sci(x, shift)).collect::<Result<Vec<_>, _>>()?.join(" "))
}
fn segment(meta_lines: &[Line], rest: &[Line]) -> Result<OemSegment, CcsdsError> {
    let meta = meta(meta_lines)?;
    let [start, stop] = ["START_TIME", "STOP_TIME"].map(|k| need(meta_lines, k)?.epoch(meta.scale));
    let span = start?..=stop?;
    let (data, cov) =
        rest.split_at(rest.iter().position(|l| is(l, "COVARIANCE_START")).unwrap_or(rest.len()));
    let mut states: Vec<CartesianState> = Vec::new();
    for l in data {
        let (epoch, v) = l
            .value
            .split_once(char::is_whitespace)
            .filter(|_| l.key.is_empty())
            .ok_or_else(|| l.err())?;
        let epoch = l.word(epoch).epoch(meta.scale)?;
        let v = words(&l.word(v), 3)?;
        if ![6, 9].contains(&v.len())
            || !span.contains(&epoch)
            || states.last().is_some_and(|s| s.epoch >= epoch)
        {
            return Err(l.err());
        }
        let vector = |r: &[f64]| meta.rotate(Vector3::from_column_slice(r));
        states.push(CartesianState {
            epoch,
            frame: meta.frame,
            position: vector(&v[..3]),
            velocity: vector(&v[3..6]),
        });
    }
    let covariances = match cov.split_first() {
        None => Vec::new(),
        Some((_, c)) => {
            let end = c.iter().position(|l| is(l, "COVARIANCE_STOP"));
            let (c, after) = c.split_at(end.ok_or(CcsdsError::Missing("COVARIANCE_STOP"))?);
            only(&after[1..], "")?;
            c.chunk_by(|_, b| b.key != "EPOCH")
                .map(|c| covariance(c, &meta))
                .collect::<Result<_, _>>()?
        }
    };
    Ok(OemSegment { states, covariances })
}
fn covariance(c: &[Line], meta: &Meta) -> Result<(Epoch, Covariance), CcsdsError> {
    let epoch = need(c, "EPOCH")?.epoch(meta.scale)?;
    if let Some(f) = c.iter().find(|l| l.key == "COV_REF_FRAME").filter(|f| f.value != meta.name) {
        return Err(CcsdsError::CovarianceFrame(f.value.clone()));
    }
    if let Some(l) = c.iter().find(|l| !["EPOCH", "COV_REF_FRAME", ""].contains(&l.key.as_str())) {
        return Err(l.err());
    }
    let rows: Vec<_> = c.iter().filter(|l| l.key.is_empty()).collect();
    if rows.len() != 6 {
        return Err(c[0].err());
    }
    let mut p = Matrix6::zeros();
    for (i, row) in rows.into_iter().enumerate() {
        let v = words(row, 6)?;
        if v.len() != i + 1 {
            return Err(row.err());
        }
        for (j, x) in v.into_iter().enumerate() {
            (p[(i, j)], p[(j, i)]) = (x, x);
        }
    }
    Ok((epoch, meta.covariance(&p)?))
}

/// Reads an OEM in KVN, version 2.0 or 3.0.
pub fn read_oem(mut input: impl Read) -> Result<Oem, CcsdsError> {
    let mut text = String::new();
    input.read_to_string(&mut text)?;
    let l = lines(&text)?;
    let mut blocks = l.split(|x| is(x, "META_START"));
    let head = blocks.next().unwrap_or_default();
    only(head, HEAD)?;
    let version = &need(head, "CCSDS_OEM_VERS")?.value;
    if !["2.0", "3.0"].contains(&version.as_str()) {
        return Err(CcsdsError::Version(version.clone()));
    }
    let blocks: Vec<_> = blocks
        .map(|b| {
            let stop = b.iter().position(|x| is(x, "META_STOP"));
            let (m, rest) = b.split_at(stop.ok_or(CcsdsError::Missing("META_STOP"))?);
            only(m, META).map(|()| (m, rest))
        })
        .collect::<Result<_, _>>()?;
    let first = blocks.first().ok_or(CcsdsError::Missing("META_START"))?.0;
    let header = header(&[head, first].concat())?;
    let same = |b: &[Line]| {
        ["OBJECT_NAME", "OBJECT_ID"].iter().try_for_each(|k| {
            let (own, shared) = (need(b, k)?, need(first, k)?);
            if own.value == shared.value { Ok(()) } else { Err(own.err()) }
        })
    };
    let segments = blocks.iter().map(|(m, rest)| same(m).and_then(|()| segment(m, &rest[1..])));
    Ok(Oem { header, segments: segments.collect::<Result<_, _>>()? })
}

/// Writes `m` as an OEM 3.0 in KVN: TAI epochs, GCRF for centre 399 else ICRF, SI numbers in km.
pub fn write_oem(mut out: impl Write, m: &Oem) -> Result<(), CcsdsError> {
    let mut t = vec!["CCSDS_OEM_VERS = 3.0".to_string()];
    t.extend(header_lines(&m.header));
    for seg in &m.segments {
        let [first, last] = [seg.states.first(), seg.states.last()]
            .map(|s| s.ok_or(CcsdsError::Missing("START_TIME")));
        let (first, last) = (first?, last?);
        if let Some(s) = seg.states.iter().find(|s| s.frame != first.frame) {
            return Err(CcsdsError::Unwritable(s.frame));
        }
        t.push("META_START".into());
        let reference = meta_lines(&mut t, &m.header, first.frame)?;
        t.extend(
            [("START_TIME", first), ("STOP_TIME", last)]
                .map(|(k, s)| format!("{k} = {}", tai_label(s.epoch))),
        );
        t.push("META_STOP".into());
        for s in &seg.states {
            let v = s.position.iter().chain(&s.velocity).copied();
            t.push(format!("{} {}", tai_label(s.epoch), row(v, 3)?));
        }
        if !seg.covariances.is_empty() {
            t.push("COVARIANCE_START".into());
            for (epoch, c) in &seg.covariances {
                t.push(format!("EPOCH = {}\nCOV_REF_FRAME = {reference}", tai_label(*epoch)));
                for i in 0..6 {
                    t.push(row((0..=i).map(|j| c.matrix()[(i, j)]), 6)?);
                }
            }
            t.push("COVARIANCE_STOP".into());
        }
    }
    Ok(out.write_all((t.join("\n") + "\n").as_bytes())?)
}
