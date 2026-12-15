//! The record of a twin session (ADR 0040): the inputs as taken, each with the digest of the plan after it.
//! `APSISSES`, the snapshot version, ADR 0019's digest of the first plan and physics, then a `u32` length and
//! a postcard [`Frame`] per input.

use apsis_sim::run::Plan;
use apsis_sim::snapshot::{SnapshotError, VERSION, digest};
use apsis_sim::twin::Input;
use serde::Serialize;
use std::io::{Read, Write};

const MAGIC: &[u8] = b"APSISSES";
const HEADER: usize = 42;

/// An input as taken and the digest of the plan after it, `None` if refused.
pub type Frame = (Input, Option<[u8; 32]>);

/// Appends to a session record.
pub struct Recorder<W: Write>(W);

impl<W: Write> Recorder<W> {
    /// Writes the header of a record of a session that starts at `plan` under `physics`.
    pub fn new(mut out: W, plan: &Plan, physics: &impl Serialize) -> Result<Self, SnapshotError> {
        out.write_all(&[MAGIC, &VERSION.to_le_bytes(), &digest(plan, physics)?].concat())?;
        Ok(Self(out))
    }

    /// Writes and flushes `input` and the digest of the plan after it, `None` if it was refused.
    pub fn append(&mut self, input: &Input, plan: Option<[u8; 32]>) -> Result<(), SnapshotError> {
        let body = postcard::to_allocvec(&(input, plan))?;
        let length = u32::try_from(body.len()).map_err(|_| SnapshotError::Corrupt)?;
        self.0.write_all(&[&length.to_le_bytes(), &*body].concat())?;
        Ok(self.0.flush()?)
    }
}

/// Reads a record begun at the same `plan` and `physics`; a torn last frame is [`SnapshotError::Corrupt`].
pub fn read(
    mut input: impl Read,
    plan: &Plan,
    physics: &impl Serialize,
) -> Result<Vec<Frame>, SnapshotError> {
    let mut bytes = vec![];
    input.read_to_end(&mut bytes)?;
    if !bytes.starts_with(MAGIC) {
        return Err(SnapshotError::NotSnapshot);
    }
    let (header, mut rest) = bytes.split_at_checked(HEADER).ok_or(SnapshotError::Corrupt)?;
    let version = u16::from_le_bytes([header[8], header[9]]);
    if version != VERSION {
        return Err(SnapshotError::UnsupportedVersion(version));
    }
    if header[10..] != digest(plan, physics)? {
        return Err(SnapshotError::PlanMismatch);
    }
    let mut frames = vec![];
    while !rest.is_empty() {
        let (length, tail) = rest.split_first_chunk().ok_or(SnapshotError::Corrupt)?;
        let length = u32::from_le_bytes(*length) as usize;
        let (body, tail) = tail.split_at_checked(length).ok_or(SnapshotError::Corrupt)?;
        let Ok((frame, [])) = postcard::take_from_bytes(body) else {
            return Err(SnapshotError::Corrupt);
        };
        frames.push(frame);
        rest = tail;
    }
    Ok(frames)
}
