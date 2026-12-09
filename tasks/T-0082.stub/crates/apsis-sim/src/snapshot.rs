//! Snapshot of a run in progress: one `RunCheckpoint` in a versioned, checksummed file (ADR 0019).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::run::{Plan, RunCheckpoint};
use serde::Serialize;
use std::io::{self, Read, Write};

/// Format version; any change to an encoded type bumps it, and a reader reads exactly this one.
pub const VERSION: u16 = 1;

/// Why a snapshot could not be written or read.
#[derive(Debug, thiserror::Error)]
pub enum SnapshotError {
    /// The reader or writer failed.
    #[error(transparent)]
    Io(#[from] io::Error),
    /// The body did not encode, or did not decode although its checksum matched.
    #[error(transparent)]
    Encoding(#[from] postcard::Error),
    /// The file does not start with the snapshot magic.
    #[error("not an Apsis snapshot")]
    NotSnapshot,
    /// The file has another format version.
    #[error("unsupported snapshot version {0}")]
    UnsupportedVersion(u16),
    /// The checksum does not match, or bytes are missing or left over.
    #[error("corrupt snapshot")]
    Corrupt,
    /// The snapshot was taken under another plan or other forces.
    #[error("the snapshot belongs to another plan or other forces")]
    PlanMismatch,
}

/// Writes `at`, a checkpoint of a run of `plan` under the forces that `forces` describes.
pub fn write(
    out: impl Write,
    plan: &Plan,
    forces: &impl Serialize,
    at: &RunCheckpoint,
) -> Result<(), SnapshotError> {
    unimplemented!()
}

/// Reads a checkpoint written for the same `plan` and `forces`, to give to `Run::resume`.
pub fn read(
    input: impl Read,
    plan: &Plan,
    forces: &impl Serialize,
) -> Result<RunCheckpoint, SnapshotError> {
    unimplemented!()
}
