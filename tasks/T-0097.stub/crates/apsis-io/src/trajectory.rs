//! Trajectory export as CSV and fixed-record binary, bit-exact on read-back (ADR 0010, 0024): each sample
//! is a spacecraft's orbit and its propellant mass at the sample epoch.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use apsis_core::frame::FrameId;
use apsis_sim::world::SpacecraftState;
use std::io::{self, Read, Write};

/// The format version both writers write and both readers accept.
pub const VERSION: u16 = 2;


/// Why a trajectory cannot be written or read.
#[derive(Debug, thiserror::Error)]
pub enum TrajectoryError {
    /// The underlying reader or writer failed; a partial binary record is `UnexpectedEof`.
    #[error(transparent)]
    Io(#[from] io::Error),
    /// A CSV record is malformed.
    #[error(transparent)]
    Csv(#[from] csv::Error),
    /// The input does not start with the trajectory header or magic.
    #[error("not an Apsis trajectory")]
    NotTrajectory,
    /// The input declares a version this reader does not know.
    #[error("unsupported trajectory version {0}")]
    UnsupportedVersion(u16),
    /// A sample is not in the frame the file declares.
    #[error("sample frame {found:?} differs from the trajectory frame {expected:?}")]
    FrameMismatch {
        /// The frame given to the writer.
        expected: FrameId,
        /// The frame of the offending sample.
        found: FrameId,
    },
    /// An epoch does not fit `i64` ET nanoseconds since J2000 (about 1707 to 2292).
    #[error("epoch outside the range of ET nanoseconds in an i64")]
    EpochOutOfRange,
}

/// Writes `samples`, whose orbits are all in `frame`, as CSV: the `# apsis-trajectory` line, the column line
/// (`et_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg`), one row each.
pub fn write_csv<'a>(
    out: impl Write,
    frame: FrameId,
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    unimplemented!()
}

/// Reads a CSV trajectory back, bit for bit.
pub fn read_csv(input: impl Read) -> Result<Vec<SpacecraftState>, TrajectoryError> {
    unimplemented!()
}

/// Writes `samples`, whose orbits are all in `frame`, as the 18-byte header and one 64-byte little-endian
/// record each: ET nanoseconds, position, velocity, then propellant at byte 56.
pub fn write_binary<'a>(
    out: impl Write,
    frame: FrameId,
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    unimplemented!()
}

/// Reads a binary trajectory back, bit for bit.
pub fn read_binary(input: impl Read) -> Result<Vec<SpacecraftState>, TrajectoryError> {
    unimplemented!()
}
