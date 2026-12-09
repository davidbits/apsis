//! Trajectory export as CSV and fixed-record binary, bit-exact on read-back (ADR 0010, 0024): each sample
//! is a spacecraft's orbit and its propellant mass at the sample epoch.

use apsis_core::{frame::FrameId, state::CartesianState};
use apsis_sim::world::SpacecraftState;
use hifitime::{Duration, Epoch};
use std::io::{self, BufRead, BufReader, BufWriter, Read, Write};

/// The format version both writers write and both readers accept.
pub const VERSION: u16 = 2;

const MAGIC: &[u8; 8] = b"APSISTRJ";
const CSV_TAG: &str = "# apsis-trajectory";
const CSV_COLUMNS: [&str; 8] =
    ["et_ns", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "propellant_kg"];
const RECORD: usize = 64;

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

/// The epoch as `i64` ET nanoseconds since J2000, after checking the sample is in `frame`.
fn checked_et_ns(frame: FrameId, s: &CartesianState) -> Result<i64, TrajectoryError> {
    if s.frame != frame {
        return Err(TrajectoryError::FrameMismatch { expected: frame, found: s.frame });
    }
    i64::try_from(s.epoch.to_et_duration().total_nanoseconds())
        .map_err(|_| TrajectoryError::EpochOutOfRange)
}

fn sample(frame: FrameId, et_ns: i64, v: [f64; 7]) -> SpacecraftState {
    SpacecraftState {
        orbit: CartesianState {
            epoch: Epoch::from_et_duration(Duration::from_truncated_nanoseconds(et_ns)),
            frame,
            position: [v[0], v[1], v[2]].into(),
            velocity: [v[3], v[4], v[5]].into(),
        },
        propellant_mass: v[6],
    }
}

/// Writes `samples`, whose orbits are all in `frame`, as CSV: the `# apsis-trajectory` line, the column line
/// (`et_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg`), one row each.
pub fn write_csv<'a>(
    mut out: impl Write,
    frame: FrameId,
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    writeln!(out, "{CSV_TAG} {VERSION} {} {}", frame.centre, frame.orientation)?;
    let mut csv = csv::Writer::from_writer(out);
    csv.write_record(CSV_COLUMNS)?;
    for s in samples {
        let (p, v) = (s.orbit.position, s.orbit.velocity);
        let et_ns = checked_et_ns(frame, &s.orbit)?;
        csv.serialize((et_ns, p.x, p.y, p.z, v.x, v.y, v.z, s.propellant_mass))?;
    }
    csv.flush()?;
    Ok(())
}

/// Reads a CSV trajectory back, bit for bit.
pub fn read_csv(input: impl Read) -> Result<Vec<SpacecraftState>, TrajectoryError> {
    let mut input = BufReader::new(input);
    let mut line = String::new();
    input.read_line(&mut line)?;
    let mut fields = line
        .strip_prefix(CSV_TAG)
        .ok_or(TrajectoryError::NotTrajectory)?
        .split_whitespace()
        .map(str::parse::<i32>);
    let mut next = || fields.next().and_then(Result::ok).ok_or(TrajectoryError::NotTrajectory);
    let version = u16::try_from(next()?).map_err(|_| TrajectoryError::NotTrajectory)?;
    if version != VERSION {
        return Err(TrajectoryError::UnsupportedVersion(version));
    }
    let frame = FrameId { centre: next()?, orientation: next()? };
    csv::Reader::from_reader(input)
        .deserialize()
        .map(|row| {
            let (ns, x, y, z, vx, vy, vz, m) = row?;
            Ok(sample(frame, ns, [x, y, z, vx, vy, vz, m]))
        })
        .collect()
}

/// Writes `samples`, whose orbits are all in `frame`, as the 18-byte header and one 64-byte little-endian
/// record each: ET nanoseconds, position, velocity, then propellant at byte 56.
pub fn write_binary<'a>(
    out: impl Write,
    frame: FrameId,
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    let mut out = BufWriter::new(out);
    out.write_all(MAGIC)?;
    out.write_all(&VERSION.to_le_bytes())?;
    out.write_all(&frame.centre.to_le_bytes())?;
    out.write_all(&frame.orientation.to_le_bytes())?;
    for s in samples {
        out.write_all(&checked_et_ns(frame, &s.orbit)?.to_le_bytes())?;
        for x in s.orbit.to_vector().iter().chain([&s.propellant_mass]) {
            out.write_all(&x.to_le_bytes())?;
        }
    }
    Ok(out.flush()?)
}

/// Reads a binary trajectory back, bit for bit.
pub fn read_binary(input: impl Read) -> Result<Vec<SpacecraftState>, TrajectoryError> {
    let mut input = BufReader::new(input);
    let mut header = [0; 18];
    input.read_exact(&mut header)?;
    if &header[..8] != MAGIC {
        return Err(TrajectoryError::NotTrajectory);
    }
    let version = u16::from_le_bytes([header[8], header[9]]);
    if version != VERSION {
        return Err(TrajectoryError::UnsupportedVersion(version));
    }
    let word = |at: usize| i32::from_le_bytes(std::array::from_fn(|i| header[at + i]));
    let frame = FrameId { centre: word(10), orientation: word(14) };
    let mut states = Vec::new();
    let mut record = Vec::with_capacity(RECORD);
    loop {
        record.clear();
        input.by_ref().take(RECORD as u64).read_to_end(&mut record)?;
        match record.len() {
            0 => return Ok(states),
            RECORD => {}
            _ => return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into()),
        }
        let field = |k: usize| std::array::from_fn(|i| record[8 * k + i]);
        let et_ns = i64::from_le_bytes(field(0));
        let v = std::array::from_fn(|k| f64::from_le_bytes(field(k + 1)));
        states.push(sample(frame, et_ns, v));
    }
}
