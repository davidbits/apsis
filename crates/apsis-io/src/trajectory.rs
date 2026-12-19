//! Trajectory export as CSV and fixed-record binary, bit-exact on read-back (ADR 0010, 0024): each sample
//! is a spacecraft's orbit, its propellant mass and, if it has one, its attitude at the sample epoch. Also the state events of a run as CSV.

use apsis_core::{attitude::Attitude, frame::FrameId, state::CartesianState};
use apsis_sim::run::StateEvent;
use apsis_sim::world::{SpacecraftId, SpacecraftState};
use hifitime::{Duration, Epoch};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::io::{self, BufRead, BufReader, BufWriter, Read, Write};

/// The format version both writers write and both readers accept.
pub const VERSION: u16 = 3;

/// The version of the events file the writer writes and the reader accepts.
pub const EVENTS_VERSION: u16 = 2;

const MAGIC: &[u8; 8] = b"APSISTRJ";
const CSV_TAG: &str = "# apsis-trajectory";
const EVENTS_TAG: &str = "# apsis-events";
const CSV_COLUMNS: [&str; 8] =
    ["et_ns", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "propellant_kg"];
const ATTITUDE_COLUMNS: [&str; 7] = ["qx", "qy", "qz", "qw", "wx_rad_s", "wy_rad_s", "wz_rad_s"];
const EVENT_COLUMNS: &str =
    "et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s";
/// Bytes of a binary record without attitude, and the attitude's seven f64 added to it.
const RECORD: usize = 64;
const ATTITUDE_BYTES: usize = 56;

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
    /// An event names a spacecraft or detector that is not in the lists given: the name read, or the id
    /// to be written.
    #[error("unknown spacecraft or detector {0}")]
    UnknownName(String),
    /// Some samples have an attitude and others do not.
    #[error("samples differ in having an attitude")]
    AttitudeMismatch,
}

/// The epoch as `i64` ET nanoseconds since J2000, after checking the sample is in `frame`.
fn checked_et_ns(frame: FrameId, s: &CartesianState) -> Result<i64, TrajectoryError> {
    if s.frame != frame {
        return Err(TrajectoryError::FrameMismatch { expected: frame, found: s.frame });
    }
    i64::try_from(s.epoch.to_et_duration().total_nanoseconds())
        .map_err(|_| TrajectoryError::EpochOutOfRange)
}

/// `a` is the quaternion `(qx, qy, qz, qw)` then the rate, as written: the quaternion is not renormalised.
/// Peeks whether the trajectory has attitude: its first sample does.
fn has_attitude<'a, I: Iterator<Item = &'a SpacecraftState>>(
    samples: &mut std::iter::Peekable<I>,
) -> bool {
    samples.peek().is_some_and(|s| s.attitude.is_some())
}

fn sample(frame: FrameId, et_ns: i64, v: [f64; 7], a: Option<[f64; 7]>) -> SpacecraftState {
    SpacecraftState {
        orbit: CartesianState {
            epoch: Epoch::from_et_duration(Duration::from_truncated_nanoseconds(et_ns)),
            frame,
            position: [v[0], v[1], v[2]].into(),
            velocity: [v[3], v[4], v[5]].into(),
        },
        propellant_mass: v[6],
        covariance: None,
        attitude: a.map(|a| Attitude {
            orientation: UnitQuaternion::new_unchecked(Quaternion::new(a[3], a[0], a[1], a[2])),
            rate: Vector3::new(a[4], a[5], a[6]),
        }),
        subsystems: None,
    }
}

/// Reads the `<tag> <version> <centre> <orientation>` line, refusing any version but `want`.
fn read_header(
    input: &mut impl BufRead,
    (tag, want): (&str, u16),
) -> Result<FrameId, TrajectoryError> {
    let mut line = String::new();
    input.read_line(&mut line)?;
    let fields = line.strip_prefix(tag).ok_or(TrajectoryError::NotTrajectory)?.split_whitespace();
    let fields: Result<Vec<i32>, _> = fields.map(str::parse).collect();
    let Ok([version, centre, orientation]) = fields.as_deref() else {
        return Err(TrajectoryError::NotTrajectory);
    };
    match u16::try_from(*version) {
        Ok(v) if v == want => Ok(FrameId { centre: *centre, orientation: *orientation }),
        Ok(v) => Err(TrajectoryError::UnsupportedVersion(v)),
        Err(_) => Err(TrajectoryError::NotTrajectory),
    }
}

/// Writes `samples`, whose orbits are all in `frame`, as CSV: the `# apsis-trajectory` line, the column line
/// (`et_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg`, then `qx,qy,qz,qw,wx_rad_s,wy_rad_s,wz_rad_s` if
/// the first sample has an attitude), one row each. Every sample must match the first in having an attitude.
pub fn write_csv<'a>(
    mut out: impl Write,
    frame: FrameId,
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    let mut samples = samples.into_iter().peekable();
    let has = has_attitude(&mut samples);
    writeln!(out, "{CSV_TAG} {VERSION} {} {}", frame.centre, frame.orientation)?;
    let mut csv = csv::Writer::from_writer(out);
    csv.write_record(CSV_COLUMNS.iter().chain(ATTITUDE_COLUMNS.iter().filter(|_| has)))?;
    for s in samples {
        let (p, v, m) = (s.orbit.position, s.orbit.velocity, s.propellant_mass);
        let et_ns = checked_et_ns(frame, &s.orbit)?;
        match s.attitude {
            None if !has => csv.serialize((et_ns, p.x, p.y, p.z, v.x, v.y, v.z, m))?,
            Some(Attitude { orientation: q, rate: w }) if has => csv.serialize((
                et_ns, p.x, p.y, p.z, v.x, v.y, v.z, m, q.i, q.j, q.k, q.w, w.x, w.y, w.z,
            ))?,
            _ => return Err(TrajectoryError::AttitudeMismatch),
        }
    }
    csv.flush()?;
    Ok(())
}

/// Writes the covariance of each `(name, sample)` that has one, in the order given and in `frame` (SI): the
/// `# apsis-trajectory` line, the column line `et_ns,spacecraft,c11,c12,..,c66` (the 21 entries of the
/// upper triangle by rows), one row each, numbers in the shortest form that parses back to the same bits.
pub fn write_covariance_csv<'a>(
    mut out: impl Write,
    frame: FrameId,
    rows: impl IntoIterator<Item = (&'a str, &'a SpacecraftState)>,
) -> Result<(), TrajectoryError> {
    writeln!(out, "{CSV_TAG} {VERSION} {} {}", frame.centre, frame.orientation)?;
    let mut csv = csv::Writer::from_writer(out);
    let upper: Vec<_> = (0..6).flat_map(|i| (i..6).map(move |j| (i, j))).collect();
    csv.write_record(
        ["et_ns", "spacecraft"]
            .map(String::from)
            .into_iter()
            .chain(upper.iter().map(|(i, j)| format!("c{}{}", i + 1, j + 1))),
    )?;
    for (name, s) in rows {
        let Some(c) = s.covariance else { continue };
        let (p, et_ns) = (c.matrix(), checked_et_ns(frame, &s.orbit)?);
        csv.write_record(
            [et_ns.to_string(), name.to_string()]
                .into_iter()
                .chain(upper.iter().map(|&ij| p[ij].to_string())),
        )?;
    }
    Ok(csv.flush()?)
}

/// Reads a CSV trajectory back, bit for bit; the column line says whether it has attitude.
pub fn read_csv(input: impl Read) -> Result<Vec<SpacecraftState>, TrajectoryError> {
    let mut input = BufReader::new(input);
    let frame = read_header(&mut input, (CSV_TAG, VERSION))?;
    let mut csv = csv::Reader::from_reader(input);
    let has = match csv.headers()?.len() {
        8 => false,
        15 => true,
        _ => return Err(TrajectoryError::NotTrajectory),
    };
    csv.into_records()
        .map(|row| {
            let row = row?;
            if has {
                let (ns, x, y, z, vx, vy, vz, m, qx, qy, qz, qw, wx, wy, wz) =
                    row.deserialize(None)?;
                Ok(sample(frame, ns, [x, y, z, vx, vy, vz, m], Some([qx, qy, qz, qw, wx, wy, wz])))
            } else {
                let (ns, x, y, z, vx, vy, vz, m) = row.deserialize(None)?;
                Ok(sample(frame, ns, [x, y, z, vx, vy, vz, m], None))
            }
        })
        .collect()
}

/// Writes `samples`, whose orbits are all in `frame`, as the 19-byte header (magic, version, centre,
/// orientation, then byte 18: 1 if the first sample has an attitude, else 0) and one little-endian record each:
/// ET nanoseconds, position, velocity, propellant at byte 56 (64 bytes), and with attitude `qx, qy, qz, qw,
/// wx, wy, wz` after it (120 bytes). Every sample must match the first in having an attitude.
pub fn write_binary<'a>(
    out: impl Write,
    frame: FrameId,
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    let mut samples = samples.into_iter().peekable();
    let has = has_attitude(&mut samples);
    let mut out = BufWriter::new(out);
    out.write_all(MAGIC)?;
    out.write_all(&VERSION.to_le_bytes())?;
    out.write_all(&frame.centre.to_le_bytes())?;
    out.write_all(&frame.orientation.to_le_bytes())?;
    out.write_all(&[u8::from(has)])?;
    for s in samples {
        if s.attitude.is_some() != has {
            return Err(TrajectoryError::AttitudeMismatch);
        }
        out.write_all(&checked_et_ns(frame, &s.orbit)?.to_le_bytes())?;
        let attitude =
            s.attitude.iter().flat_map(|a| a.orientation.as_vector().iter().chain(&a.rate));
        for x in s.orbit.to_vector().iter().chain([&s.propellant_mass]).chain(attitude) {
            out.write_all(&x.to_le_bytes())?;
        }
    }
    Ok(out.flush()?)
}

/// Reads a binary trajectory back, bit for bit; byte 18 of the header says whether it has attitude.
pub fn read_binary(input: impl Read) -> Result<Vec<SpacecraftState>, TrajectoryError> {
    let mut input = BufReader::new(input);
    let mut header = [0; 19];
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
    let has = match header[18] {
        0 => false,
        1 => true,
        _ => return Err(TrajectoryError::NotTrajectory),
    };
    let size = RECORD + if has { ATTITUDE_BYTES } else { 0 };
    let mut states = Vec::new();
    let mut record = Vec::with_capacity(size);
    loop {
        record.clear();
        input.by_ref().take(size as u64).read_to_end(&mut record)?;
        if record.is_empty() {
            return Ok(states);
        }
        if record.len() != size {
            return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into());
        }
        let field = |k: usize| std::array::from_fn(|i| record[8 * k + i]);
        let float = |k: usize| f64::from_le_bytes(field(k));
        let v = std::array::from_fn(|k| float(k + 1));
        let a = has.then(|| std::array::from_fn(|k| float(k + 8)));
        states.push(sample(frame, i64::from_le_bytes(field(0)), v, a));
    }
}

fn name(list: &[String], id: u32) -> Result<&String, TrajectoryError> {
    list.get(id as usize).ok_or_else(|| TrajectoryError::UnknownName(id.to_string()))
}

/// Writes `events`, whose states are all in `frame`, as CSV: the `# apsis-events` line with the version and
/// the frame, the column line (`et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s`), one
/// row each in the order given. `spacecraft[id]` and `detectors[id]` are the names written, `other` is the
/// second spacecraft's of a pair's event and empty otherwise; `rising` is `true` or `false`.
pub fn write_events_csv<'a>(
    mut out: impl Write,
    frame: FrameId,
    spacecraft: &[String],
    detectors: &[String],
    events: impl IntoIterator<Item = &'a StateEvent>,
) -> Result<(), TrajectoryError> {
    writeln!(
        out,
        "{EVENTS_TAG} {EVENTS_VERSION} {} {}\n{EVENT_COLUMNS}",
        frame.centre, frame.orientation
    )?;
    let mut csv = csv::Writer::from_writer(out);
    for e in events {
        let (p, v) = (e.state.position, e.state.velocity);
        let et_ns = checked_et_ns(frame, &e.state)?;
        let (sc, det) = (name(spacecraft, e.spacecraft.0)?, name(detectors, e.detector)?);
        let other = e.other.map(|o| name(spacecraft, o.0)).transpose()?;
        let other = other.map_or("", String::as_str);
        csv.serialize((et_ns, sc, other, det, e.rising, p.x, p.y, p.z, v.x, v.y, v.z))?;
    }
    Ok(csv.flush()?)
}

/// Reads an events file back, bit for bit, mapping each name to its place in `spacecraft` or `detectors`.
pub fn read_events_csv(
    input: impl Read,
    spacecraft: &[String],
    detectors: &[String],
) -> Result<Vec<StateEvent>, TrajectoryError> {
    let mut input = BufReader::new(input);
    let frame = read_header(&mut input, (EVENTS_TAG, EVENTS_VERSION))?;
    let id = |list: &[String], name: &str| {
        let found = list.iter().zip(0..).find_map(|(n, i)| (n == name).then_some(i));
        found.ok_or_else(|| TrajectoryError::UnknownName(name.into()))
    };
    csv::Reader::from_reader(input)
        .deserialize::<(i64, String, String, String, bool, f64, f64, f64, f64, f64, f64)>()
        .map(|row| {
            let (ns, sc, other, det, rising, x, y, z, vx, vy, vz) = row?;
            Ok(StateEvent {
                spacecraft: SpacecraftId(id(spacecraft, &sc)?),
                detector: id(detectors, &det)?,
                rising,
                state: sample(frame, ns, [x, y, z, vx, vy, vz, 0.0], None).orbit,
                other: (!other.is_empty())
                    .then(|| id(spacecraft, &other).map(SpacecraftId))
                    .transpose()?,
            })
        })
        .collect()
}
