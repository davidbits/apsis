//! Trajectory export as CSV and fixed-record binary, bit-exact on read-back (ADR 0010, 0024): each sample
//! is a spacecraft's orbit, its propellant mass and, if it has one, its attitude at the sample epoch. Also the state events,
//! subsystem levels and mode changes of a run as CSV.

use crate::scenario::{ConstraintKind, ConstraintTerm};
use apsis_core::estimate::Covariance;
use apsis_core::subsystem::{self, Mode, Quantity, Rule, SubsystemState};
use apsis_core::{attitude::Attitude, frame::FrameId, state::CartesianState};
use apsis_sim::constraint::{Level, Violation};
use apsis_sim::optimise::Element;
use apsis_sim::run::StateEvent;
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix6, Quaternion, UnitQuaternion, Vector3};
use std::io::{self, BufRead, BufReader, BufWriter, Read, Write};

/// The format version both writers write and both readers accept.
pub const VERSION: u16 = 3;

/// The version of the events file the writer writes and the reader accepts.
pub const EVENTS_VERSION: u16 = 2;

/// The version of the violations and margins files the writer writes and the reader accepts.
pub const CONSTRAINTS_VERSION: u16 = 1;

const MAGIC: &[u8; 8] = b"APSISTRJ";
const CSV_TAG: &str = "# apsis-trajectory";
const EVENTS_TAG: &str = "# apsis-events";
const VIOLATIONS_TAG: &str = "# apsis-violations";
const MARGINS_TAG: &str = "# apsis-margins";
const CSV_COLUMNS: [&str; 8] =
    ["et_ns", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "propellant_kg"];
const ATTITUDE_COLUMNS: [&str; 7] = ["qx", "qy", "qz", "qw", "wx_rad_s", "wy_rad_s", "wz_rad_s"];
const VIOLATION_COLUMNS: &str = "constraint,spacecraft,start_et_ns,end_et_ns,worst,worst_et_ns";
const MARGIN_COLUMNS: &str = "constraint,spacecraft,unit,least,least_et_ns,violations";
const SUBSYSTEM_COLUMNS: &str = "et_ns,mode,energy_j,data_bit,temperature_k";
const CHANGE_COLUMNS: &str = "et_ns,spacecraft,crossing,mode";
const EVENT_COLUMNS: &str =
    "et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s";
/// Bytes of a binary record without attitude.
const RECORD: usize = 64;
/// Bytes the attitude's seven f64 add to a binary record.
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
    /// An event or change names a spacecraft, detector, crossing or mode that is not in the lists given: the
    /// name read, or the id to be written.
    #[error("unknown spacecraft, detector, crossing or mode {0}")]
    UnknownName(String),
    /// Some samples have an attitude and others do not.
    #[error("samples differ in having an attitude")]
    AttitudeMismatch,
    /// A sample given to the subsystems writer has no subsystem state.
    #[error("a sample has no subsystem state")]
    NoSubsystemState,
    /// The margins given are not one per constraint: (margins, constraints).
    #[error("{0} margins for {1} constraints")]
    MarginsLength(usize, usize),
    /// The plan has another digest than the one in the file's first line.
    #[error(
        "not a run of this scenario as it is now: edited since, or cut by `apsis predict --hours`"
    )]
    PlanMismatch,
    /// This line, from 1, is cut, has other columns or fields than its format, or a value that does not parse.
    #[error("line {0} is cut or malformed")]
    Malformed(usize),
}

pub(crate) fn et_ns(epoch: Epoch) -> Result<i64, TrajectoryError> {
    i64::try_from(epoch.to_et_duration().total_nanoseconds())
        .map_err(|_| TrajectoryError::EpochOutOfRange)
}

pub(crate) fn epoch(et_ns: i64) -> Epoch {
    Epoch::from_et_duration(Duration::from_truncated_nanoseconds(et_ns))
}

/// The epoch as `i64` ET nanoseconds since J2000, after checking the sample is in `frame`.
fn checked_et_ns(frame: FrameId, s: &CartesianState) -> Result<i64, TrajectoryError> {
    if s.frame != frame {
        return Err(TrajectoryError::FrameMismatch { expected: frame, found: s.frame });
    }
    et_ns(s.epoch)
}

/// `a` is the quaternion `(qx, qy, qz, qw)` then the rate, as written: the quaternion is not renormalised.
fn sample(frame: FrameId, et_ns: i64, v: [f64; 7], a: Option<[f64; 7]>) -> SpacecraftState {
    SpacecraftState {
        orbit: CartesianState {
            epoch: epoch(et_ns),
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
        control: None,
        phase: Phase::Free,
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
    let has = samples.peek().is_some_and(|s| s.attitude.is_some());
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

/// (row, column) of each covariance column.
pub(crate) fn upper() -> impl Iterator<Item = (usize, usize)> {
    (0..6).flat_map(|i| (i..6).map(move |j| (i, j)))
}

/// `et_ns,spacecraft`, the columns `between`, then `c11,c12,..,c66`.
pub(crate) fn covariance_columns(between: &[&str]) -> String {
    let entries = upper().map(|(i, j)| format!("c{}{}", i + 1, j + 1));
    let leading = ["et_ns", "spacecraft"].iter().chain(between).map(|&c| c.to_owned());
    leading.chain(entries).collect::<Vec<_>>().join(",")
}

/// The covariance of the 21 `values` of its columns, unchecked (see [`Covariance::pack`]).
pub(crate) fn unpack(values: [f64; 21]) -> Covariance {
    let mut p = Matrix6::zeros();
    upper().zip(values).for_each(|(ij, x)| p[ij] = x);
    Covariance::pack(&p)
}

/// The whole of `input`, whose every line must end in a newline: a file cut inside a line is refused.
pub(crate) fn whole(mut input: impl Read) -> Result<String, TrajectoryError> {
    let mut text = String::new();
    input.read_to_string(&mut text)?;
    if text.ends_with('\n') {
        Ok(text)
    } else {
        Err(TrajectoryError::Malformed(text.lines().count().max(1)))
    }
}

/// `row` of each record of `text` and its line number, after the first line and the line of `columns`.
pub(crate) fn rows<T>(
    text: &str,
    columns: &str,
    row: impl Fn(&csv::StringRecord, usize) -> Result<T, TrajectoryError>,
) -> Result<Vec<T>, TrajectoryError> {
    let body = text.split_once('\n').map_or("", |(_, body)| body);
    let mut csv = csv::Reader::from_reader(body.as_bytes());
    if csv.headers()?.iter().ne(columns.split(',')) {
        return Err(TrajectoryError::Malformed(2));
    }
    (3..)
        .zip(csv.records())
        .map(|(n, r)| row(&r.map_err(|_| TrajectoryError::Malformed(n))?, n))
        .collect()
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
    csv.write_record(covariance_columns(&[]).split(','))?;
    for (name, s) in rows {
        let Some(c) = s.covariance else { continue };
        let (p, et_ns) = (c.matrix(), checked_et_ns(frame, &s.orbit)?);
        csv.write_record(
            [et_ns.to_string(), name.to_string()]
                .into_iter()
                .chain(upper().map(|ij| p[ij].to_string())),
        )?;
    }
    Ok(csv.flush()?)
}

/// Reads a covariance file back, bit for bit and unchecked (see [`Covariance::pack`]), mapping each name to
/// its place in `spacecraft`.
pub fn read_covariance_csv(
    input: impl Read,
    spacecraft: &[String],
) -> Result<Vec<(SpacecraftId, Epoch, Covariance)>, TrajectoryError> {
    let text = whole(input)?;
    read_header(&mut text.as_bytes(), (CSV_TAG, VERSION))?;
    rows(&text, &covariance_columns(&[]), |r, n| {
        let (ns, sc, values): (i64, String, [f64; 21]) =
            r.deserialize(None).map_err(|_| TrajectoryError::Malformed(n))?;
        let id = spacecraft.iter().zip(0..).find_map(|(s, i)| (*s == sc).then_some(i));
        let id = id.ok_or_else(|| TrajectoryError::UnknownName(format!("{sc} at line {n}")))?;
        Ok((SpacecraftId(id), epoch(ns), unpack(values)))
    })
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
    let has = samples.peek().is_some_and(|s| s.attitude.is_some());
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
    let mut flag = [0];
    input.read_exact(&mut flag)?;
    let has = match flag[0] {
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

fn open_ns(e: Option<Epoch>) -> Result<Option<i64>, TrajectoryError> {
    e.map(et_ns).transpose()
}

pub(crate) fn unit(kind: &ConstraintKind) -> &'static str {
    use {
        Element::{Eccentricity, SemiMajorAxis},
        subsystem::Quantity::{Data, Energy, Temperature},
    };
    let ConstraintKind::Band(level, ..) = kind else { return "s" };
    match level {
        Level::Altitude(_) | Level::Range(_) | Level::Element(SemiMajorAxis, _) => "m",
        Level::Element(Eccentricity, _) => "1",
        Level::Element(..) => "rad",
        Level::Subsystem(Energy) => "J",
        Level::Subsystem(Data) => "bit",
        Level::Subsystem(Temperature) => "K",
    }
}

/// Writes the violations file (`# apsis-violations 1`, then `constraint,spacecraft,start_et_ns,end_et_ns,worst,
/// worst_et_ns`; an open start or end, or no least, is an empty field) and the margins file (`# apsis-margins 1`,
/// then `constraint,spacecraft,unit,least,least_et_ns,violations`, a row per term). `names[id]` is a spacecraft's
/// name, `v[k].constraint` and `least[i]` index `terms`; units: m, rad, s, `1` (eccentricity), J, bit, K.
pub fn write_constraints_csv(
    mut violations: impl Write,
    mut margins: impl Write,
    names: &[String],
    terms: &[ConstraintTerm],
    v: &[Violation],
    least: &[Option<(f64, Epoch)>],
) -> Result<(), TrajectoryError> {
    if least.len() != terms.len() {
        return Err(TrajectoryError::MarginsLength(least.len(), terms.len()));
    }
    let term = |i: usize| terms.get(i).ok_or_else(|| TrajectoryError::UnknownName(i.to_string()));
    writeln!(violations, "{VIOLATIONS_TAG} {CONSTRAINTS_VERSION}\n{VIOLATION_COLUMNS}")?;
    writeln!(margins, "{MARGINS_TAG} {CONSTRAINTS_VERSION}\n{MARGIN_COLUMNS}")?;
    let mut csv = csv::Writer::from_writer(violations);
    for x in v {
        let t = term(x.constraint)?;
        let sc = name(names, t.spacecraft.0)?;
        csv.serialize((&t.name, sc, open_ns(x.start)?, open_ns(x.end)?, x.worst, et_ns(x.at)?))?;
    }
    csv.flush()?;
    let mut csv = csv::Writer::from_writer(margins);
    for (i, (t, l)) in terms.iter().zip(least).enumerate() {
        let count = v.iter().filter(|x| x.constraint == i).count();
        let (value, at) = (l.map(|l| l.0), open_ns(l.map(|l| l.1))?);
        csv.serialize((&t.name, name(names, t.spacecraft.0)?, unit(&t.kind), value, at, count))?;
    }
    Ok(csv.flush()?)
}

/// Reads a violations file back, bit for bit, mapping each constraint name to its place in `terms`.
pub fn read_violations_csv(
    input: impl Read,
    terms: &[ConstraintTerm],
) -> Result<Vec<Violation>, TrajectoryError> {
    let mut input = BufReader::new(input);
    let mut line = String::new();
    input.read_line(&mut line)?;
    if line != format!("{VIOLATIONS_TAG} {CONSTRAINTS_VERSION}\n") {
        return Err(TrajectoryError::NotTrajectory);
    }
    csv::Reader::from_reader(input)
        .deserialize::<(String, String, Option<i64>, Option<i64>, f64, i64)>()
        .map(|row| {
            let (constraint, _, start, end, worst, at) = row?;
            let place = terms.iter().position(|t| t.name == constraint);
            Ok(Violation {
                constraint: place.ok_or(TrajectoryError::UnknownName(constraint))?,
                start: start.map(epoch),
                end: end.map(epoch),
                worst,
                at: epoch(at),
            })
        })
        .collect()
}

/// Writes the subsystem levels of `samples` as CSV: `# modes` and the names of `modes` in index order, the column
/// line `et_ns,mode,energy_j,data_bit,temperature_k`, one row per sample, each with a subsystem state; an absent part
/// is an empty field.
pub fn write_subsystems_csv<'a>(
    mut out: impl Write,
    modes: &[Mode],
    samples: impl IntoIterator<Item = &'a SpacecraftState>,
) -> Result<(), TrajectoryError> {
    let modes: Vec<_> = modes.iter().map(|m| m.name.as_str()).collect();
    writeln!(out, "# modes {}\n{SUBSYSTEM_COLUMNS}", modes.join(" "))?;
    let mut csv = csv::Writer::from_writer(out);
    for s in samples {
        let z = s.subsystems.ok_or(TrajectoryError::NoSubsystemState)?;
        csv.serialize((et_ns(s.orbit.epoch)?, z.mode, z.energy, z.data, z.temperature))?;
    }
    Ok(csv.flush()?)
}

/// Reads the states of a subsystems file back, one per row; a NaN reads as NaN.
pub fn read_subsystems_csv(input: impl Read) -> Result<Vec<SubsystemState>, TrajectoryError> {
    csv::ReaderBuilder::new()
        .comment(Some(b'#'))
        .from_reader(input)
        .deserialize::<(i64, u16, Option<f64>, Option<f64>, Option<f64>)>()
        .map(|row| {
            let (_, mode, energy, data, temperature) = row?;
            Ok(SubsystemState { mode, energy, data, temperature })
        })
        .collect()
}

/// `full:<quantity>`, `empty:<quantity>` or `rule:<name>`; `None` for a rule that is not in `rules`.
fn crossing_word(x: Crossing, rules: &[Rule]) -> Option<String> {
    let word = |q| match q {
        Quantity::Energy => "energy",
        Quantity::Data => "data",
        Quantity::Temperature => "temperature",
    };
    Some(match x {
        Crossing::Full(q) => format!("full:{}", word(q)),
        Crossing::Empty(q) => format!("empty:{}", word(q)),
        Crossing::Rule(j) => format!("rule:{}", rules.get(usize::from(j))?.name),
    })
}

/// Writes `changes` as CSV in the order given: the column line `et_ns,spacecraft,crossing,mode`, then each with its
/// spacecraft's name, `full:<quantity>`, `empty:<quantity>` or `rule:<name>`, and the name of the mode after it.
/// `craft[id]` is the spacecraft of `SpacecraftId(id)`.
pub fn write_changes_csv<'a>(
    mut out: impl Write,
    craft: &[SpacecraftConfig],
    changes: impl IntoIterator<Item = &'a Change>,
) -> Result<(), TrajectoryError> {
    writeln!(out, "{CHANGE_COLUMNS}")?;
    let mut csv = csv::Writer::from_writer(out);
    for c in changes {
        let unknown = || TrajectoryError::UnknownName(format!("{c:?}"));
        let k = craft.get(c.spacecraft.0 as usize).ok_or_else(unknown)?;
        let s = k.subsystems.as_ref().ok_or_else(unknown)?;
        let crossing = crossing_word(c.crossing, &s.rules).ok_or_else(unknown)?;
        let mode = s.modes.get(usize::from(c.mode)).ok_or_else(unknown)?;
        csv.serialize((et_ns(c.epoch)?, &k.name, crossing, &mode.name))?;
    }
    Ok(csv.flush()?)
}

/// Reads a changes file back, mapping each name to its place in `craft` and that spacecraft's subsystems.
pub fn read_changes_csv(
    input: impl Read,
    craft: &[SpacecraftConfig],
) -> Result<Vec<Change>, TrajectoryError> {
    csv::Reader::from_reader(input)
        .deserialize::<(i64, String, String, String)>()
        .map(|row| {
            let (ns, sc, word, after) = row?;
            let unknown = || TrajectoryError::UnknownName(format!("{sc} {word} {after}"));
            let (k, id) = craft.iter().zip(0..).find(|(k, _)| k.name == sc).ok_or_else(unknown)?;
            let s = k.subsystems.as_ref().ok_or_else(unknown)?;
            let quantities = [Quantity::Energy, Quantity::Data, Quantity::Temperature];
            let bounds =
                quantities.into_iter().flat_map(|q| [Crossing::Full(q), Crossing::Empty(q)]);
            let rules = (0..).zip(&s.rules).map(|(j, _)| Crossing::Rule(j));
            let crossing =
                bounds.chain(rules).find(|&x| crossing_word(x, &s.rules).as_ref() == Some(&word));
            let mode = (0..).zip(&s.modes).find_map(|(i, m)| (m.name == after).then_some(i));
            Ok(Change {
                spacecraft: SpacecraftId(id),
                epoch: epoch(ns),
                crossing: crossing.ok_or_else(unknown)?,
                mode: mode.ok_or_else(unknown)?,
            })
        })
        .collect()
}
