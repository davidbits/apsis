//! CCSDS Orbit Data Messages in KVN (502.0-B-3, ADR 0041): SI numbers rounded once (OMM elements stay in the file's units); OPM and OEM epochs are TAI labels, OMM epochs UTC labels (second 60 inside a leap second).

mod oem;
mod omm;
pub(crate) mod opm;

use apsis_core::estimate::{Covariance, CovarianceError};
use apsis_core::frame::FrameId;
use apsis_core::time::{TimeError, format_utc, parse_utc};
use hifitime::{Epoch, TimeScale};
use nalgebra::{Matrix2, Matrix3, Matrix6, Rotation3, Vector3};

pub use oem::{Oem, OemSegment, read_oem, write_oem};
pub use omm::{MeanElements, Omm, read_omm, write_omm};
pub use opm::{Opm, OpmManeuver, read_opm, write_opm};

/// Message header.
#[derive(Clone, Debug, PartialEq)]
pub struct Header {
    /// `ORIGINATOR`: the creating organisation.
    pub originator: String,
    /// `CREATION_DATE`, always read and written as a UTC label.
    pub created: Epoch,
    /// `OBJECT_NAME`.
    pub object_name: String,
    /// `OBJECT_ID`, e.g. the international designator.
    pub object_id: String,
}

/// Why a message was refused or cannot be written.
#[derive(Debug, thiserror::Error)]
pub enum CcsdsError {
    /// The stream failed or is not UTF-8.
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    /// The input is XML, which is not read.
    #[error("xml is not read")]
    Xml,
    /// `CCSDS_*_VERS` is not 2.0 or 3.0.
    #[error("version {0}")]
    Version(String),
    /// A line that is not KVN, or has an unknown key, a bad number, unit or epoch (1-based `line`).
    #[error("line {line}: {text}")]
    Kvn {
        /// 1-based line number.
        line: usize,
        /// The key and value of the line.
        text: String,
    },
    /// A required key is absent.
    #[error("missing {0}")]
    Missing(&'static str),
    /// A UTC epoch with second 60 at 1-based `line`: any in an OPM or OEM, one outside an inserted leap second in an OMM.
    #[error("leap second at line {line}")]
    LeapSecond {
        /// 1-based line number.
        line: usize,
    },
    /// A `TIME_SYSTEM` other than UTC, TAI, TT, GPS or TDB.
    #[error("time system {0}")]
    TimeSystem(String),
    /// A `REF_FRAME` other than ICRF, GCRF or EME2000; in an OMM, other than TEME.
    #[error("frame {0}")]
    Frame(String),
    /// A `COV_REF_FRAME` other than `REF_FRAME`.
    #[error("covariance frame {0}")]
    CovarianceFrame(String),
    /// A `MAN_REF_FRAME` that is neither RTN nor `REF_FRAME`.
    #[error("maneuver frame {0}")]
    ManeuverFrame(String),
    /// A `CENTER_NAME` that is not a NAIF body name of `de440s`; in an OMM, anything but EARTH.
    #[error("centre {0}")]
    Centre(String),
    /// An OMM `MEAN_ELEMENT_THEORY` other than SGP/SGP4, SGP4 or SGP.
    #[error("theory {0}")]
    Theory(String),
    /// The matrix is not a covariance.
    #[error("covariance: {0}")]
    Covariance(#[from] CovarianceError),
    /// A state frame with no CCSDS name: not orientation 1, or a centre outside the table.
    #[error("unwritable frame {0:?}")]
    Unwritable(FrameId),
    /// A NaN or infinite value.
    #[error("non-finite value")]
    NonFinite,
}

const SCALES: [(&str, TimeScale); 5] = [
    ("UTC", TimeScale::UTC),
    ("TAI", TimeScale::TAI),
    ("TT", TimeScale::TT),
    ("GPS", TimeScale::GPST),
    ("TDB", TimeScale::ET),
];
const CENTRES: [(&str, i32); 15] = [
    ("SOLAR SYSTEM BARYCENTER", 0),
    ("MERCURY BARYCENTER", 1),
    ("VENUS BARYCENTER", 2),
    ("EARTH BARYCENTER", 3),
    ("MARS BARYCENTER", 4),
    ("JUPITER BARYCENTER", 5),
    ("SATURN BARYCENTER", 6),
    ("URANUS BARYCENTER", 7),
    ("NEPTUNE BARYCENTER", 8),
    ("PLUTO BARYCENTER", 9),
    ("SUN", 10),
    ("MERCURY", 199),
    ("VENUS", 299),
    ("MOON", 301),
    ("EARTH", 399),
];

#[derive(Clone)]
pub(crate) struct Line {
    pub(crate) n: usize,
    pub(crate) key: String,
    pub(crate) value: String,
    pub(crate) unit: Option<String>,
}
fn lines(text: &str) -> Result<Vec<Line>, CcsdsError> {
    if text.trim_start().starts_with('<') {
        return Err(CcsdsError::Xml);
    }
    let rows = text.lines().enumerate().map(|(i, l)| (i + 1, l.trim()));
    rows.filter(|(_, l)| !l.is_empty() && !l.starts_with("COMMENT"))
        .map(|(n, text)| {
            // A line without `=` (a data line or keyword of an OEM) has an empty key and the whole line as value.
            let (key, rest) = text.split_once('=').unwrap_or(("", text));
            // Only a keyed line has a unit field: a data line or covariance row ending in `[m]` fails to parse.
            let unit = rest.trim().strip_suffix(']').and_then(|r| r.split_once('['));
            let (value, unit) = match unit.filter(|_| !key.is_empty()) {
                Some((v, u)) => (v.trim(), Some(u.trim().into())),
                None => (rest.trim(), None),
            };
            Ok(Line { n, key: key.trim().into(), value: value.into(), unit })
        })
        .collect()
}
fn need<'a>(l: &'a [Line], key: &'static str) -> Result<&'a Line, CcsdsError> {
    l.iter().find(|x| x.key == key).ok_or(CcsdsError::Missing(key))
}

/// The values of `keys`, each in its unit, in SI after moving the exponent by `shift`.
fn numbers(
    l: &[Line],
    keys: &[&'static str],
    units: &[&str],
    shift: i32,
) -> Result<Vec<f64>, CcsdsError> {
    keys.iter().zip(units).map(|(k, u)| need(l, k)?.number(u, shift)).collect()
}
impl Line {
    fn err(&self) -> CcsdsError {
        let eq = if self.key.is_empty() { "" } else { " = " };
        CcsdsError::Kvn { line: self.n, text: format!("{}{eq}{}", self.key, self.value) }
    }
    /// This line with `value` in place of its own: one word of a data line.
    fn word(&self, value: &str) -> Line {
        Line { n: self.n, key: String::new(), value: value.into(), unit: None }
    }
    /// The value in SI: its decimal exponent plus `shift` (3 for km, 6 for km^2), parsed once.
    fn number(&self, unit: &str, shift: i32) -> Result<f64, CcsdsError> {
        let (m, e) = self.value.rsplit_once(['e', 'E']).unwrap_or((&self.value, "0"));
        e.parse::<i32>()
            .ok()
            .and_then(|e| format!("{m}e{}", e + shift).parse::<f64>().ok())
            .filter(|x| x.is_finite() && self.unit.as_deref().is_none_or(|u| u == unit))
            .ok_or_else(|| self.err())
    }
    /// The epoch as an ET epoch; a UTC label is read by `parse_utc`.
    pub(crate) fn epoch(&self, scale: TimeScale) -> Result<Epoch, CcsdsError> {
        let (y, mo, d, h, mi, s, ns) =
            label(&self.value).filter(|l| l.3 < 24).ok_or_else(|| self.err())?;
        if scale == TimeScale::UTC {
            // `parse_utc` reads only `YYYY-MM-DDThh:mm:ss.fffffffffZ`; `label` has put every CCSDS form (day of
            // year, no `Z`, any fraction) into that one.
            let utc = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ns:09}Z");
            return parse_utc(&utc).map_err(|e| match e {
                TimeError::LeapSecond => CcsdsError::LeapSecond { line: self.n },
                TimeError::Invalid(_) => self.err(),
            });
        }
        Epoch::maybe_from_gregorian(y, mo, d, h, mi, s, ns, scale)
            .map(|e| e.to_time_scale(TimeScale::ET))
            .map_err(|_| self.err())
    }
}

/// `YYYY-MM-DDThh:mm:ss[.f][Z]` or `YYYY-DDDThh:mm:ss[.f][Z]`; fraction digits past 9 must be 0.
fn label(text: &str) -> Option<(i32, u8, u8, u8, u8, u8, u32)> {
    let digits =
        |s: &str| s.bytes().all(|b| b.is_ascii_digit()).then(|| s.parse::<u32>().ok()).flatten();
    let (date, time) = text.trim_end_matches('Z').split_once('T').filter(|_| text.is_ascii())?;
    let (hms, frac) = time.split_once('.').unwrap_or((time, "0"));
    let (frac, tail) = frac.split_at(frac.len().min(9));
    let ns = digits(&format!("{frac:0<9}")).filter(|_| tail.bytes().all(|b| b == b'0'))?;
    let d = date.split('-').map(digits).collect::<Option<Vec<_>>>()?;
    let t = hms.split(':').map(digits).collect::<Option<Vec<_>>>()?;
    let (y, mo, day) = match d[..] {
        [y, mo, day] => (y, mo, day),
        [y, doy] => {
            let first = Epoch::from_day_of_year(y.try_into().ok()?, f64::from(doy), TimeScale::TAI);
            // `from_day_of_year` does not range-check: a day outside the year lands in another year.
            let (year, mo, d, ..) = first.to_gregorian(TimeScale::TAI);
            (u32::try_from(year).ok().filter(|&n| n == y)?, mo.into(), d.into())
        }
        _ => return None,
    };
    let [h, mi, s] = t[..] else { return None };
    let [mo, day, h, mi, s] = [mo, day, h, mi, s].map(|x| u8::try_from(x).ok());
    Some((i32::try_from(y).ok()?, mo?, day?, h?, mi?, s?, ns))
}

pub(crate) struct Meta {
    pub(crate) scale: TimeScale,
    pub(crate) frame: FrameId,
    /// `REF_FRAME` as written.
    name: String,
    /// B transposed, GCRS from mean J2000, when the file says EME2000.
    bias: Option<Matrix3<f64>>,
}
impl Meta {
    pub(crate) fn rotate(&self, v: Vector3<f64>) -> Vector3<f64> {
        self.bias.map_or(v, |b| b * v)
    }
    /// The covariance of `p` (SI) rotated like `rotate`.
    pub(crate) fn covariance(&self, p: &Matrix6<f64>) -> Result<Covariance, CovarianceError> {
        let cov = Covariance::new(p)?;
        Ok(self.bias.map_or(cov, |b| cov.propagate(&Matrix2::identity().kronecker(&b))))
    }
}
pub(crate) fn meta(l: &[Line]) -> Result<Meta, CcsdsError> {
    let system = need(l, "TIME_SYSTEM")?;
    let scale = SCALES.iter().find(|s| s.0 == system.value);
    let scale = scale.ok_or_else(|| CcsdsError::TimeSystem(system.value.clone()))?.1;
    let name = need(l, "CENTER_NAME")?;
    let centre = CENTRES.iter().find(|c| c.0 == name.value);
    let centre = centre.ok_or_else(|| CcsdsError::Centre(name.value.clone()))?.1;
    let name = need(l, "REF_FRAME")?.value.clone();
    let bias = match name.as_str() {
        "ICRF" | "GCRF" => None,
        "EME2000" => Some(frame_bias().transpose()),
        other => return Err(CcsdsError::Frame(other.into())),
    };
    Ok(Meta { scale, frame: FrameId { centre, orientation: 1 }, bias, name })
}
fn header(l: &[Line]) -> Result<Header, CcsdsError> {
    let text = |k: &'static str| need(l, k).map(|x| x.value.clone());
    Ok(Header {
        originator: text("ORIGINATOR")?,
        created: need(l, "CREATION_DATE")?.epoch(TimeScale::UTC)?,
        object_name: text("OBJECT_NAME")?,
        object_id: text("OBJECT_ID")?,
    })
}

/// B of IERS Conventions 2010 eq. 5.21, GCRS to mean J2000 (Orekit `EME2000Provider`) = R1(-eta0) R2(xi0) R3(dalpha0), angles in arcsec.
fn frame_bias() -> Matrix3<f64> {
    let [da, xi, eta] = [-0.0146, -0.016617, -0.0068192].map(|a: f64| a.to_radians() / 3600.0);
    let about = |axis, a| Rotation3::from_axis_angle(&axis, a);
    (about(Vector3::x_axis(), eta) * about(Vector3::y_axis(), -xi) * about(Vector3::z_axis(), -da))
        .into_inner()
}

/// `KEY = value [unit]`: the SI value's shortest digits, exponent lowered by `shift`.
fn kv(key: &str, x: f64, unit: &str, shift: i32) -> Result<String, CcsdsError> {
    Ok(format!("{key} = {} [{unit}]", sci(x, shift)?))
}
/// The SI value's shortest digits as `m e exp`, exponent lowered by `shift`.
fn sci(x: f64, shift: i32) -> Result<String, CcsdsError> {
    let s = format!("{x:e}");
    let (m, e) = s.split_once('e').ok_or(CcsdsError::NonFinite)?;
    let e = e.parse::<i32>().map_err(|_| CcsdsError::NonFinite)?;
    Ok(format!("{m}e{}", e - shift))
}
/// The `CREATION_DATE` and `ORIGINATOR` lines.
fn header_lines(h: &Header) -> [String; 2] {
    [format!("CREATION_DATE = {}", format_utc(h.created)), format!("ORIGINATOR = {}", h.originator)]
}
/// Pushes the object and metadata lines of a message in `frame`, TAI as the time system; returns the frame's name.
fn meta_lines(t: &mut Vec<String>, h: &Header, frame: FrameId) -> Result<&'static str, CcsdsError> {
    let centre = CENTRES.iter().find(|c| c.1 == frame.centre && frame.orientation == 1);
    let centre = centre.ok_or(CcsdsError::Unwritable(frame))?.0;
    let reference = if frame.centre == 399 { "GCRF" } else { "ICRF" };
    t.extend([
        format!("OBJECT_NAME = {}", h.object_name),
        format!("OBJECT_ID = {}", h.object_id),
        format!("CENTER_NAME = {centre}"),
        format!("REF_FRAME = {reference}"),
        "TIME_SYSTEM = TAI".into(),
    ]);
    Ok(reference)
}
fn tai_label(e: Epoch) -> String {
    let (y, mo, d, h, mi, s, ns) = e.to_gregorian(TimeScale::TAI);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ns:09}")
}
