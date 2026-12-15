//! The Orbit Mean-Elements Message of an SGP4 TLE: TEME, EARTH, SGP/SGP4, elements in the file's units (502.0-B-3 §4).

use super::{
    CcsdsError, Header, Line, SCALES, header, header_lines, kv, lines, need, numbers, tai_label,
};
use hifitime::Epoch;
use std::collections::HashSet;
use std::io::{Read, Write};

/// SGP4 mean elements in TEME, in the file's units, as SGP4 takes them (ADR 0042).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeanElements {
    /// `EPOCH`, in the file's time system.
    pub epoch: Epoch,
    /// `NORAD_CAT_ID`.
    pub norad_cat_id: u32,
    /// `MEAN_MOTION`, rev/day.
    pub mean_motion_rev_per_day: f64,
    /// `ECCENTRICITY`.
    pub eccentricity: f64,
    /// `INCLINATION`, deg.
    pub inclination_deg: f64,
    /// `RA_OF_ASC_NODE`, deg.
    pub raan_deg: f64,
    /// `ARG_OF_PERICENTER`, deg.
    pub arg_of_pericenter_deg: f64,
    /// `MEAN_ANOMALY`, deg.
    pub mean_anomaly_deg: f64,
    /// `BSTAR`, 1/Earth radii.
    pub bstar_per_earth_radius: f64,
    /// `MEAN_MOTION_DOT` as written, rev/day^2: no factor 2 (SGP4 uses neither this nor the next).
    pub mean_motion_dot_rev_per_day2: f64,
    /// `MEAN_MOTION_DDOT` as written, rev/day^3: no factor 6.
    pub mean_motion_ddot_rev_per_day3: f64,
}

/// An OMM: the elements of one object in TEME about the Earth.
#[derive(Clone, Debug, PartialEq)]
pub struct Omm {
    /// Originator, creation date and object.
    pub header: Header,
    /// The mean elements.
    pub elements: MeanElements,
}

const ELEMENT_KEYS: [&str; 9] = [
    "MEAN_MOTION",
    "ECCENTRICITY",
    "INCLINATION",
    "RA_OF_ASC_NODE",
    "ARG_OF_PERICENTER",
    "MEAN_ANOMALY",
    "BSTAR",
    "MEAN_MOTION_DOT",
    "MEAN_MOTION_DDOT",
];
const ELEMENT_UNITS: [&str; 9] =
    ["rev/day", "", "deg", "deg", "deg", "deg", "1/ER", "rev/day**2", "rev/day**3"];
/// Keys read above, then the header, the TLE fields, the spacecraft parameters and the covariance that are skipped.
const KEYS: &str = "CCSDS_OMM_VERS CREATION_DATE ORIGINATOR MESSAGE_ID OBJECT_NAME OBJECT_ID CENTER_NAME \
    REF_FRAME REF_FRAME_EPOCH TIME_SYSTEM MEAN_ELEMENT_THEORY EPOCH NORAD_CAT_ID SEMI_MAJOR_AXIS GM \
    EPHEMERIS_TYPE CLASSIFICATION CLASSIFICATION_TYPE ELEMENT_SET_NO REV_AT_EPOCH MASS SOLAR_RAD_AREA \
    SOLAR_RAD_COEFF DRAG_AREA DRAG_COEFF COV_REF_FRAME CX_X CY_X CY_Y CZ_X CZ_Y CZ_Z CX_DOT_X CX_DOT_Y \
    CX_DOT_Z CX_DOT_X_DOT CY_DOT_X CY_DOT_Y CY_DOT_Z CY_DOT_X_DOT CY_DOT_Y_DOT CZ_DOT_X CZ_DOT_Y CZ_DOT_Z \
    CZ_DOT_X_DOT CZ_DOT_Y_DOT CZ_DOT_Z_DOT";

/// The value of `key`, which must be one of `allowed`; `refuse` makes the error of any other.
fn only_value<'a>(
    l: &'a [Line],
    key: &'static str,
    allowed: &[&str],
    refuse: fn(String) -> CcsdsError,
) -> Result<&'a Line, CcsdsError> {
    let x = need(l, key)?;
    allowed.contains(&x.value.as_str()).then_some(x).ok_or_else(|| refuse(x.value.clone()))
}

/// Reads an OMM in KVN, version 2.0 or 3.0.
pub fn read_omm(mut input: impl Read) -> Result<Omm, CcsdsError> {
    let mut text = String::new();
    input.read_to_string(&mut text)?;
    let l = lines(&text)?;
    let known = |k: &str| KEYS.split_whitespace().chain(ELEMENT_KEYS).any(|x| x == k);
    let mut seen = HashSet::new();
    for x in &l {
        let fine = known(&x.key) || x.key.starts_with("USER_DEFINED_");
        if x.key.is_empty() || !fine || !seen.insert(&x.key) {
            return Err(x.err());
        }
    }
    let version = &need(&l, "CCSDS_OMM_VERS")?.value;
    if !["2.0", "3.0"].contains(&version.as_str()) {
        return Err(CcsdsError::Version(version.clone()));
    }
    let system = need(&l, "TIME_SYSTEM")?;
    let scale = SCALES.iter().find(|s| s.0 == system.value);
    let scale = scale.ok_or_else(|| CcsdsError::TimeSystem(system.value.clone()))?.1;
    only_value(&l, "CENTER_NAME", &["EARTH"], CcsdsError::Centre)?;
    only_value(&l, "REF_FRAME", &["TEME"], CcsdsError::Frame)?;
    only_value(&l, "MEAN_ELEMENT_THEORY", &["SGP/SGP4", "SGP4", "SGP"], CcsdsError::Theory)?;
    let header = header(&l)?;
    let epoch = need(&l, "EPOCH")?.epoch(scale)?;
    let id = need(&l, "NORAD_CAT_ID")?;
    let norad_cat_id = id.value.parse().map_err(|_| id.err())?;
    let v = numbers(&l, &ELEMENT_KEYS, &ELEMENT_UNITS, 0)?;
    let [n, e, i, raan, argp, m, bstar, dot, ddot] = v[..] else { unreachable!() };
    let elements = MeanElements {
        epoch,
        norad_cat_id,
        mean_motion_rev_per_day: n,
        eccentricity: e,
        inclination_deg: i,
        raan_deg: raan,
        arg_of_pericenter_deg: argp,
        mean_anomaly_deg: m,
        bstar_per_earth_radius: bstar,
        mean_motion_dot_rev_per_day2: dot,
        mean_motion_ddot_rev_per_day3: ddot,
    };
    Ok(Omm { header, elements })
}

/// Writes `m` as an OMM 3.0 in KVN: TAI epoch, TEME about the Earth, theory SGP4, elements in the file's units.
pub fn write_omm(mut out: impl Write, m: &Omm) -> Result<(), CcsdsError> {
    let e = &m.elements;
    let mut t = vec!["CCSDS_OMM_VERS = 3.0".to_string()];
    t.extend(header_lines(&m.header));
    t.extend([
        format!("OBJECT_NAME = {}", m.header.object_name),
        format!("OBJECT_ID = {}", m.header.object_id),
        "CENTER_NAME = EARTH".into(),
        "REF_FRAME = TEME".into(),
        "TIME_SYSTEM = TAI".into(),
        "MEAN_ELEMENT_THEORY = SGP4".into(),
        format!("EPOCH = {}", tai_label(e.epoch)),
        format!("NORAD_CAT_ID = {}", e.norad_cat_id),
    ]);
    let values = [
        e.mean_motion_rev_per_day,
        e.eccentricity,
        e.inclination_deg,
        e.raan_deg,
        e.arg_of_pericenter_deg,
        e.mean_anomaly_deg,
        e.bstar_per_earth_radius,
        e.mean_motion_dot_rev_per_day2,
        e.mean_motion_ddot_rev_per_day3,
    ];
    for ((key, unit), x) in ELEMENT_KEYS.iter().zip(ELEMENT_UNITS).zip(values) {
        t.push(kv(key, x, unit, 0)?.replace(" []", ""));
    }
    Ok(out.write_all((t.join("\n") + "\n").as_bytes())?)
}
