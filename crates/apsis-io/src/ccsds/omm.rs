//! The Orbit Mean-Elements Message of an SGP4 TLE: TEME, EARTH, SGP/SGP4, elements in the file's units (502.0-B-3 §4).

use super::{
    CcsdsError, Header, Line, SCALES, header, header_lines, kv, label, lines, need, numbers, sci,
};
use apsis_core::time::{format_utc, parse_utc};
use hifitime::{Epoch, TimeScale, Unit};
use std::io::{Read, Write};

/// SGP4 mean elements in TEME, in the file's units, as SGP4 takes them (ADR 0042).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeanElements {
    /// `EPOCH` as an ET epoch (ADR 0003), read in the file's time system.
    pub epoch: Epoch,
    /// `NORAD_CAT_ID`.
    pub norad_cat_id: u32,
    /// `ELEMENT_SET_NO`, when the file has it.
    pub element_set_no: Option<u32>,
    /// `REV_AT_EPOCH`, when the file has it.
    pub rev_at_epoch: Option<u32>,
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
    /// `MEAN_MOTION_DOT` as written, rev/day^2. The standard's 4.2.4.7 note 2 says 2 times the TLE's field,
    /// `CelesTrak`'s practice the TLE's field: the file's value is kept, and SGP4 uses neither this nor the next.
    pub mean_motion_dot_rev_per_day2: f64,
    /// `MEAN_MOTION_DDOT` as written, rev/day^3. The standard's 4.2.4.7 note 2 says 6 times the TLE's field,
    /// `CelesTrak`'s practice the TLE's field: the file's value is kept.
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
type Refuse = fn(String) -> CcsdsError;
const ELEMENTS: [(&str, &str); 9] = [
    ("MEAN_MOTION", "rev/day"),
    ("ECCENTRICITY", ""),
    ("INCLINATION", "deg"),
    ("RA_OF_ASC_NODE", "deg"),
    ("ARG_OF_PERICENTER", "deg"),
    ("MEAN_ANOMALY", "deg"),
    ("BSTAR", "1/ER"),
    ("MEAN_MOTION_DOT", "rev/day**2"),
    ("MEAN_MOTION_DDOT", "rev/day**3"),
];
const AXES: [&str; 6] = ["X", "Y", "Z", "X_DOT", "Y_DOT", "Z_DOT"];
/// Skipped keys with a unit in tables 4-2 and 4-3.
const SKIPPED: [(&str, &str); 5] = [
    ("GM", "km**3/s**2"),
    ("SEMI_MAJOR_AXIS", "km"),
    ("MASS", "kg"),
    ("SOLAR_RAD_AREA", "m**2"),
    ("DRAG_AREA", "m**2"),
];
/// Keys without a unit in tables 4-1 to 4-3.
const UNITLESS: &str = "CCSDS_OMM_VERS CREATION_DATE ORIGINATOR MESSAGE_ID OBJECT_NAME OBJECT_ID CENTER_NAME \
    REF_FRAME REF_FRAME_EPOCH TIME_SYSTEM MEAN_ELEMENT_THEORY EPOCH NORAD_CAT_ID EPHEMERIS_TYPE CLASSIFICATION \
    CLASSIFICATION_TYPE ELEMENT_SET_NO REV_AT_EPOCH SOLAR_RAD_COEFF DRAG_COEFF COV_REF_FRAME";
const COVARIANCE_UNITS: [&str; 3] = ["km**2", "km**2/s", "km**2/s**2"];
/// The unit of a covariance key `C<row>_<column>`, column up to row, in the order of `AXES`.
fn covariance_unit(key: &str) -> Option<&'static str> {
    let key = key.strip_prefix('C')?;
    AXES.iter().enumerate().find_map(|(i, row)| {
        let column = key.strip_prefix(row)?.strip_prefix('_')?;
        let j = AXES[..=i].iter().position(|a| *a == column)?;
        Some(COVARIANCE_UNITS[i / 3 + j / 3])
    })
}
/// The unit the tables give a key, empty for none; `None` for a key the tables do not have.
fn table_unit(key: &str) -> Option<&'static str> {
    let with_unit = ELEMENTS.iter().chain(&SKIPPED).find(|e| e.0 == key).map(|e| e.1);
    let unitless = UNITLESS.split_whitespace().any(|k| k == key).then_some("");
    with_unit.or(unitless).or_else(|| covariance_unit(key))
}
/// The epoch of `x`; unlike OPM and OEM, a UTC second 60 inside an inserted leap second is read, as `write_omm` prints it.
fn epoch(x: &Line, scale: TimeScale) -> Result<Epoch, CcsdsError> {
    let leap = match x.epoch(scale) {
        Err(e @ CcsdsError::LeapSecond { .. }) => e,
        other => return other,
    };
    let (y, mo, d, h, mi, _, ns) = label(&x.value).ok_or_else(|| x.err())?;
    let minute = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}");
    let at = parse_utc(&format!("{minute}:59.{ns:09}Z")).map_err(|_| x.err())?;
    // One SI second of TAI, not of the ET that `parse_utc` returns.
    let at = at.to_time_scale(TimeScale::TAI) + Unit::Second;
    if format_utc(at).starts_with(&format!("{minute}:60")) {
        Ok(at.to_time_scale(TimeScale::ET))
    } else {
        Err(leap)
    }
}
/// Reads an OMM in KVN, version 2.0 or 3.0.
pub fn read_omm(input: impl Read) -> Result<Omm, CcsdsError> {
    let mut l = lines(&std::io::read_to_string(input)?)?;
    // Table 4-3 prints the unit of `BSTAR` as `1/[Earth radii]`, figure G-9 as `1/ER`, which is written.
    for x in
        l.iter_mut().filter(|x| x.key == "BSTAR" && x.unit.as_deref() == Some("1/[Earth radii]"))
    {
        x.unit = Some("1/ER".into());
    }
    let checks: [(&str, &[&str], Refuse); 4] = [
        ("CCSDS_OMM_VERS", &["2.0", "3.0"], CcsdsError::Version),
        ("CENTER_NAME", &["EARTH"], CcsdsError::Centre),
        ("REF_FRAME", &["TEME"], CcsdsError::Frame),
        ("MEAN_ELEMENT_THEORY", &["SGP/SGP4", "SGP4", "SGP"], CcsdsError::Theory),
    ];
    for (key, allowed, refuse) in checks {
        let x = need(&l, key)?;
        if !allowed.contains(&x.value.as_str()) {
            return Err(refuse(x.value.clone()));
        }
    }
    for (i, x) in l.iter().enumerate() {
        // 7.7.1.1: a unit shown must match the tables; a user-defined key has no table.
        let wrong_unit = match table_unit(&x.key) {
            Some(table) => x.unit.as_deref().is_some_and(|u| u != table),
            None => !x.key.starts_with("USER_DEFINED_"),
        };
        if wrong_unit || l[..i].iter().any(|y| y.key == x.key) {
            return Err(x.err());
        }
    }
    let system = need(&l, "TIME_SYSTEM")?;
    let scale = SCALES.iter().find(|s| s.0 == system.value).map(|s| s.1);
    let scale = scale.ok_or_else(|| CcsdsError::TimeSystem(system.value.clone()))?;
    let id = need(&l, "NORAD_CAT_ID")?;
    let optional = |key| {
        l.iter().find(|x| x.key == key).map(|x| x.value.parse().map_err(|_| x.err())).transpose()
    };
    let v = numbers(&l, &ELEMENTS.map(|e| e.0), &ELEMENTS.map(|e| e.1), 0)?;
    let elements = MeanElements {
        epoch: epoch(need(&l, "EPOCH")?, scale)?,
        norad_cat_id: id.value.parse().map_err(|_| id.err())?,
        element_set_no: optional("ELEMENT_SET_NO")?,
        rev_at_epoch: optional("REV_AT_EPOCH")?,
        mean_motion_rev_per_day: v[0],
        eccentricity: v[1],
        inclination_deg: v[2],
        raan_deg: v[3],
        arg_of_pericenter_deg: v[4],
        mean_anomaly_deg: v[5],
        bstar_per_earth_radius: v[6],
        mean_motion_dot_rev_per_day2: v[7],
        mean_motion_ddot_rev_per_day3: v[8],
    };
    Ok(Omm { header: header(&l)?, elements })
}
/// Writes `m` as an OMM 3.0 in KVN: UTC epoch, TEME about the Earth, theory SGP4, elements in the file's units.
pub fn write_omm(mut out: impl Write, m: &Omm) -> Result<(), CcsdsError> {
    let e = &m.elements;
    let mut t = vec!["CCSDS_OMM_VERS = 3.0".to_string()];
    t.extend(header_lines(&m.header));
    t.extend([
        format!("OBJECT_NAME = {}", m.header.object_name),
        format!("OBJECT_ID = {}", m.header.object_id),
        "CENTER_NAME = EARTH".into(),
        "REF_FRAME = TEME".into(),
        "TIME_SYSTEM = UTC".into(),
        "MEAN_ELEMENT_THEORY = SGP4".into(),
        format!("EPOCH = {}", format_utc(e.epoch).trim_end_matches('Z')),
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
    for ((key, unit), x) in ELEMENTS.into_iter().zip(values) {
        // The standard's order (7.4.8, table 4-3): the catalogue number follows the six elements.
        if key == "BSTAR" {
            t.push(format!("NORAD_CAT_ID = {}", e.norad_cat_id));
            let optional = [("ELEMENT_SET_NO", e.element_set_no), ("REV_AT_EPOCH", e.rev_at_epoch)];
            t.extend(optional.into_iter().filter_map(|(k, v)| Some(format!("{k} = {}", v?))));
        }
        t.push(if unit.is_empty() {
            format!("{key} = {}", sci(x, 0)?)
        } else {
            kv(key, x, unit, 0)?
        });
    }
    Ok(out.write_all((t.join("\n") + "\n").as_bytes())?)
}
