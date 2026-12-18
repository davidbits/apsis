//! The Orbit Parameter Message: a state, an optional covariance and impulsive or finite maneuvers (502.0-B-3 §3).

use super::{
    CcsdsError, Header, Line, Meta, header, header_lines, kv, lines, meta, meta_lines, need,
    numbers, tai_label,
};
use apsis_core::estimate::Covariance;
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Unit};
use nalgebra::{Matrix6, Vector3};
use std::io::{Read, Write};

/// A maneuver of an OPM.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OpmManeuver {
    /// Ignition epoch, delta-v in m/s and the axes it is given in.
    pub burn: ImpulsiveManeuver,
    /// Burn duration, zero for an impulse.
    pub duration: Duration,
    /// Propellant mass change, kg, not positive.
    pub delta_mass: f64,
}

/// An OPM: one state, optionally its covariance and the planned maneuvers.
#[derive(Clone, Debug, PartialEq)]
pub struct Opm {
    /// Originator, creation date and object.
    pub header: Header,
    /// Position m and velocity m/s, in the centre named by the file and orientation 1 (ADR 0008).
    pub state: CartesianState,
    /// Covariance of `state` in its frame: SI, m^2, m^2/s, m^2/s^2.
    pub covariance: Option<Covariance>,
    /// Maneuvers in file order.
    pub maneuvers: Vec<OpmManeuver>,
}
const STATE: [&str; 6] = ["X", "Y", "Z", "X_DOT", "Y_DOT", "Z_DOT"];
const DV: [&str; 3] = ["MAN_DV_1", "MAN_DV_2", "MAN_DV_3"];
const COV: &str = "CX_X CY_X CY_Y CZ_X CZ_Y CZ_Z CX_DOT_X CX_DOT_Y CX_DOT_Z CX_DOT_X_DOT CY_DOT_X CY_DOT_Y \
    CY_DOT_Z CY_DOT_X_DOT CY_DOT_Y_DOT CZ_DOT_X CZ_DOT_Y CZ_DOT_Z CZ_DOT_X_DOT CZ_DOT_Y_DOT CZ_DOT_Z_DOT";
const COV_UNITS: [&str; 3] = ["km**2", "km**2/s", "km**2/s**2"];
/// Header and own keys, then the Keplerian and spacecraft keys that are skipped.
const KEYS: &str = "CREATION_DATE ORIGINATOR MESSAGE_ID OBJECT_NAME OBJECT_ID CENTER_NAME REF_FRAME \
    TIME_SYSTEM CCSDS_OPM_VERS EPOCH COV_REF_FRAME MAN_EPOCH_IGNITION MAN_DURATION MAN_DELTA_MASS \
    MAN_REF_FRAME SEMI_MAJOR_AXIS ECCENTRICITY INCLINATION RA_OF_ASC_NODE ARG_OF_PERICENTER \
    TRUE_ANOMALY MEAN_ANOMALY GM MASS SOLAR_RAD_AREA SOLAR_RAD_COEFF DRAG_AREA DRAG_COEFF";
pub(crate) fn lower() -> impl Iterator<Item = (usize, usize)> {
    (0..6).flat_map(|i| (0..=i).map(move |j| (i, j)))
}
fn covariance(l: &[Line], meta: &Meta) -> Result<Covariance, CcsdsError> {
    let mut p = Matrix6::zeros();
    for ((i, j), key) in lower().zip(COV.split_whitespace()) {
        p[(i, j)] = need(l, key)?.number(COV_UNITS[i / 3 + j / 3], 6)?;
        p[(j, i)] = p[(i, j)];
    }
    Ok(meta.covariance(&p)?)
}
fn maneuver(m: &[Line], meta: &Meta) -> Result<OpmManeuver, CcsdsError> {
    let mass = need(m, "MAN_DELTA_MASS")?;
    let delta_mass =
        mass.number("kg", 0).and_then(|x| if x > 0.0 { Err(mass.err()) } else { Ok(x) })?;
    let axes = match &need(m, "MAN_REF_FRAME")?.value {
        f if f == "RTN" => Axes::Rtn,
        f if *f == meta.name => Axes::Inertial,
        f => return Err(CcsdsError::ManeuverFrame(f.clone())),
    };
    let dv = Vector3::from_column_slice(&numbers(m, &DV, &["km/s"; 3], 3)?);
    let delta_v = if axes == Axes::Inertial { meta.rotate(dv) } else { dv };
    let epoch = need(m, "MAN_EPOCH_IGNITION")?.epoch(meta.scale)?;
    let duration = Unit::Nanosecond * need(m, "MAN_DURATION")?.number("s", 9)?.round();
    Ok(OpmManeuver { burn: ImpulsiveManeuver { epoch, delta_v, axes }, duration, delta_mass })
}

/// Reads an OPM in KVN, version 2.0 or 3.0.
pub fn read_opm(mut input: impl Read) -> Result<Opm, CcsdsError> {
    let mut text = String::new();
    input.read_to_string(&mut text)?;
    let l = lines(&text)?;
    let known: Vec<_> =
        KEYS.split_whitespace().chain(COV.split_whitespace()).chain(STATE).chain(DV).collect();
    let unknown =
        |x: &&Line| !known.contains(&x.key.as_str()) && !x.key.starts_with("USER_DEFINED_");
    l.iter().find(unknown).map_or(Ok(()), |x| Err(x.err()))?;
    let version = &need(&l, "CCSDS_OPM_VERS")?.value;
    if !["2.0", "3.0"].contains(&version.as_str()) {
        return Err(CcsdsError::Version(version.clone()));
    }
    let meta = meta(&l)?;
    let header = header(&l)?;
    let v = numbers(&l, &STATE, &["km", "km", "km", "km/s", "km/s", "km/s"], 3)?;
    let state = CartesianState {
        epoch: need(&l, "EPOCH")?.epoch(meta.scale)?,
        frame: meta.frame,
        position: meta.rotate(Vector3::from_column_slice(&v[..3])),
        velocity: meta.rotate(Vector3::from_column_slice(&v[3..])),
    };
    if let Some(c) = need(&l, "COV_REF_FRAME").ok().filter(|c| c.value != meta.name) {
        return Err(CcsdsError::CovarianceFrame(c.value.clone()));
    }
    let covariance = need(&l, "CX_X").ok().map(|_| covariance(&l, &meta)).transpose()?;
    let maneuvers = l
        .chunk_by(|_, b| b.key != "MAN_EPOCH_IGNITION")
        .skip_while(|m| m[0].key != "MAN_EPOCH_IGNITION")
        .map(|m| maneuver(m, &meta))
        .collect::<Result<_, _>>()?;
    Ok(Opm { header, state, covariance, maneuvers })
}

/// Writes `m` as an OPM 3.0 in KVN: TAI epochs, GCRF for centre 399 else ICRF, SI numbers in km.
pub fn write_opm(mut out: impl Write, m: &Opm) -> Result<(), CcsdsError> {
    let s = &m.state;
    let mut t = vec!["CCSDS_OPM_VERS = 3.0".to_string()];
    t.extend(header_lines(&m.header));
    let reference = meta_lines(&mut t, &m.header, s.frame)?;
    t.push(format!("EPOCH = {}", tai_label(s.epoch)));
    for (i, (key, x)) in STATE.iter().zip(s.position.iter().chain(&s.velocity)).enumerate() {
        t.push(kv(key, *x, ["km", "km/s"][i / 3], 3)?);
    }
    if let Some(c) = &m.covariance {
        t.push(format!("COV_REF_FRAME = {reference}"));
        for ((i, j), key) in lower().zip(COV.split_whitespace()) {
            t.push(kv(key, c.matrix()[(i, j)], COV_UNITS[i / 3 + j / 3], 6)?);
        }
    }
    for OpmManeuver { burn, duration, delta_mass } in &m.maneuvers {
        t.push(format!("MAN_EPOCH_IGNITION = {}", tai_label(burn.epoch)));
        t.push(kv("MAN_DURATION", duration.to_seconds(), "s", 0)?);
        t.push(kv("MAN_DELTA_MASS", *delta_mass, "kg", 0)?);
        let frame = match burn.axes {
            Axes::Rtn => "RTN",
            Axes::Inertial => reference,
            Axes::Body => return Err(CcsdsError::ManeuverFrame("BODY".into())),
        };
        t.push(format!("MAN_REF_FRAME = {frame}"));
        for (key, x) in DV.iter().zip(&burn.delta_v) {
            t.push(kv(key, *x, "km/s", 3)?);
        }
    }
    Ok(out.write_all((t.join("\n") + "\n").as_bytes())?)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn write_refuses_a_maneuver_in_body_axes() {
        let state = CartesianState {
            epoch: hifitime::Epoch::from_et_seconds(0.0),
            frame: apsis_core::frame::FrameId::EARTH_J2000,
            position: Vector3::new(7e6, 0.0, 0.0),
            velocity: Vector3::new(0.0, 7.5e3, 0.0),
        };
        let burn =
            ImpulsiveManeuver { epoch: state.epoch, delta_v: Vector3::x(), axes: Axes::Body };
        let maneuvers = vec![OpmManeuver { burn, duration: Duration::ZERO, delta_mass: 0.0 }];
        let header = Header {
            originator: "apsis".into(),
            created: state.epoch,
            object_name: "x".into(),
            object_id: "x".into(),
        };
        let opm = Opm { header, state, covariance: None, maneuvers };
        let err = write_opm(Vec::new(), &opm).unwrap_err();
        assert!(matches!(err, CcsdsError::ManeuverFrame(f) if f == "BODY"));
    }
}
