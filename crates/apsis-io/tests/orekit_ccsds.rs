//! Orekit 13.1.9 as the second reader of Apsis-written CCSDS messages, and Apsis as reader of an Orekit-written OEM
//! (ADR 0041; `tests/data/orekit_ccsds.csv` by `tests/data/orekit_ccsds.py` from `tests/data/orekit_ccsds/`). A writer must
//! reproduce its committed file byte for byte; `APSIS_WRITE_CCSDS_FIXTURES=1` recreates the files. The CSV rows of a message
//! come in the order built below: epochs and numbers each in the order of their builder. Orekit scales after parsing, so
//! the ADR allows 1 ulp; largest seen: OPM 1 (`opm.cov.44`), OEM 1 (`oem.s0.t0.v.z`), OMM 1 (`omm.n`, rev/day to rad/s).
//! Orekit defaults what Apsis omits (`default.*` rows) and requires two TLE keys Apsis omits (refusal test).
#[rustfmt::skip]
use apsis_core::{estimate::Covariance, frame::FrameId, maneuver::{Axes, ImpulsiveManeuver}, state::CartesianState};
use apsis_io::ccsds::{CcsdsError, Header, MeanElements, Oem, OemSegment, Omm, Opm, OpmManeuver};
use apsis_io::ccsds::{read_oem, write_oem, write_omm, write_opm};
use hifitime::{Epoch, TimeScale, Unit};
use nalgebra::{Matrix6, Vector3};
use std::{f64::consts::PI, fs, path::PathBuf};
const CSV: &str = include_str!("data/orekit_ccsds.csv");
// ADR 0041's bound for the frame bias B against Orekit's EME2000. Largest seen: 4.8e-6 m and 4.0e-9 m/s, so the test
// below fails: Orekit's xi0 is psi_bias sin(eps0) = 0.016617141 arcsec (IAU 2000), the reader's IERS 2010 eq. 5.21's 0.016617: 6.8e-13 rad.
const BIAS_POSITION_M: f64 = 1e-7;
const BIAS_VELOCITY_MS: f64 = 1e-10;
type Rows = (Vec<Epoch>, Vec<f64>);
fn utc(h: u8, mi: u8) -> Epoch {
    Epoch::from_gregorian_utc(2025, 6, 1, h, mi, 0, 0)
}
#[rustfmt::skip]
fn header(name: &str) -> Header {
    let created = Epoch::from_gregorian_utc(2026, 12, 15, 9, 30, 0, 0);
    Header { originator: "APSIS".into(), created, object_name: name.into(), object_id: "2026-001A".into() }
}
/// A 7e6 m circle tilted 51.6 deg at angle `theta`, SI; awkward in binary on purpose.
fn state(epoch: Epoch, theta: f64) -> CartesianState {
    let (s, c) = theta.sin_cos();
    let (n, tilt) = (7.000_000_123e6, 51.6_f64.to_radians());
    CartesianState {
        epoch,
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(n * c, n * s * tilt.cos(), n * s * tilt.sin()),
        velocity: Vector3::new(-7546.0 * s, 7546.0 * c * tilt.cos(), 7546.0 * c * tilt.sin()),
    }
}
/// D C D with D = diag(sigma) and C the correlation 0.5^|i-j|: symmetric, positive definite, 21 awkward entries.
#[rustfmt::skip]
fn covariance(scale: f64) -> Covariance {
    let sigma = [12.3456789, 8.7654321, 10.1010101, 0.0123456789, 0.0087654321, 0.0101010101];
    let p = Matrix6::from_fn(|i, j| scale * sigma[i] * sigma[j] * [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125][i.abs_diff(j)]);
    Covariance::new(&p).expect("a positive definite matrix")
}
#[rustfmt::skip]
fn opm() -> Opm {
    let delta_v = Vector3::new(0.0123456789, -0.0234567891, 0.0034567891);
    let burn = ImpulsiveManeuver { epoch: utc(12, 10), delta_v, axes: Axes::Inertial };
    let maneuvers = vec![OpmManeuver { burn, duration: 30 * Unit::Second, delta_mass: -0.5 }];
    Opm { header: header("APSIS OPM"), state: state(utc(12, 0), 0.7), covariance: Some(covariance(1.0)), maneuvers }
}
#[rustfmt::skip]
fn oem() -> Oem {
    let segment = |h: u8, covariances| OemSegment {
        states: (0..4).map(|k| state(utc(h, k), 0.1 * f64::from(h) + 0.01 * f64::from(k))).collect(),
        covariances,
    };
    let segments = vec![segment(12, vec![(utc(12, 1), covariance(2.0))]), segment(13, vec![])];
    Oem { header: header("APSIS OEM"), segments }
}
/// Vallado's SGP4 test satellite 00005 (TLE of the SGP4-VER set), in the file's units.
#[rustfmt::skip]
fn omm() -> Omm {
    let epoch = Epoch::from_gregorian_utc(2000, 6, 27, 18, 50, 19, 733_568_000);
    let elements = MeanElements {
        epoch, norad_cat_id: 5, mean_motion_rev_per_day: 10.82419157, eccentricity: 0.1859667, inclination_deg: 34.2682,
        raan_deg: 348.7242, arg_of_pericenter_deg: 331.7664, mean_anomaly_deg: 19.3264, bstar_per_earth_radius: 2.8098e-5,
        mean_motion_dot_rev_per_day2: 2.3e-7, mean_motion_ddot_rev_per_day3: 0.0,
    };
    Omm { header: header("VANGUARD 2"), elements }
}
/// The epoch in TAI to the attosecond, as the CSV prints it: `YYYY-MM-DDThh:mm:ss.` and 18 digits, the last 9 zero.
fn label(e: &Epoch) -> String {
    let (y, mo, d, h, mi, s, ns) = e.to_gregorian(TimeScale::TAI);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ns:09}000000000")
}
fn pv(s: &CartesianState) -> Vec<f64> {
    s.position.iter().chain(&s.velocity).copied().collect()
}
fn cov(c: &Covariance) -> Vec<f64> {
    let m = c.matrix();
    (0..6).flat_map(|i| (0..=i).map(move |j| m[(i, j)])).collect()
}
#[rustfmt::skip]
fn opm_rows(m: &Opm) -> Rows {
    let (b, c) = (&m.maneuvers[0], m.covariance.as_ref().expect("a covariance"));
    let man = [b.burn.delta_v.as_slice(), &[b.duration.to_seconds(), b.delta_mass]].concat();
    (vec![m.state.epoch, b.burn.epoch], [pv(&m.state), cov(c), man].concat())
}
fn oem_rows(m: &Oem) -> Rows {
    let (mut epochs, mut numbers) = (vec![], vec![]);
    for s in &m.segments {
        epochs.extend(s.states.iter().map(|s| s.epoch).chain(s.covariances.iter().map(|c| c.0)));
        numbers.extend(
            s.states.iter().flat_map(pv).chain(s.covariances.iter().flat_map(|c| cov(&c.1))),
        );
    }
    (epochs, numbers)
}
/// Orekit holds rad, rad/s, rad/s^2 and rad/s^3 for the file's degrees and revolutions per day.
#[rustfmt::skip]
fn omm_rows(m: &Omm) -> Rows {
    let e = &m.elements;
    let rev = |x: f64, n: i32| x * 2.0 * PI / 86400.0_f64.powi(n);
    let angles = [e.inclination_deg, e.raan_deg, e.arg_of_pericenter_deg, e.mean_anomaly_deg].map(f64::to_radians);
    let rest = [e.bstar_per_earth_radius, rev(e.mean_motion_dot_rev_per_day2, 2), rev(e.mean_motion_ddot_rev_per_day3, 3), f64::from(e.norad_cat_id)];
    (vec![e.epoch], [&[rev(e.mean_motion_rev_per_day, 1), e.eccentricity][..], &angles, &rest].concat())
}
/// The CSV rows of `prefix` as (epoch labels, numbers), both in file order.
type Csv = Vec<(&'static str, &'static str)>;
fn rows(prefix: &str) -> (Csv, Csv) {
    let all = CSV
        .lines()
        .filter(|l| l.starts_with(prefix))
        .map(|l| l.split_once(',').expect("key,value"));
    all.partition(|(k, _)| k.contains("epoch"))
}
#[rustfmt::skip]
fn compare(prefix: &str, (epochs, numbers): Rows, allowed: u64) {
    let (labels, values) = rows(prefix);
    assert_eq!(labels.iter().map(|r| r.1).collect::<Vec<_>>(), epochs.iter().map(label).collect::<Vec<_>>());
    assert_eq!(values.len(), numbers.len(), "{prefix} rows");
    let ulps = |(k, v): &(&str, &str), x: &f64| (v.parse::<f64>().expect("a number").to_bits().abs_diff(x.to_bits()), k.to_string());
    let (worst, at) = values.iter().zip(&numbers).map(|(v, x)| ulps(v, x)).max().expect("rows");
    assert!(worst <= allowed, "{prefix} {worst} ulp at {at}");
}
#[rustfmt::skip]
fn fixture(name: &str, write: impl FnOnce(&mut Vec<u8>) -> Result<(), CcsdsError>) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data/orekit_ccsds").join(name);
    let mut out = vec![];
    write(&mut out).expect("writable");
    if std::env::var_os("APSIS_WRITE_CCSDS_FIXTURES").is_some() {
        return fs::write(path, out).expect("a writable fixture");
    }
    assert_eq!(fs::read(path).expect("a committed fixture"), out, "{name} is no longer what Apsis writes");
}
#[test]
fn write_opm_reproduces_the_committed_file() {
    fixture("apsis.opm", |o| write_opm(o, &opm()));
}
#[test]
fn write_oem_reproduces_the_committed_file() {
    fixture("apsis.oem", |o| write_oem(o, &oem()));
}
#[test]
fn write_omm_reproduces_the_committed_file() {
    fixture("apsis.omm", |o| write_omm(o, &omm()));
}
#[test]
fn orekit_holds_the_opm_apsis_wrote() {
    compare("opm.", opm_rows(&opm()), 1);
}
#[test]
fn orekit_holds_the_oem_apsis_wrote() {
    compare("oem.", oem_rows(&oem()), 1);
}
#[test]
fn orekit_holds_the_omm_apsis_wrote_once_given_the_tle_keys_it_requires() {
    compare("omm.", omm_rows(&omm()), 1);
}
#[test]
fn orekit_refuses_the_omm_apsis_wrote_for_the_tle_keys_it_omits() {
    // ELEMENT_SET_NO and REV_AT_EPOCH, which ADR 0041 skips; the generator adds them in memory to read the elements.
    let message = "refusal.omm,org.orekit.errors.OrekitException: value for key ELEMENT_SET_NO has not been initialized";
    assert!(CSV.lines().any(|l| l == message));
}
#[test]
#[rustfmt::skip]
fn orekit_holds_the_header_and_metadata_apsis_wrote() {
    let created = label(&opm().header.created);
    let cases = [("opm", "APSIS OPM", "GCRF", "TAI"), ("oem.s0", "APSIS OEM", "GCRF", "TAI"), ("oem.s1", "APSIS OEM", "GCRF", "TAI"), ("omm", "VANGUARD 2", "TEME", "UTC")];
    for (key, name, frame, system) in cases {
        let want = [("originator", "APSIS"), ("created", &created), ("object_name", name), ("object_id", "2026-001A"), ("centre", "EARTH"), ("frame", frame), ("time_system", system)];
        for (field, value) in want {
            assert!(CSV.lines().any(|l| l == format!("meta.{key}.{field},{value}")), "{key} {field}");
        }
    }
}
#[test]
#[rustfmt::skip]
fn apsis_reads_the_oem_orekit_wrote_to_the_gcrf_states_it_was_written_from() {
    let oem =
        read_oem(include_bytes!("data/orekit_ccsds/orekit.oem").as_slice()).expect("Orekit's OEM");
    let (labels, values) = rows("src.");
    let states = &oem.segments[0].states;
    assert_eq!(
        (oem.segments.len(), states.len(), values.len()),
        (1, labels.len(), 6 * states.len())
    );
    let (mut worst_r, mut worst_v) = (0.0_f64, 0.0_f64);
    for ((s, l), v) in states.iter().zip(&labels).zip(values.chunks(6)) {
        let want: Vec<f64> = v.iter().map(|r| r.1.parse().expect("a number")).collect();
        assert_eq!((l.1.to_owned(), s.frame), (label(&s.epoch), FrameId::EARTH_J2000));
        worst_r = worst_r.max((s.position - Vector3::from_column_slice(&want[..3])).amax());
        worst_v = worst_v.max((s.velocity - Vector3::from_column_slice(&want[3..])).amax());
    }
    assert!(worst_r <= BIAS_POSITION_M, "position differs by {worst_r:e} m");
    assert!(worst_v <= BIAS_VELOCITY_MS, "velocity differs by {worst_v:e} m/s");
}
