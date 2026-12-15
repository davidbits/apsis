//! Orekit 13.1.9 as the second reader of Apsis-written CCSDS messages, and Apsis as reader of an Orekit-written OEM
//! (ADR 0041; `tests/data/orekit_ccsds.csv` by `tests/data/orekit_ccsds.py` from `tests/data/orekit_ccsds/`). A writer must
//! reproduce its committed file byte for byte; `APSIS_WRITE_CCSDS_FIXTURES=1` recreates the files. Orekit scales after
//! parsing, so the ADR allows 1 ulp; largest seen: OPM 1 (`opm.cov.44`), OEM 1 (`oem.s0.t0.v.z`), OMM 1 (`omm.n`).
//! Orekit ignores nothing Apsis writes: header, metadata, frames and time system are in the `meta.*` rows. It defaults
//! what Apsis omits (`default.*` rows): OPM mass NaN, OMM mu 3.986008e14 (EIGEN5C) with the semi-major axis from it,
//! ephemeris type 0, classification U, and it requires `ELEMENT_SET_NO` and `REV_AT_EPOCH` (the refusal test). Apsis
//! ignores Orekit's `INTERPOLATION*` lines.

use apsis_core::{estimate::Covariance, frame::FrameId};
use apsis_core::{
    maneuver::{Axes, ImpulsiveManeuver},
    state::CartesianState,
};
use apsis_io::ccsds::{CcsdsError, Header, MeanElements, Oem, OemSegment, Omm, Opm, OpmManeuver};
use apsis_io::ccsds::{read_oem, write_oem, write_omm, write_opm};
use hifitime::{Epoch, TimeScale, Unit};
use nalgebra::{Matrix6, Vector3};
use std::{collections::BTreeMap, f64::consts::PI, fs, path::PathBuf};
const CSV: &str = include_str!("data/orekit_ccsds.csv");
// ADR 0041 (amended) bound for B against Orekit's EME2000. The reader keeps the printed xi0 = 0.016617 arcsec (IERS 2010
// eq. 5.21); Orekit carries 0.016617141: the matrices differ by 6.8e-13 rad, 4.8e-6 m and 4.0e-9 m/s measured at 7e6 m
// and 7.5 km/s; with Orekit's digits the difference is 2e-16.
const BIAS_POSITION_M: f64 = 1e-5;
const BIAS_VELOCITY_MS: f64 = 1e-8;

struct Rows {
    epochs: Vec<(String, Epoch)>,
    numbers: Vec<(String, f64)>,
}

fn utc(h: u8, mi: u8) -> Epoch {
    Epoch::from_gregorian_utc(2025, 6, 1, h, mi, 0, 0)
}
fn header(name: &str) -> Header {
    let created = Epoch::from_gregorian_utc(2026, 12, 15, 9, 30, 0, 0);
    Header {
        originator: "APSIS".into(),
        created,
        object_name: name.into(),
        object_id: "2026-001A".into(),
    }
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
/// D C D, D = diag(sigma), C the correlation 0.5^|i-j|: symmetric, positive definite, awkward entries.
fn covariance(scale: f64) -> Covariance {
    let sigma = [12.3456789, 8.7654321, 10.1010101, 0.0123456789, 0.0087654321, 0.0101010101];
    let correlation = [1.0, 0.5, 0.25, 0.125, 0.0625, 0.03125];
    let p = Matrix6::from_fn(|i, j| scale * sigma[i] * sigma[j] * correlation[i.abs_diff(j)]);
    Covariance::new(&p).expect("a positive definite matrix")
}
fn opm() -> Opm {
    let delta_v = Vector3::new(0.0123456789, -0.0234567891, 0.0034567891);
    let burn = ImpulsiveManeuver { epoch: utc(12, 10), delta_v, axes: Axes::Inertial };
    let maneuvers = vec![OpmManeuver { burn, duration: 30 * Unit::Second, delta_mass: -0.5 }];
    Opm {
        header: header("APSIS OPM"),
        state: state(utc(12, 0), 0.7),
        covariance: Some(covariance(1.0)),
        maneuvers,
    }
}
fn oem() -> Oem {
    let segment = |h: u8, covariances| OemSegment {
        states: (0..4)
            .map(|k| state(utc(h, k), 0.1 * f64::from(h) + 0.01 * f64::from(k)))
            .collect(),
        covariances,
    };
    let segments = vec![segment(12, vec![(utc(12, 1), covariance(2.0))]), segment(13, vec![])];
    Oem { header: header("APSIS OEM"), segments }
}
/// Vallado's SGP4 test satellite 00005 (TLE of the SGP4-VER set), in the file's units.
fn omm() -> Omm {
    let elements = MeanElements {
        epoch: Epoch::from_gregorian_utc(2000, 6, 27, 18, 50, 19, 733_568_000),
        norad_cat_id: 5,
        mean_motion_rev_per_day: 10.82419157,
        eccentricity: 0.1859667,
        inclination_deg: 34.2682,
        raan_deg: 348.7242,
        arg_of_pericenter_deg: 331.7664,
        mean_anomaly_deg: 19.3264,
        bstar_per_earth_radius: 2.8098e-5,
        mean_motion_dot_rev_per_day2: 2.3e-7,
        mean_motion_ddot_rev_per_day3: 0.0,
    };
    Omm { header: header("VANGUARD 2"), elements }
}

/// The epoch in TAI to the attosecond, as the CSV prints it: `YYYY-MM-DDThh:mm:ss.` and 18 digits, the last 9 zero.
fn label(e: &Epoch) -> String {
    let (y, mo, d, h, mi, s, ns) = e.to_gregorian(TimeScale::TAI);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ns:09}000000000")
}
fn numbers<const N: usize>(prefix: &str, keys: [&str; N], x: &[f64]) -> Vec<(String, f64)> {
    keys.iter().zip(x).map(|(k, x)| (format!("{prefix}.{k}"), *x)).collect()
}
fn state_rows(prefix: &str, s: &CartesianState) -> Rows {
    let x = [s.position.as_slice(), s.velocity.as_slice()].concat();
    Rows {
        epochs: vec![(format!("{prefix}.epoch"), s.epoch)],
        numbers: numbers(prefix, ["r.x", "r.y", "r.z", "v.x", "v.y", "v.z"], &x),
    }
}
fn cov_rows(prefix: &str, c: &Covariance) -> Vec<(String, f64)> {
    let m = c.matrix();
    (0..6).flat_map(|i| (0..=i).map(move |j| (format!("{prefix}.cov.{i}{j}"), m[(i, j)]))).collect()
}
fn opm_rows(m: &Opm) -> Rows {
    let (b, c) = (&m.maneuvers[0], m.covariance.as_ref().expect("a covariance"));
    let mut rows = state_rows("opm", &m.state);
    rows.numbers.extend(cov_rows("opm", c));
    let man = [b.burn.delta_v.as_slice(), &[b.duration.to_seconds(), b.delta_mass]].concat();
    rows.numbers.extend(numbers("opm.man", ["dv.x", "dv.y", "dv.z", "duration", "dm"], &man));
    rows.epochs.push(("opm.man.epoch".into(), b.burn.epoch));
    rows
}
fn oem_rows(m: &Oem) -> Rows {
    let mut rows = Rows { epochs: vec![], numbers: vec![] };
    for (i, seg) in m.segments.iter().enumerate() {
        for (k, s) in seg.states.iter().enumerate() {
            let r = state_rows(&format!("oem.s{i}.t{k}"), s);
            rows.epochs.extend(r.epochs);
            rows.numbers.extend(r.numbers);
        }
        for (k, (epoch, c)) in seg.covariances.iter().enumerate() {
            rows.epochs.push((format!("oem.s{i}.c{k}.epoch"), *epoch));
            rows.numbers.extend(cov_rows(&format!("oem.s{i}.c{k}"), c));
        }
    }
    rows
}
/// Orekit holds rad, rad/s, rad/s^2, rad/s^3. The factors are the unit definitions Orekit applies (2 pi / 86400 per
/// rev/day, pi / 180 per degree); `omm_values_are_the_hand_worked_si` pins two results as literals.
fn omm_rows(m: &Omm) -> Rows {
    let e = &m.elements;
    let rev = |x: f64, n: i32| x * 2.0 * PI / 86400.0_f64.powi(n);
    let x = [
        rev(e.mean_motion_rev_per_day, 1),
        e.eccentricity,
        e.inclination_deg.to_radians(),
        e.raan_deg.to_radians(),
        e.arg_of_pericenter_deg.to_radians(),
        e.mean_anomaly_deg.to_radians(),
        e.bstar_per_earth_radius,
        rev(e.mean_motion_dot_rev_per_day2, 2),
        rev(e.mean_motion_ddot_rev_per_day3, 3),
        f64::from(e.norad_cat_id),
    ];
    let keys = ["n", "e", "i", "raan", "argp", "m", "bstar", "ndot", "nddot", "norad"];
    Rows { epochs: vec![("omm.epoch".into(), e.epoch)], numbers: numbers("omm", keys, &x) }
}

fn csv() -> BTreeMap<&'static str, &'static str> {
    CSV.lines()
        .filter(|l| !l.starts_with('#'))
        .map(|l| l.split_once(',').expect("key,value"))
        .collect()
}
fn compare(prefix: &str, rows: &Rows, allowed: u64) {
    let csv = csv();
    let held = csv.keys().filter(|k| k.starts_with(prefix)).count();
    assert_eq!(held, rows.epochs.len() + rows.numbers.len(), "{prefix} rows");
    for (key, epoch) in &rows.epochs {
        assert_eq!(csv[key.as_str()], label(epoch), "{key}");
    }
    let ulps = |(key, x): &(String, f64)| {
        let orekit: f64 = csv[key.as_str()].parse().expect("a number");
        (orekit.to_bits().abs_diff(x.to_bits()), key.clone())
    };
    let (worst, at) = rows.numbers.iter().map(ulps).max().expect("rows");
    assert!(worst <= allowed, "{prefix} {worst} ulp at {at}");
}
fn fixture(name: &str, write: impl FnOnce(&mut Vec<u8>) -> Result<(), CcsdsError>) {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/data/orekit_ccsds");
    let mut out = vec![];
    write(&mut out).expect("writable");
    if std::env::var_os("APSIS_WRITE_CCSDS_FIXTURES").is_some() {
        fs::write(dir.join(name), out).expect("a writable fixture");
        panic!("fixtures rewritten; unset APSIS_WRITE_CCSDS_FIXTURES");
    }
    assert_eq!(fs::read(dir.join(name)).expect("a committed fixture"), out, "{name} changed");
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
    compare("opm.", &opm_rows(&opm()), 1);
}
#[test]
fn orekit_holds_the_oem_apsis_wrote() {
    compare("oem.", &oem_rows(&oem()), 1);
}
#[test]
fn orekit_holds_the_omm_apsis_wrote_once_given_the_tle_keys_it_requires() {
    compare("omm.", &omm_rows(&omm()), 1);
}
#[test]
fn omm_values_are_the_hand_worked_si() {
    // n = 10.82419157 rev/day x 2 pi = 68.0104014347 rad/day; / 86400 s = 7.87157424013e-4 rad/s.
    // i = 34.2682 deg x pi / 180 = 0.598092918732 rad. Digits to 12: relative 1e-11 covers their rounding.
    let numbers = omm_rows(&omm()).numbers;
    for (key, want) in [("omm.n", 7.87157424013e-4), ("omm.i", 0.598092918732)] {
        let got = numbers.iter().find(|r| r.0 == key).expect("a row").1;
        assert!((got - want).abs() <= 1e-11 * want, "{key} {got:e}");
    }
}
#[test]
fn orekit_refuses_the_omm_apsis_wrote_for_the_tle_keys_it_omits() {
    // ELEMENT_SET_NO and REV_AT_EPOCH, which ADR 0041 skips; the generator adds them in memory to read the elements.
    let message =
        "org.orekit.errors.OrekitException: value for key ELEMENT_SET_NO has not been initialized";
    assert_eq!(csv()["refusal.omm"], message);
    let file = fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/data/orekit_ccsds/apsis.omm"
    ));
    let file = file.expect("a committed fixture");
    assert!(
        !file.contains("ELEMENT_SET_NO") && !file.contains("REV_AT_EPOCH"),
        "write_omm changed: rewrite this test"
    );
}
#[test]
fn orekit_holds_the_header_and_metadata_apsis_wrote() {
    let (csv, created) = (csv(), label(&opm().header.created));
    let cases = [
        ("opm", "APSIS OPM", "GCRF", "TAI"),
        ("oem.s0", "APSIS OEM", "GCRF", "TAI"),
        ("oem.s1", "APSIS OEM", "GCRF", "TAI"),
        ("omm", "VANGUARD 2", "TEME", "UTC"),
    ];
    for (key, name, frame, system) in cases {
        let want = [
            ("originator", "APSIS"),
            ("created", created.as_str()),
            ("object_name", name),
            ("object_id", "2026-001A"),
            ("centre", "EARTH"),
            ("frame", frame),
            ("time_system", system),
        ];
        for (field, value) in want {
            assert_eq!(csv[format!("meta.{key}.{field}").as_str()], value, "{key} {field}");
        }
    }
}
#[test]
fn apsis_reads_the_oem_orekit_wrote_to_the_gcrf_states_it_was_written_from() {
    let oem = read_oem(include_bytes!("data/orekit_ccsds/orekit.oem").as_slice()).expect("OEM");
    let (csv, states) = (csv(), &oem.segments[0].states);
    let held = csv.keys().filter(|k| k.starts_with("src.") && k.contains("epoch")).count();
    assert_eq!((oem.segments.len(), states.len()), (1, held));
    let (mut worst_r, mut worst_v) = (0.0_f64, 0.0_f64);
    for (k, s) in states.iter().enumerate() {
        let get = |key: &str| -> f64 {
            csv[format!("src.{k}.{key}").as_str()].parse().expect("a number")
        };
        let r = Vector3::new(get("r.x"), get("r.y"), get("r.z"));
        let v = Vector3::new(get("v.x"), get("v.y"), get("v.z"));
        assert_eq!(csv[format!("src.{k}.epoch").as_str()], label(&s.epoch), "state {k}");
        assert_eq!(s.frame, FrameId::EARTH_J2000);
        worst_r = worst_r.max((s.position - r).amax());
        worst_v = worst_v.max((s.velocity - v).amax());
    }
    assert!(worst_r <= BIAS_POSITION_M, "position differs by {worst_r:e} m");
    assert!(worst_v <= BIAS_VELOCITY_MS, "velocity differs by {worst_v:e} m/s");
}
