//! SGP4 against Vallado's verification vectors and AIAA 2006-6753 Appendix C (ADR 0042).

use apsis_core::catalogue::{CatalogueError, Sgp4};
use apsis_core::{ephemeris::Ephemeris, frame::FrameId, state::CartesianState, time};
use hifitime::{Duration, Epoch, TimeScale, Unit};
use nalgebra::Vector3;
use sgp4::Elements;
use std::{collections::BTreeMap, env, fs, path::Path};

const KM: f64 = 1e3;
/// Longer than any row of `tcppver.out`: 20413 runs to 1 844 340 min, about 1280 days.
fn max_age() -> Duration {
    Duration::from_days(2000.0)
}

struct Case {
    satellite: String,
    elements: Elements,
    /// Output step of the case, minutes: the last field of the TLE's second line.
    step: f64,
    /// (minutes since the element epoch, [km, km/s] in TEME) of every `tcppver.out` row of the case.
    rows: Vec<(f64, [f64; 6])>,
}

fn dataset(name: &str) -> String {
    let var = format!("APSIS_DATASET_{name}");
    fs::read_to_string(env::var(&var).unwrap_or_else(|_| panic!("{var} is unset: use the gate")))
        .expect("dataset reads")
}

/// TLE checksum: digits and minus signs of the first 68 columns, modulo 10.
fn checksum(line: &str) -> char {
    let sum: u32 =
        line.chars().take(68).map(|c| c.to_digit(10).unwrap_or(u32::from(c == '-'))).sum();
    char::from_digit(sum % 10, 10).expect("a digit")
}

/// The 33 cases of `SGP4-VER.TLE` paired by order with the blocks of `tcppver.out` (20413 appears twice).
fn cases() -> Vec<Case> {
    let tle = dataset("SGP4_VER_TLE");
    let lines: Vec<_> =
        tle.lines().filter(|l| l.starts_with("1 ") || l.starts_with("2 ")).collect();
    let out = dataset("SGP4_TCPPVER");
    let mut blocks: Vec<Vec<(f64, [f64; 6])>> = vec![];
    for line in out.lines() {
        let f: Vec<f64> = line.split_whitespace().take(7).map_while(|w| w.parse().ok()).collect();
        if let Ok(row) = <[f64; 7]>::try_from(f) {
            let state = [row[1], row[2], row[3], row[4], row[5], row[6]];
            blocks.last_mut().expect("a header first").push((row[0], state));
        } else {
            blocks.push(vec![]);
        }
    }
    assert_eq!((lines.len() / 2, blocks.len()), (33, 33));
    lines
        .chunks(2)
        .zip(blocks)
        .map(|(pair, rows)| {
            let satellite = pair[0][2..7].to_owned();
            // The file's second line carries the start, stop and step minutes after column 69.
            let step = pair[1][69..]
                .split_whitespace()
                .nth(2)
                .and_then(|w| w.parse().ok())
                .expect("a step");
            let [mut l1, mut l2] = [pair[0].to_owned(), pair[1][..69].to_owned()];
            // The file leaves column 63 (ephemeris type) of 11801 blank, which the parser rejects.
            if satellite == "11801" {
                l1.replace_range(62..63, "0");
            }
            // 11801 and 33333 to 33335 carry checksums that do not match their columns.
            if ["11801", "33333", "33334", "33335"].contains(&satellite.as_str()) {
                for l in [&mut l1, &mut l2] {
                    l.replace_range(68..69, &checksum(l).to_string());
                }
            }
            let elements =
                Elements::from_tle(None, l1.as_bytes(), l2.as_bytes()).expect("TLE parses");
            Case { satellite, elements, step, rows }
        })
        .collect()
}

/// The element epoch plus `after`, counted in TAI as ADR 0042 requires and returned on the ET scale.
/// `Epoch + Duration` would add in ET, whose difference from TAI has a periodic term of up to 1.657 ms.
/// A model subtracting epochs in ET is off by that times the speed, so about 5 cm at the 360 min rows
/// (00005 and 11801 step 360 min) against the 1 cm bound.
fn after(sgp4: &Sgp4, after: Duration) -> Epoch {
    Epoch::from_tai_duration(sgp4.epoch().to_tai_duration() + after).to_time_scale(TimeScale::ET)
}

fn minutes(sgp4: &Sgp4, minutes: f64) -> Epoch {
    after(sgp4, Duration::from_seconds(minutes * 60.0))
}

#[test]
#[ignore = "dataset: sgp4_ver_tle, sgp4_tcppver"]
fn states_match_vallado_tcppver_out_within_1_cm() {
    let mut count = 0;
    for case in cases().iter().filter(|c| c.satellite != "33334") {
        let sgp4 = Sgp4::new(&case.elements, max_age()).expect("elements accepted");
        for (t, row) in &case.rows {
            let got = sgp4
                .teme(minutes(&sgp4, *t))
                .unwrap_or_else(|e| panic!("{} {t}: {e}", case.satellite));
            let [r, v] = [0, 3].map(|i| Vector3::from_row_slice(&row[i..i + 3]) * KM);
            let label = format!("{} at {t} min", case.satellite);
            assert_eq!(got.state.frame, FrameId::EARTH_TEME, "{label}");
            assert_eq!(got.elements, sgp4.epoch(), "{label}");
            // 1 cm and 1e-5 m/s: the file prints 1e-8 km (1e-5 m) and 1e-9 km/s; the crate's largest
            // difference measured in the ADR 0042 prototype is 4.2 mm and 2e-6 m/s.
            assert!((got.state.position - r).norm() <= 0.01, "{label}: {}", got.state.position - r);
            assert!((got.state.velocity - v).norm() <= 1e-5, "{label}: {}", got.state.velocity - v);
            count += 1;
        }
    }
    assert_eq!(count, 666);
}

#[test]
#[ignore = "dataset: sgp4_ver_tle, sgp4_tcppver"]
fn eccentricity_below_zero_at_epoch_diverges_for_33334() {
    let case = cases().into_iter().find(|c| c.satellite == "33334").expect("33334 is in the file");
    let sgp4 = Sgp4::new(&case.elements, max_age()).expect("elements accepted");
    assert!(matches!(sgp4.teme(sgp4.epoch()), Err(CatalogueError::Diverged(_))));
}

#[test]
#[ignore = "dataset: sgp4_ver_tle, sgp4_tcppver"]
fn one_step_past_the_last_row_fails_as_vallado_codes_1_to_6() {
    // Vallado's errors 1 to 4 (diverged) and 6 (decayed). The second 20413 case, which stops at its
    // last row before its end minute, is the one that decays; the first runs on to 4320 min.
    let cases: BTreeMap<_, _> = cases().into_iter().map(|c| (c.satellite.clone(), c)).collect();
    for (satellite, diverges) in [
        ("22312", true),
        ("28350", true),
        ("33333", true),
        ("28872", false),
        ("29141", false),
        ("20413", false),
    ] {
        let case = &cases[satellite];
        let sgp4 = Sgp4::new(&case.elements, max_age()).expect("elements accepted");
        let past = minutes(&sgp4, case.rows.last().expect("rows").0 + case.step);
        let got = sgp4.teme(past);
        let ok = if diverges {
            matches!(got, Err(CatalogueError::Diverged(_)))
        } else {
            matches!(got, Err(CatalogueError::Decayed { epoch }) if epoch == past)
        };
        assert!(ok, "{satellite}: {got:?}");
    }
}

// 00005 of Vallado's first case: SGP4-VER.TLE and AIAA 2006-6753 Rev 3 Appendix C.
const TLE_1: &str = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753";
const TLE_2: &str = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667";

fn sgp4_00005(max_age: Duration) -> Sgp4 {
    let elements =
        Elements::from_tle(None, TLE_1.as_bytes(), TLE_2.as_bytes()).expect("TLE parses");
    Sgp4::new(&elements, max_age).expect("elements accepted")
}

#[test]
fn element_epoch_of_00005_is_its_tle_day_in_utc_within_1_us() {
    // Day 179.78495062 of 2000 is 2000-06-27T18:50:19.733568Z (Vallado's tcppver.out prints .733571).
    let want = time::parse_utc("2000-06-27T18:50:19.733568Z").expect("valid");
    let got = sgp4_00005(max_age()).epoch();
    assert!((got - want).abs() <= Unit::Microsecond * 1.0, "{}", got - want);
}

#[test]
fn epochs_further_than_max_age_from_the_elements_are_stale_on_both_sides() {
    let max_age = Duration::from_days(1.0);
    let sgp4 = sgp4_00005(max_age);
    for sign in [-1.0, 1.0] {
        let edge = after(&sgp4, max_age * sign);
        assert!(sgp4.teme(edge).is_ok(), "exactly max_age, side {sign}");
        let beyond = after(&sgp4, max_age * sign + Unit::Nanosecond * sign);
        assert!(
            matches!(sgp4.teme(beyond), Err(CatalogueError::Stale { epoch }) if epoch == beyond),
            "one nanosecond beyond max_age, side {sign}"
        );
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn teme_to_j2000_matches_aiaa_2006_6753_appendix_c() {
    let var = |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: use the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let ephemeris =
        Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck))
            .expect("kernels load");
    let sgp4 = sgp4_00005(max_age());
    let teme = sgp4.teme(minutes(&sgp4, 4320.0)).expect("propagates").state;
    let got = ephemeris.transform(&teme, FrameId::EARTH_J2000).expect("covered");
    // Appendix C, "of date" option (C-2, C-3): the TEME state of the Appendix at 3 days, km and km/s,
    // to the published J2000 (IAU-76/FK5) state.
    let want = CartesianState {
        epoch: teme.epoch,
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(-9059.9415541, 4659.6971990, 813.9569402) * KM,
        velocity: Vector3::new(-2.233347413, -4.110136158, -3.157394560) * KM,
    };
    // 1 m and 1e-3 m/s: the ADR 0042 prototype gives 0.82 m and 0.47 mm/s, from the 1982 nutation
    // corrections (dpsi, deps) that EARTH_TEME_LEGACY omits, against SGP4's own km accuracy.
    assert!((got.position - want.position).norm() <= 1.0, "{}", got.position - want.position);
    assert!((got.velocity - want.velocity).norm() <= 1e-3, "{}", got.velocity - want.velocity);
}
