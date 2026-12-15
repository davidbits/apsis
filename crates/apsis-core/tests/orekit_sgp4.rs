//! SGP4 and TEME to J2000 against Orekit 13.1.9's `TLEPropagator` for 00005 of Vallado's `SGP4-VER.TLE`
//! (ADR 0042; `tests/data/orekit_sgp4.csv`, made by `tests/data/orekit_sgp4.py`).

use apsis_core::{catalogue::Sgp4, ephemeris::Ephemeris, frame::FrameId};
use hifitime::{Duration, Epoch, TimeScale};
use nalgebra::Vector3;
use sgp4::Elements;
use std::{env, path::Path};

const TLE_1: &str = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753";
const TLE_2: &str = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667";

/// Rows of the CSV: minutes since the element epoch, then [r, v] in TEME and [r, v] in GCRF (m, m/s).
fn rows() -> Vec<(f64, [Vector3<f64>; 4])> {
    include_str!("data/orekit_sgp4.csv")
        .lines()
        .filter(|l| !l.starts_with('#'))
        .map(|l| {
            let x: Vec<f64> = l.split(',').map(|f| f.parse().expect("a number")).collect();
            (x[0], [1, 4, 7, 10].map(|i| Vector3::from_row_slice(&x[i..i + 3])))
        })
        .collect()
}

/// The element epoch plus `minutes` counted in TAI, as ADR 0042 requires.
fn at(sgp4: &Sgp4, minutes: f64) -> Epoch {
    let tai = sgp4.epoch().to_tai_duration() + Duration::from_seconds(minutes * 60.0);
    Epoch::from_tai_duration(tai).to_time_scale(TimeScale::ET)
}

fn sgp4() -> Sgp4 {
    let elements =
        Elements::from_tle(None, TLE_1.as_bytes(), TLE_2.as_bytes()).expect("TLE parses");
    Sgp4::new(&elements, Duration::from_days(10.0)).expect("elements accepted")
}

#[test]
fn teme_state_matches_orekit_tle_propagator() {
    let sgp4 = sgp4();
    let (mut worst_r, mut worst_v) = (0.0_f64, 0.0_f64);
    for (t, [r, v, ..]) in rows() {
        let state = sgp4.teme(at(&sgp4, t)).expect("propagates").state;
        worst_r = worst_r.max((state.position - r).norm());
        worst_v = worst_v.max((state.velocity - v).norm());
    }
    println!("TEME: largest difference {worst_r:e} m, {worst_v:e} m/s");
    // Both are SGP4 in WGS 72; ADR 0042: Vallado's file agrees with the crate to 4.2 mm.
    assert!(worst_r < 1e-2 && worst_v < 1e-5, "{worst_r:e} m, {worst_v:e} m/s");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn j2000_state_matches_orekit_gcrf_within_5e_7_of_the_radius() {
    let var = |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: use the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let ephemeris =
        Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck))
            .expect("kernels load");
    let sgp4 = sgp4();
    let mut worst = 0.0_f64;
    for (t, [_, _, r, _]) in rows() {
        let teme = sgp4.teme(at(&sgp4, t)).expect("propagates").state;
        let got = ephemeris.transform(&teme, FrameId::EARTH_J2000).expect("covered").position;
        worst = worst.max((got - r).norm() / r.norm());
    }
    println!("J2000: largest |dr| / |r| {worst:e}");
    // ADR 0042: the 23 mas frame bias plus Orekit's nutation corrections, about 2e-7 rad.
    assert!(worst < 5e-7, "{worst:e}");
}
