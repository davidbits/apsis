//! Minor bodies from kernels (ADR 0032): Phobos and Deimos from `mar099s`, the segments `load` refuses, and
//! `with_bodies`, against CSPICE and extended-precision references from `data/minor_bodies_reference.py`.

use apsis_core::ephemeris::{Body, Ephemeris, EphemerisError};
use apsis_core::force::{ForceModel, Segment, ThirdBody};
use apsis_core::frame::FrameId;
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::{env, path::Path, sync::Arc};

const SPK_ECLIPTIC: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/minor_bodies_ecliptic.bsp");
const SPK_TYPE13: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/minor_bodies_type13.bsp");
const SPK_GAP: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/minor_bodies_gap.bsp");
const SPK_CYCLE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/minor_bodies_cycle.bsp");
const SPK_TYPE15: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/minor_bodies_type15.bsp");

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}"))
        .unwrap_or_else(|_| panic!("APSIS_DATASET_{name} is unset: run through the gate"))
}

fn load(kernels: &[&str]) -> Result<Ephemeris, EphemerisError> {
    let paths: Vec<_> = kernels.iter().map(Path::new).collect();
    Ephemeris::load(&paths, Path::new(&var("GM_DE440")), Path::new(&var("PCK00011")))
}

fn ephemeris() -> Ephemeris {
    load(&[&var("DE440S"), &var("MAR099S")]).expect("kernels load")
}

fn et(seconds: f64) -> Epoch {
    Epoch::from_et_seconds(seconds)
}

/// Data rows of a reference CSV: comment and column-header lines dropped, fields as numbers or labels.
fn rows(csv: &str) -> Vec<Vec<&str>> {
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(|l| l.split(',').collect()).collect()
}

fn numbers(fields: &[&str]) -> Vec<f64> {
    fields.iter().map(|f| f.parse().expect("number")).collect()
}

/// Every row of a CSPICE `spkgeo` CSV (body, centre, ET, J2000 state in km and km/s, scaled by the exact factor
/// 1e3) to 1e-14 relative on each vector norm of the difference, ADR 0008's bound. The prototype of ADR 0032
/// found anise bit-identical (18 of 18 queries; scratch runs: 0 on 112 and 5 rows), so the allowance covers only
/// the round-off of the km to m scaling and of summing SPK segments (a few 1e-16 each).
fn assert_states_match(ephemeris: &Ephemeris, csv: &str, min_rows: usize) {
    let table = rows(csv);
    assert!(table.len() >= min_rows);
    for row in table {
        let [body, centre] = [row[0], row[1]].map(|f| f.parse::<i32>().expect("NAIF id"));
        let want = numbers(&row[2..]);
        let frame = FrameId { centre, orientation: 1 };
        let got = ephemeris.state(body, frame, et(want[0])).expect("covered");
        let [position, velocity] = [1, 4].map(|i| Vector3::from_row_slice(&want[i..i + 3]) * 1e3);
        let at = format!("{body} from {centre} at {}", want[0]);
        assert!((got.position - position).norm() <= 1e-14 * position.norm(), "{at}");
        assert!((got.velocity - velocity).norm() <= 1e-14 * velocity.norm(), "{at}");
    }
}

#[test]
#[ignore = "dataset: mar099s"]
fn phobos_and_deimos_states_match_cspice_spkgeo() {
    let csv = include_str!("data/minor_bodies_states.csv");
    assert_states_match(&ephemeris(), csv, 12 * 8);
}

/// Phobos's `ThirdBody` on a Mars-centred spacecraft against `minor_bodies_third_body.csv`. Tolerance 16 eps
/// scale + eps |want| as in `nbody.rs`, where scale = GM / `|s|^2` is the size of the two terms that cancel: each
/// carries a few roundings (s - r, the norm, the cube, the division), about 6 eps of its size, so 12 eps with
/// margin; plus eps of the result for adding into the accumulator.
#[test]
#[ignore = "dataset: mar099s"]
fn phobos_third_body_matches_extended_precision_reference() {
    let ephemeris = Arc::new(ephemeris());
    let table = rows(include_str!("data/minor_bodies_third_body.csv"));
    assert!(table.len() >= 8);
    let third = ThirdBody::new(ephemeris, 401).expect("GM known");
    for row in table {
        let centre = row[1].parse().expect("NAIF id");
        let [seconds, rx, ry, rz, ax, ay, az, scale] = numbers(&row[3..])[..] else {
            panic!("columns")
        };
        let segment = Segment {
            epoch: et(seconds - 3600.0),
            frame: FrameId { centre, orientation: 1 },
            mass: 1.0,
            thrust: None,
            drag: None,
            radiation: None,
            inertia: None,
            flight: None,
        };
        let mut a = Vector3::zeros();
        third.accelerate(&segment, 3600.0, &Vector6::new(rx, ry, rz, 1.0e3, -2.0e3, 3.0e3), &mut a);
        let want = Vector3::new(ax, ay, az);
        let tolerance = 16.0 * f64::EPSILON * scale + f64::EPSILON * want.norm();
        assert!((a - want).norm() <= tolerance, "{}: {a:?} against {want:?}", row[0]);
    }
}

// The SPKs are written by the generator with spkw08 in ECLIPJ2000 (frame 17) and spkw15 in J2000 (frame 1).
#[test]
#[ignore = "dataset: mar099s"]
fn load_refuses_segments_not_in_j2000_or_of_a_type_anise_lacks() {
    for (spk, frame, data_type) in [(SPK_ECLIPTIC, 17, 8), (SPK_TYPE15, 1, 15)] {
        let Err(error) = load(&[&var("DE440S"), spk]) else { panic!("{spk} loaded") };
        assert_eq!(
            error.to_string(),
            format!("body 2999001 w.r.t. 10: SPK type {data_type} in frame {frame}")
        );
        let EphemerisError::Segment { body, centre, frame: got_frame, data_type: got_type } = error
        else {
            panic!("{error:?}")
        };
        assert_eq!((body, centre, got_frame, got_type), (2999001, 10, frame, data_type));
    }
}

// anise evaluates type 13 (Hermite, written with `spkw13`): a loader that refuses it must fail here.
#[test]
#[ignore = "dataset: mar099s"]
fn load_accepts_a_type_13_segment_and_state_matches_cspice() {
    let ephemeris = load(&[&var("DE440S"), SPK_TYPE13]).expect("type 13 loads");
    assert_states_match(&ephemeris, include_str!("data/minor_bodies_type13.csv"), 3);
}

#[test]
#[ignore = "dataset: mar099s"]
fn load_still_accepts_de440s_and_mar099s() {
    assert!(load(&[&var("DE440S")]).is_ok());
    assert!(load(&[&var("DE440S"), &var("MAR099S")]).is_ok());
}

// The gap file holds body 2999001 about the Sun (10) over ET [0, 7000], [28000, 35000] and [35000, 42000] s.
#[test]
#[ignore = "dataset: de440s"]
fn covers_a_body_over_its_segments_and_not_across_a_hole_or_past_the_ends() {
    let ephemeris = load(&[&var("DE440S"), SPK_GAP]).expect("loads");
    for ((a, b), want) in [
        ((100.0, 6900.0), true),
        ((28100.0, 34900.0), true),
        ((0.0, 7000.0), true),
        ((6000.0, 29000.0), false),
        ((-100.0, 5000.0), false),
        ((30000.0, 41000.0), true),
        ((30000.0, 42100.0), false),
    ] {
        assert_eq!(ephemeris.covers(2999001, et(a), et(b)), want, "[{a}, {b}]");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn covers_refuses_a_body_whose_centre_has_no_segments() {
    let orphan = load(&[SPK_GAP]).expect("loads");
    assert!(!orphan.covers(2999001, et(100.0), et(6900.0)), "the Sun is in no kernel");
}

#[test]
#[ignore = "dataset: mar099s"]
fn covers_a_planetary_body_inside_its_span_and_not_past_it() {
    let ephemeris = ephemeris();
    let (inside, past) = (et(1.0e9), Epoch::from_et_seconds(2.0e9));
    assert!(ephemeris.covers(401, inside, inside + hifitime::Unit::Day));
    assert!(!ephemeris.covers(401, inside, past));
}

#[test]
#[ignore = "dataset: de440s"]
fn covers_the_barycentre_always() {
    let ephemeris = load(&[&var("DE440S")]).expect("loads");
    assert!(ephemeris.covers(0, et(-1.0e12), et(1.0e12)));
}

// CSPICE cannot write a body about itself; two bodies about each other is the shortest cycle it can.
#[test]
#[ignore = "dataset: de440s"]
fn covers_refuses_bodies_centred_on_each_other_without_recursing_forever() {
    let ephemeris = load(&[&var("DE440S"), SPK_CYCLE]).expect("loads");
    for body in [2999002, 2999003] {
        assert!(!ephemeris.covers(body, et(100.0), et(6900.0)), "{body}");
    }
}

fn invented() -> [Body; 3] {
    [
        Body { naif_id: 2999001, gm: Some(1.5e9), radius: Some(111.0e3) },
        Body { naif_id: 2999002, gm: Some(2.5e9), radius: None },
        Body { naif_id: 2999003, gm: None, radius: Some(7.0e3) },
    ]
}

#[test]
#[ignore = "dataset: mar099s"]
fn with_bodies_adds_a_gm_and_a_radius_for_bodies_the_kernels_lack() {
    let ephemeris = ephemeris().with_bodies(&invented());
    assert_eq!(ephemeris.gm(2999001).expect("given").to_bits(), 1.5e9_f64.to_bits());
    assert_eq!(ephemeris.radius(2999001).expect("given").to_bits(), 111.0e3_f64.to_bits());
    assert_eq!(ephemeris.gm(2999002).expect("given").to_bits(), 2.5e9_f64.to_bits());
    assert_eq!(ephemeris.radius(2999003).expect("given").to_bits(), 7.0e3_f64.to_bits());
}

#[test]
#[ignore = "dataset: mar099s"]
fn with_bodies_leaves_the_value_not_given_missing() {
    let ephemeris = ephemeris().with_bodies(&invented());
    assert!(matches!(ephemeris.radius(2999002), Err(EphemerisError::NoRadius(2999002))));
    assert!(matches!(ephemeris.gm(2999003), Err(EphemerisError::NoGm(2999003))));
}

fn bits(ephemeris: &Ephemeris, body: i32) -> [Option<u64>; 2] {
    [ephemeris.gm(body), ephemeris.radius(body)].map(|v| v.ok().map(f64::to_bits))
}

#[test]
#[ignore = "dataset: mar099s"]
fn with_bodies_leaves_other_bodies_and_an_empty_slice_unchanged() {
    let plain = ephemeris();
    let (added, empty) = (ephemeris().with_bodies(&invented()), ephemeris().with_bodies(&[]));
    for body in [10, 399, 301, 499, 401, 402, 12345] {
        assert_eq!(bits(&added, body), bits(&plain, body), "added {body}");
        assert_eq!(bits(&empty, body), bits(&plain, body), "empty {body}");
    }
    assert!(bits(&plain, 399)[0].is_some() && bits(&plain, 12345) == [None, None]);
}
