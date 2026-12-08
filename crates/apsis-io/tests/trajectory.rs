//! Trajectory export against the byte layout of ADR 0010: hand-built CSV and binary, bit-exact round trips, errors.

use apsis_core::{frame::FrameId, state::CartesianState};
use apsis_io::trajectory::{TrajectoryError, read_binary, read_csv, write_binary, write_csv};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use proptest::prelude::*;
use std::io::ErrorKind;

const FRAME: FrameId = FrameId::EARTH_J2000;
const HEADER: &str = "# apsis-trajectory 1 399 1\net_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n";
type Write = fn(&mut Vec<u8>, FrameId, &[CartesianState]) -> Result<(), TrajectoryError>;
type Read = fn(&[u8]) -> Result<Vec<CartesianState>, TrajectoryError>;
const CSV: (Write, Read) = (|o, f, s| write_csv(o, f, s), |i| read_csv(i));
const BINARY: (Write, Read) = (|o, f, s| write_binary(o, f, s), |i| read_binary(i));

fn state(et_ns: i64, frame: FrameId, v: [f64; 6]) -> CartesianState {
    CartesianState {
        epoch: Epoch::from_et_duration(Duration::from_truncated_nanoseconds(et_ns)),
        frame,
        position: Vector3::new(v[0], v[1], v[2]),
        velocity: Vector3::new(v[3], v[4], v[5]),
    }
}

const ROWS: [(i64, [f64; 6]); 2] = [
    (1_500_000_000, [1.0, 2.0, 3.0, 0.5, -0.25, 0.0]),
    (-2_000_000_000, [4.0, 5.0, 6.0, 7.0, 8.0, 9.0]),
];
fn samples() -> Vec<CartesianState> {
    ROWS.iter().map(|&(ns, v)| state(ns, FRAME, v)).collect()
}

/// Writes twice: the bytes must be a pure function of the samples.
fn written(format: (Write, Read), frame: FrameId, states: &[CartesianState]) -> Vec<u8> {
    let (mut out, mut again) = (Vec::new(), Vec::new());
    (format.0)(&mut out, frame, states).expect("writing to a Vec");
    (format.0)(&mut again, frame, states).expect("writing to a Vec");
    assert_eq!(out, again);
    out
}

/// Epoch ET duration, frame and every float bit: what a lossless round trip must keep.
fn bits(states: &[CartesianState]) -> Vec<(Duration, FrameId, [u64; 6])> {
    let key = |s: &CartesianState| {
        (s.epoch.to_et_duration(), s.frame, s.to_vector().map(f64::to_bits).into())
    };
    states.iter().map(key).collect()
}

fn write_errors(frame: FrameId, states: &[CartesianState]) -> [TrajectoryError; 2] {
    [CSV, BINARY].map(|(write, _)| write(&mut Vec::new(), frame, states).expect_err("must fail"))
}

fn assert_round_trip(frame: FrameId, states: &[CartesianState]) {
    for format in [CSV, BINARY] {
        let back = (format.1)(&written(format, frame, states)).expect("reading what was written");
        assert_eq!(bits(&back), bits(states));
    }
}

#[test]
fn csv_of_two_samples_matches_adr_0010() {
    let rows = "1500000000,1.0,2.0,3.0,0.5,-0.25,0.0\n-2000000000,4.0,5.0,6.0,7.0,8.0,9.0\n";
    assert_eq!(written(CSV, FRAME, &samples()), format!("{HEADER}{rows}").into_bytes());
}

#[test]
fn binary_of_two_samples_matches_adr_0010_layout() {
    let mut want = b"APSISTRJ".to_vec();
    want.extend([1, 0]);
    want.extend(399_i32.to_le_bytes());
    want.extend(1_i32.to_le_bytes());
    for (et_ns, v) in ROWS {
        want.extend(et_ns.to_le_bytes());
        want.extend(v.iter().flat_map(|x| x.to_le_bytes()));
    }
    assert_eq!(want.len(), 18 + 56 * 2);
    assert_eq!(written(BINARY, FRAME, &samples()), want);
}

#[test]
fn extreme_floats_and_epochs_round_trip_bit_exactly() {
    let floats = [
        [0.0, -0.0, 5e-324, f64::from_bits(0x000f_ffff_ffff_ffff)],
        [f64::MIN_POSITIVE, f64::MAX, -f64::MAX, f64::INFINITY],
    ]
    .concat();
    let epochs = [i64::MIN, -1, 0, 1, 850_000_020_000_002_460, i64::MAX];
    let row = |i: usize| std::array::from_fn(|k| floats[(i + k) % floats.len()]);
    let states: Vec<_> =
        (0..floats.len()).map(|i| state(epochs[i % epochs.len()], FRAME, row(i))).collect();
    assert_round_trip(FRAME, &states);
}

proptest! {
    #[test]
    fn arbitrary_trajectories_round_trip_bit_exactly(
        centre: i32,
        orientation: i32,
        rows in prop::collection::vec((any::<i64>(), prop::array::uniform6(any::<u64>())), 0..8),
    ) {
        prop_assume!(rows.iter().all(|(_, v)| v.iter().all(|b| !f64::from_bits(*b).is_nan())));
        let frame = FrameId { centre, orientation };
        let states: Vec<_> = rows.iter().map(|&(ns, v)| state(ns, frame, v.map(f64::from_bits))).collect();
        assert_round_trip(frame, &states);
    }
}

#[test]
fn empty_trajectory_writes_the_header_only_and_reads_back_empty() {
    assert_eq!(written(CSV, FRAME, &[]), HEADER.as_bytes());
    // Magic, version 1, centre 399 = 0x018f, orientation 1.
    assert_eq!(written(BINARY, FRAME, &[]), b"APSISTRJ\x01\x00\x8f\x01\x00\x00\x01\x00\x00\x00");
    assert_round_trip(FRAME, &[]);
}

#[test]
fn sample_in_another_frame_is_a_frame_mismatch() {
    let other = FrameId { centre: 10, orientation: 1 };
    for err in write_errors(FRAME, &[samples()[0], state(0, other, [0.0; 6])]) {
        let TrajectoryError::FrameMismatch { expected, found } = err else { panic!("{err:?}") };
        assert_eq!((expected, found), (FRAME, other));
    }
}

#[test]
fn epoch_beyond_i64_nanoseconds_is_out_of_range() {
    // |1e10 s| = 1e19 ns > i64::MAX = 9.22e18 ns.
    for seconds in [1e10, -1e10] {
        let far = CartesianState { epoch: Epoch::from_et_seconds(seconds), ..samples()[0] };
        for err in write_errors(FRAME, &[far]) {
            assert!(matches!(err, TrajectoryError::EpochOutOfRange), "{err:?}");
        }
    }
}

#[test]
fn wrong_magic_or_first_line_is_not_a_trajectory() {
    let mut binary = written(BINARY, FRAME, &samples());
    binary[..8].copy_from_slice(b"APSISTRX");
    for r in [read_csv(b"time,x\n1,2\n".as_slice()), read_binary(&binary[..])] {
        assert!(matches!(r, Err(TrajectoryError::NotTrajectory)), "{r:?}");
    }
}

#[test]
fn version_2_is_unsupported_in_both_formats() {
    let mut binary = written(BINARY, FRAME, &samples());
    binary[8..10].copy_from_slice(&2_u16.to_le_bytes());
    for r in [read_csv(b"# apsis-trajectory 2 399 1\n".as_slice()), read_binary(&binary[..])] {
        assert!(matches!(r, Err(TrajectoryError::UnsupportedVersion(2))), "{r:?}");
    }
}

#[test]
fn binary_cut_inside_a_record_is_unexpected_eof() {
    let bytes = written(BINARY, FRAME, &samples());
    for len in [18 + 56 + 1, 18 + 56 + 55, bytes.len() - 1] {
        let Err(TrajectoryError::Io(e)) = read_binary(&bytes[..len]) else { panic!("{len}") };
        assert_eq!(e.kind(), ErrorKind::UnexpectedEof);
    }
}

#[test]
fn csv_row_with_a_non_numeric_field_is_an_error() {
    let text = format!("{HEADER}1500000000,1.0,two,3.0,0.5,-0.25,0.0\n");
    assert!(read_csv(text.as_bytes()).is_err());
}
