//! Trajectory export against the byte layout of ADR 0010 and 0024 (version 3): hand-built CSV and binary,
//! bit-exact round trips, errors.

use apsis_core::propagator::{Integrator, Method};
use apsis_core::subsystem::{Mode, Quantity, Rule, SubsystemState, Subsystems};
use apsis_core::{attitude::Attitude, estimate::Covariance, frame::FrameId, state::CartesianState};
use apsis_io::trajectory::{
    TrajectoryError, read_binary, read_changes_csv, read_covariance_csv, read_csv,
    read_subsystems_csv, write_binary, write_changes_csv, write_covariance_csv, write_csv,
    write_subsystems_csv,
};
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState};
use hifitime::{Duration, Epoch};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use proptest::prelude::*;
use std::io::ErrorKind;

const FRAME: FrameId = FrameId::EARTH_J2000;
const HEADER: &str =
    "# apsis-trajectory 3 399 1\net_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg\n";
const ATTITUDE_HEADER: &str = "# apsis-trajectory 3 399 1\net_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg,\
    qx,qy,qz,qw,wx_rad_s,wy_rad_s,wz_rad_s\n";
type Write = fn(&mut Vec<u8>, FrameId, &[SpacecraftState]) -> Result<(), TrajectoryError>;
type Read = fn(&[u8]) -> Result<Vec<SpacecraftState>, TrajectoryError>;
const CSV: (Write, Read) = (|o, f, s| write_csv(o, f, s), |i| read_csv(i));
const BINARY: (Write, Read) = (|o, f, s| write_binary(o, f, s), |i| read_binary(i));

/// `v` is position, velocity, then propellant.
fn state(et_ns: i64, frame: FrameId, v: [f64; 7]) -> SpacecraftState {
    let orbit = CartesianState {
        epoch: Epoch::from_et_duration(Duration::from_truncated_nanoseconds(et_ns)),
        frame,
        position: Vector3::new(v[0], v[1], v[2]),
        velocity: Vector3::new(v[3], v[4], v[5]),
    };
    SpacecraftState {
        orbit,
        propellant_mass: v[6],
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    }
}

/// Attitude `qx, qy, qz, qw, wx, wy, wz`; the quaternion is stored as given, whatever its norm.
fn with_attitude(s: &SpacecraftState, a: [f64; 7]) -> SpacecraftState {
    let attitude = Attitude {
        orientation: UnitQuaternion::new_unchecked(Quaternion::new(a[3], a[0], a[1], a[2])),
        rate: Vector3::new(a[4], a[5], a[6]),
    };
    SpacecraftState { attitude: Some(attitude), ..*s }
}

const ATTITUDES: [[f64; 7]; 2] =
    [[0.5, 0.5, 0.5, 0.5, 0.125, -0.5, 0.0], [0.0, 0.0, 0.6, 0.8, 1e-3, 2.0, -3.0]];
fn attitude_samples() -> Vec<SpacecraftState> {
    samples().into_iter().zip(ATTITUDES).map(|(s, a)| with_attitude(&s, a)).collect()
}

const ROWS: [(i64, [f64; 7]); 2] = [
    (1_500_000_000, [1.0, 2.0, 3.0, 0.5, -0.25, 0.0, 12.5]),
    (-2_000_000_000, [4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 0.25]),
];
fn samples() -> Vec<SpacecraftState> {
    ROWS.iter().map(|&(ns, v)| state(ns, FRAME, v)).collect()
}

/// Writes twice: the bytes must be a pure function of the samples.
fn written(format: (Write, Read), frame: FrameId, states: &[SpacecraftState]) -> Vec<u8> {
    let (mut out, mut again) = (Vec::new(), Vec::new());
    (format.0)(&mut out, frame, states).expect("writing to a Vec");
    (format.0)(&mut again, frame, states).expect("writing to a Vec");
    assert_eq!(out, again);
    out
}

/// Epoch ET duration, frame and every float bit, propellant then attitude last: what a lossless round trip
/// must keep.
fn bits(states: &[SpacecraftState]) -> Vec<(Duration, FrameId, Vec<u64>)> {
    let key = |s: &SpacecraftState| {
        let orbit = s.orbit.to_vector();
        let attitude = s.attitude.iter().flat_map(|a| a.orientation.coords.iter().chain(&a.rate));
        let floats = orbit.iter().chain([&s.propellant_mass]).chain(attitude).map(|x| x.to_bits());
        (s.orbit.epoch.to_et_duration(), s.orbit.frame, floats.collect())
    };
    states.iter().map(key).collect()
}

fn write_errors(frame: FrameId, states: &[SpacecraftState]) -> [TrajectoryError; 2] {
    [CSV, BINARY].map(|(write, _)| write(&mut Vec::new(), frame, states).expect_err("must fail"))
}

fn assert_round_trip(frame: FrameId, states: &[SpacecraftState]) {
    for format in [CSV, BINARY] {
        let back = (format.1)(&written(format, frame, states)).expect("reading what was written");
        assert_eq!(bits(&back), bits(states));
    }
}

#[test]
fn csv_of_two_samples_matches_adr_0024() {
    let rows =
        "1500000000,1.0,2.0,3.0,0.5,-0.25,0.0,12.5\n-2000000000,4.0,5.0,6.0,7.0,8.0,9.0,0.25\n";
    assert_eq!(written(CSV, FRAME, &samples()), format!("{HEADER}{rows}").into_bytes());
}

#[test]
fn binary_of_two_samples_matches_adr_0024_layout() {
    let mut want = b"APSISTRJ".to_vec();
    want.extend([3, 0]);
    want.extend(399_i32.to_le_bytes());
    want.extend(1_i32.to_le_bytes());
    want.push(0);
    for (et_ns, v) in ROWS {
        want.extend(et_ns.to_le_bytes());
        want.extend(v.iter().flat_map(|x| x.to_le_bytes()));
    }
    assert_eq!(want.len(), 19 + 64 * 2);
    assert_eq!(written(BINARY, FRAME, &samples()), want);
}

#[test]
fn csv_of_two_samples_with_attitude_has_the_seven_columns_after_propellant() {
    let rows = "1500000000,1.0,2.0,3.0,0.5,-0.25,0.0,12.5,0.5,0.5,0.5,0.5,0.125,-0.5,0.0\n\
        -2000000000,4.0,5.0,6.0,7.0,8.0,9.0,0.25,0.0,0.0,0.6,0.8,0.001,2.0,-3.0\n";
    let text = format!("{ATTITUDE_HEADER}{rows}").into_bytes();
    assert_eq!(written(CSV, FRAME, &attitude_samples()), text);
}

#[test]
fn binary_of_two_samples_with_attitude_has_flag_1_and_120_byte_records() {
    let mut want = b"APSISTRJ".to_vec();
    want.extend([3, 0]);
    want.extend(399_i32.to_le_bytes());
    want.extend(1_i32.to_le_bytes());
    want.push(1);
    for ((et_ns, v), a) in ROWS.into_iter().zip(ATTITUDES) {
        want.extend(et_ns.to_le_bytes());
        want.extend(v.iter().chain(&a).flat_map(|x| x.to_le_bytes()));
    }
    assert_eq!(want.len(), 19 + 120 * 2);
    assert_eq!(written(BINARY, FRAME, &attitude_samples()), want);
}

#[test]
fn binary_without_attitude_differs_from_version_2_only_in_the_version_and_the_flag_byte() {
    let mut v2 = b"APSISTRJ\x02\x00\x8f\x01\x00\x00\x01\x00\x00\x00".to_vec();
    for (et_ns, v) in ROWS {
        v2.extend(et_ns.to_le_bytes());
        v2.extend(v.iter().flat_map(|x| x.to_le_bytes()));
    }
    v2[8] = 3;
    v2.insert(18, 0);
    assert_eq!(written(BINARY, FRAME, &samples()), v2);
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

#[test]
fn attitude_extremes_round_trip_bit_exactly_without_renormalising() {
    let floats = [0.0, -0.0, 5e-324, f64::MAX, -f64::MAX, f64::INFINITY, 0.1 + 0.2, 1e300];
    let states: Vec<_> = (0..floats.len())
        .map(|i| {
            with_attitude(&state(7, FRAME, [1.0; 7]), std::array::from_fn(|k| floats[(i + k) % 8]))
        })
        .collect();
    assert_round_trip(FRAME, &states);
}

#[test]
fn propellant_values_round_trip_bit_exactly() {
    // Zero, a subnormal, the largest finite value, and 0.1 + 0.2 = 0.30000000000000004 (17 digits).
    let propellant = [0.0, 5e-324, f64::MAX, 0.1 + 0.2];
    let states: Vec<_> =
        propellant.map(|p| state(7, FRAME, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, p])).into();
    assert_round_trip(FRAME, &states);
}

proptest! {
    #[test]
    fn arbitrary_trajectories_round_trip_bit_exactly(
        centre: i32,
        orientation: i32,
        rows in prop::collection::vec((any::<i64>(), prop::array::uniform7(any::<u64>())), 0..8),
    ) {
        prop_assume!(rows.iter().all(|(_, v)| v.iter().all(|b| !f64::from_bits(*b).is_nan())));
        let frame = FrameId { centre, orientation };
        let states: Vec<_> = rows.iter().map(|&(ns, v)| state(ns, frame, v.map(f64::from_bits))).collect();
        assert_round_trip(frame, &states);
    }

    #[test]
    fn arbitrary_trajectories_with_attitude_round_trip_bit_exactly(
        rows in prop::collection::vec(
            (any::<i64>(), prop::array::uniform7(any::<u64>()), prop::array::uniform7(any::<u64>())),
            1..8,
        ),
    ) {
        let finite = |v: &[u64; 7]| v.iter().all(|b| !f64::from_bits(*b).is_nan());
        prop_assume!(rows.iter().all(|(_, v, a)| finite(v) && finite(a)));
        let states: Vec<_> = rows
            .iter()
            .map(|&(ns, v, a)| with_attitude(&state(ns, FRAME, v.map(f64::from_bits)), a.map(f64::from_bits)))
            .collect();
        assert_round_trip(FRAME, &states);
    }
}

#[test]
fn empty_trajectory_writes_the_header_only_and_reads_back_empty() {
    assert_eq!(written(CSV, FRAME, &[]), HEADER.as_bytes());
    // Magic, version 3, centre 399 = 0x018f, orientation 1, flag 0.
    assert_eq!(
        written(BINARY, FRAME, &[]),
        b"APSISTRJ\x03\x00\x8f\x01\x00\x00\x01\x00\x00\x00\x00"
    );
    assert_round_trip(FRAME, &[]);
}

#[test]
fn sample_in_another_frame_is_a_frame_mismatch() {
    let other = FrameId { centre: 10, orientation: 1 };
    for err in write_errors(FRAME, &[samples()[0], state(0, other, [0.0; 7])]) {
        let TrajectoryError::FrameMismatch { expected, found } = err else { panic!("{err:?}") };
        assert_eq!((expected, found), (FRAME, other));
    }
}

#[test]
fn a_second_sample_that_lacks_or_gains_an_attitude_is_an_attitude_mismatch() {
    let [with, without] = [attitude_samples()[0], samples()[1]];
    for pair in [[with, without], [without, with]] {
        for err in write_errors(FRAME, &pair) {
            assert!(matches!(err, TrajectoryError::AttitudeMismatch), "{err:?}");
        }
    }
}

#[test]
fn epoch_beyond_i64_nanoseconds_is_out_of_range() {
    // |1e10 s| = 1e19 ns > i64::MAX = 9.22e18 ns.
    for seconds in [1e10, -1e10] {
        let orbit = CartesianState { epoch: Epoch::from_et_seconds(seconds), ..samples()[0].orbit };
        let far = SpacecraftState { orbit, ..samples()[0] };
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

/// Version 1 (ADR 0010) built by hand: one sample, 56-byte record, no propellant.
const V1_ROW: (i64, [f64; 6]) = (1_500_000_000, [1.0, 2.0, 3.0, 0.5, -0.25, 0.0]);

fn binary_of_version(version: u16, records: &[u8]) -> Vec<u8> {
    let mut bytes = b"APSISTRJ".to_vec();
    bytes.extend(version.to_le_bytes());
    bytes.extend(399_i32.to_le_bytes());
    bytes.extend(1_i32.to_le_bytes());
    bytes.extend(records);
    bytes
}

#[test]
fn versions_other_than_3_are_unsupported_in_both_formats() {
    let v1_record: Vec<u8> =
        [V1_ROW.0.to_le_bytes().to_vec(), V1_ROW.1.iter().flat_map(|x| x.to_le_bytes()).collect()]
            .concat();
    let v1_csv = "# apsis-trajectory 1 399 1\net_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n\
        1500000000,1.0,2.0,3.0,0.5,-0.25,0.0\n";
    for (version, csv) in
        [(1, v1_csv), (2, "# apsis-trajectory 2 399 1\n"), (4, "# apsis-trajectory 4 399 1\n")]
    {
        let binary = binary_of_version(version, &v1_record);
        for r in [read_csv(csv.as_bytes()), read_binary(&binary[..])] {
            assert!(
                matches!(r, Err(TrajectoryError::UnsupportedVersion(v)) if v == version),
                "{r:?}"
            );
        }
    }
}

#[test]
fn binary_of_version_2_with_no_records_is_unsupported_not_eof() {
    let r = read_binary(&binary_of_version(2, &[])[..]);
    assert!(matches!(r, Err(TrajectoryError::UnsupportedVersion(2))), "{r:?}");
}

#[test]
fn binary_version_3_header_without_the_flag_byte_is_unexpected_eof() {
    let Err(TrajectoryError::Io(e)) = read_binary(&binary_of_version(3, &[])[..]) else { panic!() };
    assert_eq!(e.kind(), ErrorKind::UnexpectedEof);
}

#[test]
fn binary_cut_inside_a_record_is_unexpected_eof() {
    let bytes = written(BINARY, FRAME, &samples());
    // 56 bytes is a whole version 1 record, still short of a 64-byte one.
    for len in [19 + 64 + 1, 19 + 64 + 63, 19 + 56, bytes.len() - 1] {
        let Err(TrajectoryError::Io(e)) = read_binary(&bytes[..len]) else { panic!("{len}") };
        assert_eq!(e.kind(), ErrorKind::UnexpectedEof);
    }
}

#[test]
fn binary_with_attitude_cut_inside_a_120_byte_record_is_unexpected_eof() {
    let bytes = written(BINARY, FRAME, &attitude_samples());
    // 64 bytes is a whole record without attitude, still short of one with.
    for len in [19 + 120 + 1, 19 + 120 + 64, 19 + 64, bytes.len() - 1] {
        let Err(TrajectoryError::Io(e)) = read_binary(&bytes[..len]) else { panic!("{len}") };
        assert_eq!(e.kind(), ErrorKind::UnexpectedEof);
    }
}

#[test]
fn a_flag_byte_other_than_0_or_1_is_refused() {
    let mut bytes = written(BINARY, FRAME, &samples());
    bytes[18] = 2;
    assert!(matches!(read_binary(&bytes[..]), Err(TrajectoryError::NotTrajectory)));
}

#[test]
fn csv_row_with_a_non_numeric_field_is_an_error() {
    let text = format!("{HEADER}1500000000,1.0,two,3.0,0.5,-0.25,0.0,12.5\n");
    assert!(read_csv(text.as_bytes()).is_err());
}

#[test]
fn csv_column_line_of_14_columns_is_not_a_trajectory() {
    let text = "# apsis-trajectory 3 399 1\n1,2,3,4,5,6,7,8,9,10,11,12,13,14\n";
    assert!(matches!(read_csv(text.as_bytes()), Err(TrajectoryError::NotTrajectory)));
}

#[test]
fn csv_rows_of_the_other_width_than_the_column_line_are_csv_errors() {
    let plain = "1500000000,1.0,2.0,3.0,0.5,-0.25,0.0,12.5";
    let full = format!("{plain},0.5,0.5,0.5,0.5,0.125,-0.5,0.0");
    for (header, row) in [(HEADER, &full), (ATTITUDE_HEADER, &plain.to_string())] {
        let r = read_csv(format!("{header}{row}\n").as_bytes());
        assert!(matches!(r, Err(TrajectoryError::Csv(_))), "{r:?}");
    }
}

#[test]
fn csv_row_with_7_fields_is_a_csv_error() {
    let text = format!("{HEADER}1500000000,1.0,2.0,3.0,0.5,-0.25,0.0\n");
    assert!(matches!(read_csv(text.as_bytes()), Err(TrajectoryError::Csv(_))));
}

#[test]
fn the_covariance_file_has_one_row_per_sample_that_has_one_and_parses_back_to_the_bits() {
    let mut full = state(1_500_000_000, FRAME, [1.0; 7]);
    let mut p = nalgebra::Matrix6::identity() * 0.1;
    p[(0, 1)] = 0.025;
    p[(1, 0)] = 0.025;
    p[(5, 5)] = 1e-9;
    full.covariance = Some(Covariance::new(&p).expect("positive definite"));
    let bare = state(-2_000_000_000, FRAME, [1.0; 7]);
    let mut out = vec![];
    write_covariance_csv(&mut out, FRAME, [("a", &full), ("b", &bare), ("c b", &full)])
        .expect("write");
    let want = "# apsis-trajectory 3 399 1\n\
        et_ns,spacecraft,c11,c12,c13,c14,c15,c16,c22,c23,c24,c25,c26,c33,c34,c35,c36,c44,c45,c46,c55,c56,c66\n\
        1500000000,a,0.1,0.025,0,0,0,0,0.1,0,0,0,0,0.1,0,0,0,0.1,0,0,0.1,0,0.000000001\n\
        1500000000,c b,0.1,0.025,0,0,0,0,0.1,0,0,0,0,0.1,0,0,0,0.1,0,0,0.1,0,0.000000001\n";
    assert_eq!(String::from_utf8(out).expect("utf8"), want);
    let row = want.lines().nth(2).expect("row").split(',').skip(2);
    let back: Vec<u64> = row.map(|x| x.parse::<f64>().expect("number").to_bits()).collect();
    let upper = (0..6).flat_map(|i| (i..6).map(move |j| (i, j))).map(|ij| p[ij].to_bits());
    assert!(back.into_iter().eq(upper));
}

/// Spacecraft `bare` without subsystems and `leo` with modes `nominal`, `safe` and the rule `low`.
fn craft() -> [SpacecraftConfig; 2] {
    let mode = |name: &str| Mode {
        name: name.into(),
        load: 0.0,
        data: 0.0,
        pointing: None,
        thrust: true,
        transmit: true,
    };
    let low = Rule {
        name: "low".into(),
        quantity: Quantity::Energy,
        level: 1.0,
        rising: false,
        mode: Some(1),
    };
    let subsystems = Subsystems {
        array: None,
        battery: None,
        storage: None,
        thermal: None,
        modes: vec![mode("nominal"), mode("safe")],
        rules: vec![low],
    };
    let craft = |name: &str, subsystems| SpacecraftConfig {
        name: name.into(),
        dry_mass: 1.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method: Method::Rk4 { step: 1.0 }, max_steps: 1 },
        mass_properties: None,
        subsystems,
        control: None,
        vehicle: None,
    };
    [craft("bare", None), craft("leo", Some(subsystems))]
}

#[test]
fn the_subsystems_file_has_an_empty_field_for_an_absent_part_and_writes_nan() {
    let z = [(0, Some(5.4e5), None, Some(290.25)), (1, Some(f64::NAN), None, Some(0.1 + 0.2))].map(
        |(mode, energy, data, temperature)| SubsystemState { mode, energy, data, temperature },
    );
    let states: Vec<_> = samples()
        .into_iter()
        .zip(z)
        .map(|(s, z)| SpacecraftState { subsystems: Some(z), ..s })
        .collect();
    let modes = &craft()[1].subsystems.clone().expect("leo").modes;
    let mut out = vec![];
    write_subsystems_csv(&mut out, modes, &states).expect("writing to a Vec");
    let want = "# modes nominal safe\net_ns,mode,energy_j,data_bit,temperature_k\n\
        1500000000,0,540000.0,,290.25\n-2000000000,1,NaN,,0.30000000000000004\n";
    assert_eq!(String::from_utf8_lossy(&out), want);
    let read = read_subsystems_csv(&out[..]).expect("reading back");
    assert_eq!(read[0], z[0]);
    assert!(read[1].energy.is_some_and(f64::is_nan));
    assert_eq!((read[1].mode, read[1].data, read[1].temperature), (1, None, z[1].temperature));
}

#[test]
fn the_changes_file_names_the_spacecraft_crossing_and_mode_and_reads_back() {
    use Quantity::{Data, Energy, Temperature};
    let crossings = [
        (Crossing::Full(Energy), 0, "full:energy,nominal"),
        (Crossing::Empty(Data), 1, "empty:data,safe"),
        (Crossing::Full(Temperature), 0, "full:temperature,nominal"),
        (Crossing::Rule(0), 1, "rule:low,safe"),
    ];
    let changes = crossings.map(|(crossing, mode, _)| Change {
        spacecraft: SpacecraftId(1),
        epoch: samples()[0].orbit.epoch,
        crossing,
        mode,
    });
    let mut out = vec![];
    write_changes_csv(&mut out, &craft(), &changes).expect("writing to a Vec");
    let want = "et_ns,spacecraft,crossing,mode\n1500000000,leo,full:energy,nominal\n\
        1500000000,leo,empty:data,safe\n1500000000,leo,full:temperature,nominal\n1500000000,leo,rule:low,safe\n";
    assert_eq!(String::from_utf8_lossy(&out), want);
    assert_eq!(read_changes_csv(&out[..], &craft()).expect("reading back"), changes);
}

#[test]
fn a_sample_without_a_subsystem_state_is_refused_by_the_subsystems_writer() {
    let written = write_subsystems_csv(&mut vec![], &[], &samples());
    assert!(matches!(written, Err(TrajectoryError::NoSubsystemState)), "{written:?}");
}

#[test]
fn a_change_that_names_nothing_in_the_craft_is_refused_by_the_writer() {
    let cases = [
        (2, Crossing::Rule(0), 0),
        (0, Crossing::Rule(0), 0),
        (1, Crossing::Rule(1), 0),
        (1, Crossing::Rule(0), 2),
    ];
    for (id, crossing, mode) in cases {
        let epoch = samples()[0].orbit.epoch;
        let change = Change { spacecraft: SpacecraftId(id), epoch, crossing, mode };
        let written = write_changes_csv(&mut vec![], &craft(), [&change]);
        assert!(matches!(written, Err(TrajectoryError::UnknownName(_))), "{change:?}");
    }
}

#[test]
fn a_change_row_with_an_unknown_name_is_refused() {
    for row in ["x,rule:low,safe", "bare,rule:low,safe", "leo,rule:high,safe", "leo,rule:low,x"] {
        let text = format!("et_ns,spacecraft,crossing,mode\n0,{row}\n");
        let read = read_changes_csv(text.as_bytes(), &craft());
        assert!(matches!(read, Err(TrajectoryError::UnknownName(_))), "{row}");
    }
}

fn covariance_text(p: &nalgebra::Matrix6<f64>) -> String {
    let mut s = state(1_500_000_000, FRAME, [1.0; 7]);
    s.covariance = Some(Covariance::pack(p));
    let mut out = vec![];
    write_covariance_csv(&mut out, FRAME, [("a", &s), ("b", &s)]).expect("write");
    String::from_utf8(out).expect("utf8")
}

#[test]
fn a_covariance_that_rounding_made_indefinite_reads_back_to_the_same_bits() {
    let mut p = nalgebra::Matrix6::identity() * 0.1;
    (p[(5, 5)], p[(0, 1)], p[(1, 0)]) = (-1e-300, 1.0 / 3.0, 1.0 / 3.0);
    assert!(Covariance::new(&p).is_err());
    let names = ["a", "b"].map(String::from);
    let read = read_covariance_csv(covariance_text(&p).as_bytes(), &names).expect("reads");
    let ids: Vec<_> =
        read.iter().map(|r| (r.0, r.1.to_et_duration().total_nanoseconds())).collect();
    assert_eq!(ids, [(SpacecraftId(0), 1_500_000_000), (SpacecraftId(1), 1_500_000_000)]);
    for (_, _, c) in read {
        assert!(c.matrix().iter().map(|x| x.to_bits()).eq(p.iter().map(|x| x.to_bits())));
    }
}

#[test]
fn a_damaged_covariance_file_is_refused_at_its_line() {
    let text = covariance_text(&nalgebra::Matrix6::identity());
    let cases = [
        (text[..text.len() - 2].to_owned(), "line 4 is cut or malformed"),
        (text[..10].to_owned(), "line 1 is cut or malformed"),
        (String::new(), "line 1 is cut or malformed"),
        (text.replacen(",c66", "", 1), "line 2 is cut or malformed"),
        (text.replacen(",1\n", "\n", 1), "line 3 is cut or malformed"),
        (text.replacen(",b,1,", ",b,x,", 1), "line 4 is cut or malformed"),
        (
            text.replacen(",b,", ",ghost,", 1),
            "unknown spacecraft, detector, crossing or mode ghost at line 4",
        ),
        (text.replacen("trajectory 3", "trajectory 2", 1), "unsupported trajectory version 2"),
    ];
    let names = ["a", "b"].map(String::from);
    for (text, want) in cases {
        let error = read_covariance_csv(text.as_bytes(), &names).expect_err(want);
        assert_eq!(error.to_string(), want, "{text}");
    }
}
