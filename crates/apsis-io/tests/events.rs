//! State-events CSV against the layout of ADR 0024: hand-built text, bit-exact round trips, names, errors.

use apsis_core::{frame::FrameId, state::CartesianState};
use apsis_io::trajectory::{
    EVENTS_VERSION, TrajectoryError, read_events_csv, write_csv, write_events_csv,
};
use apsis_sim::{run::StateEvent, world::SpacecraftId};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;

const FRAME: FrameId = FrameId::EARTH_J2000;
const COLUMNS: &str = "et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n";
const HEADER: &str = "# apsis-events 2 399 1\n\
    et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n";

fn names(list: &[&str]) -> Vec<String> {
    list.iter().map(ToString::to_string).collect()
}

/// `v` is position then velocity.
fn event(et_ns: i64, spacecraft: u32, detector: u32, rising: bool, v: [f64; 6]) -> StateEvent {
    let state = CartesianState {
        epoch: Epoch::from_et_duration(Duration::from_truncated_nanoseconds(et_ns)),
        frame: FRAME,
        position: Vector3::new(v[0], v[1], v[2]),
        velocity: Vector3::new(v[3], v[4], v[5]),
    };
    StateEvent { spacecraft: SpacecraftId(spacecraft), detector, rising, state, other: None }
}

fn fixture() -> Vec<StateEvent> {
    vec![
        event(1_500_000_000, 0, 0, true, [1.0, 2.0, 3.0, 0.5, -0.25, 0.0]),
        event(-2_000_000_000, 1, 0, false, [4.0, 5.0, 6.0, 7.0, 8.0, 9.0]),
        event(3, 1, 1, true, [-1.5, 0.125, 1e3, 2.0, 3.0, 4.0]),
    ]
}

fn write(
    spacecraft: &[String],
    detectors: &[String],
    events: &[StateEvent],
) -> Result<Vec<u8>, TrajectoryError> {
    let mut out = Vec::new();
    write_events_csv(&mut out, FRAME, spacecraft, detectors, events)?;
    Ok(out)
}

/// Ids, direction, ET duration, frame and every float bit: what a lossless round trip must keep.
fn bits(events: &[StateEvent]) -> Vec<(u32, u32, bool, Duration, FrameId, Vec<u64>)> {
    let key = |e: &StateEvent| {
        let floats = e.state.to_vector().iter().map(|x| x.to_bits()).collect();
        (
            e.spacecraft.0,
            e.detector,
            e.rising,
            e.state.epoch.to_et_duration(),
            e.state.frame,
            floats,
        )
    };
    events.iter().map(key).collect()
}

fn unknown_name(r: Result<impl std::fmt::Debug, TrajectoryError>) -> String {
    match r {
        Err(TrajectoryError::UnknownName(name)) => name,
        other => panic!("{other:?}"),
    }
}

#[test]
fn events_version_is_2() {
    assert_eq!(EVENTS_VERSION, 2);
}

#[test]
fn three_events_match_adr_0024_layout() {
    let rows = "1500000000,sat-a,,umbra,true,1.0,2.0,3.0,0.5,-0.25,0.0\n\
        -2000000000,sat-b,,umbra,false,4.0,5.0,6.0,7.0,8.0,9.0\n\
        3,sat-b,,penumbra,true,-1.5,0.125,1000.0,2.0,3.0,4.0\n";
    let bytes = write(&names(&["sat-a", "sat-b"]), &names(&["umbra", "penumbra"]), &fixture());
    assert_eq!(bytes.expect("writing to a Vec"), format!("{HEADER}{rows}").into_bytes());
}

#[test]
fn extreme_floats_epochs_and_unsorted_order_round_trip_bit_exactly() {
    let floats = [
        [0.0, -0.0, 5e-324, f64::from_bits(0x000f_ffff_ffff_ffff)],
        [f64::MIN_POSITIVE, f64::MAX, -f64::MAX, -f64::MIN_POSITIVE],
    ]
    .concat();
    // Not ascending: the writer must not sort.
    let epochs = [850_000_020_000_002_460, i64::MIN, 1, -1, i64::MAX, 0];
    let events: Vec<_> = epochs
        .into_iter()
        .enumerate()
        .map(|(i, et_ns)| {
            let v = std::array::from_fn(|k| floats[(i + k) % floats.len()]);
            event(et_ns, u32::from(i % 2 == 1), u32::from(i / 2 % 2 == 1), i % 3 != 0, v)
        })
        .collect();
    let (spacecraft, detectors) = (names(&["a", "b"]), names(&["u", "p"]));
    let bytes = write(&spacecraft, &detectors, &events).expect("writing to a Vec");
    let back = read_events_csv(&bytes[..], &spacecraft, &detectors).expect("reading back");
    assert_eq!(bits(&back), bits(&events));
}

#[test]
fn names_not_ids_are_written_and_reading_maps_them_to_the_new_lists() {
    let (spacecraft, detectors) = (names(&["sat-1_a2", "B_3"]), names(&["umbra-0", "pen_umbra9"]));
    let events = fixture();
    let text =
        String::from_utf8(write(&spacecraft, &detectors, &events).expect("write")).expect("UTF-8");
    for row in text.lines().skip(2) {
        let [_, sc, _, det, ..] = row.split(',').collect::<Vec<_>>()[..] else { panic!("{row}") };
        assert!(spacecraft.iter().any(|n| n == sc) && detectors.iter().any(|n| n == det), "{row}");
    }
    let back = read_events_csv(text.as_bytes(), &spacecraft, &detectors).expect("same lists");
    assert_eq!(bits(&back), bits(&events));

    let reversed = |l: &[String]| l.iter().rev().cloned().collect::<Vec<_>>();
    let swapped = read_events_csv(text.as_bytes(), &reversed(&spacecraft), &reversed(&detectors))
        .expect("swapped lists");
    let flipped: Vec<_> = events
        .iter()
        .map(|e| StateEvent {
            spacecraft: SpacecraftId(1 - e.spacecraft.0),
            detector: 1 - e.detector,
            ..*e
        })
        .collect();
    assert_eq!(bits(&swapped), bits(&flipped));
}

#[test]
fn a_pairs_row_names_the_other_spacecraft_and_a_plain_row_leaves_it_empty() {
    let (spacecraft, detectors) = (names(&["a", "b"]), names(&["link", "u"]));
    let pair = StateEvent { other: Some(SpacecraftId(1)), ..event(7, 0, 0, true, [1.0; 6]) };
    let events = [pair, event(8, 1, 1, false, [2.0; 6])];
    let text =
        String::from_utf8(write(&spacecraft, &detectors, &events).expect("write")).expect("UTF-8");
    let rows: Vec<_> = text.lines().skip(2).collect();
    assert_eq!(rows[0], "7,a,b,link,true,1.0,1.0,1.0,1.0,1.0,1.0");
    assert_eq!(rows[1], "8,b,,u,false,2.0,2.0,2.0,2.0,2.0,2.0");
    let back = read_events_csv(text.as_bytes(), &spacecraft, &detectors).expect("reads back");
    assert_eq!(back, events);
}

#[test]
fn an_other_name_outside_the_list_is_unknown_on_reading_and_writing() {
    let (spacecraft, detectors) = (names(&["a", "b"]), names(&["u"]));
    let text = format!("{HEADER}0,a,ghost,u,true,0.0,0.0,0.0,0.0,0.0,0.0\n");
    assert_eq!(unknown_name(read_events_csv(text.as_bytes(), &spacecraft, &detectors)), "ghost");
    let bad = StateEvent { other: Some(SpacecraftId(2)), ..event(0, 0, 0, true, [0.0; 6]) };
    assert_eq!(unknown_name(write(&spacecraft, &detectors, &[bad])), "2");
}

#[test]
fn empty_event_list_writes_the_two_header_lines_and_reads_back_empty() {
    let (spacecraft, detectors) = (names(&["a"]), names(&["u"]));
    let bytes = write(&spacecraft, &detectors, &[]).expect("writing to a Vec");
    assert_eq!(bytes, HEADER.as_bytes());
    let back = read_events_csv(&bytes[..], &spacecraft, &detectors).expect("reading back");
    assert_eq!(back.len(), 0);
}

#[test]
fn ids_outside_their_lists_are_unknown_names_on_writing() {
    let (spacecraft, detectors) = (names(&["a", "b"]), names(&["u", "p"]));
    let bad_spacecraft = [event(0, 2, 0, true, [0.0; 6])];
    let bad_detector = [event(0, 0, 5, true, [0.0; 6])];
    assert_eq!(unknown_name(write(&spacecraft, &detectors, &bad_spacecraft)), "2");
    assert_eq!(unknown_name(write(&spacecraft, &detectors, &bad_detector)), "5");
}

#[test]
fn names_outside_their_lists_are_unknown_names_on_reading() {
    let row = |sc: &str, det: &str| format!("{HEADER}0,{sc},,{det},true,0.0,0.0,0.0,0.0,0.0,0.0\n");
    let (spacecraft, detectors) = (names(&["a", "b"]), names(&["u", "p"]));
    let read = |text: String| read_events_csv(text.as_bytes(), &spacecraft, &detectors);
    assert_eq!(unknown_name(read(row("ghost", "u"))), "ghost");
    assert_eq!(unknown_name(read(row("a", "phantom"))), "phantom");
}

#[test]
fn event_in_another_frame_is_a_frame_mismatch() {
    let other = FrameId { centre: 10, orientation: 1 };
    let mut odd = event(0, 0, 0, true, [0.0; 6]);
    odd.state.frame = other;
    let r = write(&names(&["a"]), &names(&["u"]), &[fixture()[0], odd]);
    let Err(TrajectoryError::FrameMismatch { expected, found }) = r else { panic!("{r:?}") };
    assert_eq!((expected, found), (FRAME, other));
}

#[test]
fn epoch_beyond_i64_nanoseconds_is_out_of_range() {
    // |1e10 s| = 1e19 ns > i64::MAX = 9.22e18 ns.
    for seconds in [1e10, -1e10] {
        let mut far = fixture()[0];
        far.state.epoch = Epoch::from_et_seconds(seconds);
        let r = write(&names(&["sat-a", "sat-b"]), &names(&["umbra"]), &[far]);
        assert!(matches!(r, Err(TrajectoryError::EpochOutOfRange)), "{r:?}");
    }
}

#[test]
fn versions_other_than_2_are_unsupported() {
    for version in [1_u16, 0, 3] {
        let text = format!("# apsis-events {version} 399 1\n{COLUMNS}");
        let r = read_events_csv(text.as_bytes(), &names(&["a"]), &names(&["u"]));
        assert!(matches!(r, Err(TrajectoryError::UnsupportedVersion(v)) if v == version), "{r:?}");
    }
}

#[test]
fn input_without_the_events_tag_is_not_a_trajectory() {
    let mut trajectory = Vec::new();
    write_csv(&mut trajectory, FRAME, &[]).expect("writing to a Vec");
    let bad: [&[u8]; 3] = [&trajectory, b"", b"time,x\n1,2\n"];
    for input in bad {
        let r = read_events_csv(input, &names(&["a"]), &names(&["u"]));
        assert!(matches!(r, Err(TrajectoryError::NotTrajectory)), "{r:?}");
    }
}

#[test]
fn row_with_a_missing_field_or_a_bad_rising_is_a_csv_error() {
    let rows = [
        "0,a,,u,true,1.0,2.0,3.0,0.5,-0.25\n",
        "0,a,,u,yes,1.0,2.0,3.0,0.5,-0.25,0.0\n",
        "0,a,,u,1,1.0,2.0,3.0,0.5,-0.25,0.0\n",
        "0,a,,u,True,1.0,2.0,3.0,0.5,-0.25,0.0\n",
    ];
    for row in rows {
        let text = format!("{HEADER}{row}");
        let r = read_events_csv(text.as_bytes(), &names(&["a"]), &names(&["u"]));
        assert!(matches!(r, Err(TrajectoryError::Csv(_))), "{row}: {r:?}");
    }
}
