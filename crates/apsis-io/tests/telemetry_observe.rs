//! The wire `observe` of ADR 0044's T-0259 amendment against ADR 0041's `read_opm`: labels and EME2000 rotation are
//! those of an OPM with the same vectors, every other number is as sent.

use apsis_core::{
    filter::{Measurement, Observation},
    frame::FrameId,
};
use apsis_io::{
    ccsds::read_opm,
    telemetry::{Gate, TelemetryError, parse},
};
use apsis_sim::{twin::Input, world::SpacecraftId};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use serde_json::{Value, json};

const EPOCH: &str = "2022-12-18T14:28:15.1172";
// Multiples of 1/8 km and 1/8 km/s: exact in binary, so the OPM's km (x 1e3) and the line's m are the same bits.
const P: [f64; 3] = [4_100_125.0, -2_250_375.0, 5_000_625.0];
const S: [f64; 3] = [1_250_000.0, -4_875_500.0, 3_999_875.0];
const W: [f64; 3] = [-375.0, 250.0, 1_125.0];
const RANGE_M: f64 = 712_345.5;
const SIGMA_M: f64 = 2.5;

const KINDS: [&str; 2] = ["position", "range"];

/// A valid line of `kind`, `"position"` or `"range"`.
fn line(kind: &str, ts: &str, epoch: &str, frame: &str, centre: &str) -> Value {
    let measurement = match kind {
        "position" => json!({"r_m": P}),
        _ => json!({"station_r_m": S, "station_v_m_s": W, "range_m": RANGE_M}),
    };
    json!({"source": "radar", "sequence": 7, "time_system": ts, "epoch": epoch, "input": {"observe": {
        "spacecraft": 4, "ref_frame": frame, "center_name": centre, "sigma_m": SIGMA_M, kind: measurement}}})
}
fn base(kind: &str) -> Value {
    line(kind, "UTC", EPOCH, "GCRF", "EARTH")
}
fn remove(v: &mut Value, pointer: &str) {
    let (parent, key) = pointer.rsplit_once('/').expect("a pointer");
    v.pointer_mut(parent).and_then(Value::as_object_mut).expect("object").remove(key);
}
fn opm(ts: &str, epoch: &str, frame: &str, centre: &str, r: [f64; 3], v: [f64; 3]) -> String {
    let head = format!(
        "CCSDS_OPM_VERS = 3.0\nCREATION_DATE = 2022-11-06T09:23:57\nORIGINATOR = T\nOBJECT_NAME = S\n\
         OBJECT_ID = 2022-999A\nCENTER_NAME = {centre}\nREF_FRAME = {frame}\nTIME_SYSTEM = {ts}\nEPOCH = {epoch}\n"
    );
    let axes = ["X", "Y", "Z", "X_DOT", "Y_DOT", "Z_DOT"];
    axes.iter().zip(r.iter().chain(&v)).fold(head, |t, (a, x)| t + &format!("{a} = {}\n", x / 1e3))
}
/// What `read_opm` gives for the same labels and vectors `r`, `v`: (epoch in ET, frame, r, v).
fn opm_state(
    ts: &str,
    frame: &str,
    r: [f64; 3],
    v: [f64; 3],
) -> (Epoch, FrameId, Vector3<f64>, Vector3<f64>) {
    let s =
        read_opm(opm(ts, EPOCH, frame, "EARTH", r, v).as_bytes()).expect("reference input").state;
    (s.epoch, s.frame, s.position, s.velocity)
}
fn observe(v: &Value) -> (SpacecraftId, Observation) {
    let Input::Observe(id, o) = parse(v.to_string().as_bytes(), 0).expect("a line").input else {
        panic!("not an observe")
    };
    (id, o)
}
fn station(s: Vector3<f64>, w: Vector3<f64>) -> Vector6<f64> {
    Vector6::new(s.x, s.y, s.z, w.x, w.y, w.z)
}
fn refusal(v: &Value) -> String {
    match parse(v.to_string().as_bytes(), 0).expect_err("a refused line") {
        TelemetryError::Ccsds(c) => format!("Ccsds/{}", name(&c)),
        e => name(&e),
    }
}
fn name(e: &impl std::fmt::Debug) -> String {
    format!("{e:?}").chars().take_while(|c| c.is_alphanumeric()).collect()
}

#[test]
fn a_position_line_gives_the_observation_as_sent_in_gcrf_in_utc_and_tai() {
    for ts in ["UTC", "TAI"] {
        let (epoch, frame, ..) = opm_state(ts, "GCRF", P, W);
        let got = observe(&line("position", ts, EPOCH, "GCRF", "EARTH"));
        let measurement = Measurement::Position { r: Vector3::from(P), sigma: SIGMA_M };
        assert_eq!(got, (SpacecraftId(4), Observation { epoch, frame, measurement }), "{ts}");
        assert_eq!(frame, FrameId::EARTH_J2000);
    }
}

#[test]
fn a_range_line_gives_the_observation_as_sent_in_gcrf_in_utc_and_tai() {
    for ts in ["UTC", "TAI"] {
        let (epoch, frame, ..) = opm_state(ts, "GCRF", S, W);
        let got = observe(&line("range", ts, EPOCH, "GCRF", "EARTH"));
        let measurement = Measurement::Range {
            station: station(Vector3::from(S), Vector3::from(W)),
            range: RANGE_M,
            sigma: SIGMA_M,
        };
        assert_eq!(got, (SpacecraftId(4), Observation { epoch, frame, measurement }), "{ts}");
    }
}

#[test]
fn an_eme2000_position_is_rotated_as_an_opm_state_position() {
    let (epoch, frame, r, _) = opm_state("UTC", "EME2000", P, W);
    assert_ne!(r, Vector3::from(P), "reference input: the rotation moves it");
    let got = observe(&line("position", "UTC", EPOCH, "EME2000", "EARTH"));
    let measurement = Measurement::Position { r, sigma: SIGMA_M };
    assert_eq!(got.1, Observation { epoch, frame, measurement });
}

#[test]
fn an_eme2000_station_is_rotated_as_an_opm_state_and_range_and_sigma_are_not() {
    let (epoch, frame, s, w) = opm_state("UTC", "EME2000", S, W);
    assert_ne!((s, w), (Vector3::from(S), Vector3::from(W)), "reference input");
    let got = observe(&line("range", "UTC", EPOCH, "EME2000", "EARTH"));
    let measurement = Measurement::Range { station: station(s, w), range: RANGE_M, sigma: SIGMA_M };
    assert_eq!(got.1, Observation { epoch, frame, measurement });
}

#[test]
fn a_sigma_that_is_not_positive_is_refused_as_sigma() {
    for sigma in [0.0, -0.0, -5.0] {
        for kind in KINDS {
            let mut v = base(kind);
            v["input"]["observe"]["sigma_m"] = json!(sigma);
            assert_eq!(refusal(&v), "Sigma", "{sigma} {kind}");
        }
    }
}

#[test]
fn both_measurements_or_neither_are_refused_as_json() {
    let mut both = base("position");
    both["input"]["observe"]["range"] = base("range")["input"]["observe"]["range"].clone();
    let mut neither = base("position");
    remove(&mut neither, "/input/observe/position");
    assert_eq!([refusal(&both), refusal(&neither)], ["Json", "Json"]);
}

#[test]
fn an_unknown_field_at_each_level_is_refused_as_json() {
    for kind in KINDS {
        for parent in ["", "/input", "/input/observe", &format!("/input/observe/{kind}")] {
            let mut v = base(kind);
            let at = v.pointer_mut(parent).and_then(Value::as_object_mut).expect("object");
            at.insert("extra".into(), json!(1));
            assert_eq!(refusal(&v), "Json", "{parent} {kind}");
        }
    }
}

#[test]
fn a_missing_field_is_refused_as_json() {
    let common = "source time_system epoch input input/observe input/observe/spacecraft \
        input/observe/ref_frame input/observe/center_name input/observe/sigma_m";
    let own = [
        ("position", "r_m"),
        ("range", "station_r_m"),
        ("range", "station_v_m_s"),
        ("range", "range_m"),
    ];
    for kind in KINDS {
        let fields =
            own.iter().filter(|(k, _)| *k == kind).map(|(k, f)| format!("input/observe/{k}/{f}"));
        for field in common.split_whitespace().map(String::from).chain(fields) {
            let mut v = base(kind);
            remove(&mut v, &format!("/{field}"));
            assert_eq!(refusal(&v), "Json", "{kind} {field}");
        }
    }
}

#[test]
fn a_vector_of_the_wrong_length_is_refused_as_json() {
    let cases = [("position", "r_m"), ("range", "station_r_m"), ("range", "station_v_m_s")];
    for (kind, key) in cases {
        for len in [2, 4] {
            let mut v = base(kind);
            v["input"]["observe"][kind][key] = json!(vec![1.0; len]);
            assert_eq!(refusal(&v), "Json", "{key} {len}");
        }
    }
}

#[test]
fn a_bad_frame_centre_or_epoch_is_refused_as_an_opm_refuses_it() {
    let cases = [
        ("UTC", EPOCH, "TEME", "EARTH", "Frame"),
        ("UTC", EPOCH, "GCRF", "KRYPTON", "Centre"),
        ("UTC", "2022-13-18T14:28:15", "GCRF", "EARTH", "Kvn"),
        ("UT1", EPOCH, "GCRF", "EARTH", "TimeSystem"),
    ];
    for (ts, epoch, frame, centre, variant) in cases {
        let reference = read_opm(opm(ts, epoch, frame, centre, P, W).as_bytes()).expect_err("OPM");
        assert_eq!(name(&reference), variant, "OPM {epoch} {ts} {frame} {centre}");
        for kind in KINDS {
            assert_eq!(
                refusal(&line(kind, ts, epoch, frame, centre)),
                format!("Ccsds/{variant}"),
                "{kind}"
            );
        }
    }
}

#[test]
fn schedule_and_cancel_are_refused_as_json() {
    for key in ["schedule", "cancel"] {
        let mut v = base("position");
        v["input"] = json!({ key: {} });
        assert_eq!(refusal(&v), "Json", "{key}");
    }
}

#[test]
fn an_observe_line_is_gated_by_its_sequence_and_a_refused_one_is_invalid() {
    let (mut gate, mut bad) = (Gate::default(), base("position"));
    let good = base("position").to_string().into_bytes();
    bad["input"]["observe"]["sigma_m"] = json!(0.0);
    let got = [good.clone(), good, bad.to_string().into_bytes()].map(|l| gate.admit(&l).is_some());
    assert_eq!(got, [true, false, false]);
    let c = gate.counts;
    assert_eq!((c.lines, c.delivered, c.duplicate, c.invalid), (3, 1, 1, 1));
}
