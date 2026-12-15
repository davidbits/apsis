//! `apsis_io::telemetry` against ADR 0044 and ADR 0041's `read_opm`. Window rule of every expectation (RFC 4303
//! section 3.4.3, `WINDOW` = 128 per source), `h` the high mark, `n` a new number: `n > h` is delivered and its
//! `n - h - 1` skipped numbers add to `missing` (a move of 128 or more forgets all seen, 127 keeps `h`);
//! `h - n < 128` is delivered `late` (`missing` - 1) if unseen, else `duplicate`; `h - n >= 128` is `expired`.

use apsis_core::estimate::Provenance;
use apsis_io::{
    ccsds::read_opm,
    telemetry::{TelemetryError, parse},
};
use apsis_sim::{twin::Input, world::SpacecraftId};
use serde_json::{Value, json};

const EPOCH: &str = "2022-12-18T14:28:15.1172";
// Multiples of 1/8 km and 1/8 km/s: exact in binary, so the OPM's km (x 1e3) and the line's m are the same bits.
const R_M: [f64; 3] = [6_503_500.0, 1_239_625.0, -717_500.0];
const V_M_S: [f64; 3] = [-875.0, 8750.0, -4125.0];
const AXES: [&str; 6] = ["X", "Y", "Z", "X_DOT", "Y_DOT", "Z_DOT"];

/// OPM covariance in km units, lower triangle by rows: diagonal 8 then 2, the others k/64 (dyadic: x 1e6 is exact),
/// diagonally dominant, so positive definite.
fn cov_km() -> Vec<(String, f64)> {
    let mut k = 0.0;
    (0..6)
        .flat_map(|i| (0..=i).map(move |j| (i, j)))
        .map(|(i, j)| {
            k += 1.0;
            let x = if i == j { [8.0, 2.0][i / 3] } else { k / 64.0 };
            (format!("C{}_{}", AXES[i], AXES[j]), x)
        })
        .collect()
}
fn cov_si() -> Vec<f64> {
    cov_km().iter().map(|(_, x)| x * 1e6).collect()
}
fn estimate(ts: &str, epoch: &str, frame: &str, centre: &str) -> Value {
    json!({"source": "gnss-a", "sequence": 42, "time_system": ts, "epoch": epoch, "input": {"estimate": {
        "spacecraft": 3, "ref_frame": frame, "center_name": centre, "r_m": R_M, "v_m_s": V_M_S,
        "covariance": cov_si()}}})
}
fn base() -> Value {
    estimate("UTC", EPOCH, "GCRF", "EARTH")
}
fn opm(ts: &str, epoch: &str, frame: &str, centre: &str) -> String {
    let head = format!(
        "CCSDS_OPM_VERS = 3.0\nCREATION_DATE = 2022-11-06T09:23:57\nORIGINATOR = T\nOBJECT_NAME = S\n\
         OBJECT_ID = 2022-999A\nCENTER_NAME = {centre}\nREF_FRAME = {frame}\nTIME_SYSTEM = {ts}\n\
         EPOCH = {epoch}\n"
    );
    let state = AXES.iter().zip(R_M.iter().chain(&V_M_S)).map(|(a, x)| (a.to_string(), x / 1e3));
    state.chain(cov_km()).fold(head, |text, (key, x)| text + &format!("{key} = {x}\n"))
}
fn bytes(v: &Value) -> Vec<u8> {
    v.to_string().into_bytes()
}
fn edited(f: impl FnOnce(&mut Value)) -> Vec<u8> {
    let mut v = base();
    f(&mut v);
    bytes(&v)
}
fn remove(v: &mut Value, pointer: &str) {
    let (parent, key) = pointer.rsplit_once('/').expect("a pointer");
    v.pointer_mut(parent).and_then(Value::as_object_mut).expect("reference input").remove(key);
}
fn name(e: &impl std::fmt::Debug) -> String {
    format!("{e:?}").chars().take_while(|c| c.is_alphanumeric()).collect()
}
fn refusal(line: &[u8]) -> String {
    match parse(line, 0).expect_err("a refused line") {
        TelemetryError::Ccsds(c) => format!("Ccsds/{}", name(&c)),
        e => name(&e),
    }
}

#[test]
fn a_line_equals_read_opm_of_its_state_in_every_time_system_and_frame() {
    for ts in ["UTC", "TAI", "TT", "GPS"] {
        for (frame, rotated) in [("GCRF", false), ("EME2000", true)] {
            let want =
                read_opm(opm(ts, EPOCH, frame, "EARTH").as_bytes()).expect("reference input");
            let line = bytes(&estimate(ts, EPOCH, frame, "EARTH"));
            let got = parse(&line, 9).expect("a valid line");
            let Input::Estimate(id, est) = got.input else {
                panic!("{ts} {frame}: not an estimate")
            };
            assert_eq!(id, SpacecraftId(3));
            assert_eq!(est.provenance, Provenance::Given);
            assert_eq!(est.state, want.state, "{ts} {frame}");
            // State to the bit (epoch in ET, frame). The bias is two 3 x 3 products, 1e-15 of the largest
            // entry; a missing rotation moves entries by 1e-7 of it (as in `ccsds_opm.rs`).
            let (g, w) = (est.covariance.matrix(), want.covariance.expect("reference").matrix());
            let tol = if rotated { 1e-13 } else { 0.0 };
            assert!((g - w).amax() <= tol * w.diagonal().amax(), "{ts} {frame}");
        }
    }
}

#[test]
fn a_gcrf_line_gives_the_si_numbers_the_lower_triangle_by_rows_and_its_labels() {
    let got = parse(&bytes(&base()), 9).expect("a valid line");
    assert_eq!((got.source.as_str(), got.sequence, got.received), ("gnss-a", Some(42), 9));
    let Input::Estimate(_, est) = got.input else { panic!("not an estimate") };
    assert_eq!(est.state.position.as_slice(), R_M.as_slice());
    assert_eq!(est.state.velocity.as_slice(), V_M_S.as_slice());
    // Each off-diagonal entry is told apart by its k/64: a transposed or column-wise order moves them.
    let p = est.covariance.matrix();
    let lower: Vec<f64> = (0..6).flat_map(|i| (0..=i).map(move |j| p[(i, j)])).collect();
    assert_eq!(lower, cov_si());
    assert_eq!(parse(&edited(|v| remove(v, "/sequence")), 0).expect("a valid line").sequence, None);
}

#[test]
fn json_that_is_not_an_object_of_the_wire_is_refused_as_json() {
    let whole = bytes(&base());
    for line in [&b"not json"[..], b"", b"[]", b"{}", &whole[..whole.len() / 2]] {
        assert_eq!(refusal(line), "Json", "{}", String::from_utf8_lossy(line));
    }
}

#[test]
fn an_unknown_field_at_each_level_is_refused_as_json() {
    // `observe`, `schedule` and `cancel` have no wire form yet, so they are unknown fields too.
    for parent in ["", "/input", "/input/estimate"] {
        for key in ["extra", "observe", "schedule", "cancel"] {
            let line = edited(|v| {
                let at = v.pointer_mut(parent).and_then(Value::as_object_mut).expect("reference");
                at.insert(key.into(), json!({}));
            });
            assert_eq!(refusal(&line), "Json", "{parent} {key}");
        }
    }
}

#[test]
fn a_missing_field_is_refused_as_json() {
    let fields = "source time_system epoch input input/estimate input/estimate/spacecraft \
        input/estimate/ref_frame input/estimate/center_name input/estimate/r_m \
        input/estimate/v_m_s input/estimate/covariance";
    for field in fields.split_whitespace() {
        assert_eq!(refusal(&edited(|v| remove(v, &format!("/{field}")))), "Json", "{field}");
    }
}

#[test]
fn a_vector_or_covariance_of_the_wrong_length_is_refused_as_json() {
    let cases = [("r_m", json!(&R_M[..2])), ("covariance", json!(&cov_si()[..20]))];
    for (key, value) in cases {
        let line = edited(|v| v["input"]["estimate"][key] = value.clone());
        assert_eq!(refusal(&line), "Json", "{key} {value}");
    }
}

#[test]
fn nan_and_infinity_are_not_json_numbers_and_are_refused_as_json() {
    // The first number of r_m, and the first of the covariance (8 km^2 = 8000000.0 m^2).
    let text = base().to_string();
    for (n, t) in [("6503500.0", "NaN"), ("6503500.0", "-Infinity"), ("8000000.0", "1e999")] {
        assert!(text.contains(n), "reference input");
        assert_eq!(refusal(text.replacen(n, t, 1).as_bytes()), "Json", "{n} {t}");
    }
}

#[test]
fn time_system_frame_centre_and_epoch_are_refused_as_an_opm_refuses_them() {
    // (time system, epoch, frame, centre, variant): ADR 0041's reader is the reference, so the OPM of the same
    // labels must give the same variant.
    let cases = [
        ("UT1", EPOCH, "GCRF", "EARTH", "TimeSystem"),
        ("UTC", EPOCH, "TEME", "EARTH", "Frame"),
        ("UTC", EPOCH, "GCRF", "KRYPTON", "Centre"),
        ("UTC", "2022-13-18T14:28:15", "GCRF", "EARTH", "Kvn"),
        ("UTC", "2022-12-18T24:00:00", "GCRF", "EARTH", "Kvn"),
        ("UTC", "2016-12-31T23:59:60", "GCRF", "EARTH", "LeapSecond"),
    ];
    for (ts, epoch, frame, centre, variant) in cases {
        let got = name(&read_opm(opm(ts, epoch, frame, centre).as_bytes()).expect_err("OPM"));
        assert_eq!(got, variant, "OPM {epoch} {ts} {frame} {centre}");
        let line = bytes(&estimate(ts, epoch, frame, centre));
        assert_eq!(refusal(&line), format!("Ccsds/{variant}"));
    }
}

#[test]
fn a_covariance_that_is_not_positive_definite_is_refused_as_covariance() {
    for diagonal in [json!(-8e6), json!(0.0)] {
        let line = edited(|v| v["input"]["estimate"]["covariance"][0] = diagonal.clone());
        assert_eq!(refusal(&line), "Covariance", "{diagonal}");
    }
}
