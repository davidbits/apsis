//! `apsis_io::telemetry` against ADR 0044 and ADR 0041's `read_opm`. Window rule of every expectation (RFC 4303
//! section 3.4.3, `WINDOW` = 128 per source), `h` the high mark, `n` a new number: `n > h` is delivered and its
//! `n - h - 1` skipped numbers add to `missing` (a move of 128 or more forgets all seen, 127 keeps `h`);
//! `h - n < 128` is delivered `late` if unseen, else `duplicate`; a late `n` above its source's first number takes 1
//! from `missing`, one at or below it (ADR 0044, T-0259) leaves `missing` as it is; `h - n >= 128` is `expired`.

use apsis_core::estimate::Provenance;
use apsis_io::{
    ccsds::read_opm,
    telemetry::{Counts, Gate, Record, TelemetryError, WINDOW, parse},
};
use apsis_sim::{twin::Input, world::SpacecraftId};
use proptest::prelude::*;
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};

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
            let Input::Estimate(id, est) = parse(&line, 9).expect("a line").input else { panic!() };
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
}

#[test]
fn a_line_without_a_sequence_gives_none() {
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
    // `schedule` and `cancel` have no wire form (ADR 0044: commands come by gRPC), so they are unknown fields too.
    for parent in ["", "/input", "/input/estimate"] {
        for key in ["extra", "schedule", "cancel"] {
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

// OPEN (ADR 0044): no length rule in `parse` (the transport cuts at 64 KiB) and no word on a trailing `\n`: untested.

/// A valid line of source `name` with `sequence`; `indefinite` makes its covariance not positive definite.
fn line(name: &str, sequence: Option<u64>, indefinite: bool) -> Vec<u8> {
    let mut v = base();
    v["source"] = json!(name);
    match sequence {
        Some(s) => v["sequence"] = json!(s),
        None => remove(&mut v, "/sequence"),
    }
    if indefinite {
        v["input"]["estimate"]["covariance"][0] = json!(-8e6);
    }
    bytes(&v)
}
/// Runs a script of tokens `<source><sequence>=<outcome><missing>` through one gate. Source: an upper-case letter,
/// or the lower-case letter of a line of that source with an indefinite covariance, or "!" for a line that is not
/// JSON. Sequence: a number, `M-<n>` for `u64::MAX - n`, `-` for none. Outcome: d delivered, l late, u duplicate,
/// e expired, i invalid. Missing: the gate's `missing` after the line.
fn run(rule: &str, script: &str) {
    let (mut gate, mut want) = (Gate::default(), Counts::default());
    for (n, token) in script.split_whitespace().enumerate() {
        let (left, right) = token.split_once('=').expect("a token");
        let sequence = match &left[1..] {
            "-" | "" => None,
            m if m.starts_with("M-") => Some(u64::MAX - m[2..].parse::<u64>().expect("a number")),
            s => Some(s.parse().expect("a number")),
        };
        let source = left[..1].to_uppercase();
        let indefinite = left.starts_with(|c: char| c.is_lowercase());
        let text = if left.starts_with('!') {
            b"not json".to_vec()
        } else {
            line(&source, sequence, indefinite)
        };
        let got = gate.admit(&text);
        want.lines += 1;
        want.missing = right[1..].parse().expect("a number");
        match &right[..1] {
            "d" | "l" => want.delivered += 1,
            "u" => want.duplicate += 1,
            "e" => want.expired += 1,
            "i" => want.invalid += 1,
            other => panic!("outcome {other}"),
        }
        want.late += u64::from(right.starts_with('l'));
        assert_eq!(got.is_some(), right.starts_with(['d', 'l']), "{rule}: {n} {token}");
        assert_eq!(gate.counts, want, "{rule}: {n} {token}");
        assert!(got.is_none_or(|r| r.sequence == sequence), "{rule}: {n} {token}");
    }
}

/// (derivation from the ADR's rule, script).
const SCRIPTS: [(&str, &str); 19] = [
    ("in order: no number skipped, missing 0", "A1=d0 A2=d0 A3=d0"),
    ("4 - 1 - 1 = 2 skipped (2, 3)", "A1=d0 A4=d2"),
    (
        "high 4: 3 and 2 are 1 and 2 below, unseen: late, missing 2 -> 1 -> 0",
        "A1=d0 A4=d2 A3=l1 A2=l0",
    ),
    (
        "repeats of 1, 2 and the late 4 are seen; 5 skips 3, 4 (2); 4 is late (1), then seen",
        "A1=d0 A2=d0 A1=u0 A2=u0 A5=d2 A4=l1 A4=u1",
    ),
    (
        "200 skips 2..199 = 198; 200 - 1 = 199 >= 128 -> expired though seen",
        "A1=d0 A200=d198 A1=e198 A200=u198",
    ),
    (
        "move of 127 keeps what was seen (A), move of 128 forgets it (B): A 1127 - 1000 = 127 -> duplicate, \
         B 1128 - 1000 = 128 -> expired; 1001 is unseen and inside on both -> late. \
         Missing: A 126, B 127 more = 253, then -1 per late",
        "A1000=d0 A1127=d126 B1000=d126 B1128=d253 A1000=u253 B1000=e253 A1001=l252 B1001=l251",
    ),
    (
        "400 skips 102..399 = 298; 400 - 101 = 299 >= 128 -> expired; 400 - 399 = 1, skipped -> late (297)",
        "A100=d0 A101=d0 A400=d298 A101=e298 A399=l297 A400=u297",
    ),
    (
        "A's high 300 expires A's 100 (200 below); B has its own window: 100 delivered, then seen",
        "A1=d0 A300=d298 B100=d298 A100=e298 B100=u298 B101=d298",
    ),
    (
        "no sequence: delivered unchecked, moves no window; 3 skips 2 (1)",
        "A1=d0 A-=d0 A-=d0 B-=d0 A3=d1",
    ),
    (
        "an invalid line (A 50, B 9) is counted, not delivered, moves no window: 6 is 1 above 5, 9 is new for B",
        "A5=d0 !=i0 a50=i0 A6=d0 b9=i0 B9=d0",
    ),
    ("sequence 0 is a number: delivered, seen, then 1 above", "A0=d0 A0=u0 A1=d0"),
    (
        "MAX first, nothing above: MAX - 1 is 1 below, unseen -> late; MAX seen; 0 is MAX below >= 128 -> expired, no wrap",
        "AM-0=d0 AM-1=l0 AM-0=u0 A0=e0",
    ),
    (
        "MAX - 2 first; MAX skips MAX - 1 (1); MAX - 1 late (0); MAX seen; 0 expired",
        "AM-2=d0 AM-0=d1 AM-1=l0 AM-0=u0 A0=e0",
    ),
    (
        "0 first, then MAX skips 1..MAX-1 = MAX - 1 = 18446744073709551614 (far over the window)",
        "A0=d0 AM-0=d18446744073709551614",
    ),
    (
        "100 first; 90 is 10 below, unseen, below the first: late, missing unchanged (0)",
        "A100=d0 A90=l0",
    ),
    // OPEN (ADR 0044): a late number below the first is assumed seen once delivered, so a resend is `duplicate`.
    (
        "90 below A's first 100 is delivered once; the resend is seen",
        "A100=d0 A90=l0 A90=u0 A100=u0",
    ),
    (
        "A: 4 - 1 - 1 = 2 skipped. B's first is 100: its late 90 and its resend must not take A's 2 (the old \
         rule took 1); 100 - 90 = 10 and 300 - 90 = 210 >= 128, so B 95 expired. B 300 skips 101..299 = 199, \
         2 + 199 = 201; A's late 3 is above A's first: 200",
        "A1=d0 A4=d2 B100=d2 B90=l2 B90=u2 B300=d201 B95=e201 A3=l200",
    ),
    (
        "B's first is 200; 50 is 150 >= 128 below it, expired: A's 2 skipped numbers (2, 3) stay 2",
        "A1=d0 A4=d2 B200=d2 B50=e2 A2=l1",
    ),
    (
        "late numbers at the first (seen, duplicate) and 1 above it (unseen, late): 5 first, 8 skips 6, 7 (2); \
         5 seen; 6 above the first takes 1 (1); 4 below it takes none",
        "A5=d0 A8=d2 A5=u2 A6=l1 A4=l1",
    ),
];

#[test]
fn window_scripts_count_as_the_adr_rule_says() {
    assert_eq!(WINDOW, 128);
    for (rule, script) in SCRIPTS {
        run(rule, script);
    }
}

// OPEN (ADR 0044): `received` is "the line's index among its gate's lines". Assumed 0-based, counting every line
// the gate saw, invalid and dropped ones included.
#[test]
fn received_is_the_index_among_all_the_lines_of_the_gate() {
    let mut gate = Gate::default();
    let lines = [Some(1), None, Some(2), Some(2), Some(5)]
        .map(|n| n.map_or(b"x".to_vec(), |n| line("A", Some(n), false)));
    let got: Vec<_> = lines.iter().map(|l| gate.admit(l).map(|r| r.received)).collect();
    assert_eq!(got, [Some(0), None, Some(2), None, Some(4)]);
}

/// A line of three sources: kind 0..=5 sequenced, 6 without sequence, 7 not JSON, 8 invalid covariance, 9 missing field.
fn scripted(source: usize, kind: u8, sequence: u64) -> Vec<u8> {
    let source = ["A", "B", "C"][source];
    match kind {
        0..=5 => line(source, Some(sequence), false),
        6 => line(source, None, false),
        7 => b"{\"source\":".to_vec(),
        8 => line(source, Some(sequence), true),
        _ => edited(|v| remove(v, "/input/estimate/r_m")),
    }
}
fn script() -> impl Strategy<Value = Vec<(usize, u8, u64)>> {
    prop::collection::vec((0..3_usize, 0..10_u8, 0..400_u64), 0..200)
}

/// The ADR's rule with a set of delivered numbers per source instead of a bitmap, and each source's first number.
#[derive(Default)]
struct Model {
    sources: BTreeMap<usize, (u64, u64, BTreeSet<u64>)>,
    counts: Counts,
}
impl Model {
    fn admit(&mut self, source: usize, kind: u8, n: u64) {
        let c = &mut self.counts;
        c.lines += 1;
        if kind >= 7 {
            c.invalid += 1;
        } else if kind == 6 {
            c.delivered += 1;
        } else if let Some((high, first, set)) = self.sources.get_mut(&source) {
            if n > *high {
                c.missing += n - *high - 1;
                if n - *high >= WINDOW {
                    set.clear();
                }
                (*high, c.delivered) = (n, c.delivered + 1);
                set.insert(n);
            } else if *high - n >= WINDOW {
                c.expired += 1;
            } else if set.insert(n) {
                c.delivered += 1;
                c.late += 1;
                c.missing -= u64::from(n > *first);
            } else {
                c.duplicate += 1;
            }
        } else {
            self.sources.insert(source, (n, n, BTreeSet::from([n])));
            c.delivered += 1;
        }
    }
}

proptest! {
    #[test]
    fn every_count_equals_the_model_and_no_number_is_delivered_twice(steps in script()) {
        let (mut gate, mut model) = (Gate::default(), Model::default());
        let mut seen = BTreeSet::new();
        for (source, kind, sequence) in steps {
            let got = gate.admit(&scripted(source, kind, sequence));
            model.admit(source, kind, sequence);
            if let Some(Record { source, sequence: Some(s), .. }) = got {
                prop_assert!(seen.insert((source, s)), "delivered twice");
            }
            prop_assert_eq!(gate.counts, model.counts);
            let c = model.counts;
            prop_assert_eq!(c.lines, c.delivered + c.duplicate + c.expired + c.invalid);
        }
    }

    #[test]
    fn the_same_lines_through_two_gates_give_equal_records_and_counts(steps in script()) {
        let (mut a, mut b) = (Gate::default(), Gate::default());
        for (source, kind, sequence) in steps {
            let text = scripted(source, kind, sequence);
            prop_assert_eq!(a.admit(&text), b.admit(&text));
            prop_assert_eq!(a.counts, b.counts);
        }
    }
}
