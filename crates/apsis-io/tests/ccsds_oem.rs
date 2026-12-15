//! `apsis_io::ccsds` OEM reader and writer against CCSDS 502.0-B-3 annex G, figures G-11 (two segments), G-12
//! (accelerations), G-13 (two covariances) in `tests/data/ccsds/oem_g*.kvn` (G-7 to G-9 are OMMs). All name EME2000
//! and UTC, which ADR 0041 accepts: none is refused. Readings in GCRF (`gcrf`) are exact against values typed from
//! the figures with the exponent moved to SI; EME2000 against the IERS 2010 frame bias and an Orekit 13.1.9 literal.

use apsis_core::{estimate::Covariance, frame::FrameId, state::CartesianState};
use apsis_io::ccsds::{CcsdsError, Header, Oem, OemSegment, read_oem, write_oem};
use hifitime::{Duration, Epoch, TimeScale};
use nalgebra::{Matrix3, Matrix6, Vector3, Vector6};
use proptest::prelude::*;
use std::collections::BTreeMap;

const G11: &str = include_str!("data/ccsds/oem_g11.kvn");
const G12: &str = include_str!("data/ccsds/oem_g12.kvn");
const G13: &str = include_str!("data/ccsds/oem_g13.kvn");
const MARS: FrameId = FrameId { centre: 4, orientation: 1 };
const COV_FRAME: &str = "COV_REF_FRAME = EME2000";
/// The epochs of G-12's first, second, third and last data line, and the six numbers of its first line.
const T0: &str = "2019-12-18T12:00:00.331";
const T1: &str = "2019-12-18T12:01:00.331";
const T2: &str = "2019-12-18T12:02:00.331";
const TN: &str = "2019-12-28T21:28:00.331";
const REST: &str = " 2789.6 -280.0 -1746.8 4.73 -2.50 -1.04";

fn read(text: &str) -> Result<Oem, CcsdsError> {
    read_oem(text.as_bytes())
}
fn ok(text: &str) -> Oem {
    read(text).expect("reference input")
}
/// The Debug text of the error `text` is refused with.
fn refusal(text: &str) -> String {
    format!("{:?}", read(text).expect_err("a refused input"))
}
fn gcrf(text: &str) -> String {
    text.replace("EME2000", "GCRF")
}
fn written(m: &Oem) -> String {
    let mut out = Vec::new();
    write_oem(&mut out, m).expect("reference input");
    String::from_utf8(out).expect("reference input")
}
fn fields(text: &str, key: &str) -> Vec<String> {
    let pairs = text.lines().filter_map(|l| l.split_once('='));
    pairs.filter(|(k, _)| k.trim() == key).map(|(_, v)| v.trim().into()).collect()
}
fn line_of(text: &str, key: &str) -> usize {
    text.lines().position(|l| l.split_whitespace().next() == Some(key)).expect("reference input")
        + 1
}
/// `text` with the first line whose first word is `key` replaced by `new`.
fn edit(text: &str, key: &str, new: &str) -> String {
    let n = line_of(text, key);
    let lines = text.lines().enumerate();
    lines.map(|(i, l)| if i + 1 == n { new } else { l }).collect::<Vec<_>>().join("\n")
}
fn utc(y: i32, mo: u8, d: u8, h: u8, mi: u8, s: u8, ns: u32) -> Epoch {
    Epoch::from_gregorian_utc(y, mo, d, h, mi, s, ns)
}
fn at(epoch: Epoch, v: [f64; 6]) -> CartesianState {
    let (position, velocity) =
        (Vector3::from_column_slice(&v[..3]), Vector3::from_column_slice(&v[3..]));
    CartesianState { epoch, frame: MARS, position, velocity }
}
fn header(created: Epoch, id: &str) -> Header {
    let (originator, object_name) = ("NASA/JPL".into(), "MARS GLOBAL SURVEYOR".into());
    Header { originator, created, object_name, object_id: id.into() }
}
/// State count, first and last state, covariance count.
fn ends(s: &OemSegment) -> (usize, [CartesianState; 2], usize) {
    (s.states.len(), [s.states[0], s.states[s.states.len() - 1]], s.covariances.len())
}
fn assert_close(got: &Vector3<f64>, want: &Vector3<f64>, tol: f64) {
    assert!((got - want).amax() <= tol, "{got} against {want}");
}
/// IERS Conventions 2010 eq. 5.21: B = R1(-eta0) R2(xi0) R3(dalpha0) takes GCRS to mean J2000, so a read EME2000
/// vector is B^T x. Angles from the text below the equation, arcsec.
fn bias() -> Matrix3<f64> {
    let arcsec = std::f64::consts::PI / 648_000.0;
    let (da, xi, eta) = (-0.0146 * arcsec, -0.016617 * arcsec, -0.0068192 * arcsec);
    let r1 = |a: f64| Matrix3::new(1.0, 0.0, 0.0, 0.0, a.cos(), a.sin(), 0.0, -a.sin(), a.cos());
    let r2 = |a: f64| Matrix3::new(a.cos(), 0.0, -a.sin(), 0.0, 1.0, 0.0, a.sin(), 0.0, a.cos());
    let r3 = |a: f64| Matrix3::new(a.cos(), a.sin(), 0.0, -a.sin(), a.cos(), 0.0, 0.0, 0.0, 1.0);
    r1(-eta) * r2(xi) * r3(da)
}
/// The lower triangle by rows, as the figure prints it, in SI (exponent moved by 6).
fn cov(lower: [f64; 21]) -> Covariance {
    let entry = |i: usize, j: usize| lower[i.max(j) * (i.max(j) + 1) / 2 + i.min(j)];
    Covariance::new(&Matrix6::from_fn(entry)).expect("reference input")
}
/// The first and last state of the second block of G-11 and of G-13 (km to m by the exponent).
#[rustfmt::skip]
fn tcm3() -> [CartesianState; 2] {
    [at(utc(2019, 12, 28, 21, 29, 7, 267_000_000), [-2432.166e3, -63.042e3, 1742.754e3, 7.33702e3, -3.495867e3, -1.041945e3]),
     at(utc(2019, 12, 30, 1, 28, 2, 267_000_000), [2164.375e3, 1115.811e3, -688.131e3, -3.53328e3, -2.88452e3, 0.88535e3])]
}
#[rustfmt::skip]
fn g13_covariances() -> [(Epoch, Covariance); 2] {
    [(utc(2019, 12, 28, 21, 29, 7, 267_000_000), cov([3.3313494e2, 4.6189273e2, 6.7824216e2, -3.0700078e2, -4.2212341e2, 3.2319319e2, -3.3493650e-1, -4.6860842e-1, 2.4849495e-1, 4.2960228e-4, -2.2118325e-1, -2.8641868e-1, 1.7980986e-1, 2.6088992e-4, 1.7675147e-4, -3.0413460e-1, -4.9894969e-1, 3.5403109e-1, 1.8692631e-4, 1.0088625e-4, 6.2244443e-4])),
     (utc(2019, 12, 29, 21, 0, 0, 0), cov([3.4424505e2, 4.5078162e2, 6.8935327e2, -3.0600067e2, -4.1101230e2, 3.3420420e2, -3.2382549e-1, -4.5750731e-1, 2.3738384e-1, 4.3071339e-4, -2.1007214e-1, -2.7530757e-1, 1.6870875e-1, 2.5077881e-4, 1.8786258e-4, -3.0302350e-1, -4.8783858e-1, 3.4302008e-1, 1.7581520e-4, 1.0077514e-4, 6.2244443e-4]))]
}

#[test]
fn figures_are_read_exactly_with_their_first_and_last_states() {
    #[rustfmt::skip]
    let g11 = [at(utc(2019, 12, 18, 12, 0, 0, 331_000_000), [2789.619e3, -280.045e3, -1746.755e3, 4.73372e3, -2.49586e3, -1.04195e3]),
               at(utc(2019, 12, 28, 21, 28, 0, 331_000_000), [-3881.024e3, 563.959e3, -682.773e3, -3.28827e3, -3.66735e3, 1.63861e3])];
    // G-12 has nine numbers per line: the accelerations are skipped.
    #[rustfmt::skip]
    let g12 = [at(utc(2019, 12, 18, 12, 0, 0, 331_000_000), [2789.6e3, -280.0e3, -1746.8e3, 4.73e3, -2.50e3, -1.04e3]),
               at(utc(2019, 12, 28, 21, 28, 0, 331_000_000), [-3881.0e3, 564.0e3, -682.8e3, -3.29e3, -3.67e3, 1.64e3])];
    let created = utc(2019, 11, 4, 17, 22, 31, 0);
    let want = [
        (
            G11,
            header(utc(1996, 11, 4, 17, 22, 31, 0), "1996-062A"),
            vec![(4, g11, 0), (4, tcm3(), 0)],
        ),
        (G12, header(created, "1996-028A"), vec![(4, g12, 0)]),
        (G13, header(created, "1996-062A"), vec![(4, tcm3(), 2)]),
    ];
    for (figure, header, segments) in want {
        let oem = ok(&gcrf(figure));
        assert_eq!(oem.header, header);
        assert_eq!(oem.segments.iter().map(ends).collect::<Vec<_>>(), segments);
    }
}

#[test]
fn g13_covariances_are_read_with_epochs_in_si_in_lower_triangle_order() {
    assert_eq!(ok(&gcrf(G13)).segments[0].covariances, g13_covariances());
}

#[test]
fn covariance_frame_absent_reads_as_the_reference_frame() {
    let absent = G13.lines().filter(|l| !l.starts_with("COV_REF_FRAME")).collect::<Vec<_>>();
    assert_eq!(ok(&absent.join("\n")), ok(G13));
}

#[test]
fn covariance_frame_other_than_the_reference_frame_is_refused_in_any_block() {
    let (rtn, other) = ("RTN", "GCRF");
    let line = |name: &str| format!("COV_REF_FRAME = {name}");
    let last = G13.rfind(COV_FRAME).expect("reference input");
    let second = format!("{}{}{}", &G13[..last], line(rtn), &G13[last + COV_FRAME.len()..]);
    let first = G13.replacen(COV_FRAME, &line(rtn), 1);
    for (text, name) in [(first, rtn), (second, rtn), (G13.replace(COV_FRAME, &line(other)), other)]
    {
        assert_eq!(refusal(&text), format!("CovarianceFrame(\"{name}\")"));
    }
}

#[test]
fn epochs_are_read_in_the_time_system_of_the_file() {
    let scales = [("TAI", TimeScale::TAI), ("TT", TimeScale::TT), ("GPS", TimeScale::GPST)];
    for (name, scale) in scales.into_iter().chain([("TDB", TimeScale::ET)]) {
        let oem = ok(&G12.replace("= UTC", &format!("= {name}")));
        let want = [(12, 18, 12, 0), (12, 28, 21, 28)]
            .map(|(mo, d, h, mi)| Epoch::from_gregorian(2019, mo, d, h, mi, 0, 331_000_000, scale));
        assert_eq!(ends(&oem.segments[0]).1.map(|s| s.epoch), want, "{name}");
    }
}

#[test]
fn version_frame_and_day_of_year_spellings_read_equal() {
    let base = gcrf(G12);
    for (key, line) in [
        ("CCSDS_OEM_VERS", "CCSDS_OEM_VERS = 2.0".to_string()),
        ("REF_FRAME", "REF_FRAME = ICRF".into()),
        ("START_TIME", "START_TIME = 2019-352T12:00:00.331000000Z".into()),
        (T0, format!("2019-352T12:00:00.331Z{REST} 0.008 0.001 -0.159")),
    ] {
        assert_eq!(ok(&edit(&base, key, &line)), ok(&base), "{line}");
    }
}

#[test]
fn eme2000_states_are_rotated_by_the_bias() {
    let states = |m: &Oem| m.segments.iter().flat_map(|s| s.states.clone()).collect::<Vec<_>>();
    for (e, g) in states(&ok(G11)).iter().zip(states(&ok(&gcrf(G11)))) {
        // B moves r by 0.3 to 4 m here; 1e-6 m and 1e-9 m/s cover the rounding of three rotations (4e-7 m).
        assert_eq!((e.frame, e.epoch), (MARS, g.epoch));
        assert_close(&e.position, &(bias().transpose() * g.position), 1e-6);
        assert_close(&e.velocity, &(bias().transpose() * g.velocity), 1e-9);
    }
}

#[test]
fn eme2000_state_matches_orekit() {
    // The r and v of OPM figure G-2 (`g2_position_in_eme2000_matches_orekit`, ccsds_opm.rs) as G-12's first line.
    // Orekit 13.1.9 `eme2000.getTransformTo(gcrf, J2000_EPOCH)` applied to r, m; 1e-3 m is its printed precision
    // (B instead of B^T would be 5.7 m off).
    let line = format!("{T0} 6655.9942 -40218.5751 -82.9177 3.11548208 0.47042605 -0.00101495");
    let got = ok(&edit(G12, T0, &line)).segments[0].states[0];
    assert_close(&got.position, &Vector3::new(6655991.3599, -40218575.5684, -82918.4934), 1e-3);
}

#[test]
fn eme2000_covariances_are_rotated_by_the_bias_in_all_blocks() {
    // Checked against `bias()`, the reader's formula; its direction (B^T) rests on the Orekit position literal above.
    let b = Matrix6::from_fn(|i, j| if i / 3 == j / 3 { bias()[(i % 3, j % 3)] } else { 0.0 });
    for ((_, got), (_, plain)) in ok(G13).segments[0].covariances.iter().zip(g13_covariances()) {
        let (got, want) = (got.matrix(), b.transpose() * plain.matrix() * b);
        for (i, j) in (0..36).map(|k| (k / 6, k % 6)) {
            // Rounding of two 3 x 3 products is 1e-15 of sqrt(P_ii P_jj); a missing bias moves entries by 1e-7 of it.
            let tol = 1e-13 * (want[(i, i)] * want[(j, j)]).sqrt();
            assert!((got[(i, j)] - want[(i, j)]).abs() <= tol, "{i} {j}");
        }
    }
}

fn finite() -> impl Strategy<Value = f64> {
    any::<u64>().prop_map(f64::from_bits).prop_filter("finite", |x| x.is_finite())
}
/// States by ET nanoseconds from J2000 (1974 to 2038, where ADR 0041 lost 0 of 2e5 ns), strictly increasing.
fn rows() -> impl Strategy<Value = BTreeMap<i64, [f64; 6]>> {
    let ns = -800_000_000_000_000_000..1_200_000_000_000_000_000_i64;
    prop::collection::btree_map(ns, prop::array::uniform6(finite()), 1..6)
}
/// Covariances at the epochs of the first states: diagonal `d` with one off-diagonal, half the smaller of d0, d1 (positive definite).
fn segment(frame: FrameId, rows: &BTreeMap<i64, [f64; 6]>, diagonals: &[[f64; 6]]) -> OemSegment {
    let epoch = |ns: &i64| Epoch::from_et_duration(Duration::from_truncated_nanoseconds(*ns));
    let states: Vec<_> =
        rows.iter().map(|(ns, v)| CartesianState { frame, ..at(epoch(ns), *v) }).collect();
    let covariances = diagonals.iter().zip(&states).map(|(d, s)| {
        let mut p = Matrix6::from_diagonal(&Vector6::from_column_slice(d));
        (p[(0, 1)], p[(1, 0)]) = (0.5 * d[0].min(d[1]), 0.5 * d[0].min(d[1]));
        (s.epoch, Covariance::new(&p).expect("reference input"))
    });
    let covariances = covariances.collect();
    OemSegment { states, covariances }
}
proptest! {
    #[test]
    fn written_oem_reads_back_equal_to_the_bit_and_repeats(
        a in rows(),
        b in rows(),
        d in prop::collection::vec(prop::array::uniform6(finite().prop_map(f64::abs).prop_filter("> 0", |x| *x > 0.0)), 1..3),
    ) {
        let segments = vec![segment(MARS, &a, &[]), segment(FrameId::EARTH_J2000, &b, &d)];
        let m = Oem { header: header(utc(2019, 11, 4, 17, 22, 31, 0), "1996-062A"), segments };
        prop_assert_eq!(ok(&written(&m)), m.clone());
        prop_assert_eq!(written(&m), written(&m));
    }
}

#[test]
fn written_figures_read_back_equal() {
    for figure in [G11, G12, G13] {
        assert_eq!(ok(&written(&ok(figure))), ok(figure));
    }
}

#[test]
fn write_states_version_3_and_tai_labels_in_every_segment() {
    let text = written(&ok(G11));
    assert_eq!(fields(&text, "CCSDS_OEM_VERS"), ["3.0"]);
    assert_eq!(fields(&text, "TIME_SYSTEM"), ["TAI", "TAI"]);
    // UTC 12:00:00.331 is TAI 12:00:37.331 in 2019 (TAI - UTC = 37 s).
    assert!(
        text.lines().any(|l| l.split_whitespace().next() == Some("2019-12-18T12:00:37.331000000"))
    );
}

#[test]
fn write_names_gcrf_for_earth_and_icrf_for_another_centre() {
    let mut m = ok(&gcrf(G11));
    m.segments[1].states.iter_mut().for_each(|s| s.frame = FrameId::EARTH_J2000);
    let text = written(&m);
    assert_eq!(fields(&text, "REF_FRAME"), ["ICRF", "GCRF"]);
    assert_eq!(fields(&text, "CENTER_NAME"), ["MARS BARYCENTER", "EARTH"]);
}

#[test]
fn write_refuses_a_frame_with_no_ccsds_name() {
    // ITRF93 is orientation 2; centre 401 (Phobos) is outside the table of ADR 0041.
    for frame in [FrameId::EARTH_ITRF93, FrameId { centre: 401, orientation: 1 }] {
        let mut m = ok(G12);
        m.segments[0].states.iter_mut().for_each(|s| s.frame = frame);
        assert!(matches!(write_oem(Vec::new(), &m), Err(CcsdsError::Unwritable(f)) if f == frame));
    }
}

#[test]
fn write_refuses_non_finite_values() {
    let edits: [fn(&mut Oem); 2] = [
        |m| m.segments[0].states[0].position.x = f64::NAN,
        |m| m.segments[1].states[3].velocity.z = f64::INFINITY,
    ];
    for corrupt in edits {
        let mut m = ok(G11);
        corrupt(&mut m);
        assert!(matches!(write_oem(Vec::new(), &m), Err(CcsdsError::NonFinite)));
    }
}

#[test]
fn xml_is_refused() {
    assert_eq!(refusal("<?xml version=\"1.0\"?>\n<ndm><oem id=\"CCSDS_OEM_VERS\"/></ndm>"), "Xml");
}

#[test]
fn bad_files_are_refused_with_their_variant_and_line() {
    // `@` is the line of the edited line. The standard allows 6 or 9 numbers (5.2.4.1, 5.2.4.2); the range and
    // increasing order of data lines are the contract's (5.2.3; 5.2.5.7 for covariances), applied to data lines.
    let (kvn, leap) = ("Kvn { line: @,", "LeapSecond { line: @ }");
    let cases = [
        ("CCSDS_OEM_VERS", "CCSDS_OEM_VERS = 4.0".into(), "Version(\"4.0\")"),
        ("CCSDS_OEM_VERS", "CCSDS_OEM_VERS = 1.0".into(), "Version(\"1.0\")"),
        ("INTERPOLATION", "BOGUS_KEY = 1".into(), kvn),
        (T0, format!("{T0} 1 2 3 4 5"), kvn),
        (T0, format!("{T0} 1 2 3 4 5 6 7"), kvn),
        (T0, format!("{T0} 1 2 3 4 5 6 7 8"), kvn),
        (T0, format!("{T0} 1 2 3 4 5 6 7 8 9 10"), kvn),
        (T0, format!("2019-12-18T11:59:59.331{REST}"), kvn),
        (TN, format!("2019-12-28T21:28:00.332{REST}"), kvn),
        (T1, format!("{T0}{REST}"), kvn),
        (T2, format!("2019-12-18T12:00:30.331{REST}"), kvn),
        (T0, format!("2019-12-18T12:00:60.331{REST}"), leap),
        ("STOP_TIME", "STOP_TIME = 2019-12-28T21:28:60.331".into(), leap),
        ("TIME_SYSTEM", "TIME_SYSTEM = UT1".into(), "TimeSystem(\"UT1\")"),
        ("REF_FRAME", "REF_FRAME = TEME".into(), "Frame(\"TEME\")"),
        ("CENTER_NAME", "CENTER_NAME = KRYPTON".into(), "Centre(\"KRYPTON\")"),
    ];
    for (key, new, want) in cases {
        let err = refusal(&edit(G12, key, &new));
        assert!(
            err.starts_with(&want.replace('@', &line_of(G12, key).to_string())),
            "{new}: {err}"
        );
    }
}

#[test]
fn missing_mandatory_keys_are_named() {
    let keys = [
        "CCSDS_OEM_VERS",
        "CREATION_DATE",
        "ORIGINATOR",
        "OBJECT_NAME",
        "OBJECT_ID",
        "CENTER_NAME",
    ];
    for key in keys.into_iter().chain(["REF_FRAME", "TIME_SYSTEM", "START_TIME", "STOP_TIME"]) {
        assert_eq!(refusal(&edit(G12, key, "")), format!("Missing(\"{key}\")"));
    }
}

#[test]
fn hour_24_and_second_60_labels_are_refused_where_the_scale_has_no_leap_second() {
    // TAI, TT, GPS and TDB have no leap second: both labels were read as the next minute or day. UTC second 60
    // is `LeapSecond` (above). UTC hour 24 is `Kvn` too: the CCSDS hour runs 00 to 23, although `parse_utc`
    // alone would take it.
    let others = ["TAI", "TT", "GPS", "TDB"].into_iter();
    let labels = others.flat_map(|s| [(s, "2019-12-18T24:00:00"), (s, "2019-12-18T23:59:60")]);
    for (system, label) in labels.chain([("UTC", "2019-12-18T24:00:00")]) {
        let base = G12.replace("= UTC", &format!("= {system}"));
        assert!(read(&base).is_ok(), "{system}");
        for (key, new) in
            [("START_TIME", format!("START_TIME = {label}")), (T0, format!("{label}{REST}"))]
        {
            let want = format!("Kvn {{ line: {},", line_of(&base, key));
            assert!(refusal(&edit(&base, key, &new)).starts_with(&want), "{system} {new}");
        }
    }
}

#[test]
fn a_later_segment_naming_another_object_is_refused_at_its_line() {
    for key in ["OBJECT_NAME", "OBJECT_ID"] {
        let mut lines: Vec<String> = G11.lines().map(Into::into).collect();
        let at =
            (0..lines.len()).filter(|&i| lines[i].starts_with(key)).nth(1).expect("two blocks");
        lines[at] = format!("{key} = OTHER");
        let want = format!("Kvn {{ line: {},", at + 1);
        assert!(refusal(&lines.join("\n")).starts_with(&want), "{key}");
    }
}

#[test]
fn write_refuses_a_segment_without_states() {
    let mut m = ok(G11);
    m.segments[1].states.clear();
    assert!(matches!(write_oem(Vec::new(), &m), Err(CcsdsError::Missing("START_TIME"))));
}

#[test]
fn write_refuses_a_segment_with_states_in_two_frames_by_the_first_differing_frame() {
    let mut m = ok(G11);
    m.segments[0].states[2].frame = FrameId::EARTH_J2000;
    m.segments[0].states[3].frame = FrameId { centre: 10, orientation: 1 };
    let err = write_oem(Vec::new(), &m);
    assert!(matches!(err, Err(CcsdsError::Unwritable(f)) if f == FrameId::EARTH_J2000));
}

#[test]
fn write_takes_start_and_stop_time_from_the_first_and_last_state() {
    // TAI labels of the UTC epochs of G-11 (TAI - UTC = 37 s in 2019).
    let text = written(&ok(G11));
    let at = |key| fields(&text, key);
    assert_eq!(
        at("START_TIME"),
        ["2019-12-18T12:00:37.331000000", "2019-12-28T21:29:44.267000000"]
    );
    assert_eq!(at("STOP_TIME"), ["2019-12-28T21:28:37.331000000", "2019-12-30T01:28:39.267000000"]);
}

#[test]
fn overlapping_segments_with_other_time_systems_and_frames_read_by_their_own_block() {
    // Block 2 of G-11 starts at 21:00:00.267 (inside block 1's span), in TAI and ICRF (no rotation).
    let (head, block) = G11.rsplit_once("META_START").expect("reference input");
    let block = block.replace("= UTC", "= TAI").replace("= EME2000", "= ICRF");
    let block = block.replace("2019-12-28T21:29:07.267", "2019-12-28T21:00:00.267");
    let got = ok(&format!("{head}META_START{block}"));
    let tai =
        |d, h, mi, s| Epoch::from_gregorian(2019, 12, d, h, mi, s, 267_000_000, TimeScale::TAI);
    let [first, last] = tcm3();
    let want = [
        CartesianState { epoch: tai(28, 21, 0, 0), ..first },
        CartesianState { epoch: tai(30, 1, 28, 2), ..last },
    ];
    assert_eq!(ends(&got.segments[1]), (4, want, 0));
    assert_eq!(got.segments[0], ok(G11).segments[0]);
}

#[test]
fn covariance_epochs_outside_the_segment_span_are_read_as_given() {
    let (late, early) = (utc(2020, 1, 5, 0, 0, 0, 0), utc(2019, 12, 1, 0, 0, 0, 0));
    for (new, want) in [("2020-01-05T00:00:00", late), ("2019-12-01T00:00:00", early)] {
        let text = G13.replace("EPOCH = 2019-12-29T21:00:00", &format!("EPOCH = {new}"));
        assert_eq!(ok(&gcrf(&text)).segments[0].covariances[1].0, want, "{new}");
    }
}

#[test]
fn covariance_epochs_out_of_order_are_read_as_given() {
    let text = G13.replace("EPOCH = 2019-12-28T21:29:07.267", "EPOCH = 2019-12-29T22:00:00");
    let epochs = ok(&gcrf(&text)).segments[0].covariances.iter().map(|c| c.0).collect::<Vec<_>>();
    assert_eq!(epochs, [utc(2019, 12, 29, 22, 0, 0, 0), utc(2019, 12, 29, 21, 0, 0, 0)]);
}

#[test]
fn lines_outside_their_place_are_refused_at_their_line_not_dropped() {
    // (figure, line after which `new` is inserted, `new`, lines from that line to the one refused).
    let state = format!("{TN} 1 2 3 4 5 6");
    let empty_section = format!("COVARIANCE_START\nCOVARIANCE_STOP\n{state}");
    let cases = [
        (G13, "COVARIANCE_STOP", state.as_str(), 1),
        (G13, "COVARIANCE_STOP", "COVARIANCE_START\nCOVARIANCE_STOP", 1),
        (G13, "COVARIANCE_STOP", "STRAY WORDS", 1),
        (G12, "ORIGINATOR", "STRAY WORDS", 1),
        (G12, "ORIGINATOR", state.as_str(), 1),
        (G12, "INTERPOLATION", "INTERPOLATION_ORDER 7", 1),
        (G12, "INTERPOLATION", state.as_str(), 1),
        (G12, TN, empty_section.as_str(), 3),
        (G12, "ORIGINATOR", "ORIGINATOR = AGAIN", 1),
        (G12, "REF_FRAME", "REF_FRAME = ICRF", 1),
    ];
    for (figure, after, new, offset) in cases {
        let n = line_of(figure, after);
        let mut lines: Vec<&str> = figure.lines().collect();
        lines.insert(n, new);
        let want = format!("Kvn {{ line: {},", n + offset);
        assert!(refusal(&lines.join("\n")).starts_with(&want), "{after} {new}");
    }
}

#[test]
fn units_on_data_and_covariance_lines_are_refused_at_their_line() {
    // Data lines and covariance rows are km, km/s and km^2 by the standard: a unit tag is not read as another unit.
    let data = format!("{T0}{REST} 0.008 0.001 -0.159 [m]");
    for (figure, key, new) in
        [(G12, T0, data.as_str()), (G13, "3.3313494e-04", "3.3313494e-04 [m**2]")]
    {
        let want = format!("Kvn {{ line: {},", line_of(figure, key));
        assert!(refusal(&edit(figure, key, new)).starts_with(&want), "{new}");
    }
}

#[test]
fn repeated_comments_read() {
    let mut lines: Vec<&str> = G12.lines().collect();
    lines.insert(line_of(G12, "ORIGINATOR"), "COMMENT again");
    lines.insert(line_of(G12, "OBJECT_NAME") + 1, "COMMENT and again");
    assert_eq!(ok(&lines.join("\n")), ok(G12));
}
