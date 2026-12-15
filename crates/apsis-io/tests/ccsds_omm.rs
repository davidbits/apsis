//! `apsis_io::ccsds` OMM reader and writer against CCSDS 502.0-B-3 annex G, figures G-7, G-8 (covariance), G-9
//! (units, user-defined parameter) in `tests/data/ccsds/omm_g*.kvn`; G-10 is XML. All three name TEME, EARTH, SGP/SGP4
//! and UTC, which ADR 0041 accepts, so the refusals are edits of G-7. "Open" marks what ADR and standard leave open.

use apsis_io::ccsds::{CcsdsError, Header, MeanElements, Omm, read_omm, write_omm};
use hifitime::{Duration, Epoch, TimeScale};
use proptest::prelude::*;

const G7: &str = include_str!("data/ccsds/omm_g7.kvn");
const G8: &str = include_str!("data/ccsds/omm_g8.kvn");
const G9: &str = include_str!("data/ccsds/omm_g9.kvn");
/// The keys read or written, in the order of tables 4-1 to 4-3.
const KEYS: &str = "CCSDS_OMM_VERS CREATION_DATE ORIGINATOR OBJECT_NAME OBJECT_ID CENTER_NAME REF_FRAME TIME_SYSTEM \
        MEAN_ELEMENT_THEORY EPOCH MEAN_MOTION ECCENTRICITY INCLINATION RA_OF_ASC_NODE ARG_OF_PERICENTER \
        MEAN_ANOMALY NORAD_CAT_ID BSTAR MEAN_MOTION_DOT MEAN_MOTION_DDOT";

fn read(text: &str) -> Result<Omm, CcsdsError> {
    read_omm(text.as_bytes())
}
fn ok(text: &str) -> Omm {
    read(text).expect("reference input")
}
fn refusal(text: &str) -> String {
    format!("{:?}", read(text).expect_err("a refused input"))
}
fn written(m: &Omm) -> String {
    let mut out = Vec::new();
    write_omm(&mut out, m).expect("reference input");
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
fn without(text: &str, keys: &[&str]) -> String {
    let first = |l: &str| l.split_whitespace().next().unwrap_or("").to_owned();
    text.lines().filter(|l| !keys.contains(&first(l).as_str())).collect::<Vec<_>>().join("\n")
}
fn utc(y: i32, mo: u8, d: u8, h: u8, mi: u8, s: u8, ns: u32) -> Epoch {
    Epoch::from_gregorian_utc(y, mo, d, h, mi, s, ns)
}
fn header() -> Header {
    let created = utc(2020, 3, 5, 16, 0, 0, 0);
    Header {
        originator: "NOAA".into(),
        created,
        object_name: "GOES 9".into(),
        object_id: "1995-025A".into(),
    }
}
/// Elements with the annex figures' `ELEMENT_SET_NO` and `REV_AT_EPOCH`, from `[n, e, i, raan, argp, M, bstar, n-dot, n-ddot]`, in file units.
fn elements(epoch: Epoch, norad_cat_id: u32, v: [f64; 9]) -> MeanElements {
    MeanElements {
        epoch,
        norad_cat_id,
        element_set_no: Some(925),
        rev_at_epoch: Some(4316),
        mean_motion_rev_per_day: v[0],
        eccentricity: v[1],
        inclination_deg: v[2],
        raan_deg: v[3],
        arg_of_pericenter_deg: v[4],
        mean_anomaly_deg: v[5],
        bstar_per_earth_radius: v[6],
        mean_motion_dot_rev_per_day2: v[7],
        mean_motion_ddot_rev_per_day3: v[8],
    }
}
const GOES: [f64; 9] =
    [1.00273272, 0.0005013, 3.0539, 81.7939, 249.2363, 150.1602, 0.0001, -0.00000113, 0.0];
/// G-7, G-8 and G-9 as typed from the figures; `2020-064` is 4 March (2020 has 29 February).
fn goes() -> Omm {
    let epoch = utc(2020, 3, 4, 10, 34, 41, 426_400_000);
    Omm { header: header(), elements: elements(epoch, 23581, GOES) }
}

#[test]
fn figures_are_read_to_the_bit_in_file_units() {
    for figure in [G7, G8, G9] {
        assert_eq!(ok(figure), goes());
        assert_eq!(ok(figure).elements.epoch.time_scale, TimeScale::ET, "ADR 0003");
    }
}

#[test]
fn epochs_are_read_in_the_time_system_of_the_file_and_creation_date_stays_utc() {
    // CREATION_DATE is UTC whatever TIME_SYSTEM says (table 4-1), as `header` in src/ccsds.rs reads OPM and OEM.
    let scales = [("TAI", TimeScale::TAI), ("TT", TimeScale::TT), ("GPS", TimeScale::GPST)];
    for (name, scale) in scales.into_iter().chain([("TDB", TimeScale::ET)]) {
        let got = ok(&G7.replace("= UTC", &format!("= {name}")));
        let epoch = Epoch::from_gregorian(2020, 3, 4, 10, 34, 41, 426_400_000, scale);
        assert_eq!(got.elements.epoch, epoch, "{name}");
        assert_eq!(got.header, header(), "{name}");
    }
}

#[test]
fn version_theory_and_date_spellings_read_equal() {
    for (key, line) in [
        ("CCSDS_OMM_VERS", "CCSDS_OMM_VERS = 2.0"),
        ("MEAN_ELEMENT_THEORY", "MEAN_ELEMENT_THEORY = SGP4"),
        ("EPOCH", "EPOCH = 2020-03-04T10:34:41.4264Z"),
        ("EPOCH", "EPOCH = 2020-064T10:34:41.4264000Z"),
        ("CREATION_DATE", "CREATION_DATE = 2020-03-05T16:00:00Z"),
    ] {
        assert_eq!(ok(&edit(G7, key, line)), goes(), "{line}");
    }
}

#[test]
fn theory_frame_centre_and_time_system_the_adr_refuses_are_named() {
    // Open: bare "SGP" is neither tested nor assumed; 4.2.4.6 fixes UTC for TLE OMMs but the ADR reads other systems.
    let cases = [
        ("MEAN_ELEMENT_THEORY", "SGP4-XP DSST USM", "Theory"),
        ("REF_FRAME", "ICRF GCRF EME2000 TOD", "Frame"),
        ("CENTER_NAME", "MARS MOON", "Centre"),
        ("TIME_SYSTEM", "UT1", "TimeSystem"),
    ];
    for (key, values, variant) in cases {
        for value in values.split(' ') {
            let got = refusal(&edit(G7, key, &format!("{key} = {value}")));
            assert_eq!(got, format!("{variant}(\"{value}\")"));
        }
    }
}

#[test]
fn skipped_keys_do_not_change_the_reading() {
    // ADR 0041 skips covariance, spacecraft and user-defined parameters, other TLE fields. Open: GM, MESSAGE_ID,
    // CLASSIFICATION, REF_FRAME_EPOCH are the standard's but not listed: assumed skipped (G-7 to G-9 carry GM, G-7 MESSAGE_ID).
    let skipped = ["MESSAGE_ID", "GM", "EPHEMERIS_TYPE", "CLASSIFICATION_TYPE"];
    let base = without(G7, &skipped);
    assert_eq!(ok(&base), goes());
    let extras = "MASS = 1500.0 [kg]|SOLAR_RAD_AREA = 20.0|SOLAR_RAD_COEFF = 1.3|DRAG_AREA = 10.0|DRAG_COEFF = 2.2|\
        USER_DEFINED_X = anything at all|EPHEMERIS_TYPE = 2|CLASSIFICATION_TYPE = S|\
        GM = 398600.8|MESSAGE_ID = OMM 1|CLASSIFICATION = SBU|COMMENT any words|\
        REF_FRAME_EPOCH = 2020-03-04T10:34:41";
    for extra in extras.split('|') {
        let line = format!("MEAN_ANOMALY = 150.1602\n{extra}");
        assert_eq!(ok(&edit(&base, "MEAN_ANOMALY", &line)), goes(), "{extra}");
    }
}

#[test]
fn semi_major_axis_in_place_of_mean_motion_is_a_missing_mean_motion() {
    // Open: the standard allows SEMI_MAJOR_AXIS (preferred) but 4.2.4.6 demands MEAN_MOTION for TLE-based OMMs and
    // SGP4 takes rev/day. The ADR names no variant; assumed: the key is the standard's, so not `Kvn`, and is not
    // read, so the elements lack `MEAN_MOTION`.
    let text = edit(G7, "MEAN_MOTION", "SEMI_MAJOR_AXIS = 42164.0 [km]");
    assert_eq!(refusal(&text), "Missing(\"MEAN_MOTION\")");
}

#[test]
fn mandatory_keys_are_named_when_missing() {
    // Table 4-2 and 4-3 (M): all but NORAD_CAT_ID, BSTAR, MEAN_MOTION_DOT and MEAN_MOTION_DDOT. Those are O or C in
    // table 4-3 (BSTAR required for SGP4; DOT and DDOT "required when SGP or PPT3", not SGP4): open. `MeanElements`
    // has no `Option`, so ADR 0041's struct needs them: assumed mandatory, as is NORAD_CAT_ID (4.2.4.1 table text).
    for key in KEYS.split_whitespace() {
        assert_eq!(refusal(&edit(G7, key, "")), format!("Missing(\"{key}\")"));
    }
}

#[test]
fn bad_lines_are_refused_with_their_variant_and_line() {
    // `@` is the line of the edited line. G-9's GM [km**3/s**2] is its only skipped key with a unit. Open, not tested:
    // a repeated skipped key, a bad number on a skipped key, the order of keys read. Units on read keys are the key's own.
    let (kvn, leap) = ("Kvn { line: @,", "LeapSecond { line: @ }");
    let cases = [
        ("CCSDS_OMM_VERS", "CCSDS_OMM_VERS = 4.0", "Version(\"4.0\")"),
        ("CCSDS_OMM_VERS", "CCSDS_OMM_VERS = 1.0", "Version(\"1.0\")"),
        ("GM", "BOGUS_KEY = 1", kvn),
        ("GM", "STRAY WORDS", kvn),
        ("GM", "ECCENTRICITY = 0.1", kvn),
        ("MEAN_MOTION", "MEAN_MOTION = 1.00273272 [deg]", kvn),
        ("INCLINATION", "INCLINATION = 3.0539 [rad]", kvn),
        ("RA_OF_ASC_NODE", "RA_OF_ASC_NODE = 81.7939 [rev/day]", kvn),
        ("ARG_OF_PERICENTER", "ARG_OF_PERICENTER = 249.2363 [km]", kvn),
        ("MEAN_ANOMALY", "MEAN_ANOMALY = 150.1602 [1/ER]", kvn),
        ("BSTAR", "BSTAR = 0.0001 [deg]", kvn),
        ("MEAN_MOTION_DOT", "MEAN_MOTION_DOT = -0.00000113 [rev/day]", kvn),
        ("ECCENTRICITY", "ECCENTRICITY = abc", kvn),
        ("MEAN_MOTION", "MEAN_MOTION =", kvn),
        ("NORAD_CAT_ID", "NORAD_CAT_ID = 12.5", kvn),
        ("NORAD_CAT_ID", "NORAD_CAT_ID = 4294967296", kvn),
        ("EPOCH", "EPOCH = 2020-064T24:00:00", kvn),
        // 7.7.1.1: a unit shown must match the tables; these keys have none (4-2, 4-3), GM has km**3/s**2.
        ("NORAD_CAT_ID", "NORAD_CAT_ID = 23581 [km]", kvn),
        ("EPOCH", "EPOCH = 2020-064T10:34:41.4264 [s]", kvn),
        ("MEAN_ELEMENT_THEORY", "MEAN_ELEMENT_THEORY = SGP/SGP4 [deg]", kvn),
        ("TIME_SYSTEM", "TIME_SYSTEM = UTC [s]", kvn),
        ("GM", "GM = 398600.8 [deg]", kvn),
        ("EPOCH", "EPOCH = 2020-064T23:59:60", leap),
    ];
    for (key, new, want) in cases {
        let err = refusal(&edit(G7, key, new));
        assert!(err.starts_with(&want.replace('@', &line_of(G7, key).to_string())), "{new}: {err}");
    }
    // A repeated key is refused at its second occurrence: here the original NORAD_CAT_ID line, not the edited one.
    let err = refusal(&edit(G7, "ECCENTRICITY", "NORAD_CAT_ID = 5"));
    assert!(err.starts_with(&format!("Kvn {{ line: {},", line_of(G7, "NORAD_CAT_ID"))), "{err}");
}

#[test]
fn a_covariance_key_outside_the_standards_21_names_is_refused_at_its_line() {
    let text = edit(G8, "CX_X", "CX_X = 3.331349476038534e-04\nCX_BOGUS = 1.0");
    assert!(refusal(&text).starts_with(&format!("Kvn {{ line: {},", line_of(G8, "CX_X") + 1)));
}

#[test]
fn covariance_keys_read_with_their_own_unit_and_are_refused_with_another() {
    // Units as table 4-3 prints them: position-position km**2, velocity-position km**2/s, velocity-velocity
    // km**2/s**2. Each covariance key keeps its figure value and gains a unit; a unit of another kind is `Kvn`.
    let cases = [
        ("CX_X", "km**2", "km"),
        ("CZ_Z", "km**2", "km**2/s"),
        ("CY_X", "km**2", "km**2/s**2"),
        ("CX_DOT_Y", "km**2/s", "km**2"),
        ("CX_DOT_X", "km**2/s", "km**2/s**2"),
        ("CZ_DOT_Z", "km**2/s", "km"),
        ("CZ_DOT_Z_DOT", "km**2/s**2", "km**2/s"),
        ("CY_DOT_Y_DOT", "km**2/s**2", "km**2"),
    ];
    for (key, own, other) in cases {
        let line = |unit| format!("{key} = {} [{unit}]", fields(G8, key)[0]);
        assert_eq!(ok(&edit(G8, key, &line(own))), goes(), "{key} [{own}]");
        let want = format!("Kvn {{ line: {},", line_of(G8, key));
        assert!(refusal(&edit(G8, key, &line(other))).starts_with(&want), "{key} [{other}]");
    }
}

#[test]
fn spacecraft_keys_read_with_their_table_unit_and_not_another() {
    // Table 4-3: MASS kg, SOLAR_RAD_AREA and DRAG_AREA m**2 (all skipped).
    let base = without(G7, &["GM"]);
    for (line, wrong) in [
        ("MASS = 1500.0 [kg]", "MASS = 1500.0 [m**2]"),
        ("SOLAR_RAD_AREA = 20.0 [m**2]", "SOLAR_RAD_AREA = 20.0 [kg]"),
        ("DRAG_AREA = 10.0 [m**2]", "DRAG_AREA = 10.0 [km**2]"),
    ] {
        let at =
            |new: &str| edit(&base, "MEAN_ANOMALY", &format!("MEAN_ANOMALY = 150.1602\n{new}"));
        assert_eq!(ok(&at(line)), goes(), "{line}");
        let want = format!("Kvn {{ line: {},", line_of(&base, "MEAN_ANOMALY") + 1);
        assert!(refusal(&at(wrong)).starts_with(&want), "{wrong}");
    }
}

#[test]
fn bstar_reads_with_either_spelling_of_its_unit_or_none() {
    // Table 4-3 prints the unit as 1/[Earth radii]; G-9 writes [1/ER]; 7.7.1.1 requires the table's to read.
    for unit in ["", " [1/ER]", " [1/[Earth radii]]"] {
        assert_eq!(ok(&edit(G7, "BSTAR", &format!("BSTAR = 0.0001{unit}"))), goes(), "{unit}");
    }
}

#[test]
fn hour_24_and_second_60_labels_are_refused_where_the_scale_has_no_leap_second() {
    // TAI, TT, GPS and TDB have no leap second, so both labels would be the next minute or day (as the OEM test).
    let labels = ["2020-064T24:00:00", "2020-064T23:59:60"];
    for system in ["TAI", "TT", "GPS", "TDB"] {
        let base = G7.replace("= UTC", &format!("= {system}"));
        for label in labels {
            let want = format!("Kvn {{ line: {},", line_of(&base, "EPOCH"));
            assert!(
                refusal(&edit(&base, "EPOCH", &format!("EPOCH = {label}"))).starts_with(&want),
                "{system} {label}"
            );
        }
    }
}

fn finite() -> impl Strategy<Value = f64> {
    any::<u64>().prop_map(f64::from_bits).prop_filter("finite", |x| x.is_finite())
}
/// Elements at an ET nanosecond count of 1974 to 2038, where ADR 0041 lost 0 of 2e5 ns, with any finite figures.
fn omm() -> impl Strategy<Value = Omm> {
    let ns = -800_000_000_000_000_000..1_200_000_000_000_000_000_i64;
    let tle = (any::<Option<u32>>(), any::<Option<u32>>());
    (ns, any::<u32>(), tle, prop::array::uniform9(finite())).prop_map(|(ns, id, (set, rev), v)| {
        let epoch = Epoch::from_et_duration(Duration::from_truncated_nanoseconds(ns));
        let elements =
            MeanElements { element_set_no: set, rev_at_epoch: rev, ..elements(epoch, id, v) };
        Omm { header: header(), elements }
    })
}
proptest! {
    #[test]
    fn written_omm_reads_back_equal_to_the_bit_and_repeats(m in omm()) {
        let back = ok(&written(&m));
        prop_assert_eq!(&back, &m);
        // Debug prints the shortest text that parses back, so it tells -0.0 from 0.0 and differs in any bit.
        prop_assert_eq!(format!("{:?}", back.elements), format!("{:?}", m.elements));
        prop_assert_eq!(written(&m), written(&m));
    }
}

#[test]
fn written_figures_read_back_equal() {
    for figure in [G7, G8, G9] {
        assert_eq!(ok(&written(&ok(figure))), goes());
    }
}

#[test]
fn write_states_version_3_utc_label_teme_earth_and_sgp4() {
    let text = written(&goes());
    for (key, want) in [
        ("CCSDS_OMM_VERS", "3.0"),
        ("TIME_SYSTEM", "UTC"),
        ("REF_FRAME", "TEME"),
        ("CENTER_NAME", "EARTH"),
        ("MEAN_ELEMENT_THEORY", "SGP4"),
        // 502.0-B-3 4.2.4.6: TIME_SYSTEM "shall be 'UTC'" for a TLE-based OMM; the label is the UTC one, 9 digits, no
        // `Z` (as `tai_label`). CREATION_DATE is not pinned: it is UTC by table 4-1 and the round trip covers its value.
        ("EPOCH", "2020-03-04T10:34:41.426400000"),
    ] {
        assert_eq!(fields(&text, key), [want], "{key}");
    }
    // Open: only BSTAR's unit is pinned of the written units; the number is the writer's shortest form.
    assert!(fields(&text, "BSTAR")[0].ends_with(" [1/ER]"));
}

#[test]
fn epochs_inside_a_leap_second_are_written_with_second_60_and_read_back_equal() {
    // TAI - UTC before each leap second: 36 s (2016), 30 s (1997; 31 s from 1997-07-01), 34 s (2012; 35 s from
    // 2012-07-01), so second 60 is that many s after TAI midnight. Built in TAI; June checks TAI, not ET, adds it.
    let cases = [
        ((2017, 1, 1, 0, 0, 36, 500_000_000), "2016-12-31T23:59:60.500000000"),
        ((1997, 7, 1, 0, 0, 30, 500_000_000), "1997-06-30T23:59:60.500000000"),
        ((2012, 7, 1, 0, 0, 34, 690_086_198), "2012-06-30T23:59:60.690086198"),
    ];
    for ((y, mo, d, h, mi, sec, ns), label) in cases {
        let epoch = Epoch::from_gregorian(y, mo, d, h, mi, sec, ns, TimeScale::TAI);
        let m = Omm { header: header(), elements: elements(epoch, 23581, GOES) };
        assert_eq!(fields(&written(&m), "EPOCH"), [label]);
        // ADR 0003: every epoch in the engine is ET; `==` converts scales, so the tag is checked.
        let back = ok(&written(&m));
        assert_eq!((back.clone(), back.elements.epoch.time_scale), (m, TimeScale::ET), "{label}");
    }
}

#[test]
fn written_keys_follow_the_order_of_tables_4_1_to_4_3() {
    // 502.0-B-3 7.4.8: the order is that of tables 4-1 to 4-3 (NORAD_CAT_ID after the six elements, then
    // ELEMENT_SET_NO and REV_AT_EPOCH, before BSTAR); a `None` key is not written.
    let keys = |text: &str| -> Vec<String> {
        text.lines().filter_map(|l| l.split_once('=')).map(|(k, _)| k.trim().into()).collect()
    };
    let mut all: Vec<_> = KEYS.split_whitespace().map(String::from).collect();
    let at = all.iter().position(|k| k == "NORAD_CAT_ID").expect("a key") + 1;
    all.splice(at..at, ["ELEMENT_SET_NO".into(), "REV_AT_EPOCH".into()]);
    assert_eq!(keys(&written(&goes())), all);
    let mut bare = goes();
    bare.elements = MeanElements { element_set_no: None, rev_at_epoch: None, ..bare.elements };
    assert_eq!(keys(&written(&bare)), KEYS.split_whitespace().collect::<Vec<_>>());
}

// 502.0-B-3 table 4-3, TLE Related Parameters, verbatim (the units column is empty for both):
//   ELEMENT_SET_NO   "Element set number for this satellite. Normally incremented sequentially but may be out of
//                    sync if it is generated from a backup source. Used to distinguish different TLEs, and
//                    therefore only meaningful if TLE-based data is being exchanged (i.e.,
//                    MEAN_ELEMENT_THEORY = SGP/SGP4)."  O
//   REV_AT_EPOCH     "Revolution Number"  O
// Both are Optional, with no range stated, so `Option<u32>` is right and neither is obligatory for SGP4.
#[test]
fn element_set_no_and_rev_at_epoch_are_read_from_the_figures() {
    for figure in [G7, G8, G9] {
        let e = ok(figure).elements;
        assert_eq!((e.element_set_no, e.rev_at_epoch), (Some(925), Some(4316)));
    }
}

#[test]
fn an_absent_element_set_no_or_rev_at_epoch_reads_as_none_alone() {
    let cases = [
        (&["ELEMENT_SET_NO"][..], (None, Some(4316))),
        (&["REV_AT_EPOCH"], (Some(925), None)),
        (&["ELEMENT_SET_NO", "REV_AT_EPOCH"], (None, None)),
    ];
    for (keys, want) in cases {
        let e = ok(&without(G7, keys)).elements;
        assert_eq!((e.element_set_no, e.rev_at_epoch), want, "{keys:?}");
    }
}

#[test]
fn element_set_no_and_rev_at_epoch_round_trip_when_some_and_when_none() {
    for (set, rev) in
        [(Some(925), Some(4316)), (None, Some(0)), (Some(u32::MAX), None), (None, None)]
    {
        let mut m = goes();
        m.elements = MeanElements { element_set_no: set, rev_at_epoch: rev, ..m.elements };
        let text = written(&m);
        assert_eq!(ok(&text), m, "{set:?} {rev:?}");
        let want = |x: Option<u32>| x.map(|x| x.to_string()).into_iter().collect::<Vec<_>>();
        assert_eq!(fields(&text, "ELEMENT_SET_NO"), want(set));
        assert_eq!(fields(&text, "REV_AT_EPOCH"), want(rev));
    }
}

#[test]
fn element_set_no_and_rev_at_epoch_refuse_what_is_not_an_unsigned_integer_as_norad_cat_id() {
    // Table 4-3 gives no unit; a minus sign, a fraction, text, an empty value and 2^32 are `Kvn` at the line, as for NORAD_CAT_ID.
    for key in ["ELEMENT_SET_NO", "REV_AT_EPOCH"] {
        for value in ["-5", "12.5", "abc", "", "4294967296", "925 [km]", "925 [rev]"] {
            let err = refusal(&edit(G7, key, &format!("{key} = {value}")));
            assert!(
                err.starts_with(&format!("Kvn {{ line: {},", line_of(G7, key))),
                "{key} {value}: {err}"
            );
        }
    }
}

#[test]
fn a_repeated_element_set_no_or_rev_at_epoch_is_refused_at_its_second_occurrence() {
    for key in ["ELEMENT_SET_NO", "REV_AT_EPOCH"] {
        let err = refusal(&edit(G7, "ECCENTRICITY", &format!("{key} = 5")));
        assert!(err.starts_with(&format!("Kvn {{ line: {},", line_of(G7, key))), "{key}: {err}");
    }
}

#[test]
fn an_sgp4_xp_file_with_bterm_is_a_theory_refusal_not_kvn() {
    let xp = edit(G7, "MEAN_ELEMENT_THEORY", "MEAN_ELEMENT_THEORY = SGP4-XP");
    assert_eq!(refusal(&edit(&xp, "BSTAR", "BTERM = 0.02")), "Theory(\"SGP4-XP\")");
}

#[test]
fn write_refuses_non_finite_values_in_every_field() {
    for (i, bad) in
        (0..9).flat_map(|i| [f64::NAN, f64::INFINITY, f64::NEG_INFINITY].map(|b| (i, b)))
    {
        let mut v = GOES;
        v[i] = bad;
        let m = Omm { header: header(), elements: elements(goes().elements.epoch, 23581, v) };
        assert!(matches!(write_omm(Vec::new(), &m), Err(CcsdsError::NonFinite)), "{i} {bad}");
    }
}

#[test]
fn elements_of_vallado_00005_read_as_the_tle_fields() {
    // Line 1 and 2 of 00005 in Vallado's SGP4-VER.TLE (ADR 0042, dataset `sgp4_ver_tle`):
    //   1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753
    //   2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667
    // `sgp4` is not a dependency of apsis-io, so `Elements::from_tle` is out of reach: the expectation is the TLE's
    // fields. Day 179.78495062 of 2000 is 27 June 18:50:19.733568 (0.78495062 d = 67 819.733568 s); "28098-4" is
    // 0.28098e-4. Open: 502.0-B-3 4.2.4.7 note 2 doubles n-dot and sextuples n-ddot for an OMM; as CelesTrak's OMM
    // (ADR 0042: bit-identical) none is applied: the file's value is the TLE field.
    let text = "CCSDS_OMM_VERS = 3.0\nCREATION_DATE = 2000-06-28T00:00:00\nORIGINATOR = TEST\n\
        OBJECT_NAME = 00005\nOBJECT_ID = 1958-002B\nCENTER_NAME = EARTH\nREF_FRAME = TEME\nTIME_SYSTEM = UTC\n\
        MEAN_ELEMENT_THEORY = SGP4\nEPOCH = 2000-06-27T18:50:19.733568\nMEAN_MOTION = 10.82419157\n\
        ECCENTRICITY = 0.1859667\nINCLINATION = 34.2682\nRA_OF_ASC_NODE = 348.7242\n\
        ARG_OF_PERICENTER = 331.7664\nMEAN_ANOMALY = 19.3264\nEPHEMERIS_TYPE = 0\nCLASSIFICATION_TYPE = U\n\
        NORAD_CAT_ID = 5\nELEMENT_SET_NO = 475\nREV_AT_EPOCH = 41366\nBSTAR = 0.000028098\n\
        MEAN_MOTION_DOT = 0.00000023\nMEAN_MOTION_DDOT = 0.0\n";
    let epoch = utc(2000, 6, 27, 18, 50, 19, 733_568_000);
    let v = [10.82419157, 0.1859667, 34.2682, 348.7242, 331.7664, 19.3264, 2.8098e-5, 2.3e-7, 0.0];
    let want = MeanElements {
        element_set_no: Some(475),
        rev_at_epoch: Some(41366),
        ..elements(epoch, 5, v)
    };
    assert_eq!(ok(text).elements, want);
}

#[test]
fn a_leading_plus_on_element_set_no_and_rev_at_epoch_reads_as_the_unsigned_value() {
    // 502.0-B-3 7.5.4: "Integer values shall consist of a sequence of decimal digits with an optional leading sign
    // ('+' or '-'). If the sign is omitted, '+' shall be assumed. Leading zeroes may be used."
    let text = edit(
        &edit(G7, "ELEMENT_SET_NO", "ELEMENT_SET_NO = +5"),
        "REV_AT_EPOCH",
        "REV_AT_EPOCH = +007",
    );
    let e = ok(&text).elements;
    assert_eq!((e.element_set_no, e.rev_at_epoch), (Some(5), Some(7)));
}
