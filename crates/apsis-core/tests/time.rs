//! UTC boundary against SPICE `str2et` with `naif0012.tls` (CSPICE N0067, ADR 0003 prototype).

use approx::assert_abs_diff_eq;
use apsis_core::time::{TimeError, format_utc, parse_utc};
use hifitime::{TimeScale, TimeUnits};
use proptest::prelude::*;

#[test]
fn utc_maps_to_spice_et_seconds() {
    for (text, et, tol) in [
        ("2000-01-01T12:00:00Z", 64.183_927_285, 1e-8),
        ("2016-12-31T23:59:59Z", 536_500_867.183_929_8, 1e-6),
        ("2017-01-01T00:00:00Z", 536_500_869.183_929_8, 1e-6),
    ] {
        let epoch = parse_utc(text).unwrap();
        assert_eq!(epoch.time_scale, TimeScale::ET);
        assert_abs_diff_eq!(epoch.to_et_seconds(), et, epsilon = tol);
    }
}

#[test]
fn leap_second_label_is_refused() {
    assert_eq!(parse_utc("2016-12-31T23:59:60Z"), Err(TimeError::LeapSecond));
}

#[test]
fn malformed_text_is_invalid() {
    for text in [
        "2000-01-01T12:00:00",
        "2000-01-01T12:00:00+01:00",
        "2000-01-01T12:00:00.Z",
        "2000-01-01 12:00:00Z",
        "2000-13-01T12:00:00Z",
        "+000-01-01T12:00:00Z",
        "2000-01-01T12:00Z",
        "2000-01-01-05T12:00:00Z",
        "2000-01-01T12:00:00.0123456789Z",
        "garbage",
        "",
    ] {
        assert!(matches!(parse_utc(text), Err(TimeError::Invalid(_))), "{text}");
    }
}

#[test]
fn format_writes_nine_fraction_digits() {
    let epoch = parse_utc("2000-01-01T12:00:00.5Z").unwrap();
    assert_eq!(format_utc(epoch), "2000-01-01T12:00:00.500000000Z");
}

// Positive leap seconds ending these days (TAI-UTC +1 s): IERS Bulletin C 52 (2016) and C 49 (2015);
// 1972-06-30 is the first, per the IERS/IETF leap-seconds.list.
// `base + dt` adds ET (TDB) seconds; the periodic TDB-TT term (about 1.657 ms amplitude) makes the ET
// rate differ from TAI by up to 3.35e-10, i.e. 0.84 ns over 2.5 s, plus truncation to whole
// nanoseconds. Instants built by arithmetic are so exact only to 1 ns (about 0.16 ns spare);
// whole-second labels are compared as text.
const LEAPS: [(&str, &str); 3] =
    [("2016-12-31", "2017-01-01"), ("2015-06-30", "2015-07-01"), ("1972-06-30", "1972-07-01")];

#[test]
fn format_reproduces_whole_second_labels_around_the_leap_second() {
    for (day, next) in LEAPS {
        for text in [
            format!("{day}T23:59:00.000000000Z"),
            format!("{day}T23:59:20.000000000Z"),
            format!("{day}T23:59:30.000000000Z"),
            format!("{day}T23:59:58.000000000Z"),
            format!("{day}T23:59:59.000000000Z"),
            format!("{next}T00:00:00.000000000Z"),
            format!("{next}T00:00:01.000000000Z"),
        ] {
            assert_eq!(format_utc(parse_utc(&text).unwrap()), text);
        }
    }
}

#[test]
fn format_labels_inside_the_leap_second() {
    for (day, next) in LEAPS {
        let base = parse_utc(&format!("{day}T23:59:59Z")).unwrap();
        for (dt, second, nanos) in [
            (1.25, format!("{day}T23:59:60"), 250_000_000),
            (1.5, format!("{day}T23:59:60"), 500_000_000),
            (2.5, format!("{next}T00:00:00"), 500_000_000),
        ] {
            let label = format_utc(base + dt.seconds());
            let fraction: u64 = label[20..29].parse().unwrap();
            assert_eq!(&label[..19], second, "{label}");
            assert!(fraction.abs_diff(nanos) <= 1, "{label}");
        }
        assert_eq!(parse_utc(&format!("{day}T23:59:60Z")), Err(TimeError::LeapSecond));
    }
}

#[test]
fn format_round_trips_around_the_leap_second() {
    for (day, _) in LEAPS {
        let base = parse_utc(&format!("{day}T23:59:59Z")).unwrap();
        for e in [base - 1.days(), base + 0.3.seconds(), base + 2.3.seconds(), base + 1.days()] {
            let back = parse_utc(&format_utc(e)).unwrap();
            assert!((back - e).abs() <= 1.nanoseconds(), "{day}: {e}");
        }
    }
}

// Before 1972-01-01 labels follow hifitime's IERS-only table, not rubber-second UTC (0.108 s off).
#[test]
fn format_before_the_1972_step_follows_hifitime() {
    let start = parse_utc("1972-01-01T00:00:00Z").unwrap();
    for (k, second) in [(0.5, 59), (4.5, 55), (9.5, 50)] {
        let label = format_utc(start - k.seconds());
        let fraction: u64 = label[20..29].parse().unwrap();
        assert_eq!(&label[..17], "1971-12-31T23:59:", "{label}");
        assert_eq!(label[17..19].parse::<u32>().unwrap(), second, "{label}");
        // 5 ns: the ET-TAI rate difference, 3.35e-10 x 9.5 s = 3.19 ns (3 ns seen); the pre-1972
        // offset is a whole 10 s, so truncation cannot cause it.
        assert!(fraction.abs_diff(500_000_000) <= 5, "{label}");
    }
    for text in ["1972-01-01T00:00:00.000000000Z", "1972-01-01T00:00:01.000000000Z"] {
        assert_eq!(format_utc(parse_utc(text).unwrap()), text);
    }
}

#[test]
fn format_is_plain_away_from_leap_seconds() {
    let epoch = parse_utc("2025-03-14T01:02:03.123456789Z").unwrap();
    assert_eq!(format_utc(epoch), "2025-03-14T01:02:03.123456789Z");
}

proptest! {
    #[test]
    fn format_then_parse_round_trips(
        y in 1972..2100, mo in 1..=12, d in 1..=28, h in 0..24, mi in 0..60, s in 0..60, ms in 0..1000,
    ) {
        let text = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ms:03}Z");
        let epoch = parse_utc(&text).unwrap();
        let back = parse_utc(&format_utc(epoch)).unwrap();
        prop_assert!((back - epoch).to_seconds().abs() < 1e-9);
    }
}
