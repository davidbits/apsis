//! UTC boundary against SPICE `str2et` with `naif0012.tls` (CSPICE N0067, ADR 0003 prototype).

use approx::assert_abs_diff_eq;
use apsis_core::time::{TimeError, format_utc, parse_utc};
use hifitime::TimeScale;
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
