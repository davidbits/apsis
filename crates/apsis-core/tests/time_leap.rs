//! UTC labels within a second of a leap second against the IERS leap second table.
//!
//! TAI - UTC: 10 s from 1972-01-01, 11 s from 1972-07-01, 31 s from 1997-07-01, 35 s from 2012-07-01,
//! 37 s from 2017-01-01 (IERS `Leap_Second.dat`, Bulletin C 1-52; the same table as USNO `tai-utc.dat`).
//! A label's TAI instant is its calendar reading as if TAI, plus the table offset in force at that label.
//! Expectations are exact to 1 ns, the resolution of `Epoch`.

use approx::assert_abs_diff_eq;
use apsis_core::time::{format_utc, parse_utc, utc_day};
use hifitime::{Duration, Epoch, TimeScale, TimeUnits};
use proptest::prelude::*;

type Date = (i32, u8, u8);

/// A UTC midnight: the day before it, the day after, TAI - UTC either side, and each day's MJD and day of year.
struct Midnight {
    day: Date,
    next: Date,
    before: i64,
    after: i64,
    mjd: [i64; 2],
    doy: [i32; 2],
}

const fn m(day: Date, next: Date, before: i64, after: i64, mjd: i64, doy: [i32; 2]) -> Midnight {
    Midnight { day, next, before, after, mjd: [mjd, mjd + 1], doy }
}

const LEAPS: [Midnight; 4] = [
    m((1972, 6, 30), (1972, 7, 1), 10, 11, 41498, [182, 183]),
    m((1997, 6, 30), (1997, 7, 1), 30, 31, 50629, [181, 182]),
    m((2012, 6, 30), (2012, 7, 1), 34, 35, 56108, [182, 183]),
    m((2016, 12, 31), (2017, 1, 1), 36, 37, 57753, [366, 1]),
];
/// An ordinary midnight, no leap second: TAI - UTC is 37 s throughout.
const CONTROL: Midnight = m((2020, 3, 4), (2020, 3, 5), 37, 37, 58912, [64, 65]);

const FRACTIONS: [u32; 6] = [0, 1, 500_000_000, 999_999_762, 999_999_990, 999_999_999];

fn text((y, mo, d): Date, hms: &str, ns: u32) -> String {
    format!("{y:04}-{mo:02}-{d:02}T{hms}.{ns:09}Z")
}

fn tai(date: Date, (h, mi, s): (u8, u8, u8), ns: u32, offset: i64) -> Epoch {
    Epoch::from_gregorian_tai(date.0, date.1, date.2, h, mi, s, ns) + offset.seconds()
}

/// A UTC label with its TAI instant, the index of its UTC day (0 the leap day, 1 the next), its seconds
/// of that day, and whether it lies in the inserted second.
type Point = (String, Epoch, usize, f64, bool);

/// The instants 23:59:58, 23:59:59, [23:59:60 if inserted,] 00:00:00 with fraction `ns`.
fn points(c: &Midnight, ns: u32) -> Vec<Point> {
    let (d, n) = (c.day, c.next);
    // (label date, label h:m:s, TAI reading date, TAI reading h:m:s, TAI - UTC, day index, whole seconds of day)
    let mut rows = vec![
        (d, (23, 59, 58), d, (23, 59, 58), c.before, 0, 86398.0),
        (d, (23, 59, 59), d, (23, 59, 59), c.before, 0, 86399.0),
        (n, (0, 0, 0), n, (0, 0, 0), c.after, 1, 0.0),
    ];
    if c.after != c.before {
        rows.insert(2, (d, (23, 59, 60), n, (0, 0, 0), c.before, 0, 86400.0));
    }
    rows.into_iter()
        .map(|(date, (h, mi, s), reading, hms, offset, day, secs)| {
            let label = text(date, &format!("{h:02}:{mi:02}:{s:02}"), ns);
            (label, tai(reading, hms, ns, offset), day, secs + f64::from(ns) * 1e-9, s == 60)
        })
        .collect()
}

fn each_point(check: impl Fn(&Midnight, Point)) {
    for c in LEAPS.iter().chain([&CONTROL]) {
        FRACTIONS.iter().flat_map(|&ns| points(c, ns)).for_each(|p| check(c, p));
    }
}

#[test]
fn parse_gives_the_table_tai_instant() {
    each_point(|_, (label, expected, _, _, inserted)| {
        if !inserted {
            let error: Duration =
                parse_utc(&label).unwrap().to_time_scale(TimeScale::TAI) - expected;
            assert!(error.abs() <= 1.nanoseconds(), "{label}: {error}");
        }
    });
}

#[test]
fn format_labels_the_table_tai_instant() {
    each_point(|_, (label, instant, ..)| assert_eq!(format_utc(instant), label));
}

#[test]
fn utc_day_follows_the_label() {
    each_point(|c, (label, instant, day, seconds, _)| {
        let (m, d, s) = utc_day(instant);
        assert_eq!((m, d), (c.mjd[day], c.doy[day]), "{label}");
        assert_abs_diff_eq!(s, seconds, epsilon = 5e-10);
    });
}

proptest! {
    // Parse and format agree only to 1 ns (ET resolution), so a label may come back one ns off, and across
    // a second at .0 and .999999999. The instants must agree to 1 ns; the seconds field, where no carry
    // can occur. A whole-second error fails the first check.
    #[test]
    fn format_inverts_parse_outside_the_inserted_second(
        case in 0..=LEAPS.len(), after in any::<bool>(), k in 0u32..2_000_000_000,
    ) {
        let c = LEAPS.iter().chain([&CONTROL]).nth(case).unwrap();
        let (s, ns) = (k / 1_000_000_000, k % 1_000_000_000);
        let label = if after {
            text(c.next, &format!("00:00:{s:02}"), ns)
        } else {
            text(c.day, &format!("23:59:{}", 58 + s), ns)
        };
        let back = format_utc(parse_utc(&label).unwrap());
        let error = parse_utc(&back).unwrap() - parse_utc(&label).unwrap();
        prop_assert!(error.abs() <= 1.nanoseconds(), "{label} -> {back}");
        if (2..=999_999_998).contains(&ns) {
            prop_assert_eq!(&back[..19], &label[..19]);
        }
    }
}
