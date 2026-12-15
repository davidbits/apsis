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

/// Label, TAI instant, MJD, day of year and seconds of day (excluding the fraction) around a midnight.
type Point = (String, Epoch, i64, i32, f64);

/// The instants 23:59:58, 23:59:59, [23:59:60 if inserted,] 00:00:00 with fraction `ns`.
fn points(c: &Midnight, ns: u32) -> Vec<Point> {
    let (d, n) = (c.day, c.next);
    let frac = f64::from(ns) * 1e-9;
    let mut out = vec![
        (
            text(d, "23:59:58", ns),
            tai(d, (23, 59, 58), ns, c.before),
            c.mjd[0],
            c.doy[0],
            86398.0 + frac,
        ),
        (
            text(d, "23:59:59", ns),
            tai(d, (23, 59, 59), ns, c.before),
            c.mjd[0],
            c.doy[0],
            86399.0 + frac,
        ),
        (text(n, "00:00:00", ns), tai(n, (0, 0, 0), ns, c.after), c.mjd[1], c.doy[1], frac),
    ];
    if c.after != c.before {
        out.insert(
            2,
            (
                text(d, "23:59:60", ns),
                tai(n, (0, 0, 0), ns, c.before),
                c.mjd[0],
                c.doy[0],
                86400.0 + frac,
            ),
        );
    }
    out
}

fn each_point(check: impl Fn(&Midnight, Point)) {
    for c in LEAPS.iter().chain([&CONTROL]) {
        FRACTIONS.iter().flat_map(|&ns| points(c, ns)).for_each(|p| check(c, p));
    }
}

#[test]
fn parse_gives_the_table_tai_instant() {
    each_point(|_, (label, expected, ..)| {
        if !label.contains(":60.") {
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
    each_point(|_, (label, instant, mjd, doy, seconds)| {
        let (m, d, s) = utc_day(instant);
        assert_eq!((m, d), (mjd, doy), "{label}");
        assert_abs_diff_eq!(s, seconds, epsilon = 5e-10);
    });
}

proptest! {
    #[test]
    fn format_inverts_parse_outside_the_inserted_second(
        case in 0..=LEAPS.len(), after in any::<bool>(), k in 0u32..2_000_000_000,
    ) {
        let c = LEAPS.iter().chain([&CONTROL]).nth(case).unwrap();
        let (s, ns) = (k / 1_000_000_000, k % 1_000_000_000);
        let label = if after { text(c.next, &format!("00:00:{s:02}"), ns) } else { text(c.day, &format!("23:59:{}", 58 + s), ns) };
        prop_assert_eq!(format_utc(parse_utc(&label).unwrap()), label);
    }
}
