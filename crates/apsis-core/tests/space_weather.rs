//! Space-weather reader (ADR 0029): the pinned `CelesTrak` `SW-All.txt` against Orekit's `CssiSpaceWeatherData` (data
//! from `data/space_weather_reference.py`), `read_cssi` on texts built here, and `time::utc_day`. Tests that need the
//! pinned file are ignored without the dataset.

use approx::assert_abs_diff_eq;
use apsis_core::space_weather::{Drivers, SpaceWeather, SpaceWeatherError};
use apsis_core::time::{format_utc, parse_utc, utc_day};
use hifitime::{Epoch, TimeScale, TimeUnits};
use proptest::prelude::*;
use std::{env, fs::File, io::BufReader};

const DRIVERS: &str = include_str!("data/space_weather_drivers.csv");
/// Seconds: the fixture's ET is Orekit's TDB, hifitime's ET series differs from it by 1.25 us at most (measured at
/// the fixture's midnights and 3-hour boundaries); 5 us leaves a margin and is far below any label error.
const ET_TOL: f64 = 5e-6;
/// A UTC-midnight epoch converted through ET is good to a few ns; a wrong span is off by whole slots (3 h) at least.
const SPAN_TOL_S: f64 = 1e-6;
/// Header lines `text` writes before `BEGIN OBSERVED`.
const HEADER_LINES: usize = 3;

fn pinned() -> SpaceWeather {
    let path =
        env::var("APSIS_DATASET_SPACE_WEATHER").expect("dataset unset: run through the gate");
    SpaceWeather::read_cssi(BufReader::new(File::open(path).expect("opens")))
        .expect("pinned file reads")
}

/// `YYYY-MM-DDThh:mm:ss` UTC as an epoch; second 60 is the inserted second, 1 s after second 59.
fn utc(text: &str) -> Epoch {
    match text.strip_suffix(":60") {
        Some(head) => parse_utc(&format!("{head}:59Z")).expect("UTC label") + 1.seconds(),
        None => parse_utc(&format!("{text}Z")).expect("UTC label"),
    }
}

fn seconds_between(a: Epoch, b: Epoch) -> f64 {
    (a - b).to_seconds()
}

/// `(UTC label, ET s, drivers, source)` of each fixture row.
fn fixture() -> Vec<(String, f64, Drivers, String)> {
    let row = |line: &str| {
        let f: Vec<&str> = line.split(',').collect();
        let v: Vec<f64> = f[1..11].iter().map(|x| x.parse().expect("number")).collect();
        let drivers =
            Drivers { f107: v[1], f107_average: v[2], ap: v[3..10].try_into().expect("seven ap") };
        (f[0].to_owned(), v[0], drivers, f[11].to_owned())
    };
    DRIVERS.lines().filter(|l| !l.starts_with('#')).skip(1).map(row).collect()
}

#[test]
#[ignore = "dataset: space_weather"]
fn drivers_equal_every_orekit_row() {
    // Every value is a file number or the mean of eight integers: the sum of integers is exact and /8 is exact in
    // binary, so equality is exact whatever the summing order. Rows are built from their UTC label: the fixture's ET
    // is Orekit's TDB, 1.25 us from hifitime's, and a row at a slot boundary would land on the wrong side of it.
    let weather = pinned();
    let rows = fixture();
    assert_eq!(rows.len(), 58);
    assert_eq!(rows.iter().filter(|r| r.3 == "file").count(), 2);
    for (label, et, want, source) in rows {
        let epoch = utc(&label);
        assert_abs_diff_eq!(epoch.to_et_duration().to_seconds(), et, epsilon = ET_TOL);
        assert_eq!(weather.drivers(epoch), Some(want), "{label} ({source})");
    }
}

#[test]
#[ignore = "dataset: space_weather"]
fn span_is_the_adrs_first_and_last_usable_midnights() {
    let (start, end) = pinned().span();
    for (got, text) in [(start, "1957-11-10T00:00:00"), (end, "2026-10-26T00:00:00")] {
        assert_abs_diff_eq!(seconds_between(got, utc(text)), 0.0, epsilon = SPAN_TOL_S);
        assert_eq!(got.time_scale, TimeScale::ET, "{text}");
    }
    // Elapsed time: 25187 days (calendar difference of the two dates) of 86400 s, plus TAI - UTC at the end less
    // its value at the start. That is 37 s (IERS Bulletin C 52, in force since 2017-01-01) minus 0 s, which is
    // hifitime's value before 1972 (see `format_utc`): the 1972 step of 10 s and the 27 leap seconds since.
    // ET differs from TAI by 1.7 ms at most at each end (the periodic term), so 5 ms; a span in UTC scale loses
    // the 37 s.
    assert_abs_diff_eq!((end - start).to_seconds(), 25187.0 * 86400.0 + 37.0, epsilon = 5e-3);
}

#[test]
#[ignore = "dataset: space_weather"]
fn drivers_exist_from_the_span_start_to_the_second_before_its_end() {
    let weather = pinned();
    let (start, end) = weather.span();
    for (epoch, some) in
        [(start - 1.seconds(), false), (start, true), (end - 1.seconds(), true), (end, false)]
    {
        assert_eq!(weather.drivers(epoch).is_some(), some, "{}", format_utc(epoch));
    }
}

#[test]
#[ignore = "dataset: space_weather"]
fn drivers_are_constant_in_a_three_hour_slot_and_step_at_its_boundary() {
    // Slots 1 to 6 of 2015-06-10, a day with no leap second. Neighbouring slots differ in the ap history shifted by one.
    let weather = pinned();
    // Boundaries are built from their labels: ET sums of hours land a few ns either side of them.
    let at = |hour: i32| utc(&format!("2015-06-10T{hour:02}:00:00"));
    for hour in (3..21).step_by(3) {
        let (first, next) = (at(hour), at(hour + 3));
        let slot = weather.drivers(first).expect("in span");
        for inside in [first + 1.hours(), next - 1.seconds()] {
            assert_eq!(weather.drivers(inside), Some(slot), "{}", format_utc(inside));
        }
        assert_ne!(weather.drivers(next), Some(slot), "{}", format_utc(next));
    }
}

/// The row of day `i` of a test file: the 33 fields of the pinned file's lines (FORMAT(I4,I3,I3,I5,I3,8I3,I4,8I4,
/// I4,F4.1,I2,I4,F6.1,I2,5F6.1)). The eight 3-hour ap are the day's slots `8i..8i+8` counted from the first day, the
/// daily Ap is `7i + 1`, F10.7 observed `100 + i`, its centred mean `200 + i`; the other columns hold other numbers.
fn row(i: i64) -> Vec<String> {
    let day = Epoch::from_gregorian_utc_at_midnight(2001, 1, 1) + i.days();
    let (year, month, d, ..) = day.to_gregorian_utc();
    let [bsrn, count, kp, sum, c9, isn, q] = [1700, 19, 30, 240, 5, 80, 0].map(|n| n.to_string());
    let mut f = vec![year.to_string(), month.to_string(), d.to_string(), bsrn, count];
    f.extend(std::iter::repeat_n(kp, 8));
    f.push(sum);
    f.extend((0..8).map(|k| (8 * i + k).to_string()));
    f.extend([(7 * i + 1).to_string(), "1.1".into(), c9, isn]);
    f.extend([format!("{}.0", 500 + i), q, format!("{}.0", 600 + i), format!("{}.0", 700 + i)]);
    f.extend([100 + i, 200 + i, 300 + i].map(|x| format!("{x}.0")));
    assert_eq!(f.len(), 33);
    f
}

/// A file of the days `rows` between the markers, then predicted rows in the pinned file's layout.
fn text(rows: &[Vec<String>]) -> String {
    let body: Vec<String> = rows.iter().map(|f| f.join(" ")).collect();
    let predicted = row(100).join(" ");
    format!(
        "DATATYPE CssiSpaceWeather\nVERSION 1.2\nNUM_OBSERVED_POINTS {}\nBEGIN OBSERVED\n{}\nEND OBSERVED\n\n\
         BEGIN DAILY_PREDICTED\n{predicted}\nEND DAILY_PREDICTED\n",
        rows.len(),
        body.join("\n")
    )
}

fn days(n: i64) -> Vec<Vec<String>> {
    (0..n).map(row).collect()
}

fn read(text: &str) -> Result<SpaceWeather, SpaceWeatherError> {
    SpaceWeather::read_cssi(text.as_bytes())
}

/// Midnight UTC of day `n` of the test file, counted from 2001-01-01 (no leap second in 2001 or 2002), as ET.
fn day(n: i64) -> Epoch {
    (Epoch::from_gregorian_utc_at_midnight(2001, 1, 1) + n.days()).to_time_scale(TimeScale::ET)
}

#[test]
fn read_cssi_reads_n_days_into_the_columns_of_the_adr() {
    // Margins of 1 s keep the checks off the ns of the epoch conversion.
    // Day 50, slot 2 (06:00 to 09:00), probed at 07:00: an ET sum from midnight is microseconds off the UTC time of day.
    // Slot j of the history is j: the epoch's slot is 402, then 401, 400, 399; the means are of 391..=398 (12-33 h
    // before) and 383..=390 (36-57 h before). F10.7 is day 49's, the mean day 50's.
    let weather = read(&text(&days(100))).unwrap();
    let want = Drivers {
        f107: 149.0,
        f107_average: 250.0,
        ap: [351.0, 402.0, 401.0, 400.0, 399.0, 394.5, 386.5],
    };
    assert_eq!(weather.drivers(day(50) + 7.hours()), Some(want));
    // 100 rows: usable days 40..60, the 60th excluded.
    let (start, end) = weather.span();
    for (got, n) in [(start, 40), (end, 60)] {
        assert_abs_diff_eq!(seconds_between(got, day(n)), 0.0, epsilon = SPAN_TOL_S);
    }
    for (epoch, some) in [
        (day(40) - 1.seconds(), false),
        (day(40) + 1.seconds(), true),
        (day(60) - 1.seconds(), true),
        (day(60) + 1.seconds(), false),
    ] {
        assert_eq!(weather.drivers(epoch).is_some(), some, "{}", format_utc(epoch));
    }
}

#[test]
fn read_cssi_ignores_the_predicted_rows() {
    // The predicted row is a well-formed day 100, the day after the last observed: read as observed it would end
    // the span a day later.
    let full = text(&days(100));
    let observed = full.split("\nBEGIN DAILY_PREDICTED").next().expect("split");
    assert_eq!(read(&full).unwrap().span(), read(observed).unwrap().span());
}

#[test]
fn read_cssi_refuses_a_missing_marker_naming_it() {
    for marker in ["BEGIN OBSERVED", "END OBSERVED"] {
        match read(&text(&days(100)).replace(marker, "")) {
            Err(SpaceWeatherError::Header(name)) => assert!(name.contains(marker), "{name}"),
            other => panic!("{marker}: {other:?}"),
        }
    }
}

#[test]
fn read_cssi_refuses_a_bad_row_with_its_line() {
    let line = HEADER_LINES + 1 + 5 + 1; // 1-based line of day 5: after the header, BEGIN OBSERVED and days 0 to 4
    let field = |col: usize, value: &str| {
        let mut rows = days(100);
        rows[5][col] = value.to_owned();
        text(&rows)
    };
    let missing = {
        let mut rows = days(100);
        rows[5].remove(31);
        text(&rows)
    };
    let mut gap = days(100);
    gap.remove(5);
    let mut repeat = days(100);
    repeat[5] = repeat[4].clone();
    let mut cases = vec![
        ("field missing", missing, line),
        ("day skipped", text(&gap), line),
        ("day repeated", text(&repeat), line),
    ];
    for col in [2, 14, 22, 30, 31] {
        cases.push(("not a number", field(col, "x"), line));
    }
    for (what, text, want) in cases {
        match read(&text) {
            Err(SpaceWeatherError::Record(got)) => assert_eq!(got, want, "{what}"),
            other => panic!("{what}: {other:?}"),
        }
    }
}

#[test]
fn read_cssi_of_80_days_or_fewer_has_an_empty_span_and_no_drivers() {
    // The span is first + 40 days to last - 39 days whatever the length: start == end at 80 rows, start after end below.
    for n in [80, 79, 10] {
        let weather = read(&text(&days(n))).unwrap();
        let (start, end) = weather.span();
        assert_abs_diff_eq!(seconds_between(start, day(40)), 0.0, epsilon = SPAN_TOL_S);
        assert_abs_diff_eq!(seconds_between(end, day(n - 40)), 0.0, epsilon = SPAN_TOL_S);
        for hour in (0_i64..120 * 24).step_by(5) {
            let epoch = day(-10) + hour.hours();
            assert!(weather.drivers(epoch).is_none(), "{n} days: {}", format_utc(epoch));
        }
    }
}

/// `(UTC label, MJD, day of year, seconds)`; the leap second is second 86400.
const DAYS: [(&str, i64, i32, f64); 6] = [
    ("2000-01-01T12:00:00", 51544, 1, 43200.0),
    ("2020-12-31T12:00:00", 59214, 366, 43200.0),
    ("2016-12-31T23:59:59", 57753, 366, 86399.0),
    ("2016-12-31T23:59:60", 57753, 366, 86400.0),
    ("2017-01-01T00:00:00", 57754, 1, 0.0),
    ("2025-03-14T12:00:00", 60748, 73, 43200.0),
];

#[test]
fn utc_day_matches_known_mjd_and_day_of_year() {
    // MJD of 2000-01-01 is 51544 and of 2017-01-01 57754 (IAU/USNO tables); the leap second belongs to 2016-12-31.
    // Error: a few ns in the ET round trip; 1e-6 s is far below the whole seconds a wrong day or leap rule gives.
    for (label, mjd, doy, seconds) in DAYS {
        let (m, d, s) = utc_day(utc(label));
        assert_eq!((m, d), (mjd, doy), "{label}");
        assert_abs_diff_eq!(s, seconds, epsilon = 1e-6);
    }
}

#[test]
fn utc_day_a_microsecond_before_midnight_is_still_that_day() {
    let (m, d, s) = utc_day(parse_utc("2025-03-14T23:59:59.999999Z").unwrap());
    assert_eq!((m, d), (60748, 73));
    assert_abs_diff_eq!(s, 86399.999999, epsilon = 1e-7);
}

#[test]
fn utc_day_half_a_second_into_the_leap_second_is_second_86400_point_5() {
    let (m, d, s) = utc_day(utc("2016-12-31T23:59:60") + 0.5.seconds());
    assert_eq!((m, d), (57753, 366));
    assert_abs_diff_eq!(s, 86400.5, epsilon = 1e-6);
}

/// `utc_day` of `epoch` against the date and time of day of its `format_utc` label.
fn day_agrees_with_label(epoch: Epoch) -> Result<(), TestCaseError> {
    let label = format_utc(epoch);
    let mjd = |date: &str| {
        parse_utc(&format!("{date}T00:00:00Z")).expect("date").to_mjd_utc_days().round()
    };
    let want_mjd = mjd(&label[..10]);
    let want_doy = want_mjd - mjd(&format!("{}-01-01", &label[..4])) + 1.0;
    let part = |a: usize, b: usize| label[a..b].parse::<f64>().expect("number");
    let seconds = part(11, 13) * 3600.0 + part(14, 16) * 60.0 + part(17, 19) + part(20, 29) * 1e-9;
    let (m, d, s) = utc_day(epoch);
    prop_assert!(
        (m as f64 - want_mjd).abs() < 0.5 && (f64::from(d) - want_doy).abs() < 0.5,
        "{label}: {m} {d}"
    );
    prop_assert!((s - seconds).abs() < 1e-6, "{label}: {s}");
    Ok(())
}

proptest! {
    #[test]
    fn utc_day_reproduces_the_label_anywhere_since_1972(secs in 0_i64..4_100_000_000, ns in 0_i64..1_000_000_000) {
        day_agrees_with_label(parse_utc("1972-01-01T00:00:00Z").unwrap() + secs.seconds() + ns.nanoseconds())?;
    }

    #[test]
    fn utc_day_reproduces_the_label_across_the_2016_leap_second(ms in -3000_i64..5000) {
        day_agrees_with_label(utc("2016-12-31T23:59:59") + ms.milliseconds())?;
    }
}
