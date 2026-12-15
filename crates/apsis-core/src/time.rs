//! Epochs and time scales.
//!
//! UTC exists only as text at the boundary; inside, every epoch is a [`TimeScale::ET`] epoch (ADR 0003).

use hifitime::leap_seconds::LatestLeapSeconds;
use hifitime::{Duration, Epoch, NAIF_EB, NAIF_K, NAIF_M0, NAIF_M1, TimeScale, TimeUnits};

/// Why a UTC string was refused.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum TimeError {
    /// Seconds field is 60; hifitime would read it as 59.
    #[error("leap-second label 60 is not accepted")]
    LeapSecond,
    /// Not `YYYY-MM-DDThh:mm:ss[.fraction]Z`.
    #[error("invalid UTC timestamp: {0}")]
    Invalid(String),
}

/// Parses `YYYY-MM-DDThh:mm:ss[.fraction]Z` (UTC) into an ET epoch.
pub fn parse_utc(text: &str) -> Result<Epoch, TimeError> {
    let invalid = || TimeError::Invalid(text.to_owned());
    let body = text.strip_suffix('Z').ok_or_else(invalid)?;
    let (date, time) = body.split_once('T').ok_or_else(invalid)?;
    let (whole, fraction) = time.split_once('.').unwrap_or((time, "0"));
    let fields: Vec<&str> = date.split('-').chain(whole.split(':')).collect();
    let all_digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    let widths = [4, 2, 2, 2, 2, 2];
    let well_formed = fields.len() == 6
        && fields.iter().zip(widths).all(|(f, n)| f.len() == n && all_digits(f))
        && all_digits(fraction)
        && fraction.len() <= 9;
    if !well_formed {
        return Err(invalid());
    }
    let n: Vec<u8> =
        fields[1..].iter().map(|f| f.parse().map_err(|_| invalid())).collect::<Result<_, _>>()?;
    if n[4] == 60 {
        return Err(TimeError::LeapSecond);
    }
    let year = fields[0].parse().map_err(|_| invalid())?;
    let nanos = format!("{fraction:0<9}").parse().map_err(|_| invalid())?;
    // The label read as a TAI calendar is UTC since J1900; before 1972 TAI - UTC is taken as 0, as hifitime does.
    Epoch::maybe_from_gregorian_tai(year, n[0], n[1], n[2], n[3], n[4], nanos)
        .map(|utc| utc + leap_offset(utc.to_tai_duration()).unwrap_or(Duration::ZERO))
        .map(|tai| tai.to_time_scale(TimeScale::ET))
        .map_err(|_| invalid())
}

/// TAI - UTC from hifitime's IERS leap second table at `t` since J1900, compared with the table's UTC
/// keys in exact nanoseconds. Not `Epoch::leap_seconds`: hifitime 4.3.2 compares f64 seconds there, which
/// round onto a key in the last 238 ns before it.
fn leap_offset(t: Duration) -> Option<Duration> {
    LatestLeapSeconds::default()
        .rev()
        .find(|l| l.announced_by_iers && t >= l.timestamp_tai_s.seconds())
        .map(|l| l.delta_at.seconds())
}

/// The UTC label of an epoch as a UTC-scale epoch, and whether the epoch is an inserted leap second
/// (the label is then that of the second before it).
fn utc_label(epoch: Epoch) -> (Epoch, bool) {
    // The table is keyed by UTC, so a lookup with the TAI value switches early; look up again at `tai - offset`.
    let tai = epoch.to_duration_in_time_scale(TimeScale::TAI);
    let (utc, leap) = match leap_offset(tai).and_then(|o| leap_offset(tai - o)) {
        // A UTC label that already crosses into an offset one second larger is the inserted second.
        Some(true_offset) => {
            let utc = tai - true_offset;
            (utc, leap_offset(utc) == Some(true_offset + 1.seconds()))
        }
        None => (epoch.to_duration_in_time_scale(TimeScale::UTC), false),
    };
    (Epoch::from_duration(if leap { utc - 1.seconds() } else { utc }, TimeScale::UTC), leap)
}

/// Formats an epoch as UTC `YYYY-MM-DDThh:mm:ss.nnnnnnnnnZ`; an inserted leap second prints as second 60.
///
/// Labels before 1972-01-01T00:00:00 UTC follow `hifitime`'s IERS-only table and are not true UTC (up to
/// about 9.9 s off; the last 10 s of 1971 repeat).
#[must_use]
pub fn format_utc(epoch: Epoch) -> String {
    let (label, leap) = utc_label(epoch);
    let (y, mo, d, h, mi, s, ns) = label.to_gregorian_utc();
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{:02}.{ns:09}Z", u8::from(leap) + s)
}

/// The UTC calendar day of an epoch: its Modified Julian Date number, its day of the year from 1, and
/// the seconds since its UTC midnight. An inserted leap second belongs to the day it ends, as second
/// 86400 and on (as [`format_utc`] labels it 60). Before 1972 as [`format_utc`].
#[must_use]
#[expect(clippy::cast_possible_truncation, reason = "MJD and day of year are small")]
pub fn utc_day(epoch: Epoch) -> (i64, i32, f64) {
    let (label, leap) = utc_label(epoch);
    let (y, mo, d, h, mi, s, ns) = label.to_gregorian_utc();
    let mjd = |month, day| {
        Epoch::from_gregorian_utc_at_midnight(y, month, day).to_mjd_utc_days().round() as i64
    };
    let today = mjd(mo, d);
    let seconds =
        f64::from(h) * 3600.0 + f64::from(mi) * 60.0 + f64::from(s) + f64::from(ns) * 1e-9;
    (today, (today - mjd(1, 1)) as i32 + 1, seconds + f64::from(u8::from(leap)))
}

/// dTT/dET at `et` s past J2000 ET: 1 minus the derivative of hifitime's ET - TT, within 3.5e-10 of 1 (ADR 0043).
#[must_use]
pub fn tt_rate(et: f64) -> f64 {
    let m = NAIF_M0 + NAIF_M1 * et;
    let (sin, cos) = m.sin_cos();
    1.0 - NAIF_K * NAIF_M1 * (m + NAIF_EB * sin).cos() * (1.0 + NAIF_EB * cos)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn et(days: i64) -> f64 {
        (parse_utc("2024-05-10T00:00:00Z").unwrap() + days.days()).to_et_duration().to_seconds()
    }

    #[test]
    fn integral_is_hifitime_tt_elapsed() {
        for t0 in [et(0), et(182)] {
            let f = |i: u32| tt_rate(t0 + 60.0 * f64::from(i)) - 1.0;
            let sum: f64 = (1..4320).map(|i| f(i) * if i % 2 == 1 { 4.0 } else { 2.0 }).sum();
            let integral = 259200.0 + (f(0) + sum + f(4320)) * 20.0;
            let a = Epoch::from_et_seconds(t0);
            let tt = (a + 3.days()).to_tt_duration() - a.to_tt_duration();
            approx::assert_abs_diff_eq!(integral, tt.to_seconds(), epsilon = 1e-9);
        }
    }

    #[test]
    fn rate_stays_within_bound_and_reaches_it() {
        let worst = (0..=365).map(|d| (tt_rate(et(d)) - 1.0).abs()).fold(0.0, f64::max);
        assert!(worst <= 3.5e-10 && worst > 3e-10);
    }

    #[test]
    fn rate_matches_central_difference_of_et_minus_tt() {
        let gap = |e: Epoch| e.to_et_duration() - e.to_tt_duration();
        for t in (0..4).map(|q| et(q * 91)) {
            let e = Epoch::from_et_seconds(t);
            let slope = (gap(e + 500.seconds()) - gap(e - 500.seconds())).to_seconds() / 1000.0;
            // hifitime rounds each ET - TT to 1 ns, so the slope is good to 2 ns / 1000 s.
            approx::assert_abs_diff_eq!(slope, 1.0 - tt_rate(t), epsilon = 2e-12);
        }
    }
}
