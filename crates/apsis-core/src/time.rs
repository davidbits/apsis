//! Epochs and time scales.
//!
//! UTC exists only as text at the boundary; inside, every epoch is a [`TimeScale::ET`] epoch (ADR 0003).

use hifitime::{Duration, Epoch, TimeScale, TimeUnits};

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
    Epoch::maybe_from_gregorian_utc(year, n[0], n[1], n[2], n[3], n[4], nanos)
        .map(|e| e.to_time_scale(TimeScale::ET))
        .map_err(|_| invalid())
}

/// The UTC label of an epoch as a UTC-scale epoch, and whether the epoch is an inserted leap second
/// (the label is then that of the second before it).
fn utc_label(epoch: Epoch) -> (Epoch, bool) {
    let offset = |t: Duration| {
        Epoch::from_duration(t, TimeScale::TAI).leap_seconds(true).map(Duration::from_seconds)
    };
    // hifitime 4.3.2 looks its UTC-keyed leap table up with the TAI value, so TAI to UTC
    // switches early; look up again at `tai - offset`.
    let tai = epoch.to_duration_in_time_scale(TimeScale::TAI);
    let (utc, leap) = match offset(tai).and_then(|o| offset(tai - o)) {
        // A UTC label that already crosses into an offset one second larger is the inserted second.
        Some(true_offset) => {
            let utc = tai - true_offset;
            (utc, offset(utc) == Some(true_offset + 1.seconds()))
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
