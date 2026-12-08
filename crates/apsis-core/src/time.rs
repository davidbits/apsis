//! Epochs and time scales.
//!
//! UTC exists only as text at the boundary; inside, every epoch is a [`TimeScale::ET`] epoch (ADR 0003).

use hifitime::{Epoch, TimeScale};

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

/// Formats an epoch as UTC `YYYY-MM-DDThh:mm:ss.nnnnnnnnnZ`.
#[must_use]
pub fn format_utc(epoch: Epoch) -> String {
    let (y, mo, d, h, mi, s, ns) = epoch.to_gregorian_utc();
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ns:09}Z")
}
