//! Observed solar and geomagnetic activity from a CSSI space-weather file (ADR 0029).
#![expect(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    reason = "day counts and slots are small and non-negative"
)]

use crate::time::utc_day;
use hifitime::Epoch;
use std::io::BufRead;

/// Why a space-weather file cannot be read.
#[derive(Debug, thiserror::Error)]
pub enum SpaceWeatherError {
    /// The text could not be read.
    #[error("space-weather file")]
    Io(#[from] std::io::Error),
    /// A marker line is missing: the one named.
    #[error("space-weather file has no {0}")]
    Header(&'static str),
    /// The observed row on this line, from 1, has not 33 fields that parse, or is not the day after
    /// the row before it.
    #[error("space-weather file line {0}")]
    Record(usize),
}

/// What NRLMSISE-00 takes from the record at one epoch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drivers {
    /// Observed F10.7 of the previous UTC day, sfu.
    pub f107: f64,
    /// Observed 81-day mean of F10.7 centred on the UTC day, sfu.
    pub f107_average: f64,
    /// The ap history: the day's Ap; the 3-hour ap of the epoch; those 3, 6 and 9 h before; the mean of
    /// the eight 3-hour ap from 12 to 33 h before; the mean of the eight from 36 to 57 h before.
    pub ap: [f64; 7],
}

/// The observed rows of a CSSI space-weather file (`CelesTrak`'s `SW-All.txt`), one per UTC day.
#[derive(Debug)]
pub struct SpaceWeather {
    /// Modified Julian Date (UTC) of `days[0]`.
    first_day: i64,
    days: Vec<Day>,
}

/// One observed day: the eight 3-hour ap, the daily Ap, the observed F10.7 and its centred 81-day mean.
#[derive(Debug)]
struct Day {
    ap: [f64; 8],
    ap_average: f64,
    f107: f64,
    f107_centred: f64,
}

/// Days at the start, and one more than at the end, whose centred 81-day mean is not wholly observed.
const MARGIN: usize = 40;

impl SpaceWeather {
    /// Reads the rows between `BEGIN OBSERVED` and `END OBSERVED`; predicted rows are not read.
    ///
    /// # Errors
    /// [`SpaceWeatherError`]: unreadable text, a missing marker, or a row that is malformed or out of
    /// sequence.
    pub fn read_cssi(text: impl BufRead) -> Result<Self, SpaceWeatherError> {
        let lines = text.lines().collect::<Result<Vec<_>, _>>()?;
        let marker = |name, from| {
            let at = lines[from..].iter().position(|l| l.trim() == name);
            at.map(|i| i + from).ok_or(SpaceWeatherError::Header(name))
        };
        let begin = marker("BEGIN OBSERVED", 0)?;
        let end = marker("END OBSERVED", begin)?;
        let mut first_day = 0;
        let mut days: Vec<Day> = Vec::new();
        for (number, line) in (begin + 2..).zip(&lines[begin + 1..end]) {
            let bad = || SpaceWeatherError::Record(number);
            let f: Vec<&str> = line.split_whitespace().collect();
            if f.len() != 33 {
                return Err(bad());
            }
            let value = |i: usize| f[i].parse::<f64>().map_err(|_| bad());
            let [year, month, day] = [0, 1, 2].map(|i| f[i].parse::<i64>().map_err(|_| bad()));
            let midnight = Epoch::maybe_from_gregorian_utc(
                i32::try_from(year?).map_err(|_| bad())?,
                u8::try_from(month?).map_err(|_| bad())?,
                u8::try_from(day?).map_err(|_| bad())?,
                0,
                0,
                0,
                0,
            )
            .map_err(|_| bad())?;
            let mjd = utc_day(midnight).0;
            if days.is_empty() {
                first_day = mjd;
            } else if mjd != first_day + days.len() as i64 {
                return Err(bad());
            }
            let mut ap = [0.0; 8];
            for (k, a) in ap.iter_mut().enumerate() {
                *a = value(14 + k)?;
            }
            days.push(Day {
                ap,
                ap_average: value(22)?,
                f107: value(30)?,
                f107_centred: value(31)?,
            });
        }
        Ok(Self { first_day, days })
    }

    /// The epochs with drivers, `start..end`: the UTC midnights 40 days after the first row and 39
    /// days before the last, so that every centred mean used is of observed days only.
    #[must_use]
    pub fn span(&self) -> (Epoch, Epoch) {
        let midnight = |day: i64| Epoch::from_mjd_utc((self.first_day + day) as f64);
        let (margin, rows) = (MARGIN as i64, self.days.len() as i64);
        (midnight(margin), midnight(rows - margin))
    }

    /// The drivers at `epoch`, stepping at UTC midnight and every 3 h; `None` outside [`Self::span`].
    #[must_use]
    pub fn drivers(&self, epoch: Epoch) -> Option<Drivers> {
        let (mjd, _, seconds) = utc_day(epoch);
        let day = usize::try_from(mjd - self.first_day).ok()?;
        if !(MARGIN..self.days.len().saturating_sub(MARGIN)).contains(&day) {
            return None;
        }
        // An inserted leap second is second 86400 of its day: still the day's last slot. An epoch built by
        // adding hours to a midnight in ET lands a few ns before its boundary: 1 us is taken as on it.
        let slot = 8 * day + (((seconds + 1e-6) / 10_800.0) as usize).min(7);
        let ap = |s: usize| self.days[s / 8].ap[s % 8];
        let mean = |back: usize| (0..8).map(|j| ap(slot - back - j)).sum::<f64>() / 8.0;
        Some(Drivers {
            f107: self.days[day - 1].f107,
            f107_average: self.days[day].f107_centred,
            ap: [
                self.days[day].ap_average,
                ap(slot),
                ap(slot - 1),
                ap(slot - 2),
                ap(slot - 3),
                mean(4),
                mean(12),
            ],
        })
    }
}
