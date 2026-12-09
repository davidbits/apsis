//! Observed solar and geomagnetic activity from a CSSI space-weather file (ADR 0029).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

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

/// The observed rows of a CSSI space-weather file (CelesTrak `SW-All.txt`), one per UTC day.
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

impl SpaceWeather {
    /// Reads the rows between `BEGIN OBSERVED` and `END OBSERVED`; predicted rows are not read.
    ///
    /// # Errors
    /// [`SpaceWeatherError`]: unreadable text, a missing marker, or a row that is malformed or out of
    /// sequence.
    pub fn read_cssi(text: impl BufRead) -> Result<Self, SpaceWeatherError> {
        unimplemented!()
    }

    /// The epochs with drivers, `start..end`: the UTC midnights 40 days after the first row and 39
    /// days before the last, so that every centred mean used is of observed days only.
    #[must_use]
    pub fn span(&self) -> (Epoch, Epoch) {
        unimplemented!()
    }

    /// The drivers at `epoch`, stepping at UTC midnight and every 3 h; `None` outside [`Self::span`].
    #[must_use]
    pub fn drivers(&self, epoch: Epoch) -> Option<Drivers> {
        unimplemented!()
    }
}
