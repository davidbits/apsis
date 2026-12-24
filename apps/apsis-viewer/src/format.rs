//! Numbers as the interface shows them, and as a user types them.

use apsis_core::time;
use hifitime::{Epoch, Unit};

/// UTC to the nearest millisecond, `2025-06-01 12:50:00.000`.
#[must_use]
pub fn utc(epoch: Epoch) -> String {
    // The nine decimals are cut to three, so half a millisecond is added first.
    time::format_utc(epoch + 500 * Unit::Microsecond)[..23].replace('T', " ")
}

/// An epoch typed in the form of [`utc`], its fraction and its seconds optional.
#[must_use]
pub fn parse_utc(text: &str) -> Option<Epoch> {
    let text = text.trim().replace(' ', "T");
    ["Z", ":00Z"].iter().find_map(|end| time::parse_utc(&format!("{text}{end}")).ok())
}

/// Seconds as days, hours, minutes and seconds to the millisecond, `0d 00:50:00.000`.
#[must_use]
pub fn elapsed(seconds: f64) -> String {
    let millis = (seconds * 1e3).round();
    let of = |unit: f64, per: f64| (millis / unit).floor() % per;
    let (d, h, m) = (of(864e5, f64::INFINITY), of(36e5, 24.0), of(6e4, 60.0));
    format!("{d}d {h:02}:{m:02}:{:06.3}", millis % 6e4 / 1e3)
}

/// Seconds as a tick's label, no finer than its `step`: `6d 12:00`, `12:00:05`, `00:00:00.250`.
#[must_use]
pub fn clock(seconds: f64, step: f64) -> String {
    let text = elapsed(seconds);
    let text = text.strip_prefix("0d ").unwrap_or(&text);
    let end = text.len()
        - if step >= 60.0 {
            7
        } else if step >= 1.0 {
            4
        } else {
            0
        };
    text[..end].to_owned()
}

/// A length to four figures or the metre, m or km.
#[must_use]
pub fn distance(m: f64) -> String {
    if m < 1e4 { format!("{m:.0} m") } else { format!("{:.0} km", m / 1e3) }
}

/// A rate, `-1000x`.
#[must_use]
pub fn rate(rate: f64) -> String {
    format!("{rate}x")
}

/// A rate typed as [`rate`] shows it, the `x` optional; `None` for zero and what is not finite.
#[must_use]
pub fn parse_rate(text: &str) -> Option<f64> {
    let rate = text.trim().trim_end_matches('x').parse().ok()?;
    (f64::is_finite(rate) && rate != 0.0).then_some(rate)
}

/// A camera typed as its yaw and pitch, degrees, and its distance, km; as rad and m.
#[must_use]
pub fn parse_camera(text: &str) -> Option<[f64; 3]> {
    let numbers =
        text.split_whitespace().map(|word| word.parse().ok().filter(|x: &f64| x.is_finite()));
    let numbers: Vec<_> = numbers.collect::<Option<_>>()?;
    let [yaw, pitch, km] = numbers[..] else { return None };
    (km > 0.0).then_some([yaw.to_radians(), pitch.to_radians(), km * 1e3])
}

/// A length of one significant digit, m or km.
#[must_use]
pub fn length(m: f64) -> String {
    if m < 1e3 { format!("{m} m") } else { format!("{} km", m / 1e3) }
}

/// 1, 2, 5 and 10 times the power of ten at or below `x`, which is positive.
fn round_near(x: f64) -> [f64; 4] {
    let exponent = x.log10().floor();
    // A negative power is divided by, so that 0.2 is the number nearest to a fifth.
    let power = 10_f64.powf(exponent.abs());
    [1.0, 2.0, 5.0, 10.0].map(|n| if exponent < 0.0 { n / power } else { n * power })
}

/// The greatest of 1, 2 and 5 times a power of ten that is at most `limit`, which is positive.
#[must_use]
pub fn round_below(limit: f64) -> f64 {
    let [least, rest @ ..] = round_near(limit);
    rest.into_iter().rev().find(|x| *x <= limit).unwrap_or(least)
}

/// The least of 1, 2 and 5 times a power of ten that is at least `x`, which is positive.
#[must_use]
pub fn round_above(x: f64) -> f64 {
    round_near(x).into_iter().find(|n| *n >= x).unwrap_or(x)
}

/// The decimals that tell multiples of `step` apart, one of [`round_above`]'s.
#[must_use]
pub fn decimals(step: f64) -> usize {
    std::iter::successors(Some(step), |x| Some(x * 10.0))
        .take(15)
        .take_while(|x| *x < 1.0 - 1e-9)
        .count()
}

/// The least round spacing of time ticks, s, that is at least `least`: decimal below a second and in days, the
/// clock's between.
#[must_use]
pub fn tick(least: f64) -> f64 {
    const DAY: f64 = 86400.0;
    const CLOCK: [f64; 16] = [
        1.0, 2.0, 5.0, 10.0, 30.0, 60.0, 120.0, 300.0, 600.0, 1800.0, 3600.0, 7200.0, 10800.0,
        21600.0, 43200.0, DAY,
    ];
    if least < 1.0 {
        return round_above(least);
    }
    CLOCK.into_iter().find(|step| *step >= least).unwrap_or_else(|| DAY * round_above(least / DAY))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn utc_is_the_nearest_millisecond_and_reads_back() {
        let at = time::parse_utc("2025-06-01T12:50:00Z").expect("valid");
        for off in [-400_000, 0, 23_796, 400_000] {
            assert_eq!(utc(at + off * Unit::Nanosecond), "2025-06-01 12:50:00.000");
        }
        assert_eq!(utc(at + 600 * Unit::Microsecond), "2025-06-01 12:50:00.001");
        assert_eq!(parse_utc(" 2025-06-01 12:50:00.000"), Some(at));
        assert_eq!(parse_utc("2025-06-01 12:50:00"), Some(at));
        assert_eq!(parse_utc("2025-06-01 12:50"), Some(at));
        assert_eq!(parse_utc("noon"), None);
    }

    #[test]
    fn elapsed_carries_into_minutes_hours_and_days() {
        for (seconds, shown) in [
            (0.0, "0d 00:00:00.000"),
            (3000.0, "0d 00:50:00.000"),
            (59.9996, "0d 00:01:00.000"),
            (90061.25, "1d 01:01:01.250"),
        ] {
            assert_eq!(elapsed(seconds), shown);
        }
    }

    #[test]
    fn a_ticks_label_is_as_fine_as_its_step() {
        for (seconds, step, shown) in [
            (561_600.0, 43200.0, "6d 12:00"),
            (43_200.0, 60.0, "12:00"),
            (65.0, 5.0, "00:01:05"),
            (0.25, 0.05, "00:00:00.250"),
        ] {
            assert_eq!(clock(seconds, step), shown);
        }
    }

    #[test]
    fn a_rate_reads_back_and_refuses_what_is_none() {
        for (value, shown) in [(0.1, "0.1x"), (-1000.0, "-1000x"), (1e7, "10000000x")] {
            assert_eq!((rate(value).as_str(), parse_rate(shown)), (shown, Some(value)));
        }
        assert_eq!(parse_rate("20"), Some(20.0));
        for none in ["", "x", "fast", "0", "nan", "inf"] {
            assert_eq!(parse_rate(none), None, "{none}");
        }
    }

    #[test]
    fn a_camera_is_two_angles_and_a_distance() {
        assert_eq!(parse_camera(" 180 -90 2 "), Some([PI, -PI / 2.0, 2e3]));
        for none in ["", "1 2", "1 2 0", "1 2 -3", "1 2 nan", "1 2 3 4", "a b c"] {
            assert_eq!(parse_camera(none), None, "{none}");
        }
    }

    #[test]
    fn round_numbers_stay_below_a_limit_and_ticks_above_it() {
        for (limit, round) in [(1.0, 1.0), (4.99, 2.0), (999.0, 500.0), (0.3, 0.2)] {
            assert_eq!(round_below(limit), round);
        }
        for (least, step) in
            [(0.03, 0.05), (0.7, 1.0), (3.0, 5.0), (5400.0, 7200.0), (3e5, 5.0 * 86400.0)]
        {
            assert_eq!(tick(least), step);
        }
        for (step, places) in [(500.0, 0), (1.0, 0), (0.5, 1), (0.002, 3)] {
            assert_eq!((round_above(step * 0.99), decimals(step)), (step, places));
        }
        assert_eq!((length(200.0), length(5e6)), ("200 m".into(), "5000 km".into()));
    }
}
