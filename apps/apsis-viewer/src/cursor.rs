//! The epoch on show and its rate (ADR 0057).

use std::time::Duration;

use hifitime::{Epoch, Unit};

/// The epoch on show, moved over a finished prediction without pacing the engine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cursor {
    /// The epoch on show, in any time scale.
    pub at: Epoch,
    /// Simulated seconds per wall second: zero is paused, negative runs backwards.
    pub rate: f64,
}

impl Cursor {
    /// Moves by `rate` times `wall`, stopping at the ends of `span` (first, last; in that order).
    ///
    /// # Panics
    /// If `rate` is not finite.
    pub fn advance(&mut self, wall: Duration, span: (Epoch, Epoch)) {
        self.seek(self.at + self.rate * wall.as_secs_f64() * Unit::Second, span);
    }

    /// Goes to `to`, or to the nearer end of `span` (first, last) if `to` is outside it.
    pub fn seek(&mut self, to: Epoch, span: (Epoch, Epoch)) {
        self.at = to.max(span.0).min(span.1);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn span() -> (Epoch, Epoch) {
        (Epoch::from_tdb_seconds(0.0), Epoch::from_tdb_seconds(100.0))
    }

    fn advanced(rate: f64) -> Cursor {
        let mut cursor = Cursor { at: Epoch::from_tdb_seconds(50.0), rate };
        cursor.advance(Duration::from_millis(16), span());
        cursor
    }

    fn sought(to: f64) -> Epoch {
        let mut cursor = advanced(0.0);
        cursor.seek(Epoch::from_tdb_seconds(to), span());
        cursor.at
    }

    #[test]
    fn advances_by_rate_times_wall() {
        assert_eq!(advanced(1000.0).at, Epoch::from_tdb_seconds(66.0));
    }

    #[test]
    fn paused_does_not_move() {
        assert_eq!(advanced(0.0).at, Epoch::from_tdb_seconds(50.0));
    }

    #[test]
    fn negative_rate_moves_back() {
        assert_eq!(advanced(-1000.0).at, Epoch::from_tdb_seconds(34.0));
    }

    #[test]
    fn stops_at_the_ends_keeping_its_rate() {
        for (rate, end) in [(1e7, span().1), (-1e7, span().0)] {
            assert_eq!(advanced(rate), Cursor { at: end, rate });
        }
    }

    #[test]
    fn seek_inside_the_span_lands_there() {
        assert_eq!(sought(75.0), Epoch::from_tdb_seconds(75.0));
    }

    #[test]
    fn seek_outside_the_span_is_clamped() {
        assert_eq!((sought(-1.0), sought(101.0)), span());
    }
}
