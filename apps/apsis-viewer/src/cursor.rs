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

/// The least and the greatest rate that can be asked for, either way, simulated s per wall s (ADR 0059 item 2).
pub const RATES: (f64, f64) = (0.1, 1e7);

/// Play, pause, rate and direction of the cursor over a finished run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Playback {
    /// The epoch on show.
    pub at: Epoch,
    /// The rate asked for, negative for reverse: its size stays within [`RATES`], also while paused.
    pub asked: f64,
    /// Whether time is to move.
    pub playing: bool,
    /// The run's first and last epoch.
    pub span: (Epoch, Epoch),
}

impl Playback {
    /// Paused at the start of `span` (first, last), at real time.
    #[must_use]
    pub fn new(span: (Epoch, Epoch)) -> Self {
        Self { at: span.0, asked: 1.0, playing: false, span }
    }

    /// Whether the cursor waits at the end it is asked to play towards.
    #[must_use]
    pub fn ended(&self) -> bool {
        self.at == if self.asked > 0.0 { self.span.1 } else { self.span.0 }
    }

    /// The rate the cursor moves at: zero while paused or ended.
    #[must_use]
    pub fn rate(&self) -> f64 {
        if self.playing && !self.ended() { self.asked } else { 0.0 }
    }

    /// Plays `wall` on.
    pub fn advance(&mut self, wall: Duration) {
        let mut cursor = Cursor { at: self.at, rate: self.rate() };
        cursor.advance(wall, self.span);
        self.at = cursor.at;
    }

    /// Goes to `to`, or to the nearer end of the run.
    pub fn seek(&mut self, to: Epoch) {
        let mut cursor = Cursor { at: self.at, rate: 0.0 };
        cursor.seek(to, self.span);
        self.at = cursor.at;
    }

    /// Asks for `rate`, brought within [`RATES`], in the direction of its sign.
    pub fn ask(&mut self, rate: f64) {
        self.asked = rate.abs().clamp(RATES.0, RATES.1).copysign(rate);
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

    #[test]
    fn playback_moves_only_while_playing_and_waits_at_the_end_it_plays_towards() {
        let mut playback = Playback::new(span());
        playback.ask(50.0);
        playback.advance(Duration::from_secs(1));
        assert_eq!((playback.at, playback.rate()), (span().0, 0.0));
        playback.playing = true;
        playback.advance(Duration::from_secs(1));
        assert_eq!((playback.at, playback.rate()), (Epoch::from_tdb_seconds(50.0), 50.0));
        playback.advance(Duration::from_secs(3));
        assert_eq!((playback.at, playback.rate(), playback.ended()), (span().1, 0.0, true));
        playback.ask(-50.0);
        assert_eq!((playback.rate(), playback.ended()), (-50.0, false));
    }

    #[test]
    fn a_rate_asked_for_keeps_its_direction_within_the_limits() {
        let mut playback = Playback::new(span());
        for (rate, asked) in [(0.01, 0.1), (-0.01, -0.1), (1e9, 1e7), (-1e9, -1e7), (20.0, 20.0)] {
            playback.ask(rate);
            assert_eq!(playback.asked, asked);
        }
    }
}
