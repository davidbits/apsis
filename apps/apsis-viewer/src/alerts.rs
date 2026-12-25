//! The alert list: every violation and every subsystem change that is shown, in time order (ADR 0059 item 5).

use hifitime::Epoch;

use crate::events::{Cut, Events, Kind};
use crate::source::State;

/// The most alerts that are listed: past that the earliest are left out, and counted.
pub const HOLDS: usize = 1_000_000;

/// How grave an alert is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// A violation recorded, before now, or under way now.
    Warning,
    /// A violation that is predicted.
    Caution,
    /// A change of a subsystem.
    Status,
}

/// One alert.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Alert {
    /// Its place in [`Events::all`].
    pub event: usize,
    /// When it begins, by an outdated prediction too: the latest that gets there does not move it.
    pub at: Epoch,
    /// How grave it is.
    pub level: Level,
}

/// The alerts of a run.
#[derive(Clone, Debug, Default)]
pub struct Alerts {
    /// Those listed, in time order.
    pub all: Vec<Alert>,
    /// How many earlier ones are left out.
    pub dropped: usize,
    /// How many of those listed there are of each [`Level`], in its order.
    pub counts: [usize; 3],
}

impl Alerts {
    /// Those of `events` when it is `now`, of which at most `holds` are listed.
    #[must_use]
    pub fn new(events: &Events, now: Epoch, holds: usize) -> Self {
        let kinds =
            |lane: &&crate::events::Lane| matches!(lane.kind, Kind::Violation | Kind::Level);
        let own = events.lanes.iter().filter(kinds).flat_map(|lane| &lane.events);
        // One that goes on in an outdated prediction is listed already.
        let found = own.filter_map(|event| match events.all[*event].cut {
            Some(Cut::GoesOn) => None,
            Some(Cut::Since(at)) => Some((at, *event)),
            None => Some((events.all[*event].at(), *event)),
        });
        let mut found: Vec<_> = found.collect();
        found.sort_by_key(|(at, _)| *at);
        let dropped = found.len().saturating_sub(holds);
        let all = found.into_iter().skip(dropped).map(|(at, event)| {
            let of = &events.all[event];
            let level = match (of.kind, of.state) {
                (Kind::Level, _) => Level::Status,
                (_, State::Recorded | State::Past) => Level::Warning,
                (_, State::Predicted) if at <= now => Level::Warning,
                _ => Level::Caution,
            };
            Alert { event, at, level }
        });
        let all: Vec<_> = all.collect();
        let mut counts = [0; 3];
        for alert in &all {
            counts[alert.level as usize] += 1;
        }
        Self { all, dropped, counts }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::events::{Event, Lane, When};
    use hifitime::Unit;

    #[test]
    fn past_what_the_list_holds_the_earliest_are_left_out_and_counted() {
        let start = Epoch::from_tdb_seconds(0.0);
        let event = |(kind, seconds, state): (Kind, i64, State)| {
            let at = start + seconds * Unit::Second;
            let (when, within) = (When::At(at), [at, at]);
            let what = String::new();
            Event { kind, craft: 0, what, when, done: true, push: None, state, within, cut: None }
        };
        // By lane, so not in time order; a mode is no alert.
        let all: Vec<_> = [
            (Kind::Mode, 0, State::Past),
            (Kind::Level, 30, State::Predicted),
            (Kind::Level, 60, State::Predicted),
            (Kind::Violation, 10, State::Past),
            (Kind::Violation, 40, State::Predicted),
            (Kind::Violation, 50, State::Outdated),
        ]
        .map(event)
        .into();
        let lane = |kind, events| {
            let (of, note) = (String::new(), String::new());
            Lane { kind, craft: Some(0), detector: None, of, events, note }
        };
        let lanes = vec![
            lane(Kind::Mode, vec![0]),
            lane(Kind::Level, vec![1, 2]),
            lane(Kind::Violation, vec![3, 4, 5]),
        ];
        let mut events = Events::default();
        (events.all, events.lanes) = (all, lanes);
        let now = start + 40 * Unit::Second;
        let of = |holds| {
            let alerts = Alerts::new(&events, now, holds);
            let listed: Vec<_> = alerts.all.iter().map(|a| (a.event, a.level)).collect();
            (listed, alerts.dropped, alerts.counts)
        };
        let status = Level::Status;
        // The one that begins now is under way.
        let later = [(4, Level::Warning), (5, Level::Caution), (2, status)];
        let whole = [&[(3, Level::Warning), (1, status)][..], &later].concat();
        assert_eq!(of(5), (whole, 0, [2, 1, 2]));
        assert_eq!(of(3), (later.to_vec(), 2, [1, 1, 1]));
    }
}
