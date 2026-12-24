//! The alert list: every violation and every subsystem change that is shown, in time order (ADR 0059 item 5).

use hifitime::Epoch;

use crate::events::{Events, Kind};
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
        let mut found: Vec<_> = own.map(|event| (events.all[*event].at(), *event)).collect();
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
            Alert { event, level }
        });
        let all: Vec<_> = all.collect();
        let mut counts = [0; 3];
        for alert in &all {
            counts[alert.level as usize] += 1;
        }
        Self { all, dropped, counts }
    }
}
