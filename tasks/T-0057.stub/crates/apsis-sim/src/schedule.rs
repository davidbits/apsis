//! Time-ordered events applied to a run (ADR 0011), each naming its spacecraft (ADR 0015).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::world::SpacecraftId;
use apsis_core::maneuver::{ImpulsiveManeuver, ManeuverError};
use apsis_core::state::CartesianState;
use hifitime::Epoch;
use serde::{Deserialize, Serialize};

/// Something that happens to one spacecraft at an epoch.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Event {
    /// An impulsive burn of that spacecraft.
    Maneuver(SpacecraftId, ImpulsiveManeuver),
}

impl Event {
    /// When the event happens.
    #[must_use]
    pub fn epoch(&self) -> Epoch {
        unimplemented!()
    }

    /// The spacecraft the event happens to.
    #[must_use]
    pub fn spacecraft(&self) -> SpacecraftId {
        unimplemented!()
    }

    /// The state just after the event; `s` must be at its epoch.
    pub fn apply(&self, s: &CartesianState) -> Result<CartesianState, ManeuverError> {
        unimplemented!()
    }
}

/// Events ordered by epoch; same-epoch events keep their input order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Schedule(Vec<Event>);

impl Schedule {
    /// Stable-sorts `events` by epoch.
    pub fn new(mut events: Vec<Event>) -> Self {
        events.sort_by_key(Event::epoch);
        Self(events)
    }

    /// The events in application order.
    #[must_use]
    pub fn events(&self) -> &[Event] {
        &self.0
    }
}
