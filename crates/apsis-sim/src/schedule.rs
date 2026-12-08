//! Time-ordered events applied to a run (ADR 0011), each naming its spacecraft (ADR 0015).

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
        let Self::Maneuver(_, m) = self;
        m.epoch
    }

    /// The spacecraft the event happens to.
    #[must_use]
    pub fn spacecraft(&self) -> SpacecraftId {
        let Self::Maneuver(id, _) = self;
        *id
    }

    /// The state just after the event; `s` must be at its epoch.
    pub fn apply(&self, s: &CartesianState) -> Result<CartesianState, ManeuverError> {
        let Self::Maneuver(_, m) = self;
        m.apply(s)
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

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_core::{frame::FrameId, maneuver::Axes};

    fn burn(t: f64, dv: f64) -> Event {
        let (epoch, delta_v) = (Epoch::from_et_seconds(t), [dv, 0.0, 0.0].into());
        let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
        Event::Maneuver(SpacecraftId(0), m)
    }

    fn state(t: f64, vx: f64) -> CartesianState {
        let (epoch, frame) = (Epoch::from_et_seconds(t), FrameId::EARTH_J2000);
        let (position, velocity) = ([7.0e6, 0.0, 0.0], [vx, 7.5e3, 0.0]);
        CartesianState { epoch, frame, position: position.into(), velocity: velocity.into() }
    }

    #[test]
    fn new_orders_by_epoch_and_keeps_input_order_for_ties() {
        let (a, b, c) = (burn(20.0, 1.0), burn(10.0, 2.0), burn(20.0, 3.0));
        assert_eq!(Schedule::new(vec![a, b, c]).events(), [b, a, c]);
    }

    #[test]
    fn apply_and_epoch_forward_to_the_maneuver() {
        let e = burn(10.0, 2.0);
        assert_eq!(e.epoch(), Epoch::from_et_seconds(10.0));
        assert_eq!(e.spacecraft(), SpacecraftId(0));
        assert_eq!(e.apply(&state(10.0, 0.0)), Ok(state(10.0, 2.0)));
        assert_eq!(e.apply(&state(11.0, 0.0)), Err(ManeuverError::EpochMismatch));
    }
}
