//! Time-ordered events applied to a run (ADR 0011), each naming its spacecraft (ADR 0015).

use crate::world::SpacecraftId;
use apsis_core::ascent::Firing;
use apsis_core::maneuver::{FiniteBurn, ImpulsiveManeuver};
use apsis_core::subsystem::Failure;
use hifitime::{Duration, Epoch, TimeScale};
use serde::{Deserialize, Serialize};

/// The time of `epoch` in ET, by which the crate orders epochs (ADR 0003). `Epoch`'s own order is TAI's: rounded to the
/// ns, it ties some ET epochs 1 ns apart.
pub(crate) fn et(epoch: Epoch) -> Duration {
    epoch.to_et_duration()
}

/// Something that happens to one spacecraft at an epoch.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Event {
    /// An impulsive burn of that spacecraft.
    Maneuver(SpacecraftId, ImpulsiveManeuver),
    /// A finite burn of that spacecraft, starting at its `start`.
    Burn(SpacecraftId, FiniteBurn),
    /// Sets that spacecraft's mode to the `u16` at the epoch.
    Command(SpacecraftId, Epoch, u16),
    /// A permanent failure of that spacecraft at the epoch.
    Failure(SpacecraftId, Epoch, Failure),
    /// A step of a launch at the epoch; the id is the stack's (ADR 0051).
    Ascent(SpacecraftId, Epoch, Action),
}

/// What the stack of a launch does.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Action {
    /// Starts the engine of the named craft of the stack.
    Fire(SpacecraftId, Firing),
    /// Stops the engine firing.
    Shutdown,
    /// Lets the named part go.
    Separate(SpacecraftId),
    /// Selects the steering programme of this index.
    Steer(u32),
}

impl Event {
    /// When the event happens: a burn's start, else the event's own epoch.
    #[must_use]
    pub fn epoch(&self) -> Epoch {
        match self {
            Self::Maneuver(_, m) => m.epoch,
            Self::Burn(_, b) => b.start,
            Self::Command(_, t, _) | Self::Failure(_, t, _) | Self::Ascent(_, t, _) => *t,
        }
    }

    /// The spacecraft the event happens to.
    #[must_use]
    pub fn spacecraft(&self) -> SpacecraftId {
        let (Self::Maneuver(id, _)
        | Self::Burn(id, _)
        | Self::Command(id, ..)
        | Self::Failure(id, ..)
        | Self::Ascent(id, ..)) = self;
        *id
    }
}

/// Events in ET (ADR 0003), ordered by epoch; same-epoch events keep their input order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Schedule(Vec<Event>);

impl Schedule {
    /// Converts the epochs of `events` to ET and stable-sorts by them.
    #[must_use]
    pub fn new(mut events: Vec<Event>) -> Self {
        for e in &mut events {
            let (Event::Maneuver(_, ImpulsiveManeuver { epoch: t, .. })
            | Event::Burn(_, FiniteBurn { start: t, .. })
            | Event::Command(_, t, _)
            | Event::Failure(_, t, _)
            | Event::Ascent(_, t, _)) = e;
            *t = t.to_time_scale(TimeScale::ET);
        }
        events.sort_by_key(|e| et(e.epoch()));
        Self(events)
    }

    /// The events in application order.
    #[must_use]
    pub fn events(&self) -> &[Event] {
        &self.0
    }
}

/// What became of one scheduled maneuver or burn (ADR 0057, "Amendment: the run's files", item 1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outcome {
    /// The spacecraft it was scheduled for.
    pub spacecraft: SpacecraftId,
    /// Its place among that spacecraft's maneuvers and burns, in schedule order.
    pub index: usize,
    /// Its scheduled epoch, ET.
    pub start: Epoch,
    /// When a flown burn ended, ET; else `start`.
    pub end: Epoch,
    /// How it went.
    pub fate: Fate,
}

/// How a maneuver or burn went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fate {
    /// The maneuver was flown.
    Applied,
    /// The burn lasted its duration.
    Completed,
    /// The burn ran out of propellant.
    Depleted,
    /// A thruster failure ended the burn.
    Cut,
    /// The burn was under way at the plan's end.
    Open,
    /// Not flown: the thruster had failed.
    Failed,
    /// Not flown: the mode of this index does not thrust.
    Mode(u16),
    /// Not flown: the burn would have lasted under 1 ns.
    Empty,
    /// Not flown: it, or the stack it was on, had hit the ground.
    Grounded,
}

impl Fate {
    /// Whether the maneuver or burn was flown, if only in part.
    #[must_use]
    pub fn flown(self) -> bool {
        !matches!(self, Self::Failed | Self::Mode(_) | Self::Empty | Self::Grounded)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_core::maneuver::{Axes, Thrust};
    use hifitime::Unit;

    fn burn(t: f64, dv: f64) -> Event {
        let (epoch, delta_v) = (Epoch::from_et_seconds(t), [dv, 0.0, 0.0].into());
        let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
        Event::Maneuver(SpacecraftId(0), m)
    }

    #[test]
    fn new_orders_by_epoch_and_keeps_input_order_for_ties() {
        let (a, b, c) = (burn(20.0, 1.0), burn(10.0, 2.0), burn(20.0, 3.0));
        assert_eq!(Schedule::new(vec![a, b, c]).events(), [b, a, c]);
    }

    #[test]
    fn epoch_and_spacecraft_forward_to_the_maneuver_and_the_burn() {
        let e = burn(10.0, 2.0);
        assert_eq!((e.epoch(), e.spacecraft()), (Epoch::from_et_seconds(10.0), SpacecraftId(0)));
        let thrust = Thrust { force: [1.0, 0.0, 0.0].into(), isp: 300.0, axes: Axes::Rtn };
        let (start, duration) = (Epoch::from_et_seconds(30.0), 5 * Unit::Second);
        let b = Event::Burn(SpacecraftId(3), FiniteBurn { start, duration, thrust });
        assert_eq!((b.epoch(), b.spacecraft()), (start, SpacecraftId(3)));
    }

    #[test]
    fn epoch_and_spacecraft_cover_a_command_and_a_failure() {
        let t = Epoch::from_et_seconds(40.0);
        let c = Event::Command(SpacecraftId(1), t, 2);
        let f = Event::Failure(SpacecraftId(2), t, Failure::Thruster);
        assert_eq!((c.epoch(), c.spacecraft()), (t, SpacecraftId(1)));
        assert_eq!((f.epoch(), f.spacecraft()), (t, SpacecraftId(2)));
    }

    #[test]
    fn an_ascent_step_is_the_stacks_ordered_in_et() {
        let t = Epoch::from_et_seconds(20.0);
        let utc = t.to_time_scale(TimeScale::UTC);
        let a = Event::Ascent(SpacecraftId(4), utc, Action::Shutdown);
        assert_eq!((a.epoch(), a.spacecraft()), (t, SpacecraftId(4)));
        let (early, late) = (burn(10.0, 1.0), burn(30.0, 2.0));
        let schedule = Schedule::new(vec![late, a, early]);
        assert_eq!(schedule.events(), [early, a, late]);
        assert_eq!(schedule.events()[1].epoch().time_scale, TimeScale::ET);
    }

    #[test]
    fn a_grounded_maneuver_is_not_flown() {
        assert!(!Fate::Grounded.flown());
    }

    #[test]
    fn new_orders_a_command_and_a_failure_among_burns() {
        let t = Epoch::from_et_seconds(20.0);
        let c = Event::Command(SpacecraftId(0), t, 1);
        let f = Event::Failure(SpacecraftId(0), Epoch::from_et_seconds(5.0), Failure::Transmitter);
        let (a, b) = (burn(20.0, 1.0), burn(30.0, 2.0));
        assert_eq!(Schedule::new(vec![b, a, c, f]).events(), [f, a, c, b]);
    }
}
