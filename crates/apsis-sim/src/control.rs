//! One craft's attitude controller in a run (ADR 0053, "Amendment: the loop", item 3): the samples' grid, and the holds
//! of the current orbit step, from which any epoch in it is read.

use crate::random::Draws;
use crate::run::{Held, Plan, RunError};
use crate::schedule::Event;
use crate::world::SpacecraftId;
use apsis_core::attitude::Attitude;
use apsis_core::control::{Command, Control, ControlState, Controller, Drive, Sample};
use apsis_core::force::Segment;
use apsis_core::subsystem::{Environment, Failure, Mode};
use hifitime::{Duration, Epoch};
use nalgebra::Vector6;

/// [`Draws::sensor`] keeps apart only the samples under this index, of the craft under [`CRAFTS`].
const SAMPLES: u64 = 1 << 51;
const CRAFTS: u32 = 4095;

/// Whether `c` has the wheel or couple whose failure is `e`; true for any other event.
pub(crate) fn has(c: Option<&Control>, e: &Event) -> bool {
    match *e {
        Event::Failure(_, _, Failure::Wheel(i)) => {
            c.is_some_and(|c| usize::from(i) < c.wheels.len())
        }
        Event::Failure(_, _, Failure::Couple(j)) => {
            c.is_some_and(|c| usize::from(j) < c.couples.len())
        }
        _ => true,
    }
}

/// The bit in [`Sample::out`] of the wheel or couple whose failure is `e`; `None` for any other event.
pub(crate) fn bit(e: &Event) -> Option<u32> {
    match *e {
        Event::Failure(_, _, Failure::Wheel(i)) => Some(u32::from(i)),
        Event::Failure(_, _, Failure::Couple(j)) => Some(8 + u32::from(j)),
        _ => None,
    }
}

/// Whether a run of `c` may go on from `z`.
pub(crate) fn holds(c: &Control, z: &ControlState) -> bool {
    z.momentum.iter().all(|h| h.is_finite())
        && z.momentum.iter().skip(c.wheels.len()).all(|&h| h == 0.0)
        && z.propellant.is_finite()
        && z.propellant >= 0.0
}

/// The hold before the first sample, from `state`.
pub(crate) fn first(state: ControlState) -> Held {
    Held { next: 0, command: Command { torque: [0.0; 6], on: [0.0; 12] }, state, error: None }
}

/// A craft's controller, its grid and its holds.
pub(crate) struct Loop {
    controller: Controller,
    id: SpacecraftId,
    /// Of the noise's [`Draws::sensor`].
    seed: u64,
    stream: u64,
    /// Sample k is at `start` + k `period`.
    start: Epoch,
    period: Duration,
    /// Each lost actuator's bit, from its time after `start` on.
    lost: Vec<(Duration, u32)>,
    /// The hold at the current step's start, before a sample due there, and that of each sample since.
    pub(crate) holds: Vec<Held>,
    /// The hold in force at the last output.
    pub(crate) shown: Option<Held>,
}

impl Loop {
    /// Craft `id`'s loop, going on from `held`; `None` without a control, `InvalidPlan` if item 3 refuses it.
    pub(crate) fn of(
        plan: &Plan,
        id: SpacecraftId,
        environment: Option<&Environment>,
        held: Option<Held>,
    ) -> Result<Option<Self>, RunError> {
        let config = &plan.world.config()[id.0 as usize];
        let (c, m, held) = match (&config.control, &config.mass_properties, held) {
            (None, _, None) => return Ok(None),
            (Some(c), Some(m), Some(held)) => (c, m, held),
            _ => return Err(RunError::InvalidPlan),
        };
        let fits = held.next < SAMPLES && id.0 < CRAFTS && holds(c, &held.state);
        let environment = environment.filter(|_| fits).ok_or(RunError::InvalidPlan)?;
        let controller = Controller::new(environment.sunlight.ephemeris().clone(), c.clone(), m);
        let start = plan.world.state().spacecraft[id.0 as usize].orbit.epoch;
        let own = plan.schedule.events().iter().filter(|e| e.spacecraft() == id);
        Ok(Some(Self {
            controller: controller.map_err(|_| RunError::InvalidPlan)?,
            id,
            seed: c.sensors.seed,
            stream: c.sensors.stream,
            start,
            period: c.period,
            lost: own.filter_map(|e| Some((e.epoch() - start, 1 << bit(e)?))).collect(),
            holds: vec![held],
            shown: None,
        }))
    }

    /// Sample `k`'s time after the start.
    fn since(&self, k: u64) -> Duration {
        self.period * i64::try_from(k).unwrap_or(i64::MAX)
    }

    /// Sample `k`'s time, s since `s`'s epoch.
    fn time(&self, s: &Segment, k: u64) -> f64 {
        (self.start + self.since(k) - s.epoch).to_seconds()
    }

    /// When `held` began; before the first sample, whose hold changes nothing, any time does.
    fn began(&self, s: &Segment, held: &Held) -> f64 {
        self.time(s, held.next.saturating_sub(1))
    }

    /// The last hold.
    pub(crate) fn last(&self) -> Held {
        self.holds[self.holds.len() - 1]
    }

    /// The hold at `t` s, the current step's end, before a sample due there.
    pub(crate) fn before(&self, s: &Segment, t: f64) -> Held {
        self.holds[self.holds.partition_point(|h| self.began(s, h) < t).saturating_sub(1)]
    }

    /// Starts a step, or a segment, from `held`.
    pub(crate) fn restart(&mut self, held: Held) {
        self.holds.clear();
        self.holds.push(held);
    }

    /// Whether the next sample is due at `t` s.
    pub(crate) fn due(&self, s: &Segment, t: f64) -> bool {
        self.time(s, self.last().next) <= t
    }

    /// Takes the next sample, due at `t` s, of the craft at `y` and `truth` in `mode`.
    pub(crate) fn sample(
        &mut self,
        (segment, t): (&Segment, f64),
        y: &Vector6<f64>,
        truth: &Attitude,
        mode: Option<&Mode>,
    ) {
        let Held { next: k, command: held, mut state, .. } = self.last();
        let z = &Draws::sensor(self.seed, self.stream, self.id, k);
        let since = self.since(k);
        let out = self.lost.iter().filter(|l| l.0 <= since).fold(0, |out, l| out | l.1);
        let at = Sample { segment, t, y, truth, mode, z, out, held };
        let (command, error) = self.controller.command(&at, &mut state);
        let error = Some(error).filter(|e| !e.is_nan());
        self.holds.push(Held { next: k + 1, command, state, error });
    }

    /// The loads from `t` s, where no sample is due, to the next sample or pulse end.
    pub(crate) fn drive(&self, s: &Segment, t: f64) -> Drive {
        let h = self.last();
        let until = self.time(s, h.next);
        self.controller.drive(self.began(s, &h), &h.command, &h.state, t, until)
    }

    /// The control state at `t` s in the current step, whose hold is then [`Loop::shown`].
    pub(crate) fn state_at(&mut self, s: &Segment, t: f64) -> ControlState {
        let i = self.holds.partition_point(|h| self.began(s, h) <= t).saturating_sub(1);
        let held = self.holds[i];
        self.shown = Some(held);
        let dt = t - self.began(s, &held);
        let momentum = Vector6::from(held.state.momentum) + Vector6::from(held.command.torque) * dt;
        ControlState { momentum: momentum.into(), ..held.state }
    }
}
