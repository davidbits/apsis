//! The run loop (ADR 0011). Samples are read from the dense output of the step that contains them, so they never
//! cut a step and the trajectory is the same at any output rate. A segment ends at the next event epoch or the
//! plan's end; the propagator lands on it exactly, the events there apply in schedule order, and a new segment
//! starts from their result.

use crate::schedule::{Event, Schedule};
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::ManeuverError;
use apsis_core::propagator::{Checkpoint, Integrator, PropagationError, Propagator};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch};
use serde::{Deserialize, Serialize};

/// Everything that fixes a run's trajectory; the same plan is given to `Run::new` and `Run::resume`.
#[derive(Clone, Debug)]
pub struct Plan {
    /// State at the start of the run; its epoch is the start and its frame the frame of every sample.
    pub initial: CartesianState,
    /// Last epoch of the run.
    pub end: Epoch,
    /// Interval between samples; sample k is at `initial.epoch + k * output`.
    pub output: Duration,
    /// Integration method and limits.
    pub integrator: Integrator,
    /// Events, applied in schedule order.
    pub schedule: Schedule,
}

/// Where a run is: enough, with its `Plan`, to continue bit-identically.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RunCheckpoint {
    /// The current integration segment.
    pub segment: Segment,
    /// Where the current segment ends: the next event epoch or the plan's end.
    pub segment_end: Epoch,
    /// The propagator checkpoint from before its current step; `resume` retakes that step.
    pub step_start: Checkpoint,
    /// Index into the schedule of the next event to apply.
    pub next_event: usize,
    /// Index k of the next sample to yield.
    pub next_sample: u64,
}

/// Why a run cannot start or continue.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum RunError {
    /// The end is before the start, the output interval is not positive, or an event is outside the run.
    #[error(
        "invalid plan: end before start, output interval not positive, or an event outside the run"
    )]
    InvalidPlan,
    /// The propagator failed.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
    /// An event could not be applied.
    #[error(transparent)]
    Maneuver(#[from] ManeuverError),
}

/// A run in progress: a pull loop that steps the propagator only as far as the next sample needs.
pub struct Run<'a> {
    plan: Plan,
    forces: &'a [Box<dyn ForceModel>],
    propagator: Propagator<'a>,
    at: RunCheckpoint,
}

/// The run at the start of the segment from `s`, before its first step.
fn segment_at(plan: &Plan, s: &CartesianState, event: usize, sample: u64) -> RunCheckpoint {
    RunCheckpoint {
        segment: Segment { epoch: s.epoch, frame: s.frame, mass: 1.0, thrust: None },
        segment_end: plan.schedule.events().get(event).map_or(plan.end, Event::epoch),
        step_start: Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0 },
        next_event: event,
        next_sample: sample,
    }
}

fn restore<'a>(
    plan: &Plan,
    forces: &'a [Box<dyn ForceModel>],
    at: &RunCheckpoint,
) -> Result<Propagator<'a>, PropagationError> {
    let dt = (at.segment_end - at.segment.epoch).to_seconds();
    Propagator::restore(at.segment, forces, &plan.integrator, dt, at.step_start)
}

impl<'a> Run<'a> {
    /// Starts a run at `plan.initial`.
    pub fn new(plan: Plan, forces: &'a [Box<dyn ForceModel>]) -> Result<Self, RunError> {
        let at = segment_at(&plan, &plan.initial, 0, 0);
        Self::resume(plan, forces, at)
    }

    /// Continues a run of the same `plan` and `forces` from a checkpoint it produced.
    pub fn resume(
        plan: Plan,
        forces: &'a [Box<dyn ForceModel>],
        at: RunCheckpoint,
    ) -> Result<Self, RunError> {
        let run = plan.initial.epoch..=plan.end;
        let stray = plan.schedule.events().iter().any(|e| !run.contains(&e.epoch()));
        if run.is_empty() || plan.output <= Duration::ZERO || stray {
            return Err(RunError::InvalidPlan);
        }
        let propagator = restore(&plan, forces, &at)?;
        Ok(Self { plan, forces, propagator, at })
    }

    /// The next sample, after every event at or before its epoch; `None` once past `plan.end`.
    pub fn next_sample(&mut self) -> Result<Option<CartesianState>, RunError> {
        let k = i64::try_from(self.at.next_sample).unwrap_or(i64::MAX);
        let epoch = self.plan.initial.epoch + self.plan.output * k;
        if epoch > self.plan.end {
            return Ok(None);
        }
        let s = self.state_at(epoch)?;
        self.at.next_sample += 1;
        Ok(Some(s))
    }

    /// Where the run is now.
    #[must_use]
    pub fn checkpoint(&self) -> RunCheckpoint {
        self.at
    }

    /// The state at `plan.end`, after the events at that epoch; consumes any samples not yet pulled.
    pub fn finish(mut self) -> Result<CartesianState, RunError> {
        self.state_at(self.plan.end)
    }

    /// The state at `epoch`, after the events at or before it; `epoch` is at or after every earlier request.
    fn state_at(&mut self, epoch: Epoch) -> Result<CartesianState, RunError> {
        // A pending event is at `segment_end`, which it ends; without one the segment runs to `plan.end`.
        while epoch >= self.at.segment_end && self.at.next_event < self.plan.schedule.events().len()
        {
            let mut s = self.in_segment(self.at.segment_end)?;
            let events = self.plan.schedule.events();
            while let Some(e) = events.get(self.at.next_event).filter(|e| e.epoch() == s.epoch) {
                s = e.apply(&s)?;
                self.at.next_event += 1;
            }
            self.at = segment_at(&self.plan, &s, self.at.next_event, self.at.next_sample);
            self.propagator = restore(&self.plan, self.forces, &self.at)?;
        }
        self.in_segment(epoch)
    }

    /// The state at `epoch` in the current segment, stepping only until a step contains it.
    #[expect(clippy::float_cmp, reason = "at the step end, or before any step, take its state")]
    fn in_segment(&mut self, epoch: Epoch) -> Result<CartesianState, RunError> {
        // Seconds since the segment epoch; at `segment_end` this is the propagator's `dt`, bit for bit.
        let t = (epoch - self.at.segment.epoch).to_seconds();
        while self.propagator.checkpoint().t < t {
            self.at.step_start = self.propagator.checkpoint();
            self.propagator.step()?;
        }
        let reached = self.propagator.checkpoint();
        let y = if reached.t == t { reached.y } else { self.propagator.interpolate(t)? };
        Ok(CartesianState {
            epoch,
            frame: self.at.segment.frame,
            position: y.fixed_rows::<3>(0).into(),
            velocity: y.fixed_rows::<3>(3).into(),
        })
    }
}
