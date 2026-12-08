//! Stub of the run loop API (ADR 0011): the signatures T-0031 implements and T-0030 tests.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::schedule::Schedule;
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::ManeuverError;
use apsis_core::propagator::{Checkpoint, Integrator, PropagationError};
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
    #[error("invalid plan: end before start, output interval not positive, or an event outside the run")]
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
    forces: &'a [Box<dyn ForceModel>],
}

impl<'a> Run<'a> {
    /// Starts a run at `plan.initial`.
    pub fn new(plan: Plan, forces: &'a [Box<dyn ForceModel>]) -> Result<Self, RunError> {
        unimplemented!()
    }

    /// Continues a run of the same `plan` and `forces` from a checkpoint it produced.
    pub fn resume(
        plan: Plan,
        forces: &'a [Box<dyn ForceModel>],
        at: RunCheckpoint,
    ) -> Result<Self, RunError> {
        unimplemented!()
    }

    /// The next sample, after every event at or before its epoch; `None` once past `plan.end`.
    pub fn next_sample(&mut self) -> Result<Option<CartesianState>, RunError> {
        unimplemented!()
    }

    /// Where the run is now.
    pub fn checkpoint(&self) -> RunCheckpoint {
        unimplemented!()
    }

    /// The state at `plan.end`, after the events at that epoch; consumes any samples not yet pulled.
    pub fn finish(self) -> Result<CartesianState, RunError> {
        unimplemented!()
    }
}
