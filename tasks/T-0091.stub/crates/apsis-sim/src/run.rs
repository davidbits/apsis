//! The run loop over a world (ADRs 0011 and 0015): one track per spacecraft, with finite burns (ADR 0016),
//! observing state-event detectors (ADR 0021) and propellant at each sample (ADR 0024).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::schedule::Schedule;
use crate::world::{SpacecraftId, World, WorldState};
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::ManeuverError;
use apsis_core::propagator::{Checkpoint, EventFunction, Integrator, PropagationError};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch};
use serde::{Deserialize, Serialize};
use std::marker::PhantomData;

/// Everything that fixes a run's trajectories; the same plan is given to `Run::new` and `Run::resume`.
#[derive(Clone, Debug, Serialize)]
pub struct Plan {
    /// The world at the start; the orbits' common epoch is the start of the run.
    pub world: World,
    /// Last epoch of the run.
    pub end: Epoch,
    /// Interval between samples; sample k is at the start plus `k * output`.
    pub output: Duration,
    /// Integration method and limits, for every spacecraft.
    pub integrator: Integrator,
    /// Events, applied in schedule order to the spacecraft each names.
    pub schedule: Schedule,
}

/// Where one spacecraft's track is.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpacecraftCheckpoint {
    /// The current integration segment.
    pub segment: Segment,
    /// Where the current segment ends: this spacecraft's next event epoch, the stop of its active burn or
    /// the plan's end, whichever is first.
    pub segment_end: Epoch,
    /// The propagator checkpoint from before its current step; `resume` retakes that step.
    pub step_start: Checkpoint,
    /// Index, among this spacecraft's own events in schedule order, of the next to apply.
    pub next_event: usize,
    /// When the active burn stops, fixed when it started; `None` while coasting.
    pub burn_stop: Option<Epoch>,
    /// Propellant mass at the start of the current segment, kg.
    pub propellant: f64,
}

/// Where a run is: enough, with its `Plan`, to continue bit-identically.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RunCheckpoint {
    /// The world state at the last sample, or the plan's before any. Propellant is as of the end of each
    /// spacecraft's last thrusting segment, not of the sample.
    pub world: WorldState,
    /// One track per spacecraft, in id order.
    pub spacecraft: Vec<SpacecraftCheckpoint>,
    /// Index k of the next sample to yield; one past the last sample once `next_sample` has returned `None`.
    pub next_sample: u64,
}

/// Why a run cannot start or continue.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum RunError {
    /// The end is before the start, the output interval is not positive, an event is outside the run or
    /// names a spacecraft not in the world, the world is empty, its orbit epochs differ, the forces, the
    /// detectors (unless empty) or a resumed checkpoint do not have one entry per spacecraft, two burns of one spacecraft overlap, or a
    /// burn names a spacecraft whose dry mass is not positive.
    #[error("invalid plan")]
    InvalidPlan,
    /// The propagator failed.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
    /// An event could not be applied.
    #[error(transparent)]
    Maneuver(#[from] ManeuverError),
}

/// A state-event detector: it observes a spacecraft's trajectory and never changes it.
pub struct Detector {
    /// Chosen by the caller; copied into every [`StateEvent`] this detector produces.
    pub id: u32,
    /// The function whose sign changes are the events.
    pub function: Box<dyn EventFunction>,
}

/// One sign change of a detector's function.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StateEvent {
    /// The spacecraft observed.
    pub spacecraft: SpacecraftId,
    /// The [`Detector::id`].
    pub detector: u32,
    /// Whether the function went from negative to zero or positive; `false` for the reverse.
    pub rising: bool,
    /// The dense-output state at the located root, before any scheduled event at that epoch; its epoch is
    /// the nanosecond at or below the root.
    pub state: CartesianState,
}

/// A run in progress: a pull loop that steps each spacecraft only as far as the next sample needs.
pub struct Run<'a>(PhantomData<&'a ()>);

impl<'a> Run<'a> {
    /// Starts `plan` at its world; `forces[i]` act on `SpacecraftId(i)` and `detectors[i]` observe it
    /// (`&[]` for no detectors at all).
    pub fn new(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
    ) -> Result<Self, RunError> {
        unimplemented!()
    }

    /// Continues `plan` from a [`Run::checkpoint`] of a run with the same plan and forces. The detectors
    /// may differ: events are reported from the checkpoint on, none twice and none missing.
    pub fn resume(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        at: RunCheckpoint,
    ) -> Result<Self, RunError> {
        unimplemented!()
    }

    /// The world state at the next sample epoch, events at it applied, with each spacecraft's propellant
    /// at that epoch; `None` once past the plan's end.
    /// Each call also delivers the state events after the previous call's epoch and at or before its own
    /// (the plan's end for the first call that returns `None`), to read with [`Run::events`].
    pub fn next_sample(&mut self) -> Result<Option<&WorldState>, RunError> {
        unimplemented!()
    }

    /// The state events the last [`Run::next_sample`] call delivered: by epoch, then spacecraft id, then
    /// the detector's place in its list. Empty before the first call.
    #[must_use]
    pub fn events(&self) -> &[StateEvent] {
        unimplemented!()
    }

    /// Where the run is, to [`Run::resume`] from.
    #[must_use]
    pub fn checkpoint(&self) -> RunCheckpoint {
        unimplemented!()
    }

    /// The world at the last sample, or the plan's before any.
    #[must_use]
    pub fn world(&self) -> &World {
        unimplemented!()
    }

    /// The world at the plan's end, after the events there; consumes any samples not yet pulled and drops
    /// undelivered state events.
    pub fn finish(self) -> Result<World, RunError> {
        unimplemented!()
    }
}
