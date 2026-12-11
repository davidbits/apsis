//! The run loop over a world (ADRs 0011, 0015 and 0021): one track per spacecraft. Samples are read from the dense
//! output of the step that contains them, so they never cut a step and a trajectory is the same at any output
//! rate and whatever else is in the world. A track's segment ends at its spacecraft's next event epoch or the
//! plan's end; the propagator lands on it exactly, the events there apply in schedule order, and a new segment
//! starts from their result. State-event detectors only observe: after each step a track locates their roots
//! and holds them until a call to [`Run::next_sample`] delivers them.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftId, World, WorldState};
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::{ManeuverError, Thrust};
use apsis_core::propagator::{Checkpoint, EventFunction, PropagationError, Propagator};
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch};
use serde::{Deserialize, Serialize};

/// Everything that fixes a run's trajectories; the same plan is given to `Run::new` and `Run::resume`.
#[derive(Clone, Debug, Serialize)]
pub struct Plan {
    /// The world at the start; the orbits' common epoch is the start of the run.
    pub world: World,
    /// Last epoch of the run.
    pub end: Epoch,
    /// Interval between samples; sample k is at the start plus `k * output`.
    pub output: Duration,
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
    /// The world state at the last sample, or the plan's before any; at the plan's end once `next_sample`
    /// has returned `None`.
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
    /// detectors (unless empty) or a resumed checkpoint do not have one entry per spacecraft, two burns of
    /// one spacecraft overlap, or a burn names a spacecraft whose dry mass is not positive.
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

/// A detector on two spacecraft (ADR 0033).
pub struct PairDetector {
    /// Chosen by the caller; copied into every [`StateEvent`] this detector produces.
    pub id: u32,
    /// The two spacecraft: the event's state is the first's, [`StateEvent::other`] the second.
    pub pair: [SpacecraftId; 2],
    /// The function whose sign changes are the events.
    pub function: apsis_core::sight::LineOfSight,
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
    /// The second spacecraft of a [`PairDetector`]; `None` for a [`Detector`].
    pub other: Option<SpacecraftId>,
}

/// A run in progress: a pull loop that steps each spacecraft only as far as the next sample needs.
pub struct Run<'a> {
    plan: Plan,
    start: Epoch,
    world: World,
    tracks: Vec<Track<'a>>,
    next_sample: u64,
    events: Vec<StateEvent>,
    /// The last delivery point, derived from `next_sample` once: `Epoch` compares are ET conversions.
    delivered: Option<Epoch>,
    /// Whether a call has already returned `None`.
    done: bool,
}

/// Sample `k`'s epoch.
fn sample_epoch(plan: &Plan, start: Epoch, k: u64) -> Epoch {
    start + plan.output * i64::try_from(k).unwrap_or(i64::MAX)
}

/// One spacecraft's segment loop: its propagator, its own events and its position in them.
struct Track<'a> {
    id: SpacecraftId,
    forces: &'a [Box<dyn ForceModel>],
    detectors: &'a [Detector],
    /// Located state events not yet delivered, in epoch order.
    pending: Vec<StateEvent>,
    events: Vec<Event>,
    propagator: Propagator<'a>,
    at: SpacecraftCheckpoint,
}

/// The track at the start of the segment from `s`, before its first step.
fn segment_at(
    events: &[Event],
    end: Epoch,
    s: &CartesianState,
    dry_mass: f64,
    propellant: f64,
    burn: Option<(Thrust, Epoch)>,
    next_event: usize,
) -> SpacecraftCheckpoint {
    let burn_stop = burn.map(|b| b.1);
    SpacecraftCheckpoint {
        segment: Segment {
            epoch: s.epoch,
            frame: s.frame,
            mass: dry_mass + propellant,
            thrust: burn.map(|b| b.0),
        },
        segment_end: events.get(next_event).map_or(end, Event::epoch).min(burn_stop.unwrap_or(end)),
        step_start: Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0 },
        propellant,
        next_event,
        burn_stop,
    }
}

fn restore<'a>(
    (plan, id): (&Plan, SpacecraftId),
    forces: &'a [Box<dyn ForceModel>],
    at: &SpacecraftCheckpoint,
) -> Result<Propagator<'a>, PropagationError> {
    let dt = (at.segment_end - at.segment.epoch).to_seconds();
    let integrator = &plan.world.config()[id.0 as usize].integrator;
    Propagator::restore(at.segment, forces, integrator, dt, at.step_start)
}

impl Track<'_> {
    /// Propellant at `epoch` in the current segment, kg: ADR 0016's stop expression.
    fn propellant_at(&self, epoch: Epoch) -> f64 {
        let dt = (epoch - self.at.segment.epoch).to_seconds();
        (self.at.propellant - self.at.segment.thrust.map_or(0.0, |t| t.mass_flow() * dt)).max(0.0)
    }

    /// The state at `epoch`, after the events at or before it; `epoch` is at or after every earlier request.
    /// `propellant` receives the spacecraft's propellant at `epoch`.
    fn state_at(
        &mut self,
        plan: &Plan,
        epoch: Epoch,
        dry_mass: f64,
        propellant: &mut f64,
    ) -> Result<CartesianState, RunError> {
        // A boundary is a pending event or the end of a thrusting segment of positive length.
        while epoch >= self.at.segment_end
            && (self.at.next_event < self.events.len()
                || (self.at.segment.thrust.is_some()
                    && self.at.segment.epoch < self.at.segment_end))
        {
            let mut s = self.in_segment(self.at.segment_end)?;
            let left = self.propellant_at(self.at.segment_end);
            let seg = self.at.segment;
            let mut burn =
                (self.at.burn_stop.filter(|&e| e > s.epoch)).zip(seg.thrust).map(|(e, t)| (t, e));
            while let Some(e) = self.events.get(self.at.next_event).filter(|e| e.epoch() == s.epoch)
            {
                match e {
                    Event::Maneuver(_, m) => s = m.apply(&s)?,
                    Event::Burn(_, b) => {
                        burn = Some(b.stop(left)).filter(|&e| e > s.epoch).map(|e| (b.thrust, e));
                    }
                }
                self.at.next_event += 1;
            }
            self.at =
                segment_at(&self.events, plan.end, &s, dry_mass, left, burn, self.at.next_event);
            self.propagator = restore((plan, self.id), self.forces, &self.at)?;
        }
        *propellant = self.propellant_at(epoch);
        self.in_segment(epoch)
    }

    /// The state at `epoch` in the current segment, stepping only until a step contains it.
    #[expect(clippy::float_cmp, reason = "at the step end, or before any step, take its state")]
    fn in_segment(&mut self, epoch: Epoch) -> Result<CartesianState, RunError> {
        // Seconds since the segment epoch; at `segment_end` this is the propagator's `dt`, bit for bit.
        let t = (epoch - self.at.segment.epoch).to_seconds();
        while self.propagator.checkpoint().t < t {
            // A retaken step keeps its original start: `restore` clamps its step size to the segment end.
            let before = self.propagator.checkpoint();
            if before.t > self.at.step_start.t {
                self.at.step_start = before;
            }
            self.propagator.step()?;
            self.locate()?;
        }
        let reached = self.propagator.checkpoint();
        let y = if reached.t == t { reached.y } else { self.propagator.interpolate(t)? };
        Ok(CartesianState {
