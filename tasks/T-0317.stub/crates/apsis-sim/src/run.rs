//! The run loop over a world (ADRs 0011, 0015 and 0021): one track per spacecraft. Samples are read from the dense
//! output of the step that contains them, so they never cut a step and a trajectory is the same at any output
//! rate and whatever else is in the world. A track's segment ends at its spacecraft's next event epoch or the
//! plan's end; the propagator lands on it exactly, the events there apply in schedule order, and a new segment
//! starts from their result. State-event detectors only observe: after each step a track locates their roots
//! and holds them until a call to [`Run::next_sample`] delivers them. With a [`PairDetector`] the tracks step
//! interleaved, the one whose step ends earliest first, and each pair is searched on the overlap of its two
//! current steps whenever one of them steps (ADR 0033).
//! Constraints (ADR 0054) are cut on the same steps and overlaps and folded by the call that reaches a cut's end.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::branch::{Branch, BranchError, Origin, Provenance};
use crate::constraint::{Call, Constraint, Fold, Limit, Tally, Violation};
use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use apsis_core::attitude::Attitude;
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::{Axes, ManeuverError, Thrust};
use apsis_core::propagator::{
    Checkpoint, EventFunction, PropagationError, Propagator, RawAttitude, roots,
};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::SubsystemState;
use hifitime::{Duration, Epoch, TimeScale};
use nalgebra::{Matrix6, UnitQuaternion};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering::Relaxed},
};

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
    /// Subsystem state at `step_start`; `None` without subsystems.
    pub subsystems: Option<SubsystemState>,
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
    /// One tally per constraint given to [`Run::constrain`], in its order; empty without constraints.
    pub constraints: Vec<Tally>,
}

/// Why a run cannot start or continue.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum RunError {
    /// The end is before the start, the output interval is not positive, an event is outside the run or
    /// names a spacecraft not in the world, the world is empty, its orbit epochs differ, the forces, the
    /// detectors (unless empty) or a resumed checkpoint do not have one entry per spacecraft, two burns of
    /// one spacecraft overlap, a burn names a spacecraft whose dry mass is not positive, a body-axes event
    /// names one without an attitude, a body-axes burn one with a covariance, or a pair names a spacecraft not
    /// in the world or one spacecraft twice.
    #[error("invalid plan")]
    InvalidPlan,
    /// The propagator failed.
    #[error(transparent)]
    Propagation(#[from] PropagationError),
    /// An event could not be applied.
    #[error(transparent)]
    Maneuver(#[from] ManeuverError),
    /// The flag of [`Run::cancel_on`] was set.
    #[error("cancelled")]
    Cancelled,
    /// A branch of [`crate::branch::predict`] could not be built.
    #[error(transparent)]
    Branch(#[from] BranchError),
    /// An observation could not be taken (ADR 0045).
    #[error(transparent)]
    Update(#[from] apsis_core::filter::UpdateError),
    /// Two rules changed a spacecraft's mode at one epoch (ADR 0050).
    #[error("mode loop on spacecraft {}", .0.0)]
    ModeLoop(SpacecraftId),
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
    forces: &'a [Vec<Box<dyn ForceModel>>],
    detectors: &'a [Vec<Detector>],
    pairs: &'a [PairDetector],
    digest: [u8; 32],
    /// Located pair events not yet delivered, with their pair's place, by epoch and then that place.
    paired: Vec<(usize, StateEvent)>,
    cancel: Option<&'a AtomicBool>,
    constraints: &'a [Constraint],
    tallies: Vec<Tally>,
    violations: Vec<Violation>,
    sampled: bool,
    /// Calls ending by this epoch are in the tallies: the last delivery before a resume that kept them.
    folded: Option<Epoch>,
}

/// Sample `k`'s epoch.
fn sample_epoch(plan: &Plan, start: Epoch, k: u64) -> Epoch {
    start + plan.output * i64::try_from(k).unwrap_or(i64::MAX)
}

type States = Result<[CartesianState; 2], PropagationError>;

/// The overlap [lo, hi] of tracks `ids`' current steps, in the first's segment seconds u, with that segment and
/// the two states at u; `None` unless both have a step and these overlap.
#[expect(clippy::type_complexity, reason = "a closure borrowing both tracks")]
fn overlap<'t>(
    tracks: &'t mut [Track],
    ids: [SpacecraftId; 2],
) -> Result<Option<(Segment, [f64; 2], impl FnMut(f64) -> States + 't)>, RunError> {
    let [a, b] =
        tracks.get_disjoint_mut(ids.map(|id| id.0 as usize)).map_err(|_| RunError::InvalidPlan)?;
    let (Some([a0, a1]), Some([b0, b1])) = (a.span(), b.span()) else { return Ok(None) };
    let (seg, offset) = (a.at.segment, (a.at.segment.epoch - b.at.segment.epoch).to_seconds());
    let (lo, hi) = (a0.max(b0 - offset), a1.min(b1 - offset));
    let states = move |u: f64| {
        let epoch = seg.epoch + Duration::from_seconds(u);
        Ok([a.interpolate(u, epoch)?, b.interpolate((u + offset).clamp(b0, b1), epoch)?])
    };
    Ok((lo < hi).then_some((seg, [lo, hi], states)))
}

/// The events of `pair` on the overlap of its two tracks' current steps, in the first's segment seconds u, the
/// second's u plus the segments' offset clamped to its step; none unless both have a step. At the shared end of
/// two consecutive overlaps g is read from two steps' dense outputs, which agree to rounding (about 1e-9 m of
/// position, picoseconds), not bit for bit, so a root that close to a step end may be reported twice or not at
/// all; a restore repeats the same evaluations, so it reports the same.
fn search(tracks: &mut [Track], pair: &PairDetector) -> Result<Vec<StateEvent>, RunError> {
    let Some((_, [lo, hi], mut states)) = overlap(tracks, pair.pair)? else { return Ok(vec![]) };
    let g = &pair.function;
    let found = roots(lo, hi, g.max_check(), |u| states(u).map(|[x, y]| g.value(&x, &y)))?;
    let event = |(u, rising)| {
        let (spacecraft, other) = (pair.pair[0], Some(pair.pair[1]));
        Ok(StateEvent { spacecraft, detector: pair.id, rising, state: states(u)?[0], other })
    };
    found.into_iter().map(event).collect()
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
    constraints: &'a [Constraint],
    /// Calls not yet folded, its own and its ranges', in time order per constraint.
    calls: Vec<Call>,
}

/// Where the segment ends: the next event's epoch, the stop of the active burn or the plan's end, first of them.
fn segment_end(events: &[Event], end: Epoch, next_event: usize, burn_stop: Option<Epoch>) -> Epoch {
    events.get(next_event).map_or(end, Event::epoch).min(burn_stop.unwrap_or(end))
}

/// The track at the start of the segment from `s` with transition matrix `phi` and attitude `a`, before its first
/// step; the attitude integrates from `a`'s unit quaternion with the inertia at `propellant` (ADR 0049).
/// `sub` is copied through.
pub(crate) fn segment_at(
    events: &[Event],
    end: Epoch,
    (s, phi, a, sub): (
        &CartesianState,
        Option<Matrix6<f64>>,
        Option<Attitude>,
        Option<SubsystemState>,
    ),
    craft: &SpacecraftConfig,
    propellant: f64,
    burn: Option<(Thrust, Epoch)>,
    next_event: usize,
) -> SpacecraftCheckpoint {
    let burn_stop = burn.map(|b| b.1);
    SpacecraftCheckpoint {
        segment: Segment {
            epoch: s.epoch,
            frame: s.frame,
            mass: craft.dry_mass + propellant,
            thrust: burn.map(|b| b.0),
            drag: craft.drag,
            radiation: craft.radiation,
            inertia: craft.mass_properties.map(|m| m.at(propellant)),
            flight: None,
        },
        segment_end: segment_end(events, end, next_event, burn_stop),
        step_start: Checkpoint {
            t: 0.0,
            y: s.to_vector(),
            h: 0.0,
            phi,
            attitude: a.map(|a| RawAttitude {
                q: a.orientation.into_inner(),
                rate: a.rate,
                h: 0.0,
            }),
        },
        propellant,
        next_event,
        burn_stop,
        subsystems: sub,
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

    /// Writes into `s` the state at `epoch`, after the events at or before it; `epoch` is at or after every
    /// earlier request. Its covariance is the plan's propagated from the plan start (ADR 0036).
    fn state_at(
        &mut self,
        plan: &Plan,
        epoch: Epoch,
        craft: &SpacecraftConfig,
        s: &mut SpacecraftState,
    ) -> Result<(), RunError> {
        while self.step_before(plan, epoch, craft)? {}
        s.orbit = self.in_segment(epoch)?;
        s.propellant_mass = self.propellant_at(epoch);
        s.attitude = self.attitude(epoch)?;
        if let Some(phi) = self.transition(epoch)? {
            let p0 = plan.world.state().spacecraft[self.id.0 as usize].covariance;
            s.covariance = p0.map(|p0| p0.propagate(&phi));
        }
        Ok(())
    }

    /// Takes the step [`Track::state_at`] at `epoch` takes next, after crossing the boundaries before it;
    /// `false` if it takes none, the boundaries at `epoch` crossed.
    fn step_before(
        &mut self,
        plan: &Plan,
        epoch: Epoch,
        craft: &SpacecraftConfig,
    ) -> Result<bool, RunError> {
        loop {
            let t = (epoch.min(self.at.segment_end) - self.at.segment.epoch).to_seconds();
            if self.propagator.checkpoint().t < t {
                self.step()?;
                return Ok(true);
            }
            // A boundary is a pending event or the end of a thrusting segment of positive length.
            let boundary = self.at.next_event < self.events.len()
                || (self.at.segment.thrust.is_some()
                    && self.at.segment.epoch < self.at.segment_end);
            if epoch < self.at.segment_end || !boundary {
                return Ok(false);
            }
            let (mut s, mut phi) =
                (self.in_segment(self.at.segment_end)?, self.transition(self.at.segment_end)?);
            let (left, a) =
                (self.propellant_at(self.at.segment_end), self.attitude(self.at.segment_end)?);
            let seg = self.at.segment;
            let mut burn =
                (self.at.burn_stop.filter(|&e| e > s.epoch)).zip(seg.thrust).map(|(e, t)| (t, e));
            while let Some(e) = self.events.get(self.at.next_event).filter(|e| e.epoch() == s.epoch)
            {
                match e {
                    Event::Maneuver(_, m) => {
                        let m = a.map_or(*m, |a| m.to_inertial(&a.orientation));
                        phi = phi.map(|phi| m.jacobian(&s).map(|j| j * phi)).transpose()?;
                        s = m.apply(&s)?;
                    }
                    Event::Burn(_, b) => {
                        burn = Some(b.stop(left)).filter(|&e| e > s.epoch).map(|e| (b.thrust, e));
                    }
                    Event::Command(..) | Event::Failure(..) => {
                        unreachable!("the plan check in `track` refuses commands and failures")
                    }
                }
                self.at.next_event += 1;
            }
            let next = self.at.next_event;
            self.at = segment_at(
                &self.events,
                plan.end,
                (&s, phi, a, self.at.subsystems),
                craft,
                left,
                burn,
                next,
            );
            self.propagator = restore((plan, self.id), self.forces, &self.at)?;
        }
    }

    fn step(&mut self) -> Result<(), PropagationError> {
        // A retaken step keeps its original start: `restore` clamps its step size to the segment end.
        let before = self.propagator.checkpoint();
        if before.t > self.at.step_start.t {
            self.at.step_start = before;
        }
        self.propagator.step()?;
        self.locate()?;
        if self.constraints.is_empty() { Ok(()) } else { self.margins() }
    }

    /// Keeps one call of each of its constraints but ranges on the step just taken.
    fn margins(&mut self) -> Result<(), PropagationError> {
        let (own, id) = (self.constraints.iter().enumerate(), self.id);
        for (c, k) in own.filter(|(_, k)| k.spacecraft == id && k.range().is_none()) {
            let (seg, Some(span)) = (self.at.segment, self.span()) else { break };
            let g = |t| {
                let x = self.interpolate(t, seg.epoch + Duration::from_seconds(t))?;
                Ok(k.margin(&seg, t, &x, None))
            };
            let call = Call::new(k, c, seg.epoch, span, g)?;
            self.calls.push(call);
        }
        Ok(())
    }

    /// The state at `t` s since the segment epoch, within the current step, labelled `epoch`.
    fn interpolate(&mut self, t: f64, epoch: Epoch) -> Result<CartesianState, PropagationError> {
        let y = self.propagator.interpolate(t)?;
        Ok(CartesianState {
            epoch,
            frame: self.at.segment.frame,
            position: y.fixed_rows::<3>(0).into(),
            velocity: y.fixed_rows::<3>(3).into(),
        })
    }

    /// The current step's start and end, s since the segment epoch; `None` before the segment's first step.
    fn span(&self) -> Option<[f64; 2]> {
        let [a, b] = [self.at.step_start.t, self.propagator.checkpoint().t];
        (a < b).then_some([a, b])
    }

    /// The state at `epoch` in the current segment, which a step taken contains.
    #[expect(clippy::float_cmp, reason = "at the step end, or before any step, take its state")]
    fn in_segment(&mut self, epoch: Epoch) -> Result<CartesianState, RunError> {
        // Seconds since the segment epoch; at `segment_end` this is the propagator's `dt`, bit for bit.
        let t = (epoch - self.at.segment.epoch).to_seconds();
        let reached = self.propagator.checkpoint();
        let y = if reached.t == t { reached.y } else { self.propagator.interpolate(t)? };
        Ok(CartesianState {
            epoch,
            frame: self.at.segment.frame,
            position: y.fixed_rows::<3>(0).into(),
            velocity: y.fixed_rows::<3>(3).into(),
        })
    }

    /// The attitude at `epoch` in the current segment, which a step taken contains; before the segment's first
    /// step, its start's, whose quaternion is the stored unit one.
    fn attitude(&mut self, epoch: Epoch) -> Result<Option<Attitude>, RunError> {
        let Some(a) = self.at.step_start.attitude else { return Ok(None) };
        if self.span().is_none() {
            return Ok(Some(Attitude {
                orientation: UnitQuaternion::new_unchecked(a.q),
                rate: a.rate,
            }));
        }
        Ok(self.propagator.attitude((epoch - self.at.segment.epoch).to_seconds())?)
    }

    /// Phi at `epoch` in the current segment, as [`Track::in_segment`]; `None` without a covariance.
    #[expect(clippy::float_cmp, reason = "at the step end, or before any step, take its matrix")]
    fn transition(&mut self, epoch: Epoch) -> Result<Option<Matrix6<f64>>, RunError> {
        if self.at.step_start.phi.is_none() {
            return Ok(None);
        }
        let t = (epoch - self.at.segment.epoch).to_seconds();
        let reached = self.propagator.checkpoint();
        Ok(if reached.t == t { reached.phi } else { self.propagator.transition(t)? })
    }

    /// Keeps every root of every detector in the step just taken, by epoch, then the detector's place.
    fn locate(&mut self) -> Result<(), PropagationError> {
        let (seg, detectors, mut found) = (self.at.segment, self.detectors, Vec::new());
        for (d, det) in detectors.iter().enumerate() {
            for (t, rising) in self.propagator.locate(&*det.function)? {
                let state = self.interpolate(t, seg.epoch + Duration::from_seconds(t))?;
                let event = StateEvent {
                    spacecraft: self.id,
                    detector: det.id,
                    rising,
                    state,
                    other: None,
                };
                found.push((d, event));
            }
        }
        found.sort_by_key(|(d, e)| (e.state.epoch, *d));
        self.pending.extend(found.into_iter().map(|(_, e)| e));
        Ok(())
    }
}

/// Spacecraft `i`'s track, from its own events and, when resuming, its checkpoint `at`.
fn track<'a>(
    plan: &Plan,
    i: usize,
    (forces, detectors): (&'a [Box<dyn ForceModel>], &'a [Detector]),
    at: Option<&SpacecraftCheckpoint>,
) -> Result<Track<'a>, RunError> {
    let (orbit, config) = (&plan.world.state().spacecraft[i], &plan.world.config()[i]);
    let events: Vec<_> = (plan.schedule.events().iter())
        .filter(|e| e.spacecraft().0 as usize == i)
        .copied()
        .collect();
    let burns: Vec<_> = (events.iter())
        .filter_map(|e| if let Event::Burn(_, b) = e { Some(b) } else { None })
        .collect();
    let overlap = burns.windows(2).any(|w| w[1].start < w[0].start + w[0].duration);
    // Body axes need an attitude; a body burn's joint segment carries no Phi (ADR 0049).
    let unfit = |axes, burn: bool| {
        axes == Axes::Body && (orbit.attitude.is_none() || burn && orbit.covariance.is_some())
    };
    let body = events.iter().any(|e| match e {
        Event::Maneuver(_, m) => unfit(m.axes, false),
        Event::Burn(_, b) => unfit(b.thrust.axes, true),
        Event::Command(..) | Event::Failure(..) => false,
    });
    let subsystem_event =
        events.iter().any(|e| matches!(e, Event::Command(..) | Event::Failure(..)));
    if overlap || body || subsystem_event || (!burns.is_empty() && config.dry_mass <= 0.0) {
        return Err(RunError::InvalidPlan);
    }
    // The plan start is Phi's origin (ADR 0036).
    let start = (
        &orbit.orbit,
        orbit.covariance.map(|_| Matrix6::identity()),
        orbit.attitude,
        orbit.subsystems,
    );
    let at = at.map_or_else(
        || segment_at(&events, plan.end, start, config, orbit.propellant_mass, None, 0),
        |t| {
            let end = segment_end(&events, plan.end, t.next_event, t.burn_stop);
            SpacecraftCheckpoint { segment_end: end, ..*t }
        },
    );
    let id = SpacecraftId(u32::try_from(i).map_err(|_| RunError::InvalidPlan)?);
    let propagator = restore((plan, id), forces, &at)?;
    let (pending, constraints, calls) = (vec![], &[][..], vec![]);
    Ok(Track { id, forces, detectors, pending, events, propagator, at, constraints, calls })
}

/// Spacecraft `i`'s Phi at `epoch` in the step its checkpoint `at` holds, that step retaken.
pub(crate) fn transition_at(
    plan: &Plan,
    i: usize,
    forces: &[Box<dyn ForceModel>],
    at: &SpacecraftCheckpoint,
    epoch: Epoch,
) -> Result<Option<Matrix6<f64>>, RunError> {
    let mut track = track(plan, i, (forces, &[]), Some(at))?;
    while track.step_before(plan, epoch, &plan.world.config()[i])? {}
    track.transition(epoch)
}

impl<'a> Run<'a> {
    /// Starts `plan` at its world; `forces[i]` act on `SpacecraftId(i)` and `detectors[i]` observe it
    /// (`&[]` for no detectors at all).
    pub fn new(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
    ) -> Result<Self, RunError> {
        Self::build(plan, forces, detectors, pairs, None)
    }

    /// Continues `plan` from a [`Run::checkpoint`] of a run with the same plan and forces. The detectors
    /// may differ: events are reported from the checkpoint on, none twice and none missing.
    pub fn resume(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
        at: RunCheckpoint,
    ) -> Result<Self, RunError> {
        Self::build(plan, forces, detectors, pairs, Some(at))
    }

    /// Starts `plan`, or continues it from `at`, with `environment[i]` seen by the subsystems of
    /// `SpacecraftId(i)` (`&[]` when no spacecraft has subsystems); [`Run::new`] and [`Run::resume`] are this
    /// with `&[]` (ADR 0050, "Amendment: the integration", item 8).
    pub fn with_subsystems(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
        environment: &'a [apsis_core::subsystem::Environment],
        at: Option<RunCheckpoint>,
    ) -> Result<Self, RunError> {
        unimplemented!()
    }

    /// The subsystem changes found by the last [`Run::next_sample`], by epoch then spacecraft.
    pub fn changes(&self) -> &[crate::subsystem::Change] {
        unimplemented!()
    }

    fn build(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
        at: Option<RunCheckpoint>,
    ) -> Result<Self, RunError> {
        let (orbits, config) = (&plan.world.state().spacecraft, plan.world.config());
        let n = orbits.len();
        let start = orbits.first().ok_or(RunError::InvalidPlan)?.orbit.epoch;
        let span = start..=plan.end;
        let placed = |e: &Event| span.contains(&e.epoch()) && (e.spacecraft().0 as usize) < n;
        let paired =
            |p: &PairDetector| p.pair[0] != p.pair[1] && p.pair.iter().all(|i| (i.0 as usize) < n);
        let invalid = span.is_empty()
            || plan.output <= Duration::ZERO
            || orbits.iter().any(|o| o.orbit.epoch != start)
            || !plan.schedule.events().iter().all(placed)
            || forces.len() != n
            || !(detectors.is_empty() || detectors.len() == n)
            || at.as_ref().is_some_and(|a| a.spacecraft.len() != n)
            || !pairs.iter().all(paired)
            || config.iter().any(|c| c.subsystems.is_some());
        if invalid {
            return Err(RunError::InvalidPlan);
        }
        let tallies = at.as_ref().map_or(vec![], |a| a.constraints.clone());
        let (world, tracked, next_sample) = match at {
            Some(a) => (World::new(config.clone(), a.world), Some(a.spacecraft), a.next_sample),
            None => (Ok(plan.world.clone()), None, 0),
        };
        let tracks = (0..n)
            .map(|i| {
                let found = detectors.get(i).map_or(&[][..], Vec::as_slice);
                track(&plan, i, (&forces[i], found), tracked.as_ref().map(|t| &t[i]))
            })
            .collect::<Result<_, RunError>>()?;
        let world = world.map_err(|_| RunError::InvalidPlan)?;
        let delivered = next_sample.checked_sub(1).map(|k| sample_epoch(&plan, start, k));
        let done = delivered.is_some_and(|e| e > plan.end);
        let delivered = delivered.map(|e| e.min(plan.end));
        let digest =
            Sha256::digest(postcard::to_allocvec(&plan).map_err(|_| RunError::InvalidPlan)?).into();
        Ok(Self {
            plan,
            start,
            world,
            tracks,
            next_sample,
            events: vec![],
            delivered,
            done,
            forces,
            detectors,
            pairs,
            digest,
            paired: vec![],
            cancel: None,
            constraints: &[],
            tallies,
            violations: vec![],
            sampled: false,
            folded: delivered,
        })
    }

    /// The world state at the next sample epoch, events at it applied; `None` once past the plan's end.
    /// The first call that returns `None` advances the world to the plan's end as [`Run::finish`] does.
    /// Each call also delivers the state events after the previous call's epoch and at or before its own
    /// (the plan's end for the first call that returns `None`), to read with [`Run::events`].
    pub fn next_sample(&mut self) -> Result<Option<&WorldState>, RunError> {
        if self.cancel.is_some_and(|f| f.load(Relaxed)) {
            return Err(RunError::Cancelled);
        }
        self.events.clear();
        self.violations.clear();
        self.sampled = true;
        if self.done {
            return Ok(None);
        }
        let epoch = sample_epoch(&self.plan, self.start, self.next_sample);
        let past = epoch > self.plan.end;
        let point = if past { self.plan.end } else { epoch };
        self.advance(point)?;
        let (from, m) = (self.delivered, self.paired.partition_point(|e| e.1.state.epoch <= point));
        let tracks = self.tracks.iter_mut().flat_map(|t| {
            let m = t.pending.partition_point(|e| e.state.epoch <= point);
            t.pending.drain(..m)
        });
        let due = tracks.chain(self.paired.drain(..m).map(|e| e.1));
        self.events.extend(due.filter(|e| from.is_none_or(|d| e.state.epoch > d)));
        self.events.sort_by_key(|e| e.state.epoch);
        if !self.constraints.is_empty() {
            self.deliver(point, past);
        }
        (self.next_sample, self.delivered, self.done) = (self.next_sample + 1, Some(point), past);
        Ok((!past).then(|| self.world.state()))
    }

    /// `id`'s Phi at `epoch` from the plan start, `epoch` not before an earlier call's; `None` without a
    /// covariance. Its track steps alone: the world is written at the next sample.
    pub(crate) fn transition(
        &mut self,
        id: SpacecraftId,
        epoch: Epoch,
    ) -> Result<Option<Matrix6<f64>>, RunError> {
        let i = id.0 as usize;
        let track = self.tracks.get_mut(i).ok_or(BranchError::Spacecraft)?;
        while track.step_before(&self.plan, epoch, &self.world.config()[i])? {}
        track.transition(epoch)
    }

    /// Makes [`Run::next_sample`] return [`RunError::Cancelled`] once `flag` is set; a sample in progress finishes.
    pub fn cancel_on(&mut self, flag: &'a AtomicBool) {
        self.cancel = Some(flag);
    }

    /// The state events the last [`Run::next_sample`] call delivered, by epoch; at one epoch the detectors'
    /// first, by spacecraft id and the detector's place in its list, then the pairs', by the pair's place.
    /// Empty before the first call.
    #[must_use]
    pub fn events(&self) -> &[StateEvent] {
        &self.events
    }

    /// Watches these constraints from here on (ADR 0054); refused after a [`Run::next_sample`] call.
    pub fn constrain(&mut self, c: &'a [Constraint]) -> Result<(), RunError> {
        let frames: Vec<_> =
            self.plan.world.state().spacecraft.iter().map(|s| s.orbit.frame).collect();
        let tallied = self.tallies.is_empty() || self.tallies.len() == c.len();
        let fine = c.iter().all(|k| k.valid(self.plan.end - self.start, &frames));
        if self.sampled || !tallied || !fine {
            return Err(RunError::InvalidPlan);
        }
        if self.tallies.is_empty() {
            (self.tallies, self.folded) = (vec![Tally::default(); c.len()], None);
        }
        self.constraints = c;
        self.tracks.iter_mut().for_each(|t| t.constraints = c);
        Ok(())
    }

    /// The violations the last [`Run::next_sample`] call ended, by constraint, then as emitted.
    #[must_use]
    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }

    /// Each constraint's least margin and its epoch, as of the last [`Run::next_sample`] call.
    #[must_use]
    pub fn least(&self) -> Vec<Option<(f64, Epoch)>> {
        self.tallies.iter().map(Tally::least).collect()
    }

    /// Folds by constraint each call ending by `point`, but retaken ones the tallies hold; `past`: closes them.
    fn deliver(&mut self, point: Epoch, past: bool) {
        let tracks = self.tracks.iter_mut();
        let calls: Vec<_> =
            tracks.flat_map(|t| t.calls.extract_if(.., |c| c.end <= point)).collect();
        let (start, from) = (self.start.to_time_scale(TimeScale::ET), self.folded);
        for (c, (k, tally)) in self.constraints.iter().zip(&mut self.tallies).enumerate() {
            let f = match k.limit {
                Limit::Band(..) => Fold::Level,
                Limit::LongestGap(_, l) | Limit::LongestEclipse(_, l) => Fold::Longest(l),
                Limit::LeastContactPerDay(_, l) => Fold::Daily(l, start),
            };
            for x in calls.iter().filter(|x| x.place == c && from.is_none_or(|d| x.end > d)) {
                self.violations.extend(tally.fold(f, c, x.epoch, x.negative, &x.pieces));
            }
            self.violations.extend(past.then(|| tally.close(f, c, self.plan.end)).flatten());
        }
    }

    /// Where the run is, to [`Run::resume`] from.
    #[must_use]
    pub fn checkpoint(&self) -> RunCheckpoint {
        RunCheckpoint {
            world: self.world.state().clone(),
            spacecraft: self.tracks.iter().map(|t| t.at).collect(),
            next_sample: self.next_sample,
            constraints: self.tallies.clone(),
        }
    }

    /// The plan's digest and the last sample's epoch, to test a branch's [`Provenance`] against.
    #[must_use]
    pub fn origin(&self) -> Origin {
        Origin { plan: self.digest, fork: self.delivered }
    }

    /// A branch from the last sample delivered; `None` before the first and once [`Run::next_sample`] has returned
    /// `None`. It borrows the slices this run was given, not the run.
    #[must_use]
    pub fn fork(&self) -> Option<Branch<'a>> {
        self.delivered.filter(|_| !self.done).map(|t0| Branch {
            t0,
            plan: self.plan.clone(),
            at: self.checkpoint(),
            forces: self.forces,
            detectors: self.detectors,
            pairs: self.pairs,
            constraints: self.constraints,
            provenance: Provenance { origin: self.origin(), until: None },
        })
    }

    /// The world at the last sample, or the plan's before any; at the plan's end, events there applied, once
    /// [`Run::next_sample`] has returned `None`.
    #[must_use]
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world at the plan's end, after the events there; consumes any samples not yet pulled and drops
    /// undelivered state events.
    pub fn finish(mut self) -> Result<World, RunError> {
        self.advance(self.plan.end)?;
        Ok(self.world)
    }

    /// Advances every spacecraft to `epoch`, tracks in id order once [`Run::interleave`] has stepped them
    /// for any pairs, and writes its orbit into the world.
    fn advance(&mut self, epoch: Epoch) -> Result<(), RunError> {
        if !self.pairs.is_empty() || self.constraints.iter().any(|k| k.range().is_some()) {
            self.interleave(epoch)?;
        }
        let config = Arc::clone(self.world.config());
        for (id, track) in (0..).map(SpacecraftId).zip(&mut self.tracks) {
            if let Some(s) = self.world.spacecraft_mut(id) {
                track.state_at(&self.plan, epoch, &config[id.0 as usize], s)?;
            }
        }
        Ok(())
    }

    /// Steps the track whose step ends earliest, s from the start and ties to the lower id, while that end is
    /// before `epoch`, and after each step searches the pairs and cuts the ranges of the track that stepped.
    fn interleave(&mut self, epoch: Epoch) -> Result<(), RunError> {
        loop {
            let due = self.tracks.iter().enumerate().filter_map(|(i, t)| {
                let (seg, end) = (t.at.segment.epoch, t.propagator.checkpoint().t);
                (end < (epoch - seg).to_seconds())
                    .then(|| (i, (seg - self.start).to_seconds() + end))
            });
            let Some((i, _)) = due.min_by(|a, b| a.1.total_cmp(&b.1)) else { return Ok(()) };
            self.tracks[i].step_before(&self.plan, epoch, &self.world.config()[i])?;
            let id = self.tracks[i].id;
            for (k, pair) in self.pairs.iter().enumerate().filter(|p| p.1.pair.contains(&id)) {
                self.paired.extend(search(&mut self.tracks, pair)?.into_iter().map(|e| (k, e)));
            }
            self.paired.sort_by_key(|(k, e)| (e.state.epoch, *k));
            let ranges = self.constraints.iter().enumerate();
            let ranges = ranges.filter_map(|(c, k)| Some((c, k, [k.spacecraft, k.range()?])));
            for (c, k, ids) in ranges.filter(|r| r.2.contains(&id)) {
                let Some((seg, span, mut states)) = overlap(&mut self.tracks, ids)? else {
                    continue;
                };
                let g = move |u| states(u).map(|[x, y]| k.margin(&seg, u, &x, Some(&y)));
                let call = Call::new(k, c, seg.epoch, span, g)?;
                self.tracks[ids[0].0 as usize].calls.push(call);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::{SpacecraftConfig, SpacecraftState};
    use apsis_core::maneuver::FiniteBurn;
    use apsis_core::{
        force::PointMass,
        frame::FrameId,
        propagator::{Integrator, Method},
    };
    use hifitime::Unit;

    #[test]
    fn a_burn_checks_the_dry_mass_of_its_own_spacecraft_only() {
        let epoch = Epoch::from_et_seconds(0.0);
        let (position, velocity) = ([7.0e6, 0.0, 0.0], [0.0, 7.5e3, 0.0]);
        let frame = FrameId::EARTH_J2000;
        let orbit =
            CartesianState { epoch, frame, position: position.into(), velocity: velocity.into() };
        let config = [0.0, 1.0].map(|dry_mass| SpacecraftConfig {
            name: "s".into(),
            dry_mass,
            drag: None,
            radiation: None,
            integrator: Integrator {
                method: Method::Dop853 { rtol: 1e-9, atol: 1e-9 },
                max_steps: 1000,
            },
            mass_properties: None,
            subsystems: None,
        });
        let spacecraft = vec![
            SpacecraftState {
                orbit,
                propellant_mass: 1.0,
                covariance: None,
                attitude: None,
                subsystems: None
            };
            2
        ];
        let thrust = Thrust { force: [1.0, 0.0, 0.0].into(), isp: 300.0, axes: Axes::Rtn };
        let burn = FiniteBurn { start: epoch, duration: Unit::Second * 1, thrust };
        let plan = |id| Plan {
            world: World::new(config.clone().into(), WorldState { spacecraft: spacecraft.clone() })
                .expect("equal lengths"),
            end: epoch + Unit::Second * 10,
            output: Unit::Second * 1,
            schedule: Schedule::new(vec![Event::Burn(SpacecraftId(id), burn)]),
        };
        let forces: Vec<Vec<Box<dyn ForceModel>>> =
            (0..2).map(|_| vec![Box::new(PointMass { mu: 3.986e14 }) as _]).collect();
        assert_eq!(Run::new(plan(0), &forces, &[], &[]).err(), Some(RunError::InvalidPlan));
        assert!(Run::new(plan(1), &forces, &[], &[]).is_ok());
    }
}
