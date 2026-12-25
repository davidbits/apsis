//! The run loop over a world (ADRs 0011, 0015 and 0021): one track per spacecraft. Samples are read from the dense
//! output of the step that contains them, so they never cut a step and a trajectory is the same at any output
//! rate and whatever else is in the world. A track's segment ends at its spacecraft's next event epoch or the
//! plan's end; the propagator lands on it exactly, the events there apply in schedule order, and a new segment
//! starts from their result. State-event detectors only observe: after each step a track locates their roots
//! and holds them until a call to [`Run::next_sample`] delivers them. With a [`PairDetector`] the tracks step
//! interleaved, the one whose step ends earliest first, and each pair is searched on the overlap of its two
//! current steps whenever one of them steps (ADR 0033).
//! Constraints (ADR 0054) are cut on the same steps and overlaps and folded by the call that reaches a cut's end.
//! Subsystems (ADR 0050) are integrated over each step once it is taken, on its dense output: they touch the orbit
//! only by skipping maneuvers and burns and ending a burn. At one epoch their changes come first, then commands and
//! failures, then maneuvers and burns, then the controller's sample, then the output's. With an array fixed to the body
//! they are integrated over each piece of the attitude, on the attitude the craft has there (ADR 0053).
//! A controlled craft's attitude follows each orbit step in pieces, cut at the controller's samples and its pulses' ends
//! (ADR 0053, "Amendment: the loop", item 3); outside a step it is level with the orbit.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::branch::{Branch, BranchError, Origin, Provenance};
use crate::constraint::{Call, Constraint, Fold, Level, Limit, Tally, Violation};
use crate::control::{Loop, bit, first, has, holds};
use crate::schedule::{Action, Event, Fate, Outcome, Schedule, et};
use crate::subsystem::{Bus, Change, Health, Sky, Sub, contact, fixed, valid, value};
use crate::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use apsis_core::attitude::Attitude;
use apsis_core::control::{Command, ControlState};
use apsis_core::event::Discs;
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::{Axes, ManeuverError, Thrust, rtn_to_inertial};
use apsis_core::propagator::{
    Checkpoint, EventFunction, PropagationError, Propagator, RawAttitude, roots,
};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{Environment, Failure, SubsystemState};
use hifitime::{Duration, Epoch, TimeScale};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    cell::RefCell,
    cmp::min_by_key,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    },
};

/// Bound on the visible fraction of an interpolated Sun: a quadratic over a substep, h <= 60 s, errs by |jerk| h^3 / 125,
/// 2e-6 m from the Earth and 0.2 m from Phobos, so by 1e-12 rad and 2e-10 of the disc.
const SLACK: f64 = 1e-8;

/// Most a craft with an array fixed to it turns in a substep of h s, rad: h w, and h sqrt(w') as its rate w changes. About
/// what the RTN axes of a low orbit do in 60 s (ADR 0050). For a turn about one axis at a constant w', Simpson's rule on
/// cos(angle) then errs by h^4 (w^4 + 6 w^2 w' + 3 w'^2) / 2880, at most TURN^4 / 288 = 8.4e-8 of the power; a tumble
/// adds terms in w'' and w''' that this leaves out.
const TURN: f64 = 0.07;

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

impl Plan {
    /// When part `id` leaves its stack; `None` if the schedule never separates it.
    #[must_use]
    pub fn separation(&self, id: SpacecraftId) -> Option<Epoch> {
        self.schedule.events().iter().find_map(|e| match *e {
            Event::Ascent(_, t, Action::Separate(part)) if part == id => Some(t),
            _ => None,
        })
    }
}

/// [`StateEvent::detector`] of a craft's fall to the ground (ADR 0051).
pub const IMPACT: u32 = u32::MAX;

/// A controller's sample in force (ADR 0053).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Held {
    /// Index k of the next sample; the other fields are sample k - 1's, and before the first: zero commands, the
    /// initial state and no error.
    pub next: u64,
    /// The actuator commands.
    pub command: Command,
    /// The state at that sample.
    pub state: ControlState,
    /// Pointing error, rad; `None` without a target.
    pub error: Option<f64>,
}

/// Where one spacecraft's track is.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpacecraftCheckpoint {
    /// The current integration segment.
    pub segment: Segment,
    /// Where the current segment ends: this spacecraft's next maneuver or burn, the stop of its active burn, at
    /// a thruster failure if that is earlier, or the plan's end, whichever is first.
    pub segment_end: Epoch,
    /// The propagator checkpoint from before its current step; `resume` retakes that step.
    pub step_start: Checkpoint,
    /// Index, among this spacecraft's own maneuvers and burns in schedule order, of the next to apply.
    pub next_event: usize,
    /// When the active burn stops, fixed when it started; `None` while coasting.
    pub burn_stop: Option<Epoch>,
    /// Propellant mass at the start of the current segment, kg.
    pub propellant: f64,
    /// Subsystem state at `step_start`; `None` without subsystems.
    pub subsystems: Option<SubsystemState>,
    /// The controller's sample at `step_start`, before one due there; `None` without a control.
    pub control: Option<Held>,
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
    /// names one without an attitude, a body-axes burn one with a covariance, a pair names a spacecraft not
    /// in the world or one spacecraft twice, or a spacecraft's subsystems, their state, its environment, its
    /// commands or its failures are refused (ADR 0050, "Amendment: the integration", item 8), or its control, that
    /// control's state, hold or failures (ADR 0053, "Amendment: the loop", item 3): an id from 4095 on, no environment; or
    /// an array has a `normal_body` without a control or off unit by 1e-9; or a spacecraft has a `vehicle` or an event
    /// is [`Event::Ascent`], which no run flies yet.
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
    environment: &'a [Environment],
    changes: Vec<Change>,
    outcomes: Vec<Outcome>,
    digest: [u8; 32],
    /// Located pair events not yet delivered, with their pair's place, by epoch and then that place.
    paired: Vec<(usize, StateEvent)>,
    cancel: Option<&'a AtomicBool>,
    constraints: &'a [Constraint],
    tallies: Vec<Tally>,
    violations: Vec<Violation>,
    sampled: bool,
    /// The last delivery before a resume: calls ending by it are in the tallies or before their first epoch.
    folded: Option<Epoch>,
}

/// `plan` with its epochs in ET (ADR 0003), as its schedule's are: a difference of two epochs is counted in the first's
/// scale, so in two scales the times since a segment's start can be ordered otherwise than the epochs.
pub(crate) fn in_et(mut plan: Plan) -> Plan {
    let mut ids = (0..).map(SpacecraftId);
    while let Some(s) = ids.next().and_then(|id| plan.world.spacecraft_mut(id)) {
        s.orbit.epoch = s.orbit.epoch.to_time_scale(TimeScale::ET);
    }
    plan.end = plan.end.to_time_scale(TimeScale::ET);
    plan
}

/// Sample `k`'s epoch, or the plan's end if that is earlier, and whether it is.
fn sample_epoch(plan: &Plan, start: Epoch, k: u64) -> (Epoch, bool) {
    let epoch = start + plan.output * i64::try_from(k).unwrap_or(i64::MAX);
    if et(epoch) > et(plan.end) { (plan.end, true) } else { (epoch, false) }
}

/// The span [a, b], s past `epoch`, from the tallies' `first` epoch on; `None` if it ends by then.
fn clip([a, b]: [f64; 2], epoch: Epoch, first: Option<Epoch>) -> Option<[f64; 2]> {
    let a = first.map_or(a, |f| a.max((f - epoch).to_seconds()));
    (a < b).then_some([a, b])
}

type Res<T> = Result<T, PropagationError>;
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
    /// Its maneuvers and burns.
    events: Vec<Event>,
    /// Its commands and failures, but its wheels' and couples', which `control` has.
    acts: Vec<Event>,
    propagator: Propagator<'a>,
    at: SpacecraftCheckpoint,
    constraints: &'a [Constraint],
    /// The tallies' first epoch, the same for all: calls begin no earlier. `None` before any piece of a whole run.
    first: Option<Epoch>,
    /// Calls not yet folded, its own and its ranges', in time order per constraint.
    calls: Vec<Call>,
    /// `None` without subsystems.
    environment: Option<&'a Environment>,
    /// The substeps of the current step and its end; before the segment's first step, the segment's start.
    subs: Vec<Sub>,
    /// The Sun from the centre, m, at each time `operate` read it in the current step; `margins` puts them in time order.
    /// Empty for an array fixed to the body: [`SLACK`] does not bound an interpolated attitude, so [`Track::bounds`] is
    /// `None` and its margins are read exactly.
    suns: Vec<(f64, Vector3<f64>)>,
    /// Subsystem changes not yet delivered, in epoch order.
    changes: Vec<Change>,
    /// Outcomes not yet delivered, by end.
    outcomes: Vec<Outcome>,
    /// `None` without a control.
    control: Option<Loop>,
}

/// Where the segment ends: the next maneuver or burn, the stop of the active burn, which a thruster failure in
/// `acts` brings forward, or the plan's end, first of them.
fn segment_end(
    (events, acts): (&[Event], &[Event]),
    end: Epoch,
    next_event: usize,
    burn_stop: Option<Epoch>,
) -> Epoch {
    let failed = |e: &&Event| matches!(e, Event::Failure(_, _, Failure::Thruster));
    let stop = burn_stop.map_or(end, |b| {
        acts.iter().find(failed).map_or(b, |e| min_by_key(b, e.epoch(), |&e| et(e)))
    });
    min_by_key(events.get(next_event).map_or(end, Event::epoch), stop, |&e| et(e))
}

/// The subsystems at `at.step_start`, their health from the failures in `acts` up to there.
fn sub_at(acts: &[Event], at: &SpacecraftCheckpoint) -> Option<Sub> {
    let (z, t) = (at.subsystems?, at.step_start.t);
    let failures = acts.iter().filter_map(|e| match *e {
        Event::Failure(_, u, f) if (u - at.segment.epoch).to_seconds() <= t => Some(f),
        _ => None,
    });
    Some(Sub { t, z, health: Health::of(&failures.collect::<Vec<_>>()), contact: false })
}

/// What `e` gives a craft at y = [r; v], `t` s past `s.epoch`; NaN for the Sun if it is lost, and for RTN axes
/// that a rectilinear orbit does not define.
pub(crate) fn sky(e: &Environment, s: &Segment, t: f64, y: &Vector6<f64>) -> Sky {
    let (position, velocity) = (y.fixed_rows::<3>(0).into(), y.fixed_rows::<3>(3).into());
    let orbit = CartesianState { epoch: s.epoch, frame: s.frame, position, velocity };
    let (sun, lit) = e.sunlight.at(s, t, y).unwrap_or((Vector3::repeat(f64::NAN), f64::NAN));
    Sky { sun, lit, rtn: rtn_to_inertial(&orbit).unwrap_or(Matrix3::repeat(f64::NAN)) }
}

/// `sky` seen from the attitude `p` has at `t` s in its step.
#[expect(clippy::float_cmp, reason = "at the attitude's own time, take it as accepted")]
fn turned(sky: Sky, p: &mut Propagator, t: f64) -> Res<Sky> {
    let reached = p.heading().filter(|h| h.0 == t).map(|h| h.1);
    let a = if reached.is_some() { reached } else { p.attitude(t)? };
    Ok(a.map_or(sky, |a| sky.seen_from(&a)))
}

/// a <= b, counted in tests.
fn ordered(a: f64, b: f64) -> bool {
    #[cfg(test)]
    tests::COMPARED.set(tests::COMPARED.get() + 1);
    a <= b
}

/// `call` on g(q, q), for q between the two bounds of `read(t, exact)`, equal if `exact`; g rises in its first argument
/// and falls in its second, rounding included, so g(a, b) and g(b, a) are its ends for q between a and b. `pieces`
/// only compares g with g and with 0, after [`Call::new`]'s lift, which keeps their order and a g of 0 met: while no two
/// reads overlap, unless both are exact, the low ends take it the way g does; else all are read exactly. The values
/// kept are.
#[expect(clippy::float_cmp, reason = "one read a time, bit for bit")]
fn certain(
    g: impl Fn(f64, f64) -> f64,
    mut read: impl FnMut(f64, bool) -> Res<[f64; 2]>,
    call: impl Fn(&mut dyn FnMut(f64) -> Res<f64>) -> Res<Call>,
) -> Res<Call> {
    let mut reads = vec![];
    let mut found = call(&mut |t| {
        let [a, b] = read(t, false)?;
        let (mut low, mut high) = (g(a, b).min(g(b, a)), g(a, b).max(g(b, a)));
        // Bisection's reads are as far apart as from the root: 3 widths keep them clear. Equal ends are exact, at 0 too.
        if low.abs() < 3.0 * (high - low) {
            low = read(t, true).map(|[a, b]| g(a, b))?;
            high = low;
        }
        reads.push((t, low, high));
        Ok(low)
    })?;
    // By low ends, the widest first: a read that overlaps a later one overlaps the next that is not itself again.
    reads.sort_unstable_by(|a, b| a.1.total_cmp(&b.1).then(b.2.total_cmp(&a.2)));
    if reads.windows(2).any(|w| {
        let [(t, low, high), next] = [w[0], w[1]];
        low < high && t != next.0 && ordered(next.1, high)
    }) {
        return call(&mut |t| read(t, true).map(|[a, b]| g(a, b)));
    }
    for p in &mut found.pieces {
        p.value = read(p.at, true).map(|[a, b]| g(a, b))?;
    }
    Ok(found)
}

/// What a segment starts from: the orbit, the transition matrix, the attitude, the subsystems and the control's hold.
type Start<'a> = (
    &'a CartesianState,
    Option<Matrix6<f64>>,
    Option<Attitude>,
    Option<SubsystemState>,
    Option<Held>,
);

/// The track at the start of the segment from `s` with transition matrix `phi` and attitude `a`, before its first
/// step; the attitude integrates from `a`'s unit quaternion with the inertia at `propellant` (ADR 0049).
/// `sub` and `held` are copied through.
pub(crate) fn segment_at(
    events: (&[Event], &[Event]),
    end: Epoch,
    (s, phi, a, sub, held): Start,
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
        control: held,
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
    /// The track, refused if a run may not start from its subsystems' state, a checkpoint's if `resumed` (ADR 0050,
    /// "Amendment: the integration", item 8's bounds).
    fn starting(self, craft: &SpacecraftConfig, resumed: bool) -> Result<Self, RunError> {
        let epoch = self.at.segment.epoch;
        let bounded = self.environment.and(craft.subsystems.as_ref()).is_none_or(|config| {
            self.subs.iter().all(|b| Bus { config, id: self.id, epoch }.holds(b, resumed))
        });
        bounded.then_some(self).ok_or(RunError::InvalidPlan)
    }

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
        let t = (epoch - self.at.segment.epoch).to_seconds();
        if let Some(e) = self.environment {
            s.subsystems = self.subsystems(e, t, craft)?;
        }
        if self.control.is_some() {
            self.sample(t, craft)?;
            let segment = &self.at.segment;
            s.control = self.control.as_mut().map(|c| c.state_at(segment, t));
        }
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
            // Not `Epoch`s, whose order is TAI's: no step reaches an `epoch` past the segment's end that it calls equal.
            let seg = self.at.segment;
            let (due, end) = (epoch - seg.epoch, self.at.segment_end - seg.epoch);
            if self.propagator.checkpoint().t < due.min(end).to_seconds() {
                self.step(craft)?;
                return Ok(true);
            }
            // A boundary is a pending event or the end of a thrusting segment of positive length.
            let boundary = self.at.next_event < self.events.len()
                || (seg.thrust.is_some() && end > Duration::ZERO);
            if due < end || !boundary {
                return Ok(false);
            }
            self.cross(plan, craft)?;
        }
    }

    /// Applies what is due at the segment's end, which the propagator has reached, and starts the next segment there.
    fn cross(&mut self, plan: &Plan, craft: &SpacecraftConfig) -> Result<(), RunError> {
        let (mut s, mut phi) =
            (self.in_segment(self.at.segment_end)?, self.transition(self.at.segment_end)?);
        let (left, a) =
            (self.propellant_at(self.at.segment_end), self.attitude(self.at.segment_end)?);
        let sub = self.subs.last().copied();
        let works = sub.is_none_or(|b| b.health.thruster);
        let skipped = craft.subsystems.as_ref().zip(sub).and_then(|(c, b)| {
            let idle = !c.modes[usize::from(b.z.mode)].thrust;
            if works { idle.then_some(Fate::Mode(b.z.mode)) } else { Some(Fate::Failed) }
        });
        let mut burn = (self.at.burn_stop.filter(|&e| works && et(e) > et(s.epoch)))
            .zip(self.at.segment.thrust)
            .map(|(e, t)| (t, e));
        if burn.is_none() {
            self.outcomes.extend(self.burned(Fate::Cut));
        }
        while let Some(e) =
            self.events.get(self.at.next_event).filter(|e| et(e.epoch()) == et(s.epoch))
        {
            let fate = match e {
                Event::Maneuver(_, m) if skipped.is_none() => {
                    let m = a.map_or(*m, |a| m.to_inertial(&a.orientation));
                    phi = phi.map(|phi| m.jacobian(&s).map(|j| j * phi)).transpose()?;
                    s = m.apply(&s)?;
                    Some(Fate::Applied)
                }
                Event::Burn(_, b) if skipped.is_none() => {
                    burn =
                        Some(b.stop(left)).filter(|&e| et(e) > et(s.epoch)).map(|e| (b.thrust, e));
                    burn.is_none().then_some(Fate::Empty)
                }
                // Still ending the segment; `events` holds no command or failure.
                _ => skipped,
            };
            let (spacecraft, index, start) = (self.id, self.at.next_event, s.epoch);
            let outcome = |fate| Outcome { spacecraft, index, start, end: start, fate };
            self.outcomes.extend(fate.map(outcome));
            self.at.next_event += 1;
        }
        let (next, held) = (self.at.next_event, self.control.as_ref().map(Loop::last));
        self.at = segment_at(
            (&self.events, &self.acts),
            plan.end,
            (&s, phi, a, sub.map(|b| b.z), held),
            craft,
            left,
            burn,
            next,
        );
        if s.epoch == plan.end {
            self.outcomes.extend(self.burned(Fate::Open));
        }
        self.propagator = restore((plan, self.id), self.forces, &self.at)?;
        self.subs = sub_at(&self.acts, &self.at).into_iter().collect();
        Ok(())
    }

    /// The outcome at the segment's end of the burn under way there, if any: `early` if that is before its stop.
    fn burned(&self, early: Fate) -> Option<Outcome> {
        let (stop, end) = (self.at.burn_stop?, self.at.segment_end);
        // The last burn begun: burns do not overlap.
        let mut begun = self.events[..self.at.next_event].iter().enumerate().rev();
        let (index, b) = begun.find_map(|(i, e)| match e {
            Event::Burn(_, b) => Some((i, b)),
            _ => None,
        })?;
        let fate = if et(end) < et(stop) {
            early
        } else if et(stop) < et(b.start + b.duration) {
            Fate::Depleted
        } else {
            Fate::Completed
        };
        Some(Outcome { spacecraft: self.id, index, start: b.start, end, fate })
    }

    fn step(&mut self, craft: &SpacecraftConfig) -> Result<(), RunError> {
        // A retaken step keeps its original start: `restore` clamps its step size to the segment end.
        let before = self.propagator.checkpoint();
        if before.t > self.at.step_start.t {
            self.at.step_start = before;
            self.at.subsystems = self.subs.last().map(|b| b.z);
            self.at.control = self.control.as_ref().map(|c| c.before(&self.at.segment, before.t));
        }
        if let Some((c, held)) = self.control.as_mut().zip(self.at.control) {
            c.restart(held);
        }
        let mut rate = self.rate();
        let [mut attitude, orbit] = self.piece(craft)?;
        self.locate()?;
        // Before the later samples, which read the mode it finds.
        let (body, mut cuts, mut last) =
            (craft.subsystems.as_ref().is_some_and(fixed), vec![], None);
        if let Some(e) = self.environment {
            self.subs = sub_at(&self.acts, &self.at).into_iter().collect();
            self.suns.clear();
            cuts = self.cuts(e, craft)?;
            self.operate(e, craft, &cuts, (if body { attitude } else { orbit }, rate), &mut last)?;
        }
        while attitude < orbit {
            rate = self.rate();
            [attitude, _] = self.piece(craft)?;
            if let Some(e) = self.environment.filter(|_| body) {
                self.operate(e, craft, &cuts, (attitude, rate), &mut last)?;
            }
        }
        if !self.constraints.is_empty() {
            self.margins(craft)?;
        }
        Ok(())
    }

    /// Takes the orbit's step unless the attitude is behind it, and the attitude's to the orbit or, with a control, to the
    /// next sample or pulse end after the samples due; the times they have reached, s since the segment epoch.
    fn piece(&mut self, craft: &SpacecraftConfig) -> Result<[f64; 2], RunError> {
        if self.control.is_some()
            && let Some((t, _)) = self.propagator.heading()
        {
            self.sample(t, craft)?;
            if let Some(c) = &self.control {
                return Ok(self.propagator.drive(c.drive(&self.at.segment, t))?);
            }
        }
        self.propagator.step()?;
        Ok([self.propagator.checkpoint().t; 2])
    }

    /// Takes the control's samples due at `t` s, the attitude's own time.
    #[expect(clippy::float_cmp, reason = "level with the orbit, take its state")]
    fn sample(&mut self, t: f64, craft: &SpacecraftConfig) -> Result<(), RunError> {
        let segment = self.at.segment;
        while self.control.as_ref().is_some_and(|c| c.due(&segment, t)) {
            let reached = self.propagator.checkpoint();
            let y = if reached.t == t { reached.y } else { self.propagator.interpolate(t)? };
            let mode = craft.subsystems.as_ref().zip(self.sub(t));
            let mode = mode.map(|(c, b)| &c.modes[usize::from(b.z.mode)]);
            if let Some((c, (_, truth))) = self.control.as_mut().zip(self.propagator.heading()) {
                c.sample((&segment, t), &y, &truth, mode);
            }
        }
        Ok(())
    }

    /// The shadow's edges and the stations' in the orbit's step just taken (ADR 0050).
    fn cuts(&mut self, e: &Environment, craft: &SpacecraftConfig) -> Res<Vec<f64>> {
        let (Some(config), mut cuts) = (&craft.subsystems, vec![]) else { return Ok(vec![]) };
        let lit = config.array.is_some() || config.thermal.is_some();
        let edges = e.sunlight.edges().iter().filter(|_| lit).map(|g| g as &dyn EventFunction);
        for g in edges.chain(e.stations.iter().map(|g| g as _)) {
            cuts.extend(self.propagator.locate(g)?.into_iter().map(|r| r.0));
        }
        Ok(cuts)
    }

    /// The attitude's rate, rad/s; 0 without one.
    fn rate(&self) -> Vector3<f64> {
        self.propagator.heading().map_or(Vector3::zeros(), |h| h.1.rate)
    }

    /// Integrates the subsystems from their last substep to `to` s, in the step just taken, cut at `cuts` and, for an
    /// array fixed to the body, at each [`TURN`] of the attitude's piece, which began at `rate` rad/s. `last` is the last
    /// sky read for one in this step, at the end of its piece, where the next starts.
    #[expect(clippy::float_cmp, reason = "a sky is read again at its own time")]
    fn operate(
        &mut self,
        e: &Environment,
        craft: &SpacecraftConfig,
        cuts: &[f64],
        (to, rate): (f64, Vector3<f64>),
        last: &mut Option<(f64, Sky)>,
    ) -> Result<(), RunError> {
        let (Some(config), Some(start)) = (&craft.subsystems, self.subs.last()) else {
            return Ok(());
        };
        let (seg, body, mut cuts) = (self.at.segment, fixed(config), cuts.to_vec());
        if body {
            // The loads are constant in a piece: its rate is greatest near an end, and changes evenly.
            let end = self.rate();
            let change = ((end - rate).norm() / (to - start.t)).sqrt();
            let part = TURN / rate.norm().max(end.norm()).max(change);
            let turns = (1..).map(|k| start.t + f64::from(k) * part);
            cuts.extend(turns.take_while(|t| (start.t.next_up()..to).contains(t)));
        }
        let path = RefCell::new(&mut self.propagator);
        let y = |t| path.borrow_mut().interpolate(t);
        let contact = |t| Ok(contact(e, &seg, t, &y(t)?));
        let bus = Bus { config, id: self.id, epoch: seg.epoch };
        // Apart from `last`: the middle is read before the start.
        let before = *last;
        let sky = |t| {
            if let Some((_, sky)) = before.filter(|l| l.0 == t) {
                return Ok(sky);
            }
            let y = y(t)?;
            let sky = sky(e, &seg, t, &y);
            if body {
                let sky = turned(sky, &mut path.borrow_mut(), t)?;
                *last = Some((t, sky));
                return Ok(sky);
            }
            self.suns.push((t, sky.sun + y.fixed_rows::<3>(0)));
            Ok(sky)
        };
        self.changes.extend(bus.advance(&mut self.subs, to, &cuts, &self.acts, sky, contact)?);
        Ok(())
    }

    /// The start of the substep that `t` s is in, or of the next at its end.
    fn sub(&self, t: f64) -> Option<Sub> {
        self.subs[..self.subs.partition_point(|b| ordered(b.t, t))].last().copied()
    }

    /// The subsystems at `t` s since the segment epoch, in the current step or at its start, after the acts there.
    fn subsystems(
        &mut self,
        e: &Environment,
        t: f64,
        craft: &SpacecraftConfig,
    ) -> Result<Option<SubsystemState>, PropagationError> {
        let seg = self.at.segment;
        let Some((config, sub)) = craft.subsystems.as_ref().zip(self.sub(t)) else {
            return Ok(None);
        };
        let sky = |t| {
            let sky = sky(e, &seg, t, &self.propagator.interpolate(t)?);
            if fixed(config) { turned(sky, &mut self.propagator, t) } else { Ok(sky) }
        };
        Ok(Some(Bus { config, id: self.id, epoch: seg.epoch }.at(&sub, t, sky)?))
    }

    /// [`Track::subsystems`] with the Sun interpolated in its substep and [`SLACK`] less, then more, of it visible: over
    /// so small a change a quantity moves one way with the light, up or down, so it is between the two. `None` at the
    /// step's end and without a Sun there.
    #[expect(clippy::float_cmp, reason = "the times of `operate`'s reads, bit for bit")]
    fn bounds(&mut self, t: f64, craft: &SpacecraftConfig) -> Res<Option<[SubsystemState; 2]>> {
        let epoch = self.at.segment.epoch;
        let (Some(e), Some(config)) = (self.environment, &craft.subsystems) else {
            return Ok(None);
        };
        let (before, after) = self.subs.split_at(self.subs.partition_point(|b| ordered(b.t, t)));
        let (Some(&b), Some(&n)) = (before.last(), after.first()) else { return Ok(None) };
        let [body, disc] = e.sunlight.radii();
        let suns = &self.suns[self.suns.partition_point(|s| !ordered(b.t, s.0))..];
        let sun = |t| {
            let read = suns.iter().find(|s| ordered(t, s.0));
            read.filter(|s| s.0 == t && s.1.x.is_finite()).map(|s| s.1)
        };
        let suns = [b.t, f64::midpoint(b.t, n.t), n.t].map(sun);
        let [Some(s0), Some(s1), Some(s2)] = suns else { return Ok(None) };
        let mut at = |slack| {
            Bus { config, id: self.id, epoch }.at(&b, t, |t| {
                let orbit = self.interpolate(t, epoch)?;
                let (x, y) = ((t - b.t) / (n.t - b.t), (n.t - t) / (n.t - b.t));
                let sun = s0 * y * (y - x) + s1 * 4.0 * x * y + s2 * x * (x - y);
                let discs = Discs::new(&orbit.position, &sun, body, disc);
                let (sun, lit) = (sun - orbit.position, 1.0 - discs.shadow_fraction() + slack);
                let rtn = rtn_to_inertial(&orbit).unwrap_or(Matrix3::repeat(f64::NAN));
                Ok(Sky { sun, lit, rtn })
            })
        };
        Ok(Some([at(-SLACK)?, at(SLACK)?]))
    }

    /// Keeps one call of each of its constraints but ranges on the step just taken.
    fn margins(&mut self, craft: &SpacecraftConfig) -> Result<(), PropagationError> {
        let (own, id) = (self.constraints.iter().enumerate(), self.id);
        for (c, k) in own.filter(|(_, k)| k.spacecraft == id && k.range().is_none()) {
            let (seg, first) = (self.at.segment, self.first);
            let Some(span) = self.span().and_then(|s| clip(s, seg.epoch, first)) else { break };
            let call = match (&k.limit, self.environment) {
                (&Limit::Band(Level::Subsystem(q), min, max), Some(e)) => {
                    // Not in `operate`, which most runs pay for: only `bounds` needs the order.
                    self.suns.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let ends = self.subs.iter().flat_map(|b| [b.t.next_down(), b.t]);
                    let ends: Vec<_> = ends.collect();
                    let g = |a: f64, b: f64| (a - min).min(max - b);
                    let mut read = |t, exact: bool| {
                        if !exact && let Some(z) = self.bounds(t, craft)? {
                            return Ok(z.map(|z| value(&z, q).unwrap_or(f64::NAN)));
                        }
                        let q = self.subsystems(e, t, craft)?.and_then(|z| value(&z, q));
                        Ok([q.unwrap_or(f64::NAN); 2])
                    };
                    let mut call = certain(g, &mut read, |g| Call::new(k, c, seg.epoch, span, g))?;
                    // Golden section misses a least from which g jumps up at a battery failure, just before a substep's
                    // end, and dates one held flat from a substep's start at a later sample: ties keep the first.
                    for t in ends {
                        let i = call.pieces.partition_point(|p| ordered(p.from, t));
                        if let Some(p) = call.pieces[..i].last_mut()
                            && read(t, false)?.map(|q| g(q, q)).into_iter().any(|g| g <= p.value)
                        {
                            let value = read(t, true).map(|[a, b]| g(a, b))?;
                            if (value, t) < (p.value, p.at) {
                                (p.at, p.value) = (t, value);
                            }
                        }
                    }
                    call
                }
                _ => Call::new(k, c, seg.epoch, span, |t| {
                    let x = self.interpolate(t, seg.epoch + Duration::from_seconds(t))?;
                    Ok(k.margin(&seg, t, &x, None))
                })?,
            };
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
        found.sort_by_key(|(d, e)| (et(e.state.epoch), *d));
        self.pending.extend(found.into_iter().map(|(_, e)| e));
        Ok(())
    }
}

/// Whether a craft that starts at `orbit` can do its maneuvers and burns, `events`: no two burns overlap, one needs a
/// dry mass, and body axes an attitude.
fn flyable(events: &[Event], orbit: &SpacecraftState, config: &SpacecraftConfig) -> bool {
    let burns: Vec<_> = (events.iter())
        .filter_map(|e| if let Event::Burn(_, b) = e { Some(b) } else { None })
        .collect();
    let overlap = burns.windows(2).any(|w| et(w[1].start) < et(w[0].start + w[0].duration));
    // Body axes need an attitude; a body burn's joint segment carries no Phi (ADR 0049).
    let unfit = |axes, burn: bool| {
        axes == Axes::Body && (orbit.attitude.is_none() || burn && orbit.covariance.is_some())
    };
    let body = events.iter().any(|e| match e {
        Event::Maneuver(_, m) => unfit(m.axes, false),
        Event::Burn(_, b) => unfit(b.thrust.axes, true),
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => false,
    });
    !(overlap || body || (!burns.is_empty() && config.dry_mass <= 0.0))
}

/// Spacecraft `i`'s track, from its own events and, when resuming, its checkpoint `at`.
fn track<'a>(
    plan: &Plan,
    i: usize,
    (forces, detectors, environment): (
        &'a [Box<dyn ForceModel>],
        &'a [Detector],
        Option<&'a Environment>,
    ),
    at: Option<&SpacecraftCheckpoint>,
) -> Result<Track<'a>, RunError> {
    let (orbit, config) = (&plan.world.state().spacecraft[i], &plan.world.config()[i]);
    let (events, acts): (Vec<_>, Vec<_>) = (plan.schedule.events().iter())
        .filter(|e| e.spacecraft().0 as usize == i && bit(e).is_none())
        .copied()
        .partition(|e| matches!(e, Event::Maneuver(..) | Event::Burn(..)));
    if !flyable(&events, orbit, config) {
        return Err(RunError::InvalidPlan);
    }
    // The plan start is Phi's origin (ADR 0036).
    let start = (
        &orbit.orbit,
        orbit.covariance.map(|_| Matrix6::identity()),
        orbit.attitude,
        orbit.subsystems,
        orbit.control.map(first),
    );
    let at = at.map_or_else(
        || segment_at((&events, &acts), plan.end, start, config, orbit.propellant_mass, None, 0),
        |t| {
            let end = segment_end((&events, &acts), plan.end, t.next_event, t.burn_stop);
            SpacecraftCheckpoint { segment_end: end, ..*t }
        },
    );
    let id = SpacecraftId(u32::try_from(i).map_err(|_| RunError::InvalidPlan)?);
    let control = Loop::of(plan, id, environment, at.control)?;
    let propagator = restore((plan, id), forces, &at)?;
    let subs = sub_at(&acts, &at).into_iter().collect();
    Ok(Track {
        id,
        forces,
        detectors,
        pending: vec![],
        events,
        acts,
        propagator,
        at,
        constraints: &[],
        first: None,
        calls: vec![],
        environment: environment.filter(|_| config.subsystems.is_some()),
        subs,
        suns: vec![],
        changes: vec![],
        outcomes: vec![],
        control,
    })
}

/// Whether `plan` has a vehicle or an ascent's step, which no run flies yet.
fn launches(plan: &Plan) -> bool {
    plan.world.config().iter().any(|c| c.vehicle.is_some())
        || plan.schedule.events().iter().any(|e| matches!(e, Event::Ascent(..)))
}

/// Whether a run accepts the environments, and each spacecraft's subsystems and acts with its own (ADR 0050, item 8;
/// ADR 0053, "Amendment: the loop", item 3); no plan that [`launches`].
fn equipped(plan: &Plan, environment: &[Environment]) -> bool {
    let crafts = plan.world.state().spacecraft.iter().zip(plan.world.config().iter());
    !launches(plan)
        && (environment.is_empty() || environment.len() == crafts.len())
        && crafts.enumerate().all(|(i, (s, craft))| {
            let own = plan.schedule.events().iter().filter(|a| a.spacecraft().0 as usize == i);
            if !own.clone().all(|a| has(craft.control.as_ref(), a)) {
                return false;
            }
            let mut acts = own.filter(|a| {
                matches!(a, Event::Command(..) | Event::Failure(..)) && bit(a).is_none()
            });
            let Some(c) = &craft.subsystems else { return acts.next().is_none() };
            let start = (&s.orbit, None, None, None, None);
            let at = segment_at((&[], &[]), plan.end, start, craft, s.propellant_mass, None, 0);
            let stations = c.storage.as_ref().map_or(0, |s| s.stations.len());
            (craft.control.is_some() || !fixed(c))
                && environment.get(i).is_some_and(|e| {
                    e.stations.len() == stations
                        && e.sunlight.at(&at.segment, 0.0, &at.step_start.y).is_some()
                })
                && valid(c, s.orbit.epoch, acts)
        })
}

/// Whether each track of `at` has a subsystem state with the parts and a mode its config declares: [`World::new`]'s
/// check, on the state the tracks continue from. And whether each control may hold its state in `at`'s world.
fn declared(plan: &Plan, at: &RunCheckpoint) -> bool {
    let mut held = at.world.clone();
    for (s, track) in held.spacecraft.iter_mut().zip(&at.spacecraft) {
        s.subsystems = track.subsystems;
    }
    let mut controls = plan.world.config().iter().zip(&at.world.spacecraft);
    controls.all(|(c, s)| c.control.as_ref().zip(s.control).is_none_or(|(c, z)| holds(c, &z)))
        && World::new(plan.world.config().clone(), held).is_ok()
}

/// Spacecraft `i`'s Phi and control hold at `epoch` in the step its checkpoint `at` holds, that step retaken; only a
/// control needs `environment`.
pub(crate) fn retaken(
    plan: &Plan,
    i: usize,
    (forces, environment): (&[Box<dyn ForceModel>], Option<&Environment>),
    at: &SpacecraftCheckpoint,
    epoch: Epoch,
) -> Result<(Option<Matrix6<f64>>, Option<Held>), RunError> {
    let mut track = track(plan, i, (forces, &[], environment), Some(at))?;
    if track.control.is_some() {
        // The step as the run took it, not cut at an event or an end given since: its samples are in the past.
        track.at.segment_end = at.segment_end;
        track.propagator = restore((plan, track.id), forces, &track.at)?;
    }
    let craft = &plan.world.config()[i];
    while track.step_before(plan, epoch, craft)? {}
    let (seg, t) = (track.at.segment, (epoch - track.at.segment.epoch).to_seconds());
    track.sample(t, craft)?;
    let held = track.control.as_mut().and_then(|c| {
        c.state_at(&seg, t);
        c.shown
    });
    Ok((track.transition(epoch)?, held))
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
        Self::with_subsystems(plan, forces, detectors, pairs, &[], None)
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
        Self::with_subsystems(plan, forces, detectors, pairs, &[], Some(at))
    }

    /// Starts `plan`, or continues it from `at`, with `environment[i]` seen by the subsystems of
    /// `SpacecraftId(i)` (`&[]` when no spacecraft has subsystems); [`Run::new`] and [`Run::resume`] are this
    /// with `&[]` (ADR 0050, "Amendment: the integration", item 8). The subsystem state checked is `at`'s, or
    /// without `at` the plan's.
    pub fn with_subsystems(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
        environment: &'a [Environment],
        at: Option<RunCheckpoint>,
    ) -> Result<Self, RunError> {
        let plan = in_et(plan);
        let (orbits, config) = (&plan.world.state().spacecraft, plan.world.config());
        let (n, start) = (orbits.len(), orbits.first().ok_or(RunError::InvalidPlan)?.orbit.epoch);
        let span = et(start)..=et(plan.end);
        let placed = |e: &Event| span.contains(&et(e.epoch())) && (e.spacecraft().0 as usize) < n;
        let paired =
            |p: &PairDetector| p.pair[0] != p.pair[1] && p.pair.iter().all(|i| (i.0 as usize) < n);
        let invalid = span.is_empty()
            || plan.output <= Duration::ZERO
            || orbits.iter().any(|o| o.orbit.epoch != start)
            || !plan.schedule.events().iter().all(placed)
            || forces.len() != n
            || !(detectors.is_empty() || detectors.len() == n)
            || at.as_ref().is_some_and(|a| a.spacecraft.len() != n || !declared(&plan, a))
            || !pairs.iter().all(paired)
            || !equipped(&plan, environment);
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
                let (e, at) = (environment.get(i), tracked.as_ref().map(|t| &t[i]));
                track(&plan, i, (&forces[i], found, e), at)?.starting(&config[i], at.is_some())
            })
            .collect::<Result<_, RunError>>()?;
        let world = world.map_err(|_| RunError::InvalidPlan)?;
        let last = next_sample.checked_sub(1).map(|k| sample_epoch(&plan, start, k));
        let (delivered, done) = (last.map(|l| l.0), last.is_some_and(|l| l.1));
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
            environment,
            changes: vec![],
            outcomes: vec![],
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
        self.changes.clear();
        self.outcomes.clear();
        self.sampled = true;
        if self.done {
            return Ok(None);
        }
        let (point, past) = sample_epoch(&self.plan, self.start, self.next_sample);
        self.advance(point)?;
        let (from, m) =
            (self.delivered, self.paired.partition_point(|e| et(e.1.state.epoch) <= et(point)));
        let tracks = self.tracks.iter_mut().flat_map(|t| {
            let m = t.pending.partition_point(|e| et(e.state.epoch) <= et(point));
            t.pending.drain(..m)
        });
        let due = tracks.chain(self.paired.drain(..m).map(|e| e.1));
        self.events.extend(due.filter(|e| from.is_none_or(|d| et(e.state.epoch) > et(d))));
        self.events.sort_by_key(|e| et(e.state.epoch));
        if !self.constraints.is_empty() {
            self.deliver(point, past);
        }
        if !self.environment.is_empty() {
            let found = self.tracks.iter_mut();
            let due = found.flat_map(|t| t.changes.extract_if(.., |c| et(c.epoch) <= et(point)));
            self.changes.extend(due.filter(|c| from.is_none_or(|d| et(c.epoch) > et(d))));
            self.changes.sort_by_key(|c| et(c.epoch));
        }
        for t in &mut self.tracks {
            self.outcomes.append(&mut t.outcomes);
        }
        self.outcomes.sort_by_key(|o| et(o.end));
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

    /// The subsystem changes found by the last [`Run::next_sample`], by epoch then spacecraft.
    #[must_use]
    pub fn changes(&self) -> &[Change] {
        &self.changes
    }

    /// What became of each maneuver and burn decided in the last [`Run::next_sample`], by end then spacecraft: a burn
    /// at its end, the others at their epoch.
    #[must_use]
    pub fn outcomes(&self) -> &[Outcome] {
        &self.outcomes
    }

    /// Watches these constraints from here on (ADR 0054), a resumed run without tallies from its last sample;
    /// refused after a [`Run::next_sample`] call.
    pub fn constrain(&mut self, c: &'a [Constraint]) -> Result<(), RunError> {
        let crafts = &self.plan.world.state().spacecraft;
        let tallied = self.tallies.is_empty() || self.tallies.len() == c.len();
        let fine = c.iter().all(|k| k.valid(self.plan.end - self.start, crafts));
        if self.sampled || !tallied || !fine {
            return Err(RunError::InvalidPlan);
        }
        if self.tallies.is_empty() {
            self.tallies = vec![Tally::since(self.delivered); c.len()];
        }
        self.constraints = c;
        let first = self.tallies.first().and_then(|t| t.first);
        self.tracks.iter_mut().for_each(|t| (t.constraints, t.first) = (c, first));
        Ok(())
    }

    /// The violations the last [`Run::next_sample`] call ended, by constraint, then as emitted.
    #[must_use]
    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }

    /// The least margin and its epoch of each constraint given to [`Run::constrain`], as of the last
    /// [`Run::next_sample`] call.
    #[must_use]
    pub fn least(&self) -> Vec<Option<(f64, Epoch)>> {
        self.constraints.iter().zip(&self.tallies).map(|(_, t)| t.least()).collect()
    }

    /// Folds by constraint each call ending by `point`, but retaken ones the tallies hold; `past`: closes them.
    fn deliver(&mut self, point: Epoch, past: bool) {
        let tracks = self.tracks.iter_mut();
        let calls: Vec<_> =
            tracks.flat_map(|t| t.calls.extract_if(.., |c| et(c.end) <= et(point))).collect();
        for (c, (k, tally)) in self.constraints.iter().zip(&mut self.tallies).enumerate() {
            let f = match k.limit {
                Limit::Band(..) => Fold::Level,
                Limit::LongestGap(_, l) | Limit::LongestEclipse(_, l) => Fold::Longest(l),
                Limit::LeastContactPerDay(_, l) => Fold::Daily(l, self.start),
            };
            for x in calls
                .iter()
                .filter(|x| x.place == c && self.folded.is_none_or(|d| et(x.end) > et(d)))
            {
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

    /// The control hold of `id` in force at the last output sample; `None` without a control and until this run, started
    /// or resumed, has taken an output sample.
    #[must_use]
    pub fn held(&self, id: SpacecraftId) -> Option<&Held> {
        self.tracks.get(id.0 as usize)?.control.as_ref()?.shown.as_ref()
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
            environment: self.environment,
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

    /// [`Run::finish`] for a plan that starts there and takes a control sample due there itself: the pulses of that
    /// sample are not charged here.
    pub(crate) fn hand_over(mut self) -> Result<World, RunError> {
        self.advance(self.plan.end)?;
        for track in &self.tracks {
            let (seg, state) = (&track.at.segment, self.world.spacecraft_mut(track.id));
            if let Some((c, z)) = track.control.as_ref().zip(state.and_then(|s| s.control.as_mut()))
            {
                let before = c.before(seg, (self.plan.end - seg.epoch).to_seconds()).state;
                *z = ControlState { momentum: z.momentum, ..before };
            }
        }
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
            let (id, first) = (self.tracks[i].id, self.tracks[i].first);
            for (k, pair) in self.pairs.iter().enumerate().filter(|p| p.1.pair.contains(&id)) {
                self.paired.extend(search(&mut self.tracks, pair)?.into_iter().map(|e| (k, e)));
            }
            self.paired.sort_by_key(|(k, e)| (et(e.state.epoch), *k));
            let ranges = self.constraints.iter().enumerate();
            let ranges = ranges.filter_map(|(c, k)| Some((c, k, [k.spacecraft, k.range()?])));
            for (c, k, ids) in ranges.filter(|r| r.2.contains(&id)) {
                let Some((seg, span, mut states)) = overlap(&mut self.tracks, ids)? else {
                    continue;
                };
                let Some(span) = clip(span, seg.epoch, first) else { continue };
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
    use crate::campaign::Campaign;
    use crate::subsystem::power;
    use crate::twin::{Input, Twin};
    use crate::world::{Phase, SpacecraftConfig, SpacecraftState};
    use apsis_core::attitude::MassProperties;
    use apsis_core::control::{Control, Couple, Dump, Law, Sensors, Target, Wheel};
    use apsis_core::estimate::{Covariance, EstimatedState};
    use apsis_core::maneuver::{FiniteBurn, ImpulsiveManeuver};
    use apsis_core::subsystem::{
        Array, Battery, Mode, Quantity, Rule, Subsystems, Sunlight, Thermal,
    };
    use apsis_core::{
        ephemeris::Ephemeris,
        force::PointMass,
        frame::FrameId,
        propagator::{Integrator, Method, Piece},
    };
    use hifitime::Unit;
    use std::{cell::Cell, f64::consts::PI, path::Path};

    thread_local! {
        /// Calls of [`ordered`].
        pub(super) static COMPARED: Cell<usize> = const { Cell::new(0) };
    }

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
            control: None,
            vehicle: None,
        });
        let spacecraft = vec![
            SpacecraftState {
                orbit,
                propellant_mass: 1.0,
                covariance: None,
                attitude: None,
                subsystems: None,
                control: None,
                phase: Phase::Free,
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

    /// Point-mass Earth and the Sun seen from around it.
    fn around() -> ([Vec<Box<dyn ForceModel>>; 1], [Environment; 1]) {
        let paths = ["DE440S", "GM_DE440", "PCK00011"]
            .map(|n| std::env::var(format!("APSIS_DATASET_{n}")).expect("dataset"));
        let [spk, gm, pck] = paths.each_ref().map(Path::new);
        let e = Arc::new(Ephemeris::load(&[spk], gm, pck).expect("kernels load"));
        let mu = e.gm(399).expect("GM");
        let sunlight = Sunlight::new(e, 399).expect("radii");
        ([vec![Box::new(PointMass { mu })]], [Environment { sunlight, stations: vec![] }])
    }

    /// `parts` with one idle mode, from 8e5 J and 290 K on the orbit of `tests/subsystems.rs`, for 5000 s, every 60 s.
    fn plan(parts: Subsystems, failure: Option<(f64, Failure)>) -> Plan {
        let (name, pointing) = (String::new(), None);
        let mode = Mode { name, load: 0.0, data: 0.0, pointing, thrust: true, transmit: true };
        let subsystems = Some(SubsystemState {
            mode: 0,
            energy: parts.battery.map(|_| 8e5),
            data: None,
            temperature: parts.thermal.map(|_| 290.0),
        });
        let epoch = Epoch::from_et_seconds(802_048_000.0);
        let orbit = CartesianState {
            epoch,
            frame: FrameId::EARTH_J2000,
            position: [5_896_957.5, 3_404_610.0, 0.0].into(),
            velocity: [-2388.063, 4136.247, 6025.972].into(),
        };
        let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
        let config = SpacecraftConfig {
            name: "s".into(),
            dry_mass: 1.0,
            drag: None,
            radiation: None,
            integrator: Integrator { method, max_steps: 1000 },
            mass_properties: None,
            subsystems: Some(Subsystems { modes: vec![mode], ..parts }),
            control: None,
            vehicle: None,
        };
        let (propellant_mass, covariance, attitude) = (0.0, None, None);
        let state = SpacecraftState {
            orbit,
            propellant_mass,
            covariance,
            attitude,
            subsystems,
            control: None,
            phase: Phase::Free,
        };
        let world = World::new([config].into(), WorldState { spacecraft: vec![state] });
        let failure =
            failure.map(|(t, f)| Event::Failure(SpacecraftId(0), epoch + Unit::Second * t, f));
        Plan {
            world: world.expect("one state per config"),
            end: epoch + Unit::Second * 5000,
            output: Unit::Second * 60,
            schedule: Schedule::new(failure.into_iter().collect()),
        }
    }

    /// Spacecraft 0's energy at most 1e6 J.
    fn under_1e6_joules() -> Constraint {
        let limit = Limit::Band(Level::Subsystem(Quantity::Energy), f64::NEG_INFINITY, 1e6);
        Constraint { spacecraft: SpacecraftId(0), limit }
    }

    const BARE: Subsystems = Subsystems {
        array: None,
        battery: None,
        storage: None,
        thermal: None,
        modes: vec![],
        rules: vec![],
    };

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn an_array_or_a_node_alone_cuts_the_substeps_at_the_shadows_edges() {
        // Item 3: the shadow's roots are cuts with an array or a thermal node, and only then. The orbit has one
        // eclipse in its first 5000 s: into and out of the penumbra and the umbra.
        let (forces, environment) = around();
        let cut = |parts| {
            let plan = plan(parts, None);
            let run = Run::with_subsystems(plan.clone(), &forces, &[], &[], &environment, None);
            let (mut run, mut found) = (run.expect("valid plan"), vec![]);
            let (track, craft) = (&mut run.tracks[0], &plan.world.config()[0]);
            while track.step_before(&plan, plan.end, craft).expect("steps") {
                for g in environment[0].sunlight.edges() {
                    let roots = track.propagator.locate(g).expect("locates");
                    let starts: Vec<_> = track.subs.iter().map(|b| b.t).collect();
                    found.extend(roots.iter().map(|(t, _)| starts.contains(t)));
                }
            }
            found
        };
        let (capacity, absorptance, emissivity) = (2e4, 0.3, 0.8);
        let node = Thermal { capacity, absorptance, emissivity, sun_area: 1.5, area: 1.5 };
        let array = Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 });
        assert_eq!(cut(Subsystems { array, ..BARE }), [true; 4]);
        assert_eq!(cut(Subsystems { thermal: Some(node), ..BARE }), [true; 4]);
        assert_eq!(cut(BARE), [false; 4]);
    }

    /// An array of 1 m^2 and a battery of 1e6 J.
    fn array_and_battery() -> Subsystems {
        let array = Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 });
        let battery = Some(Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 });
        Subsystems { array, battery, storage: None, thermal: None, modes: vec![], rules: vec![] }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_row_in_a_mode_the_plan_lacks_has_no_power() {
        // A row read from a file; `plan` has mode 0 only.
        let (plan, (_, [environment])) = (plan(array_and_battery(), None), around());
        let mut s = plan.world.state().spacecraft[0];
        for (mode, known) in [(0, true), (1, false), (u16::MAX, false)] {
            s.subsystems.as_mut().expect("subsystems").mode = mode;
            assert_eq!(power(&plan, SpacecraftId(0), &environment, &s).is_some(), known, "{mode}");
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn power_without_the_sun_is_nan() {
        // A row about the Earth in an environment about the Sun: `Sunlight::at` has none.
        let (plan, (_, [earth])) = (plan(array_and_battery(), None), around());
        let sunlight = Sunlight::new(earth.sunlight.ephemeris().clone(), 10).expect("radii");
        let environment = Environment { sunlight, stations: vec![] };
        let s = &plan.world.state().spacecraft[0];
        let got = power(&plan, SpacecraftId(0), &environment, s).expect("subsystems");
        assert!(got.array.is_some_and(f64::is_nan) && got.battery.is_some_and(f64::is_nan));
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_rectilinear_path_loses_the_rtn_axes_and_not_the_sun() {
        // Item 8: NaN for the Sun only if `Sunlight::at` is `None`. r and v along x: r x v = 0, no RTN axes.
        let ([forces], [e]) = around();
        let plan = plan(BARE, None);
        let seg = track(&plan, 0, (&forces, &[], None), None).expect("a track").at.segment;
        let sky = sky(&e, &seg, 0.0, &Vector6::new(7e6, 0.0, 0.0, 100.0, 0.0, 0.0));
        assert!(sky.sun.iter().chain([&sky.lit]).all(|x| x.is_finite()), "{sky:?}");
        assert!(sky.rtn.iter().all(|x| x.is_nan()), "{sky:?}");
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_branch_starts_exactly_on_its_capacity_and_not_above_it() {
        // Item 8, at a fork's 600 s: 408 W (1 m^2, 0.3) fill the last 2e5 J of 1e6 J in about 490 s, so E = C; a failure
        // there leaves E = k C = 5e5 J, above the 4.5e5 J of a C of 9e5 J.
        let (f, e) = around();
        let battery = |capacity| Some(Battery { capacity, charge: 1.0, discharge: 1.0 });
        let array = Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 });
        let clip = Some((600.0, Failure::Battery(0.5)));
        for (failure, held, capacity, starts) in
            [(None, 1e6, 1e6, true), (clip, 5e5, 1e6, true), (clip, 5e5, 9e5, false)]
        {
            let plan = plan(Subsystems { array, battery: battery(1e6), ..BARE }, failure);
            let mut run = Run::with_subsystems(plan, &f, &[], &[], &e, None).expect("valid plan");
            (0..11).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
            let z = run.world.state().spacecraft[0].subsystems;
            assert_eq!(z.and_then(|z| z.energy), Some(held));
            let mut config = run.world.config()[0].clone();
            config.subsystems.as_mut().expect("subsystems").battery = battery(capacity);
            let mut branch = run.fork().expect("at a sample");
            branch.configure(SpacecraftId(0), config, 0.0).expect("the same parts");
            assert_eq!(branch.start().err(), (!starts).then_some(RunError::InvalidPlan));
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn the_least_margin_just_before_a_jump_is_kept() {
        // 408 W charge 1e6 J; Battery(0.85) clips E to 8.5e5 J, so g = 1e6 - E falls until the failure and jumps up
        // there. The least is g just before: E extrapolated from the samples at 240 and 300 s. P goes as |s|^-2, |s|
        // at most 7.7 km/s of 1.5e11 m: 1e-7 /s over 58 s (mid to mid), 408 W and 56 s: 0.13 J. Golden section alone
        // misses it at 13 % of failure times, these four among them, by 2 to 22 kJ and up to 54 s.
        let (f, e) = around();
        let array = Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 });
        let battery = Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 });
        let constraints = [under_1e6_joules()];
        for u in [304.77, 315.5, 334.06, 355.52] {
            let plan =
                plan(Subsystems { array, battery, ..BARE }, Some((u, Failure::Battery(0.85))));
            let mut run = Run::with_subsystems(plan, &f, &[], &[], &e, None).expect("valid plan");
            run.constrain(&constraints).expect("a battery");
            let mut energy =
                || run.next_sample().expect("propagates")?.spacecraft[0].subsystems?.energy;
            let energy: Vec<_> = (0..12).filter_map(|_| energy()).collect();
            let least = 1e6 - energy[5] - (energy[5] - energy[4]) / 60.0 * (u - 300.0);
            let (value, at) = run.least()[0].expect("a piece");
            approx::assert_abs_diff_eq!(value, least, epsilon = 0.13);
            approx::assert_abs_diff_eq!((at - run.start).to_seconds(), u, epsilon = 1e-3);
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn the_bounds_of_a_state_hold_it_and_a_margin_kept_is_exact() {
        // Through sunlight, both penumbrae and the umbra (above). SLACK either way of 408 W over 60 s: 4.9e-4 J apart.
        let (([forces], [e]), cs) = (around(), [under_1e6_joules()]);
        let array = Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 });
        let battery = Some(Battery { capacity: 1e7, charge: 1.0, discharge: 1.0 });
        let plan = plan(Subsystems { array, battery, ..BARE }, None);
        let craft = &plan.world.config()[0];
        let mut track = track(&plan, 0, (&forces, &[], Some(&e)), None).expect("a track");
        track.constraints = &cs;
        while track.step_before(&plan, plan.end, craft).expect("steps") {
            let ([a, b], kept) = (track.span().expect("a step"), track.calls.remove(0).pieces[0]);
            for t in (0..40).map(|i| a + (b - a) * f64::from(i) / 40.0).chain([kept.at]) {
                let z = track.subsystems(&e, t, craft).expect("reads").expect("parts");
                let is_kept = t.total_cmp(&kept.at).is_eq();
                let near = track.bounds(t, craft).expect("reads").or(is_kept.then_some([z; 2]));
                let [low, high] = near.expect("bounded");
                let [low, z, high] = [low, z, high].map(|z| z.energy.expect("a battery"));
                assert!(low <= z && z <= high && high - low < 5e-4, "{t}: {low} {z} {high}");
                assert!(!is_kept || kept.value.total_cmp(&(1e6 - z)).is_eq(), "{kept:?} {z}");
            }
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_state_has_no_bounds_without_the_sun_at_its_substeps_ends_and_middle() {
        let (([forces], [e]), cs) = (around(), [under_1e6_joules()]);
        let plan = plan(
            Subsystems {
                array: Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 }),
                ..BARE
            },
            None,
        );
        let craft = &plan.world.config()[0];
        let mut track = track(&plan, 0, (&forces, &[], Some(&e)), None).expect("a track");
        track.constraints = &cs;
        assert!(track.step_before(&plan, plan.end, craft).expect("steps"));
        let ([a, b], suns) = ([track.subs[0].t, track.subs[1].t], track.suns.clone());
        let mid = f64::midpoint(a, b);
        assert!(track.bounds(mid, craft).expect("reads").is_some());
        for lost in [a, mid, b] {
            let i = suns.iter().position(|s| s.0.total_cmp(&lost).is_eq()).expect("read");
            track.suns[i].1.x = f64::NAN;
            assert_eq!(track.bounds(mid, craft), Ok(None));
            track.suns.remove(i);
            assert_eq!(track.bounds(mid, craft), Ok(None));
            track.suns.clone_from(&suns);
        }
    }

    /// The substeps, pieces and comparisons of one step of 6000 substeps of 60 s in sunlight, 1e9 m from the Earth, with
    /// `q` at most `max`, a second mode of 400 W on in every other substep if `switched`.
    fn long_step(parts: Subsystems, q: Quantity, max: f64, switched: bool) -> [usize; 3] {
        let ([forces], [e]) = around();
        let mut plan = plan(parts, None);
        let (mut craft, mut state) = (plan.world.config()[0].clone(), plan.world.state().clone());
        craft.integrator.method = Method::Rk4 { step: 3.6e5 };
        let modes = &mut craft.subsystems.as_mut().expect("subsystems").modes;
        modes.push(Mode { load: 400.0, ..modes[0].clone() });
        let orbit = &mut state.spacecraft[0].orbit;
        (orbit.position, orbit.velocity) = ([1e9, 0.0, 0.0].into(), [0.0, 600.0, 0.0].into());
        let at = |k: u16| orbit.epoch + Unit::Minute * i64::from(k);
        let switch = |k| Event::Command(SpacecraftId(0), at(k), k % 2);
        plan.schedule = Schedule::new((1..6000).filter(|_| switched).map(switch).collect());
        plan.end = at(6000);
        plan.world = World::new([craft.clone()].into(), state).expect("one state per config");
        let limit = Limit::Band(Level::Subsystem(q), f64::NEG_INFINITY, max);
        let cs = [Constraint { spacecraft: SpacecraftId(0), limit }];
        let mut track = track(&plan, 0, (&forces, &[], Some(&e)), None).expect("a track");
        track.constraints = &cs;
        COMPARED.set(0);
        assert!(track.step_before(&plan, plan.end, &craft).expect("steps"));
        [track.subs.len() - 1, track.calls[0].pieces.len(), COMPARED.get()]
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_long_step_compares_times_and_margins_in_proportion_to_its_substeps() {
        let array = Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 });
        let battery = Some(Battery { capacity: 1e9, charge: 1.0, discharge: 1.0 });
        let parts = Subsystems { array, battery, ..BARE };
        // A margin is read about 4 times a substep, twice by `pieces` and twice at its ends. A read halves the 6001
        // substeps, 13 comparisons, and the Sun's 12 001 times, 14, walks to three from there, 6, and meets its neighbour,
        // 1; an end halves the 2 pieces, 2: 140 a substep, under 160 with the last reads.
        let [subs, pieces, compared] = long_step(parts, Quantity::Energy, 1e6, false);
        assert_eq!((subs, pieces), (6000, 2));
        assert!((6000..=6000 * 160).contains(&compared), "{compared}");
        let (absorptance, emissivity) = (0.3, 0.8);
        let node = Thermal { capacity: 1e3, absorptance, emissivity, sun_area: 1.5, area: 1.5 };
        let parts = Subsystems { thermal: Some(node), ..BARE };
        // T turns between 308 and 349 K, where 612 W and 1012 W are radiated, so it crosses 330 K in nearly every substep:
        // about 40 reads halve 60 s to 6e-11 s, 26 narrow the least to 1e-3 s and 6 more; the 34 comparisons above, 13 if
        // exact and 13 if all are read again: under 4500 a substep. Ends that passed the pieces one by one took 6000 more.
        let [subs, pieces, compared] = long_step(parts, Quantity::Temperature, 330.0, true);
        assert!(subs == 6000 && pieces > 5900, "{subs} {pieces}");
        assert!(compared <= 6000 * 4500, "{compared}");
    }

    /// q, and how far its bounds are under and over it, at t s.
    type Bounded = [fn(f64) -> f64; 3];

    /// The pieces of q - `far` on [0, 100] s by [`certain`], those by exact reads alone, and how many `certain` made.
    fn cut([q, under, over]: Bounded, far: f64) -> (Vec<Piece>, Vec<Piece>, usize) {
        let (limit, epoch) = (under_1e6_joules(), Epoch::from_et_seconds(0.0));
        let call = |g: &mut dyn FnMut(f64) -> _| Call::new(&limit, 0, epoch, [0.0, 100.0], g);
        let mut reads = 0;
        let near = |t, exact| {
            reads += usize::from(exact);
            Ok(if exact { [q(t); 2] } else { [q(t) - under(t), q(t) + over(t)] })
        };
        let got = certain(|a, _| a - far, near, call).expect("reads").pieces;
        (got, call(&mut |t| Ok(q(t) - far)).expect("reads").pieces, reads)
    }

    #[test]
    fn reads_that_bounds_cannot_order_or_sign_are_exact() {
        // q least at 40 s and its lows at 45 s, no two in order, flat and steep; q over 0 from 48 to 52 s and its low at
        // 50 s not; q - 4e5 least at 40 s to its resolution, 5.8e-11, which hides a width of 2.5e-11; one read that is
        // not exact, at 100 s, its low under the least, 9 at 40 s.
        let least: Bounded = [|t| (t / 100.0 - 0.4).powi(2) + 9.0, |t| t / 1e3, |_| 0.5];
        let steep: Bounded = [
            |t| 1e9 + 1e6 * (t - 40.0).abs(),
            |t| 1e6 * ((t - 40.0).abs() - (t - 45.0).abs() + 5.0),
            |_| 1e8,
        ];
        let hill: Bounded =
            [|t| 4.0 - (t - 50.0).powi(2), |t| 5.0 * (-(t - 50.0).powi(2)).exp(), |_| 0.0];
        let far: Bounded = [|t| 250.0 + 1e-5 * (t - 40.0).powi(2), |_| 1.25e-11, |_| 1.25e-11];
        let end: Bounded = [least[0], |t| if t < 100.0 { 0.0 } else { 5.0 }, |_| 0.0];
        for (case, off) in [(least, 0.0), (steep, 0.0), (hill, 0.0), (far, 4e5), (end, 0.0)] {
            let (got, want, _) = cut(case, off);
            assert_eq!(got, want);
        }
    }

    #[test]
    fn an_exact_read_on_the_low_end_of_a_later_wide_one_makes_both_exact() {
        // 5 at 1 s, then 5 to 6 at 2 s: which is the least is not known.
        let mut exact = vec![];
        let read = |t, e: bool| {
            exact.extend(e.then_some(t));
            Ok([5.0, if e || t < 2.0 { 5.0 } else { 6.0 }])
        };
        let (epoch, limit) = (Epoch::from_et_seconds(0.0), under_1e6_joules());
        certain(
            |a, _| a,
            read,
            |g| {
                g(1.0)?;
                g(2.0)?;
                Ok(Call { pieces: vec![], ..Call::new(&limit, 0, epoch, [0.0, 1.0], |_| Ok(1.0))? })
            },
        )
        .expect("reads");
        assert_eq!(exact, [1.0, 2.0]);
    }

    #[test]
    fn bounds_in_order_leave_only_the_kept_value_to_read() {
        // One piece each: rising 0.01 /s, 2.4e-6 between golden section's last reads, on bounds 2e-12 apart; flat; and
        // flat on the bound, where g is 0.
        let rising: Bounded = [|t| 1.0 + t / 100.0, |_| 1e-12, |_| 1e-12];
        let flat: Bounded = [|_| 1.0, |_| 0.0, |_| 0.0];
        for (case, off) in [(rising, 0.0), (flat, 0.0), (flat, 1.0)] {
            let (got, want, reads) = cut(case, off);
            assert_eq!((got, reads), (want, 1));
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_margin_that_stays_the_same_keeps_its_first_epoch() {
        // ADR 0054, amendment item 3: ties keep the first. No array and no load hold E at 8e5 J of 1e6 J.
        let (f, e) = around();
        let battery = Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 });
        let plan = plan(Subsystems { battery, ..BARE }, None);
        let constraints = [under_1e6_joules()];
        let mut run = Run::with_subsystems(plan, &f, &[], &[], &e, None).expect("valid plan");
        run.constrain(&constraints).expect("a battery");
        while run.next_sample().expect("propagates").is_some() {}
        assert_eq!(run.least(), [Some((2e5, run.start))]);
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_fork_resumed_inside_its_first_step_still_counts_from_the_fork() {
        // From perigee and for less than a period, the altitude over a floor is least at the fork, and lower before it.
        // One step holds the fork and its next sample: nothing is folded there.
        let (f, e) = around();
        let limit = Limit::Band(Level::Altitude(6.378e6), 0.0, f64::INFINITY);
        let constraints = [Constraint { spacecraft: SpacecraftId(0), limit }];
        let plan = plan(BARE, None);
        let start =
            |at| Run::with_subsystems(plan.clone(), &f, &[], &[], &e, at).expect("valid plan");
        let mut run = start(None);
        (0..8).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
        let mut branch = run.fork().expect("after a sample");
        branch.constrain(&constraints);
        let mut forked = branch.start().expect("a floor");
        forked.next_sample().expect("propagates");
        assert_eq!(forked.least(), [None]);
        let mut resumed = start(Some(forked.checkpoint()));
        resumed.constrain(&constraints).expect("a floor");
        while resumed.next_sample().expect("propagates").is_some() {}
        let margin = run.world.state().spacecraft[0].orbit.position.norm() - 6.378e6;
        assert_eq!(resumed.least(), [run.delivered.map(|fork| (margin, fork))]);
    }

    #[test]
    fn a_span_ending_at_the_first_epoch_is_dropped() {
        let epoch = Epoch::from_et_seconds(0.0);
        assert_eq!(clip([0.0, 60.0], epoch, Some(epoch + Unit::Second * 60)), None);
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_change_at_the_last_sample_is_not_reported_again_on_resume() {
        // Items 4, 7: the battery's failure at 120 s, a sample, takes E from 8e5 J to k C = 5e5 J through a rule on
        // 6e5 J: one change at that sample's epoch, in the step a resume from there takes again.
        let (forces, environment) = around();
        let battery = Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 });
        let (name, quantity) = (String::new(), Quantity::Energy);
        let rules = vec![Rule { name, quantity, level: 6e5, rising: false, mode: None }];
        let parts = Subsystems { battery, rules, ..BARE };
        let plan = plan(parts, Some((120.0, Failure::Battery(0.5))));
        let start = |at| {
            Run::with_subsystems(plan.clone(), &forces, &[], &[], &environment, at).expect("valid")
        };
        let mut run = start(None);
        (0..3).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
        let found: Vec<_> = run.changes().iter().map(|c| c.epoch - run.start).collect();
        assert_eq!(found, [Unit::Second * 120]);
        let mut resumed = start(Some(run.checkpoint()));
        resumed.next_sample().expect("propagates");
        assert_eq!(resumed.changes(), []);
    }

    /// [`plan`]'s craft without subsystems, its 0.01 rad/s damped every second by wheels on x, y and z.
    fn controlled() -> Plan {
        let mut plan = plan(BARE, None);
        let (mut craft, mut state) = (plan.world.config()[0].clone(), plan.world.state().clone());
        let wheel = |axis| Wheel { axis, inertia: 0.05, torque: 0.1, speed: 600.0 };
        let (bias, dumping) = (Vector3::zeros(), false);
        craft.control = Some(Control {
            period: Unit::Second * 1,
            law: Law::Damper { gain: 0.1 },
            target: Target::Inertial(UnitQuaternion::identity()),
            sensors: Sensors { attitude: 0.0, rate: 0.0, bias, seed: 0, stream: 0 },
            wheels: [Vector3::x(), Vector3::y(), Vector3::z()].map(wheel).to_vec(),
            couples: vec![],
            dump: None,
        });
        let inertia = Matrix3::identity() * 100.0;
        craft.mass_properties = MassProperties::new(inertia, Matrix3::zeros()).ok();
        craft.subsystems = None;
        let (orientation, rate) = (UnitQuaternion::identity(), Vector3::x() * 0.01);
        let s = &mut state.spacecraft[0];
        s.attitude = Some(Attitude { orientation, rate });
        s.control = Some(ControlState { momentum: [0.0; 6], propellant: 0.0, dumping });
        s.subsystems = None;
        plan.world = World::new([craft].into(), state).expect("a control and its state");
        plan
    }

    /// `plan` without its one craft's control.
    fn uncontrolled(mut plan: Plan) -> Plan {
        let (mut craft, mut state) = (plan.world.config()[0].clone(), plan.world.state().clone());
        (craft.control, state.spacecraft[0].control) = (None, None);
        plan.world = World::new([craft].into(), state).expect("neither");
        plan
    }

    #[test]
    fn a_control_without_an_environment_is_refused() {
        let forces: [Vec<Box<dyn ForceModel>>; 1] = [vec![Box::new(PointMass { mu: 3.986e14 })]];
        for (plan, want) in
            [(uncontrolled(controlled()), None), (controlled(), Some(RunError::InvalidPlan))]
        {
            assert_eq!(Run::new(plan, &forces, &[], &[]).err(), want);
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_hold_is_shown_once_this_run_has_taken_an_output_sample() {
        // At the output 60 s in, sample 60 is taken: the next is 61. A resume holds an earlier sample until its own.
        let ((f, e), id) = (around(), SpacecraftId(0));
        let start = |plan, at| Run::with_subsystems(plan, &f, &[], &[], &e, at).expect("valid");
        let mut run = start(controlled(), None);
        assert_eq!(run.held(id), None);
        (0..2).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
        assert_eq!(run.held(id).map(|h| h.next), Some(61));
        assert_eq!(run.held(SpacecraftId(1)), None);
        let mut resumed = start(controlled(), Some(run.checkpoint()));
        assert_eq!(resumed.held(id), None);
        for run in [&mut run, &mut resumed] {
            run.next_sample().expect("propagates");
        }
        assert_eq!((resumed.held(id), run.held(id).map(|h| h.next)), (run.held(id), Some(121)));
        let mut free = start(uncontrolled(controlled()), None);
        free.next_sample().expect("propagates");
        assert_eq!(free.held(id), None);
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_step_starts_from_the_hold_before_the_sample_due_there() {
        // A body-axes burn's steps end at the samples, 1 s apart: the output at 1 s takes sample 1 early, and the one at
        // 1.5 s is in the step from there, which keeps sample 0's hold (its `next` is 1) and takes sample 1 again.
        let ((f, e), mut plan) = (around(), controlled());
        let (mut craft, mut state) = (plan.world.config()[0].clone(), plan.world.state().clone());
        craft.integrator.method = Method::Rk4 { step: 10.0 };
        state.spacecraft[0].propellant_mass = 1.0;
        let start = state.spacecraft[0].orbit.epoch;
        let thrust = Thrust { force: Vector3::x() * 1e-3, isp: 300.0, axes: Axes::Body };
        let burn = FiniteBurn { start, duration: Unit::Second * 60, thrust };
        plan.schedule = Schedule::new(vec![Event::Burn(SpacecraftId(0), burn)]);
        plan.world = World::new([craft].into(), state).expect("the same parts");
        plan.output = Unit::Millisecond * 500;
        let mut run = Run::with_subsystems(plan, &f, &[], &[], &e, None).expect("valid plan");
        (0..4).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
        let at = run.checkpoint().spacecraft[0];
        assert_eq!((at.step_start.t, at.control.map(|h| h.next)), (1.0, Some(1)));
        let holds = &run.tracks[0].control.as_ref().expect("controlled").holds;
        assert_eq!(holds.iter().map(|h| h.next).collect::<Vec<_>>(), [1, 2]);
    }

    /// A craft at rest 1 AU from the Sun, along -x, for `end` s from the normal of its array, 1 m^2 of eta 1, on the Sun
    /// and turning at `rate` rad/s about z; `law` holds 10 s and its target is 2 rad off. With what it sees.
    fn turning(law: Law, rate: f64, end: i64) -> (Plan, [Environment; 1]) {
        let (_, [e]) = around();
        let sunlight = Sunlight::new(e.sunlight.ephemeris().clone(), 10).expect("radii");
        let mut plan = controlled();
        let (mut craft, mut state) = (plan.world.config()[0].clone(), plan.world.state().clone());
        let about_z = |angle| UnitQuaternion::from_scaled_axis(Vector3::z() * angle);
        let c = craft.control.as_mut().expect("controlled");
        (c.law, c.period, c.target) = (law, Unit::Second * 10, Target::Inertial(about_z(PI + 2.0)));
        c.wheels.iter_mut().for_each(|w| w.torque = 10.0);
        let (name, pointing) = (String::new(), None);
        let mode = Mode { name, load: 0.0, data: 0.0, pointing, thrust: true, transmit: true };
        craft.subsystems = Some(Subsystems {
            array: Some(Array { area: 1.0, efficiency: 1.0, normal_body: Some(Vector3::x()) }),
            battery: Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 }),
            modes: vec![mode],
            ..BARE
        });
        let s = &mut state.spacecraft[0];
        s.orbit.frame = FrameId { centre: 10, orientation: 1 };
        (s.orbit.position, s.orbit.velocity) = (Vector3::x() * 1.495_978_707e11, Vector3::zeros());
        s.attitude = Some(Attitude { orientation: about_z(PI), rate: Vector3::z() * rate });
        s.subsystems =
            Some(SubsystemState { mode: 0, energy: Some(0.0), data: None, temperature: None });
        plan.end = s.orbit.epoch + Unit::Second * end;
        plan.world = World::new([craft].into(), state).expect("parts match");
        (plan, [Environment { sunlight, stations: vec![] }])
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_body_array_is_integrated_as_finely_as_the_craft_turns() {
        // One hold of `turning`, no load: E gains 1361.17 W times the integral of cos(angle), here by Simpson's rule in
        // 10 ms. The damper's w' = -w0 / 10 s stops the craft in the hold; the regulator has w' = 2 wn^2 sin 1 from rest.
        // Bound: `TURN`'s; uncut, up to 2e-3, 2e-4 and, for a turn of 0.03 rad under a changing rate, 4e-6. The last
        // is steady but for 1e-9, and slow: not cut.
        let regulator = Law::Regulator { bandwidth: 0.05, damping: 0.7 };
        let speeding = 2.0 * 0.05_f64.powi(2) * 1_f64.sin();
        let damper = Law::Damper { gain: 0.1 };
        // The law, the rate at the start, rad/s, that rate's change, rad/s^2, and whether the last step is cut.
        for (law, w, a, cut) in [
            (damper, 0.1, -0.01, true),
            (regulator, 0.0, speeding, true),
            (damper, 0.006, -0.0006, true),
            (Law::Damper { gain: 1e-9 }, 0.006, 0.0, false),
        ] {
            let ((plan, e), forces) = (turning(law, w, 10), [vec![]]);
            let mut run =
                Run::with_subsystems(plan, &forces, &[], &[], &e, None).expect("valid plan");
            run.advance(run.plan.end).expect("propagates");
            assert_eq!(run.tracks[0].subs.len() > 2, cut, "{w}");
            let got = run.world().state().spacecraft[0].subsystems.and_then(|z| z.energy);
            let cos = |k: u32| {
                let t = f64::from(k) / 100.0;
                (w * t + a * t * t / 2.0).cos()
            };
            let sum: f64 =
                (0..500).map(|k| cos(2 * k) + 4.0 * cos(2 * k + 1) + cos(2 * k + 2)).sum();
            let gain = 1_361.166_465_408_575_3 * sum / 300.0;
            approx::assert_relative_eq!(got.expect("a battery"), gain, max_relative = 8.4e-8);
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_later_hold_is_cut_by_the_change_of_its_own_rate() {
        // The damper of 0.05 /s halves the rate in each hold of 10 s: from 0.003 to 0.0015 rad/s in the second, w' =
        // 1.5e-4 rad/s^2, so the orbit's last step, which starts in it, has one cut, 0.07 / sqrt(w') = 5.715 476 066 s
        // on. 1e-6 s: the rates' integration at 1e-12.
        let ((plan, e), forces) = (turning(Law::Damper { gain: 0.05 }, 0.006, 20), [vec![]]);
        let mut run = Run::with_subsystems(plan, &forces, &[], &[], &e, None).expect("valid plan");
        run.advance(run.plan.end).expect("propagates");
        let times: Vec<_> = run.tracks[0].subs.iter().map(|b| b.t).collect();
        assert!(times[0] > 10.0, "{times:?}");
        approx::assert_abs_diff_eq!(
            times[..],
            [times[0], times[0] + 5.715_476_066, 20.0],
            epsilon = 1e-6
        );
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_wheel_that_fails_twice_stays_failed() {
        let ((f, e), mut plan) = (around(), controlled());
        let id = SpacecraftId(0);
        let start = plan.world.state().spacecraft[0].orbit.epoch;
        let lost = |s: i64| Event::Failure(id, start + Unit::Second * s, Failure::Wheel(0));
        plan.schedule = Schedule::new(vec![lost(10), lost(20)]);
        let mut run = Run::with_subsystems(plan, &f, &[], &[], &e, None).expect("valid plan");
        let mut torque = || {
            run.next_sample().expect("propagates");
            run.held(id).expect("controlled").command.torque[0]
        };
        assert!(torque() > 0.0, "it damps before");
        assert_eq!(torque(), 0.0);
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_reconfigured_craft_keeps_the_hold_the_run_commanded() {
        // Sample 60 falls on the fork, 60 s in: inside a step, or at the start of the segment after an impulse there. An
        // event or end given to the branch first cuts the step that holds the fork; the past stays as it was flown,
        // and the new gain waits for sample 61.
        let ((f, e), id) = (around(), SpacecraftId(0));
        let mut p = controlled();
        let (mut craft, mut state) = (p.world.config()[0].clone(), p.world.state().clone());
        let start = state.spacecraft[0].orbit.epoch;
        let inertia = Matrix3::from_diagonal(&Vector3::new(100.0, 150.0, 200.0));
        craft.mass_properties = MassProperties::new(inertia, Matrix3::zeros()).ok();
        state.spacecraft[0].attitude.as_mut().expect("one").rate = Vector3::new(0.01, 0.02, -0.01);
        p.world = World::new([craft.clone()].into(), state).expect("the same parts");
        let at = |s: i64| start + Unit::Second * s;
        let impulse = |s| {
            let (delta_v, axes) = (Vector3::x(), Axes::Inertial);
            Event::Maneuver(id, ImpulsiveManeuver { epoch: at(s), delta_v, axes })
        };
        craft.control.as_mut().expect("controlled").law = Law::Damper { gain: 0.2 };
        for events in [vec![], vec![impulse(60)]] {
            let plan = Plan { schedule: Schedule::new(events), ..p.clone() };
            let mut run = Run::with_subsystems(plan, &f, &[], &[], &e, None).expect("valid plan");
            (0..2).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
            for (event, end) in [(None, p.end), (Some(impulse(61)), p.end), (None, at(61))] {
                let mut branch = run.fork().expect("at a sample");
                branch.set_output(Unit::Millisecond * 500).expect("the fork is a sample of it");
                event.map_or(Ok(()), |e| branch.schedule(e)).expect("after the fork");
                branch.set_end(end).expect("after the fork");
                // Twice: the second starts from the first's restart.
                branch.displace(id, &Vector6::repeat(1.0)).expect("displaced");
                branch.configure(id, craft.clone(), 0.0).expect("the same parts");
                let mut branch = branch.start().expect("valid branch");
                branch.next_sample().expect("propagates");
                assert_eq!(branch.held(id).map(|h| h.next), Some(61));
                assert_eq!(branch.held(id), run.held(id));
            }
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_campaign_sets_the_stream_in_the_config_of_its_branch() {
        let ((f, e), id) = (around(), SpacecraftId(0));
        let mut run = Run::with_subsystems(controlled(), &f, &[], &[], &e, None).expect("valid");
        run.next_sample().expect("propagates");
        let mut branch = run.fork().expect("at a sample");
        let mut config = run.world().config()[0].clone();
        config.control.as_mut().expect("controlled").law = Law::Damper { gain: 0.2 };
        branch.configure(id, config.clone(), 0.0).expect("the same parts");
        let campaign = Campaign { seed: 9, variations: vec![] };
        campaign.apply(3, &run.plan.schedule, run.world(), &mut branch).expect("applies");
        config.control.as_mut().expect("controlled").sensors.stream = 3;
        assert_eq!(branch.plan.world.config()[0], config);
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_control_that_a_run_refuses_is_refused_by_configure_and_leaves_the_branch_unchanged() {
        let ((f, e), id) = (around(), SpacecraftId(0));
        let mut run = Run::with_subsystems(controlled(), &f, &[], &[], &e, None).expect("valid");
        run.next_sample().expect("propagates");
        let mut branch = run.fork().expect("at a sample");
        let (config, at) = (run.world().config()[0].clone(), branch.at.clone());
        let refused: [fn(&mut Control); 3] = [
            |c| c.law = Law::Regulator { bandwidth: 0.6, damping: 0.7 },
            // A dump without couples.
            |c| c.dump = Some(Dump { above: 0.2, below: 0.8, gain: 0.01 }),
            |c| c.wheels[0].axis = Vector3::x() * 2.0,
        ];
        for change in refused {
            let mut new = config.clone();
            change(new.control.as_mut().expect("controlled"));
            assert_eq!(branch.configure(id, new, 0.0), Err(BranchError::Spacecraft));
            assert_eq!((&branch.at, branch.provenance().until), (&at, None));
            assert_eq!(branch.plan.world.config()[0], config);
        }
        let mut new = config;
        new.control.as_mut().expect("controlled").law = Law::Damper { gain: 0.2 };
        branch.configure(id, new, 0.0).expect("a valid control");
        assert!(branch.start().is_ok());
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_controlled_craft_given_a_battery_too_small_for_its_charge_can_be_given_another() {
        // The start judges the charge, 8e5 J, by the last config, as without a control.
        let ((f, e), id) = (around(), SpacecraftId(0));
        let battery = |capacity| Some(Battery { capacity, charge: 1.0, discharge: 1.0 });
        let (mut p, parts) =
            (controlled(), plan(Subsystems { battery: battery(1e6), ..BARE }, None));
        let (mut craft, mut state) = (p.world.config()[0].clone(), p.world.state().clone());
        craft.subsystems.clone_from(&parts.world.config()[0].subsystems);
        state.spacecraft[0].subsystems = parts.world.state().spacecraft[0].subsystems;
        p.world = World::new([craft.clone()].into(), state).expect("the parts and their state");
        let mut run = Run::with_subsystems(p, &f, &[], &[], &e, None).expect("valid plan");
        run.next_sample().expect("propagates");
        let mut branch = run.fork().expect("at a sample");
        for (capacity, starts) in [(7e5, false), (9e5, true)] {
            craft.subsystems.as_mut().expect("subsystems").battery = battery(capacity);
            branch.configure(id, craft.clone(), 0.0).expect("the same parts");
            assert_eq!(branch.clone().start().err(), (!starts).then_some(RunError::InvalidPlan));
        }
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_campaign_is_refused_while_a_controlled_craft_burns() {
        let ((f, e), id, mut p) = (around(), SpacecraftId(0), controlled());
        let craft = p.world.spacecraft_mut(id).expect("one craft");
        craft.propellant_mass = 1.0;
        let start = craft.orbit.epoch + Unit::Second * 30;
        let thrust = Thrust { force: Vector3::x() * 1e-3, isp: 300.0, axes: Axes::Rtn };
        let burn = FiniteBurn { start, duration: Unit::Second * 60, thrust };
        p.schedule = Schedule::new(vec![Event::Burn(id, burn)]);
        let mut run = Run::with_subsystems(p, &f, &[], &[], &e, None).expect("valid plan");
        (0..2).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
        let mut branch = run.fork().expect("at a sample");
        let campaign = Campaign { seed: 9, variations: vec![] };
        let applied = campaign.apply(3, &run.plan.schedule, run.world(), &mut branch);
        assert_eq!(applied, Err(BranchError::Spacecraft));
        assert_eq!((&branch.at, branch.provenance().until), (&run.checkpoint(), None));
        assert_eq!(branch.plan.world.config(), run.plan.world.config());
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_twins_update_on_a_sample_charges_its_pulses_once() {
        // Without noise the new plan's sample 0 is the run's sample at the update: the same pulses from the same tank.
        // At the start, where no sample was taken before, and at 60 s.
        let ((f, e), id) = (around(), SpacecraftId(0));
        let mut p = controlled();
        let (mut craft, mut state) = (p.world.config()[0].clone(), p.world.state().clone());
        let couple = |f: f64| {
            let (position, force) = (Vector3::y(), Vector3::z() * f);
            Couple { position, force, isp: 200.0, min_on: 0.0 }
        };
        let c = craft.control.as_mut().expect("controlled");
        c.couples = [0.5, -0.5].map(couple).to_vec();
        c.dump = Some(Dump { above: 0.02, below: 0.01, gain: 0.01 });
        let z = state.spacecraft[0].control.as_mut().expect("controlled");
        (z.momentum[0], z.propellant) = (20.0, 1.0);
        p.world = World::new([craft].into(), state).expect("the same parts");
        for n in [1, 2] {
            let mut run =
                Run::with_subsystems(p.clone(), &f, &[], &[], &e, None).expect("valid plan");
            (0..n).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
            let s = run.world().state().spacecraft[0];
            let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
            let provenance = apsis_core::estimate::Provenance::Given;
            let estimate = EstimatedState { state: s.orbit, covariance, provenance };
            let mut twin = Twin::new(p.clone(), &f, &[], &[], &[]).with_environment(&e);
            twin.apply(&Input::Estimate(id, estimate)).expect("accepted");
            let mut updated = Run::with_subsystems(twin.plan().clone(), &f, &[], &[], &e, None)
                .expect("valid plan");
            updated.next_sample().expect("propagates");
            let [flown, twin] = [&run, &updated].map(|run| {
                let z = run.world().state().spacecraft[0].control.expect("controlled");
                (run.held(id).expect("controlled").command.on, z.propellant)
            });
            assert!(flown.0[1] > 0.1, "{flown:?}");
            assert_eq!(twin.0, flown.0);
            // ADR 0053's bound on the propellant, kg; a pulse of 0.1 s takes 5e-5 kg.
            approx::assert_abs_diff_eq!(twin.1, flown.1, epsilon = 1e-12);
        }
    }

    #[test]
    fn impulses_a_nanosecond_apart_that_hifitime_ties_are_applied_each_at_its_epoch() {
        // `Epoch`'s order ties these two, its equality does not (`tests/scales.rs`).
        let start = Epoch::from_et_seconds(1e8);
        let tied = [1_629_893_951, 1_629_893_952].map(|ns| start + Unit::Nanosecond * ns);
        assert!(tied[0].cmp(&tied[1]).is_eq());
        let impulse = |epoch| {
            let (delta_v, axes) = (Vector3::x(), Axes::Inertial);
            Event::Maneuver(SpacecraftId(0), ImpulsiveManeuver { epoch, delta_v, axes })
        };
        let schedule = Schedule::new(tied.map(impulse).to_vec());
        let mut plan = Plan { schedule, ..uncontrolled(controlled()) };
        plan.world.spacecraft_mut(SpacecraftId(0)).expect("one craft").orbit.epoch = start;
        plan.end = start + Unit::Second * 5;
        let forces: [Vec<Box<dyn ForceModel>>; 1] = [vec![Box::new(PointMass { mu: 3.986e14 })]];
        let mut run = Run::new(plan, &forces, &[], &[]).expect("valid plan");
        while run.next_sample().expect("propagates").is_some() {}
        let applied: Vec<_> = run.outcomes().iter().map(|o| et(o.start)).collect();
        assert_eq!(applied, tied.map(et));
    }

    #[test]
    #[ignore = "dataset: de440s, gm_de440, pck00011"]
    fn a_wheel_or_couple_failure_without_a_control_is_refused() {
        // A craft with subsystems, so that its other acts are accepted.
        let (forces, environment) = around();
        for (failure, want) in [
            (Failure::Thruster, None),
            (Failure::Wheel(0), Some(RunError::InvalidPlan)),
            (Failure::Couple(0), Some(RunError::InvalidPlan)),
        ] {
            let plan = plan(BARE, Some((120.0, failure)));
            let run = Run::with_subsystems(plan, &forces, &[], &[], &environment, None);
            assert_eq!(run.err(), want, "{failure:?}");
        }
    }
}
