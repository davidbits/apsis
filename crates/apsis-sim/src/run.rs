//! The run loop over a world (ADRs 0011 and 0015): one track per spacecraft. Samples are read from the dense
//! output of the step that contains them, so they never cut a step and a trajectory is the same at any output
//! rate and whatever else is in the world. A track's segment ends at its spacecraft's next event epoch or the
//! plan's end; the propagator lands on it exactly, the events there apply in schedule order, and a new segment
//! starts from their result.

use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftId, World, WorldState};
use apsis_core::force::{ForceModel, Segment};
use apsis_core::maneuver::{ManeuverError, Thrust};
use apsis_core::propagator::{Checkpoint, Integrator, PropagationError, Propagator};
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
}

/// Where a run is: enough, with its `Plan`, to continue bit-identically.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RunCheckpoint {
    /// The world state at the last sample, or the plan's before any. Propellant is as of the end of each
    /// spacecraft's last thrusting segment, not of the sample.
    pub world: WorldState,
    /// One track per spacecraft, in id order.
    pub spacecraft: Vec<SpacecraftCheckpoint>,
    /// Index k of the next sample to yield.
    pub next_sample: u64,
}

/// Why a run cannot start or continue.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum RunError {
    /// The end is before the start, the output interval is not positive, an event is outside the run or
    /// names a spacecraft not in the world, the world is empty, its orbit epochs differ, the forces or a
    /// resumed checkpoint do not have one entry per spacecraft, two burns of one spacecraft overlap, or a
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

/// A run in progress: a pull loop that steps each spacecraft only as far as the next sample needs.
pub struct Run<'a> {
    plan: Plan,
    start: Epoch,
    world: World,
    tracks: Vec<Track<'a>>,
    next_sample: u64,
}

/// One spacecraft's segment loop: its propagator, its own events and its position in them.
struct Track<'a> {
    forces: &'a [Box<dyn ForceModel>],
    events: Vec<Event>,
    propagator: Propagator<'a>,
    at: SpacecraftCheckpoint,
}

/// The track at the start of the segment from `s`, before its first step.
fn segment_at(
    events: &[Event],
    end: Epoch,
    s: &CartesianState,
    mass: f64,
    burn: Option<(Thrust, Epoch)>,
    next_event: usize,
) -> SpacecraftCheckpoint {
    let burn_stop = burn.map(|b| b.1);
    SpacecraftCheckpoint {
        segment: Segment { epoch: s.epoch, frame: s.frame, mass, thrust: burn.map(|b| b.0) },
        segment_end: events.get(next_event).map_or(end, Event::epoch).min(burn_stop.unwrap_or(end)),
        step_start: Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0 },
        next_event,
        burn_stop,
    }
}

fn restore<'a>(
    plan: &Plan,
    forces: &'a [Box<dyn ForceModel>],
    at: &SpacecraftCheckpoint,
) -> Result<Propagator<'a>, PropagationError> {
    let dt = (at.segment_end - at.segment.epoch).to_seconds();
    Propagator::restore(at.segment, forces, &plan.integrator, dt, at.step_start)
}

impl Track<'_> {
    /// The state at `epoch`, after the events at or before it; `epoch` is at or after every earlier request.
    /// `propellant` is the spacecraft's, written at the end of each thrusting segment.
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
            let seg = self.at.segment;
            if let Some(t) = seg.thrust {
                let dt = (self.at.segment_end - seg.epoch).to_seconds();
                *propellant = (*propellant - t.mass_flow() * dt).max(0.0);
            }
            let mut burn =
                (self.at.burn_stop.filter(|&e| e > s.epoch)).zip(seg.thrust).map(|(e, t)| (t, e));
            while let Some(e) = self.events.get(self.at.next_event).filter(|e| e.epoch() == s.epoch)
            {
                match e {
                    Event::Maneuver(_, m) => s = m.apply(&s)?,
                    Event::Burn(_, b) => {
                        burn = Some(b.stop(*propellant))
                            .filter(|&e| e > s.epoch)
                            .map(|e| (b.thrust, e));
                    }
                }
                self.at.next_event += 1;
            }
            let mass = dry_mass + *propellant;
            self.at = segment_at(&self.events, plan.end, &s, mass, burn, self.at.next_event);
            self.propagator = restore(plan, self.forces, &self.at)?;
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

impl<'a> Run<'a> {
    /// Starts `plan` at its world; `forces[i]` act on `SpacecraftId(i)`.
    pub fn new(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>]) -> Result<Self, RunError> {
        Self::build(plan, forces, None)
    }

    /// Continues `plan` from a [`Run::checkpoint`] of a run with the same plan and forces.
    pub fn resume(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        at: RunCheckpoint,
    ) -> Result<Self, RunError> {
        Self::build(plan, forces, Some(at))
    }

    fn build(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        at: Option<RunCheckpoint>,
    ) -> Result<Self, RunError> {
        let (orbits, config) = (&plan.world.state().spacecraft, plan.world.config());
        let n = orbits.len();
        let start = orbits.first().ok_or(RunError::InvalidPlan)?.orbit.epoch;
        let span = start..=plan.end;
        let placed = |e: &Event| span.contains(&e.epoch()) && (e.spacecraft().0 as usize) < n;
        let invalid = span.is_empty()
            || plan.output <= Duration::ZERO
            || orbits.iter().any(|o| o.orbit.epoch != start)
            || !plan.schedule.events().iter().all(placed)
            || forces.len() != n
            || at.as_ref().is_some_and(|a| a.spacecraft.len() != n);
        if invalid {
            return Err(RunError::InvalidPlan);
        }
        let (world, tracked, next_sample) = match at {
            Some(a) => (World::new(config.clone(), a.world), Some(a.spacecraft), a.next_sample),
            None => (Ok(plan.world.clone()), None, 0),
        };
        let tracks = (0..n)
            .map(|i| {
                let events: Vec<_> = (plan.schedule.events().iter())
                    .filter(|e| e.spacecraft().0 as usize == i)
                    .copied()
                    .collect();
                let burns: Vec<_> = (events.iter())
                    .filter_map(|e| if let Event::Burn(_, b) = e { Some(b) } else { None })
                    .collect();
                let overlap = burns.windows(2).any(|w| w[1].start < w[0].start + w[0].duration);
                if overlap || (!burns.is_empty() && config[i].dry_mass <= 0.0) {
                    return Err(RunError::InvalidPlan);
                }
                let at = tracked.as_ref().map_or_else(
                    || {
                        let mass = config[i].dry_mass + orbits[i].propellant_mass;
                        segment_at(&events, plan.end, &orbits[i].orbit, mass, None, 0)
                    },
                    |t| t[i],
                );
                let propagator = restore(&plan, &forces[i], &at)?;
                Ok(Track { forces: &forces[i], events, propagator, at })
            })
            .collect::<Result<_, RunError>>()?;
        let world = world.map_err(|_| RunError::InvalidPlan)?;
        Ok(Self { plan, start, world, tracks, next_sample })
    }

    /// The world state at the next sample epoch, events at it applied; `None` once past the plan's end.
    pub fn next_sample(&mut self) -> Result<Option<&WorldState>, RunError> {
        let k = i64::try_from(self.next_sample).unwrap_or(i64::MAX);
        let epoch = self.start + self.plan.output * k;
        if epoch > self.plan.end {
            return Ok(None);
        }
        self.advance(epoch)?;
        self.next_sample += 1;
        Ok(Some(self.world.state()))
    }

    /// Where the run is, to [`Run::resume`] from.
    #[must_use]
    pub fn checkpoint(&self) -> RunCheckpoint {
        RunCheckpoint {
            world: self.world.state().clone(),
            spacecraft: self.tracks.iter().map(|t| t.at).collect(),
            next_sample: self.next_sample,
        }
    }

    /// The world at the last sample, or the plan's before any.
    #[must_use]
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world at the plan's end, after the events there; consumes any samples not yet pulled.
    pub fn finish(mut self) -> Result<World, RunError> {
        self.advance(self.plan.end)?;
        Ok(self.world)
    }

    /// Writes every spacecraft's orbit at `epoch` into the world, tracks in id order.
    fn advance(&mut self, epoch: Epoch) -> Result<(), RunError> {
        for (id, track) in (0..).map(SpacecraftId).zip(&mut self.tracks) {
            let dry_mass = self.world.config()[id.0 as usize].dry_mass;
            if let Some(s) = self.world.spacecraft_mut(id) {
                s.orbit = track.state_at(&self.plan, epoch, dry_mass, &mut s.propellant_mass)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::{SpacecraftConfig, SpacecraftState};
    use apsis_core::maneuver::{Axes, FiniteBurn};
    use apsis_core::{force::PointMass, frame::FrameId, propagator::Method};
    use hifitime::Unit;

    #[test]
    fn a_burn_checks_the_dry_mass_of_its_own_spacecraft_only() {
        let epoch = Epoch::from_et_seconds(0.0);
        let (position, velocity) = ([7.0e6, 0.0, 0.0], [0.0, 7.5e3, 0.0]);
        let frame = FrameId::EARTH_J2000;
        let orbit =
            CartesianState { epoch, frame, position: position.into(), velocity: velocity.into() };
        let config = [0.0, 1.0].map(|dry_mass| SpacecraftConfig { name: "s".into(), dry_mass });
        let spacecraft = vec![SpacecraftState { orbit, propellant_mass: 1.0 }; 2];
        let thrust = Thrust { force: [1.0, 0.0, 0.0].into(), isp: 300.0, axes: Axes::Rtn };
        let burn = FiniteBurn { start: epoch, duration: Unit::Second * 1, thrust };
        let plan = |id| Plan {
            world: World::new(config.clone().into(), WorldState { spacecraft: spacecraft.clone() })
                .expect("equal lengths"),
            end: epoch + Unit::Second * 10,
            output: Unit::Second * 1,
            integrator: Integrator {
                method: Method::Dop853 { rtol: 1e-9, atol: 1e-9 },
                max_steps: 1000,
            },
            schedule: Schedule::new(vec![Event::Burn(SpacecraftId(id), burn)]),
        };
        let forces: Vec<Vec<Box<dyn ForceModel>>> =
            (0..2).map(|_| vec![Box::new(PointMass { mu: 3.986e14 }) as _]).collect();
        assert_eq!(Run::new(plan(0), &forces).err(), Some(RunError::InvalidPlan));
        assert!(Run::new(plan(1), &forces).is_ok());
    }
}
