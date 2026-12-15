//! The live plan of a digital twin (ADR 0040): an update is a new plan, never a change to a live run.
//! An estimate at t replaces the world at t, found by running the old plan to t; the plan restarts there and
//! lasts as long as the first one. Std only: the caller owns threads, channels and clocks.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::branch::{Branch, BranchError};
use crate::run::{Detector, PairDetector, Plan, Run, RunError};
use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftId, World};
use apsis_core::estimate::EstimatedState;
use apsis_core::filter::Observation;
use apsis_core::force::ForceModel;
use apsis_core::maneuver::FiniteBurn;
use hifitime::{Duration, Epoch};
use nalgebra::Matrix6;
use serde::{Deserialize, Serialize};

/// What the twin is told, in the order it arrives.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Input {
    /// A new estimate of a spacecraft at the estimate's epoch.
    Estimate(SpacecraftId, EstimatedState),
    /// Adds an event.
    Schedule(Event),
    /// Removes the first scheduled event equal to it.
    Cancel(Event),
    /// An observation of a spacecraft at its reception epoch (ADR 0045).
    Observe(SpacecraftId, Observation),
}

/// The current plan with what runs it.
pub struct Twin<'a> {
    plan: Plan,
    horizon: Duration,
    forces: &'a [Vec<Box<dyn ForceModel>>],
    detectors: &'a [Vec<Detector>],
    pairs: &'a [PairDetector],
    process_noise: &'a [f64],
}

fn start(plan: &Plan) -> Option<Epoch> {
    plan.world.state().spacecraft.first().map(|s| s.orbit.epoch)
}

impl<'a> Twin<'a> {
    /// Starts at `plan`; every later plan spans its end minus its start, zero without spacecraft.
    #[must_use]
    pub fn new(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
        process_noise: &'a [f64],
    ) -> Self {
        let horizon = start(&plan).map_or(Duration::ZERO, |s| plan.end - s);
        Self { plan, horizon, forces, detectors, pairs, process_noise }
    }

    /// Stub (T-0232): the world of the plan cut at `t` and `id`'s prior covariance P- there, process
    /// noise of `process_noise[id]` m^2/s^3 mapped by Phi in 30 s pieces (ADR 0045).
    pub fn prior(&self, id: SpacecraftId, t: Epoch) -> Result<(World, Matrix6<f64>), RunError> {
        unimplemented!()
    }

    /// Takes `input` into the plan; a refusal leaves the plan unchanged.
    pub fn apply(&mut self, input: &Input) -> Result<(), RunError> {
        match input {
            Input::Estimate(id, e) => self.estimate(*id, e),
            Input::Observe(..) => unimplemented!(),
            Input::Schedule(event) => {
                let known = self.plan.world.state().spacecraft.len();
                self.edit(event.epoch(), |events| {
                    if event.spacecraft().0 as usize >= known {
                        return Err(BranchError::Spacecraft);
                    }
                    events.push(*event);
                    Ok(())
                })
            }
            Input::Cancel(event) => self.edit(event.epoch(), |events| {
                let i = events.iter().position(|e| e == event).ok_or(BranchError::NoSuchEvent)?;
                events.remove(i);
                Ok(())
            }),
        }
    }

    /// Edits the events at `epoch`, which must be in (start, end], as [`Branch`] does.
    fn edit(
        &mut self,
        epoch: Epoch,
        change: impl FnOnce(&mut Vec<Event>) -> Result<(), BranchError>,
    ) -> Result<(), RunError> {
        if start(&self.plan).is_none_or(|s| epoch <= s) || epoch > self.plan.end {
            return Err(BranchError::Outside.into());
        }
        let mut events = self.plan.schedule.events().to_vec();
        change(&mut events)?;
        self.plan.schedule = Schedule::new(events);
        Ok(())
    }

    fn estimate(&mut self, id: SpacecraftId, e: &EstimatedState) -> Result<(), RunError> {
        let t = e.state.epoch;
        if start(&self.plan).is_none_or(|s| t < s) {
            return Err(BranchError::Outside.into());
        }
        let known = self.plan.world.state().spacecraft.get(id.0 as usize);
        if known.is_none_or(|s| s.orbit.frame != e.state.frame) {
            return Err(BranchError::Spacecraft.into());
        }
        let (events, later): (Vec<_>, Vec<_>) =
            self.plan.schedule.events().iter().copied().partition(|e| e.epoch() <= t);
        // A burn under way continues from t for what is left of it.
        let rest = events.iter().filter_map(|e| match e {
            Event::Burn(id, b) if b.start + b.duration > t => Some(Event::Burn(
                *id,
                FiniteBurn { start: t, duration: b.duration - (t - b.start), ..*b },
            )),
            _ => None,
        });
        let schedule = Schedule::new(rest.chain(later).collect());
        let cut = Plan { end: t, schedule: Schedule::new(events), ..self.plan.clone() };
        let mut world = Run::new(cut, self.forces, self.detectors, self.pairs)?.finish()?;
        let s = world.spacecraft_mut(id).expect("known id");
        (s.orbit, s.covariance) = (e.state, Some(e.covariance));
        self.plan = Plan { world, end: t + self.horizon, schedule, ..self.plan.clone() };
        Ok(())
    }

    /// The current plan.
    #[must_use]
    pub fn plan(&self) -> &Plan {
        &self.plan
    }

    /// A prediction of the plan from its first sample on.
    pub fn fork(&self) -> Result<Branch<'a>, RunError> {
        let mut run = Run::new(self.plan.clone(), self.forces, self.detectors, self.pairs)?;
        run.next_sample()?;
        run.fork().ok_or(RunError::InvalidPlan)
    }
}
