//! Prediction branches (ADR 0035): a run's plan and checkpoint, continued by [`Run::with_subsystems`], so unchanged
//! it is the run.

use crate::constraint::Constraint;
use crate::control::Loop;
use crate::run::{Detector, PairDetector, Plan, Run, RunCheckpoint, RunError, retaken, segment_at};
use crate::schedule::{Event, Schedule, et};
use crate::twin::Edit;
use crate::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World};
use apsis_core::force::ForceModel;
use apsis_core::subsystem::Environment;
use hifitime::{Duration, Epoch, TimeScale, Unit};
use nalgebra::Vector6;
use std::num::NonZeroUsize;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};
use std::thread;

/// What a run was at a fork.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Origin {
    /// SHA-256 of postcard(plan).
    pub plan: [u8; 32],
    /// The fork epoch; `None` before the first sample.
    pub fork: Option<Epoch>,
}

/// Where a branch came from and the earliest epoch it changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Provenance {
    /// The live run at the fork.
    pub origin: Origin,
    /// The earliest changed epoch; `None` for an unchanged branch.
    pub until: Option<Epoch>,
}

impl Provenance {
    /// Whether the branch still predicts the live run `live`: the same plan, and its last sample before `until`.
    #[must_use]
    pub fn current(&self, live: &Origin) -> bool {
        self.origin.plan == live.plan
            && self.until.is_none_or(|u| live.fork.is_none_or(|f| et(f) < et(u)))
    }
}

/// Why a change to a branch was refused.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum BranchError {
    /// An epoch outside the branch's span.
    #[error("epoch outside the branch")]
    Outside,
    /// The event to cancel is not scheduled.
    #[error("no such event")]
    NoSuchEvent,
    /// The spacecraft cannot be reconfigured: unknown, burning, or a config that adds or drops drag, radiation,
    /// `mass_properties`, `subsystems`, a part with a state (battery, storage, thermal node) or the control, changes the
    /// control's period or number of wheels or couples, or has a control that a run refuses.
    #[error("spacecraft cannot be reconfigured")]
    Spacecraft,
    /// The output interval is not usable.
    #[error("invalid output interval")]
    Output,
}

/// A prediction forked from a [`Run`] at its last sample; `Send + Sync`, unlike the run.
#[derive(Clone)]
pub struct Branch<'a> {
    pub(crate) plan: Plan,
    pub(crate) at: RunCheckpoint,
    pub(crate) forces: &'a [Vec<Box<dyn ForceModel>>],
    pub(crate) detectors: &'a [Vec<Detector>],
    pub(crate) pairs: &'a [PairDetector],
    pub(crate) environment: &'a [Environment],
    pub(crate) constraints: &'a [Constraint],
    pub(crate) provenance: Provenance,
    pub(crate) t0: Epoch,
}

impl<'a> Branch<'a> {
    fn lower(&mut self, epoch: Epoch) {
        let until = self.provenance.until.filter(|&u| et(u) < et(epoch));
        self.provenance.until = until.or(Some(epoch.to_time_scale(TimeScale::ET)));
    }

    /// Edits the events at `epoch`, which must be in (t0, end]; the branch changes from there.
    fn change_at(
        &mut self,
        epoch: Epoch,
        change: impl FnOnce(&mut Vec<Event>) -> Result<(), BranchError>,
    ) -> Result<(), BranchError> {
        if et(epoch) <= et(self.t0) || et(epoch) > et(self.plan.end) {
            return Err(BranchError::Outside);
        }
        let mut events = self.plan.schedule.events().to_vec();
        change(&mut events)?;
        self.plan.schedule = Schedule::new(events);
        self.lower(epoch);
        Ok(())
    }

    /// Adds `event`.
    pub fn schedule(&mut self, event: Event) -> Result<(), BranchError> {
        self.change_at(event.epoch(), |events| {
            events.push(event);
            Ok(())
        })
    }

    /// Removes the first scheduled event equal to `event`.
    pub fn cancel(&mut self, event: &Event) -> Result<(), BranchError> {
        self.change_at(event.epoch(), |events| {
            events.remove(events.iter().position(|e| e == event).ok_or(BranchError::NoSuchEvent)?);
            Ok(())
        })
    }

    /// [`Branch::cancel`]s the edit's removals, then [`Branch::schedule`]s its additions; a refusal changes nothing.
    pub fn edit(&mut self, edit: &Edit) -> Result<(), BranchError> {
        let before = (self.plan.schedule.clone(), self.provenance);
        let done = (edit.remove.iter().try_for_each(|e| self.cancel(e)))
            .and_then(|()| edit.add.iter().try_for_each(|&e| self.schedule(e)));
        if done.is_err() {
            (self.plan.schedule, self.provenance) = before;
        }
        done
    }

    /// Ends the branch at `end`, which is after t0 and not before a scheduled event.
    pub fn set_end(&mut self, end: Epoch) -> Result<(), BranchError> {
        let last = self.plan.schedule.events().last().map(Event::epoch);
        if et(end) <= et(self.t0) || last.is_some_and(|l| et(end) < et(l)) {
            return Err(BranchError::Outside);
        }
        self.plan.end = end.to_time_scale(TimeScale::ET);
        Ok(())
    }

    /// Samples every `output` from the plan's start; t0 must be one of them.
    pub fn set_output(&mut self, output: Duration) -> Result<(), BranchError> {
        let start = self.plan.world.state().spacecraft[0].orbit.epoch;
        let (step, since) = (output.total_nanoseconds(), (self.t0 - start).total_nanoseconds());
        if output <= Duration::ZERO || since % step != 0 {
            return Err(BranchError::Output);
        }
        self.at.next_sample = u64::try_from(since / step + 1).map_err(|_| BranchError::Output)?;
        self.plan.output = output;
        Ok(())
    }

    /// Replaces the detectors; the samples are unchanged.
    pub fn observe(&mut self, detectors: &'a [Vec<Detector>], pairs: &'a [PairDetector]) {
        (self.detectors, self.pairs) = (detectors, pairs);
    }

    /// Gives `id` `config` and `state` at t0 and restarts its track there, as `Run::new` would, Phi and the
    /// control's hold kept.
    fn restart(
        &mut self,
        id: SpacecraftId,
        config: SpacecraftConfig,
        state: &SpacecraftState,
    ) -> Result<(), BranchError> {
        let i = id.0 as usize;
        let old = self.plan.world.config().get(i).ok_or(BranchError::Spacecraft)?;
        let (next_event, burning) =
            (self.at.spacecraft[i].next_event, self.at.spacecraft[i].burn_stop);
        let shape = |c: &SpacecraftConfig| {
            let control = c.control.as_ref().map(|c| (c.period, c.wheels.len(), c.couples.len()));
            (c.drag.is_some(), c.radiation.is_some(), control)
        };
        if burning.is_some() || shape(old) != shape(&config) {
            return Err(BranchError::Spacecraft);
        }
        let environment = self.environment.get(i).filter(|_| config.control.is_some());
        let mut configs = self.plan.world.config().to_vec();
        configs[i] = config;
        let world = World::new(configs.into(), self.plan.world.state().clone())
            .map_err(|_| BranchError::Spacecraft)?;
        let plan = Plan { world, ..self.plan.clone() };
        let around = (&self.forces[i][..], environment);
        let (phi, held) = retaken(&self.plan, i, around, &self.at.spacecraft[i], self.t0)
            .map_err(|_| BranchError::Spacecraft)?;
        // Refused here, or it would be at the start and at every later change.
        Loop::of(&plan, id, environment, held).map_err(|_| BranchError::Spacecraft)?;
        // Nothing is written before this point. `resume` recomputes `segment_end`, so no events or end are needed.
        let start = (&state.orbit, phi, state.attitude, state.subsystems, held);
        let (craft, propellant) = (&plan.world.config()[i], state.propellant_mass);
        let track = segment_at((&[], &[]), self.t0, start, craft, propellant, None, next_event);
        self.plan = plan;
        self.at.spacecraft[i] = track;
        self.at.world.spacecraft[i] = *state;
        self.lower(self.t0 + Unit::Nanosecond);
        Ok(())
    }

    /// Replaces `id`'s config and propellant (kg) from t0 on; the config must keep `mass_properties`,
    /// `subsystems` and each part with a state (battery, storage, thermal node) present or absent, and a control its
    /// period and numbers of wheels and couples. The control's hold in force at t0 goes on to its next sample.
    pub fn configure(
        &mut self,
        id: SpacecraftId,
        config: SpacecraftConfig,
        propellant: f64,
    ) -> Result<(), BranchError> {
        let state = self.at.world.spacecraft.get(id.0 as usize).ok_or(BranchError::Spacecraft)?;
        self.restart(id, config, &SpacecraftState { propellant_mass: propellant, ..*state })
    }

    /// Adds `by` (m, m/s, in the state's frame) to `id`'s state at t0.
    pub fn displace(&mut self, id: SpacecraftId, by: &Vector6<f64>) -> Result<(), BranchError> {
        let i = id.0 as usize;
        let mut state = *self.at.world.spacecraft.get(i).ok_or(BranchError::Spacecraft)?;
        state.orbit.position += by.fixed_rows::<3>(0);
        state.orbit.velocity += by.fixed_rows::<3>(3);
        self.restart(id, self.plan.world.config()[i].clone(), &state)
    }

    /// Watches these constraints from the fork on, with empty tallies (ADR 0054).
    pub fn constrain(&mut self, c: &'a [Constraint]) {
        self.constraints = c;
        self.at.constraints.clear();
    }

    /// Stops propagating every covariance; the orbits keep their bits (ADR 0036).
    ///
    /// # Panics
    /// Never: the fork has one track for each spacecraft of the plan.
    pub fn without_covariance(&mut self) {
        for (id, s) in (0..).map(SpacecraftId).zip(&mut self.at.world.spacecraft) {
            s.covariance = None;
            self.plan.world.spacecraft_mut(id).expect("one track each").covariance = None;
        }
        self.at.spacecraft.iter_mut().for_each(|t| t.step_start.phi = None);
    }

    /// The plan the branch runs.
    #[must_use]
    pub fn plan(&self) -> &Plan {
        &self.plan
    }

    /// Where the branch came from; read before [`Branch::start`].
    #[must_use]
    pub fn provenance(&self) -> Provenance {
        self.provenance
    }

    /// The branch as a run, from the fork on.
    pub fn start(self) -> Result<Run<'a>, RunError> {
        let (at, environment) = (Some(self.at), self.environment);
        Run::with_subsystems(self.plan, self.forces, self.detectors, self.pairs, environment, at)
            .and_then(|mut run| run.constrain(self.constraints).map(|()| run))
    }
}

/// Runs branches `0..n` on `min(threads, n)` scoped threads: `branch(k)` is built, started and drained by `drain`
/// on one worker, and slot k of the result holds k's outcome, the same for any `threads` (ADR 0038). Once `cancel`
/// is set, branches not yet taken and runs between samples are [`RunError::Cancelled`]. A panic stops the handout
/// and is re-raised here.
pub fn predict<'a, T: Send>(
    threads: NonZeroUsize,
    n: usize,
    cancel: &'a AtomicBool,
    branch: impl Fn(usize) -> Result<Branch<'a>, BranchError> + Sync,
    drain: impl Fn(usize, Run<'a>) -> Result<T, RunError> + Sync,
) -> Vec<Result<T, RunError>> {
    let next = AtomicUsize::new(0);
    let worker = || {
        let mut done = vec![];
        loop {
            let k = next.fetch_add(1, Relaxed);
            if k >= n || cancel.load(Relaxed) {
                break done;
            }
            let work = || {
                let mut run = branch(k)?.start()?;
                run.cancel_on(cancel);
                drain(k, run)
            };
            let r = catch_unwind(AssertUnwindSafe(work)).unwrap_or_else(|p| {
                next.store(n, Relaxed);
                resume_unwind(p)
            });
            done.push((k, r));
        }
    };
    let mut out: Vec<_> = (0..n).map(|_| Err(RunError::Cancelled)).collect();
    thread::scope(|s| {
        let workers: Vec<_> = (0..threads.get().min(n)).map(|_| s.spawn(worker)).collect();
        for (k, r) in
            workers.into_iter().flat_map(|w| w.join().unwrap_or_else(|p| resume_unwind(p)))
        {
            out[k] = r;
        }
    });
    out
}
