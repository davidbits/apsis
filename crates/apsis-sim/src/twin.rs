//! The live plan of a digital twin (ADR 0040): an update is a new plan, never a change to a live run.
//! An estimate at t replaces the world at t, found by running the old plan to t; the plan restarts there and
//! lasts as long as the first one. Std only: the caller owns threads, channels and clocks.

use crate::branch::{Branch, BranchError};
use crate::run::{Detector, PairDetector, Plan, Run, RunError, in_et};
use crate::schedule::{Event, Schedule, et};
use crate::world::{SpacecraftId, SpacecraftState, World};
use apsis_core::estimate::{Covariance, CovarianceError, EstimatedState};
use apsis_core::filter::{Observation, UpdateError, process_noise, update};
use apsis_core::force::ForceModel;
use apsis_core::maneuver::FiniteBurn;
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::Environment;
use hifitime::{Duration, Epoch, TimeScale, Unit};
use nalgebra::Matrix6;
use serde::{Deserialize, Serialize};

/// Events replaced at once.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Edit {
    /// Taken out first, each the first scheduled event equal to it.
    pub remove: Vec<Event>,
    /// Scheduled after the removals.
    pub add: Vec<Event>,
}

impl Edit {
    /// The edit that removes what this one adds and adds what it removes.
    #[must_use]
    pub fn inverse(&self) -> Self {
        Self { remove: self.add.clone(), add: self.remove.clone() }
    }
}

/// What the twin is told, in the order it arrives.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Input {
    /// A new estimate of a spacecraft at the estimate's epoch.
    Estimate(SpacecraftId, EstimatedState),
    /// Adds an event.
    Schedule(Event),
    /// Removes the first scheduled event equal to it.
    Cancel(Event),
    /// An observation of a spacecraft at its reception epoch (ADR 0045).
    Observe(SpacecraftId, Observation),
    /// Replaces events, whole or not at all; refused too if [`Twin::fork`] would refuse the plan after it.
    Edit(Edit),
}

/// The current plan with what runs it.
pub struct Twin<'a> {
    plan: Plan,
    horizon: Duration,
    forces: &'a [Vec<Box<dyn ForceModel>>],
    detectors: &'a [Vec<Detector>],
    pairs: &'a [PairDetector],
    process_noise: &'a [f64],
    environment: &'a [Environment],
}

fn start(plan: &Plan) -> Option<Epoch> {
    plan.world.state().spacecraft.first().map(|s| s.orbit.epoch)
}

/// A world and the spacecraft with subsystems on which no burn thrusts there.
type Cut = (World, Vec<SpacecraftId>);

/// `id`'s prior `P- = Phi (P0 + sum_k Phi_k^-1 Q(t_k - t_k-1) Phi_k^-T) Phi^T` at `t` in `run`, from P0
/// at `start` and noise `q` m^2/s^3; the pieces end at `start + 30 k` s before `t`, then at `t`, which keeps the
/// mapping error at 7.4e-4 of the noise (ADR 0045).
fn mapped(
    run: &mut Run,
    id: SpacecraftId,
    (q, p0): (f64, Covariance),
    (start, t): (Epoch, Epoch),
) -> Result<Covariance, RunError> {
    let ends = (1..).map(|k| start + 30 * Unit::Second * k).take_while(|&e| et(e) < et(t));
    let (mut sum, mut from, mut phi) = (Matrix6::zeros(), start, Matrix6::identity());
    for to in ends.chain([t]) {
        phi = run.transition(id, to)?.ok_or(BranchError::Spacecraft)?;
        let inverse = phi.try_inverse().ok_or(CovarianceError::NotPositiveDefinite);
        let inverse = inverse.map_err(UpdateError::from)?;
        sum += inverse * process_noise(q, (to - from).to_seconds()) * inverse.transpose();
        from = to;
    }
    let n = phi * sum * phi.transpose();
    let p = p0.propagate(&phi).matrix() + (n + n.transpose()) * 0.5;
    Ok(Covariance::new(&p).map_err(UpdateError::from)?)
}

impl<'a> Twin<'a> {
    /// Starts at `plan`; every later plan spans its end minus its start, zero without spacecraft.
    /// `process_noise[i]` is q of `SpacecraftId(i)`, m^2/s^3 (ADR 0045); a missing entry or a q that is not
    /// positive (zero, negative or NaN) is no noise.
    #[must_use]
    pub fn new(
        plan: Plan,
        forces: &'a [Vec<Box<dyn ForceModel>>],
        detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector],
        process_noise: &'a [f64],
    ) -> Self {
        let plan = in_et(plan);
        let horizon = start(&plan).map_or(Duration::ZERO, |s| plan.end - s);
        Self { plan, horizon, forces, detectors, pairs, process_noise, environment: &[] }
    }

    /// Gives the subsystems of `SpacecraftId(i)` `environment[i]` to see, as [`Run::with_subsystems`] does; without
    /// it a plan with subsystems does not run.
    #[must_use]
    pub fn with_environment(self, environment: &'a [Environment]) -> Self {
        Self { environment, ..self }
    }

    /// The world of the plan cut at `t` and `id`'s prior covariance P- there: the run's own with `id`'s
    /// process noise mapped by Phi in 30 s pieces (ADR 0045), with none exactly the run's, but for the pulses of a
    /// control sample at `t`: they are not charged yet.
    pub fn prior(&self, id: SpacecraftId, t: Epoch) -> Result<(World, Matrix6<f64>), RunError> {
        let ((world, _), p) = self.priors(id, t, |j| j == id, |_| true)?;
        Ok((world, p))
    }

    /// [`Twin::prior`] of an `id` that `fits`, with the priors of the spacecraft `among` picks as their
    /// covariances in the world, and [`Twin::cut`]'s idle ones.
    fn priors(
        &self,
        id: SpacecraftId,
        t: Epoch,
        among: impl Fn(SpacecraftId) -> bool,
        fits: impl Fn(&SpacecraftState) -> bool,
    ) -> Result<(Cut, Matrix6<f64>), RunError> {
        self.known(id, |s| s.covariance.is_some() && fits(s))?;
        let t = t.to_time_scale(TimeScale::ET);
        if et(t) > et(self.plan.end) {
            return Err(BranchError::Outside.into());
        }
        let cut = self.cut(t, among)?;
        let p = cut.0.state().spacecraft[id.0 as usize].covariance.expect("known to have one");
        Ok((cut, p.matrix()))
    }

    /// Takes `input` into the plan; a refusal leaves the plan unchanged.
    pub fn apply(&mut self, input: &Input) -> Result<(), RunError> {
        // No twin flies a launch yet, and a cut drops the later steps, so no run would refuse them.
        let ascent = |e: &Event| matches!(e, Event::Ascent(..));
        let launch = self.plan.schedule.events().iter().any(ascent);
        match input {
            Input::Estimate(..) | Input::Observe(..) if launch => Err(RunError::InvalidPlan),
            Input::Schedule(e) if launch || ascent(e) => Err(RunError::InvalidPlan),
            Input::Estimate(id, e) => self.estimate(*id, e),
            Input::Observe(id, o) => self.observe(*id, o),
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
            Input::Edit(edit) => {
                let before = self.plan.schedule.clone();
                let removals = edit.remove.iter().map(|&e| Input::Cancel(e));
                let done = removals
                    .chain(edit.add.iter().map(|&e| Input::Schedule(e)))
                    .try_for_each(|i| self.apply(&i))
                    .and_then(|()| self.fork().map(drop));
                if done.is_err() {
                    self.plan.schedule = before;
                }
                done
            }
        }
    }

    /// Edits the events at `epoch`, which must be in (start, end], as [`Branch`] does.
    fn edit(
        &mut self,
        epoch: Epoch,
        change: impl FnOnce(&mut Vec<Event>) -> Result<(), BranchError>,
    ) -> Result<(), RunError> {
        if start(&self.plan).is_none_or(|s| et(epoch) <= et(s)) || et(epoch) > et(self.plan.end) {
            return Err(BranchError::Outside.into());
        }
        let mut events = self.plan.schedule.events().to_vec();
        change(&mut events)?;
        self.plan.schedule = Schedule::new(events);
        Ok(())
    }

    fn estimate(&mut self, id: SpacecraftId, e: &EstimatedState) -> Result<(), RunError> {
        self.known(id, |s| s.orbit.frame == e.state.frame)?;
        let state = State { epoch: e.state.epoch.to_time_scale(TimeScale::ET), ..e.state };
        let cut = self.cut(state.epoch, |j| j != id)?;
        self.restart(cut, id, state, e.covariance)
    }

    /// `Estimate`'s path with the update of `id`'s prior at the observation's epoch (ADR 0045).
    fn observe(&mut self, id: SpacecraftId, o: &Observation) -> Result<(), RunError> {
        let (cut, p) = self.priors(id, o.epoch, |_| true, |s| s.orbit.frame == o.frame)?;
        let u = update(&cut.0.state().spacecraft[id.0 as usize].orbit, &p, &o.measurement)?;
        self.restart(cut, id, u.state, u.covariance)
    }

    /// `Spacecraft` unless `id` is in the world and its state `fits`.
    fn known(
        &self,
        id: SpacecraftId,
        fits: impl Fn(&SpacecraftState) -> bool,
    ) -> Result<(), RunError> {
        let known = self.plan.world.state().spacecraft.get(id.0 as usize);
        known.filter(|s| fits(s)).map(|_| ()).ok_or(BranchError::Spacecraft.into())
    }

    /// The world of the plan cut at `t`, before the pulses of a control sample due there, which the new plan takes;
    /// `Outside` before its start. Each spacecraft `among` picks with a covariance and q > 0 has its prior there as its
    /// covariance (ADR 0045's amendment); one run serves all.
    fn cut(&self, t: Epoch, among: impl Fn(SpacecraftId) -> bool) -> Result<Cut, RunError> {
        let start = start(&self.plan).filter(|&s| et(s) <= et(t)).ok_or(BranchError::Outside)?;
        let events = self.plan.schedule.events().iter().filter(|e| et(e.epoch()) <= et(t)).copied();
        let cut = Plan { end: t, schedule: Schedule::new(events.collect()), ..self.plan.clone() };
        let (f, d, p) = (self.forces, self.detectors, self.pairs);
        let mut run = Run::with_subsystems(cut, f, d, p, self.environment, None)?;
        let (mut priors, mut idle) = (vec![], vec![]);
        let crafts = (0..).map(SpacecraftId).zip(&self.plan.world.state().spacecraft);
        for (j, s) in crafts.filter(|(j, _)| among(*j)) {
            let q = self.process_noise.get(j.0 as usize).filter(|&&q| q > 0.0);
            if let (Some(&q), Some(p0)) = (q, s.covariance) {
                priors.push((j, mapped(&mut run, j, (q, p0), (start, t))?));
            }
        }
        let configs = (0..).map(SpacecraftId).zip(self.plan.world.config().iter());
        for (j, _) in configs.filter(|(_, c)| c.subsystems.is_some()) {
            // Steps `j`'s track to `t`, past the burns that start or stop there.
            run.transition(j, t)?;
            if run.checkpoint().spacecraft[j.0 as usize].burn_stop.is_none() {
                idle.push(j);
            }
        }
        let mut world = run.hand_over()?;
        for (j, p) in priors {
            world.spacecraft_mut(j).expect("known id").covariance = Some(p);
        }
        Ok((world, idle))
    }

    /// Restarts the plan at `world`, the plan cut at `state`'s epoch t, with `id`'s orbit and covariance. `Spacecraft`
    /// if a burn under way is of a craft whose mode has stopped thrusting since: the new plan would skip it.
    fn restart(
        &mut self,
        (mut world, idle): Cut,
        id: SpacecraftId,
        state: State,
        covariance: Covariance,
    ) -> Result<(), RunError> {
        let t = state.epoch;
        let under_way = |id, b: &FiniteBurn| {
            et(b.start) <= et(t) && et(b.start + b.duration) > et(t) && !idle.contains(&id)
        };
        let skips = |id: SpacecraftId| {
            let i = id.0 as usize;
            let (c, z) = (&world.config()[i].subsystems, world.state().spacecraft[i].subsystems);
            c.as_ref().zip(z).is_some_and(|(c, z)| !c.modes[usize::from(z.mode)].thrust)
        };
        let events = self.plan.schedule.events();
        if events.iter().any(|e| matches!(e, Event::Burn(id, b) if under_way(*id, b) && skips(*id)))
        {
            return Err(BranchError::Spacecraft.into());
        }
        let later = events.iter().filter_map(|e| match *e {
            // A burn under way continues from t for what is left of it.
            Event::Burn(id, b) if under_way(id, &b) => Some(Event::Burn(
                id,
                FiniteBurn { start: t, duration: b.duration - (t - b.start), ..b },
            )),
            // A failure is permanent but not in the world: the new plan has it from its start (ADR 0050).
            Event::Failure(id, u, f) if et(u) <= et(t) => Some(Event::Failure(id, t, f)),
            e => Some(e).filter(|e| et(e.epoch()) > et(t)),
        });
        let schedule = Schedule::new(later.collect());
        let s = world.spacecraft_mut(id).expect("known id");
        (s.orbit, s.covariance) = (state, Some(covariance));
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
        let (f, d, p) = (self.forces, self.detectors, self.pairs);
        let mut run = Run::with_subsystems(self.plan.clone(), f, d, p, self.environment, None)?;
        run.next_sample()?;
        run.fork().ok_or(RunError::InvalidPlan)
    }
}
