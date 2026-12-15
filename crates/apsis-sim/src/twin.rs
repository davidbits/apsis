//! The live plan of a digital twin (ADR 0040): an update is a new plan, never a change to a live run.
//! An estimate at t replaces the world at t, found by running the old plan to t; the plan restarts there and
//! lasts as long as the first one. Std only: the caller owns threads, channels and clocks.

use crate::branch::{Branch, BranchError};
use crate::run::{Detector, PairDetector, Plan, Run, RunError};
use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftId, World};
use apsis_core::estimate::{Covariance, CovarianceError, EstimatedState};
use apsis_core::filter::{Observation, UpdateError, process_noise, update};
use apsis_core::force::ForceModel;
use apsis_core::frame::FrameId;
use apsis_core::maneuver::FiniteBurn;
use apsis_core::state::CartesianState as State;
use hifitime::{Duration, Epoch, Unit};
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

/// `id`'s prior `P- = Phi (P0 + sum_k Phi_k^-1 Q(t_k - t_k-1) Phi_k^-T) Phi^T` at `t` in `run`, from P0
/// at `start` and noise `q` m^2/s^3; the pieces end at `start + 30 k` s before `t`, then at `t`, which keeps the
/// mapping error at 7.4e-4 of the noise (ADR 0045).
fn mapped(
    run: &mut Run,
    id: SpacecraftId,
    (q, p0): (f64, Covariance),
    (start, t): (Epoch, Epoch),
) -> Result<Covariance, RunError> {
    let ends = (1..).map(|k| start + 30 * Unit::Second * k).take_while(|&e| e < t);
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
    /// `process_noise[i]` is q of `SpacecraftId(i)`, m^2/s^3, none for a missing entry (ADR 0045).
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

    /// The world of the plan cut at `t` and `id`'s prior covariance P- there: the run's own with `id`'s
    /// process noise mapped by Phi in 30 s pieces (ADR 0045), with none exactly the run's.
    pub fn prior(&self, id: SpacecraftId, t: Epoch) -> Result<(World, Matrix6<f64>), RunError> {
        self.priors(id, t, |j| j == id)
    }

    /// [`Twin::prior`] with the priors of the spacecraft `among` picks as their covariances in the world.
    fn priors(
        &self,
        id: SpacecraftId,
        t: Epoch,
        among: impl Fn(SpacecraftId) -> bool,
    ) -> Result<(World, Matrix6<f64>), RunError> {
        let known = self.plan.world.state().spacecraft.get(id.0 as usize);
        if known.is_none_or(|s| s.covariance.is_none()) {
            return Err(BranchError::Spacecraft.into());
        }
        if t > self.plan.end {
            return Err(BranchError::Outside.into());
        }
        let world = self.cut(t, among)?;
        let p =
            world.state().spacecraft[id.0 as usize].covariance.ok_or(BranchError::Spacecraft)?;
        Ok((world, p.matrix()))
    }

    /// Takes `input` into the plan; a refusal leaves the plan unchanged.
    pub fn apply(&mut self, input: &Input) -> Result<(), RunError> {
        match input {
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
        self.known(id, e.state.frame)?;
        let world = self.cut(e.state.epoch, |j| j != id)?;
        self.restart(world, id, e.state, e.covariance);
        Ok(())
    }

    /// `Estimate`'s path with the update of `id`'s prior at the observation's epoch (ADR 0045).
    fn observe(&mut self, id: SpacecraftId, o: &Observation) -> Result<(), RunError> {
        self.known(id, o.frame)?;
        let (world, p) = self.priors(id, o.epoch, |_| true)?;
        let u = update(&world.state().spacecraft[id.0 as usize].orbit, &p, &o.measurement)?;
        self.restart(world, id, u.state, u.covariance);
        Ok(())
    }

    /// `Spacecraft` unless `id` is in the world with its orbit in `frame`.
    fn known(&self, id: SpacecraftId, frame: FrameId) -> Result<(), RunError> {
        let known = self.plan.world.state().spacecraft.get(id.0 as usize);
        if known.is_none_or(|s| s.orbit.frame != frame) {
            return Err(BranchError::Spacecraft.into());
        }
        Ok(())
    }

    /// The world of the plan cut at `t`, `Outside` before its start. Each spacecraft `among` picks with a
    /// covariance and q != 0 has its prior there as its covariance (ADR 0045's amendment); one run serves all.
    fn cut(&self, t: Epoch, among: impl Fn(SpacecraftId) -> bool) -> Result<World, RunError> {
        let start = start(&self.plan).filter(|&s| s <= t).ok_or(BranchError::Outside)?;
        let events = self.plan.schedule.events().iter().filter(|e| e.epoch() <= t).copied();
        let cut = Plan { end: t, schedule: Schedule::new(events.collect()), ..self.plan.clone() };
        let mut run = Run::new(cut, self.forces, self.detectors, self.pairs)?;
        let mut priors = vec![];
        let crafts = (0..).map(SpacecraftId).zip(&self.plan.world.state().spacecraft);
        for (j, s) in crafts.filter(|(j, _)| among(*j)) {
            let q = self.process_noise.get(j.0 as usize).filter(|&&q| q != 0.0);
            if let (Some(&q), Some(p0)) = (q, s.covariance) {
                priors.push((j, mapped(&mut run, j, (q, p0), (start, t))?));
            }
        }
        let mut world = run.finish()?;
        for (j, p) in priors {
            world.spacecraft_mut(j).expect("known id").covariance = Some(p);
        }
        Ok(world)
    }

    /// Restarts the plan at `world`, the plan cut at `state`'s epoch t, with `id`'s orbit and covariance.
    fn restart(
        &mut self,
        mut world: World,
        id: SpacecraftId,
        state: State,
        covariance: Covariance,
    ) {
        let t = state.epoch;
        // A burn under way continues from t for what is left of it.
        let later = self.plan.schedule.events().iter().filter_map(|e| match *e {
            Event::Burn(id, b) if b.start <= t && b.start + b.duration > t => Some(Event::Burn(
                id,
                FiniteBurn { start: t, duration: b.duration - (t - b.start), ..b },
            )),
            e => Some(e).filter(|e| e.epoch() > t),
        });
        let schedule = Schedule::new(later.collect());
        let s = world.spacecraft_mut(id).expect("known id");
        (s.orbit, s.covariance) = (state, Some(covariance));
        self.plan = Plan { world, end: t + self.horizon, schedule, ..self.plan.clone() };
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
