//! A finished run as the viewer shows it: recorded states and nothing newer.

use std::sync::Arc;

use apsis_core::frame::FrameId;
use apsis_io::record::{self, Output, RecordError};
use apsis_io::scenario::{Physics, Scenario};
use apsis_sim::run::Plan;
use apsis_sim::world::{SpacecraftConfig, SpacecraftState, WorldState};
use hifitime::Epoch;

use crate::body::Body;
use crate::events::Events;
use crate::interpolate::{Drawn, world_at};
use crate::source;

/// What every recorded row of a spacecraft holds after the plan's start, whose state is the scenario's.
#[expect(clippy::struct_excessive_bools, reason = "each is of its own column")]
pub struct Held {
    /// Energy in the battery.
    pub energy: bool,
    /// Data in the store.
    pub data: bool,
    /// Of the thermal node.
    pub temperature: bool,
    /// Attitude and body rate.
    pub attitude: bool,
}

impl Held {
    fn by(samples: &[WorldState], id: usize) -> Self {
        let every = |has: fn(&SpacecraftState) -> bool| {
            samples.iter().all(|world| has(&world.spacecraft[id]))
        };
        Self {
            energy: every(|s| s.subsystems.is_some_and(|z| z.energy.is_some())),
            data: every(|s| s.subsystems.is_some_and(|z| z.data.is_some())),
            temperature: every(|s| s.subsystems.is_some_and(|z| z.temperature.is_some())),
            attitude: every(|s| s.attitude.is_some()),
        }
    }
}

/// A finished run's states, with the central body they go around.
pub struct Recording {
    /// The scenario's file name without its extension.
    pub name: String,
    /// The spacecraft's names, by id.
    pub names: Vec<String>,
    /// The frame of every position.
    pub frame: FrameId,
    /// The body at the frame's centre.
    pub body: Body,
    /// What happened.
    pub events: Events,
    /// Forces, detectors and constraints.
    pub physics: Physics,
    /// Gravitational parameter of the central body, m^3/s^2; `None` for a centre without one.
    pub mu: Option<f64>,
    /// What `apsis run --out` was given.
    pub file: String,
    /// What the rows of each spacecraft hold, by id.
    pub held: Vec<Held>,
    plan: Arc<(Plan, [u8; 32])>,
    /// Every state after the plan's start, an end off the output grid included.
    samples: Vec<WorldState>,
}

impl Recording {
    /// Reads what `apsis run --out` wrote for `scenario`; a run cut short is refused.
    ///
    /// # Panics
    /// If a plan does not serialise.
    pub fn read(name: String, scenario: Scenario, out: &Output) -> Result<Self, RecordError> {
        let (names, frame) = (record::names(&scenario), record::frame(&scenario));
        let (scene, shown) = source::files(scenario, out)?;
        let prediction = shown.prediction.as_deref();
        let samples: Vec<_> =
            prediction.iter().flat_map(|p| p.samples.iter().chain(&p.last)).cloned().collect();
        let events = prediction.map_or_else(Events::default, |p| {
            Events::new(&names, &scene.physics, &shown.plan.0, p, &samples)
        });
        let body = Body::new(frame, scene.ephemeris);
        let (physics, mu, plan) = (scene.physics, scene.mu, shown.plan);
        let file = out.path.display().to_string();
        let held = (0..names.len()).map(|id| Held::by(&samples, id)).collect();
        Ok(Self { name, names, frame, body, events, physics, mu, file, held, plan, samples })
    }

    /// The epochs of the states, in order, the plan's start first.
    pub fn epochs(&self) -> impl Iterator<Item = Epoch> {
        (0..self.states()).map(|k| self.epoch(k))
    }

    /// How many states there are, the plan's start among them.
    #[must_use]
    pub fn states(&self) -> usize {
        self.samples.len() + 1
    }

    /// What stays the same of each spacecraft, by id.
    #[must_use]
    pub fn config(&self) -> &[SpacecraftConfig] {
        self.plan.0.world.config()
    }

    /// Spacecraft `id` in the recorded state `k`, the plan's start being 0.
    #[must_use]
    pub fn recorded(&self, k: usize, id: usize) -> Drawn {
        Drawn::from(&self.world(k).spacecraft[id])
    }

    /// The name of the frame's axes.
    #[must_use]
    pub fn axes(&self) -> String {
        match self.frame.orientation {
            1 => "J2000 axes".to_owned(),
            3000 => "Earth-fixed ITRF93 axes".to_owned(),
            id => format!("axes of NAIF frame {id}"),
        }
    }

    /// The first and the last epoch.
    #[must_use]
    pub fn span(&self) -> (Epoch, Epoch) {
        (self.epoch(0), self.epoch(self.samples.len()))
    }

    /// Every spacecraft at `at`, by id: a recorded state, or one interpolated between two for display.
    #[must_use]
    pub fn at(&self, at: Epoch) -> Vec<Drawn> {
        world_at(&self.plan.0, &self.samples, at)
    }

    /// States recorded up to and including `at`, the plan's start among them.
    #[must_use]
    pub fn until(&self, at: Epoch) -> usize {
        1 + self.samples.partition_point(|w| w.spacecraft[0].orbit.epoch <= at)
    }

    /// The place among the states, from 0, of the one recorded at `at`; `None` between two.
    #[must_use]
    pub fn sample(&self, at: Epoch) -> Option<usize> {
        let k = self.until(at) - 1;
        (self.epoch(k) == at).then_some(k)
    }

    fn world(&self, k: usize) -> &WorldState {
        k.checked_sub(1).map_or(self.plan.0.world.state(), |k| &self.samples[k])
    }

    fn epoch(&self, k: usize) -> Epoch {
        self.world(k).spacecraft[0].orbit.epoch
    }

    /// The epoch of the next state after `at` or, with `back`, of the last one before it; the run's end without one.
    #[must_use]
    pub fn step(&self, at: Epoch, back: bool) -> Epoch {
        let until = self.until(at);
        self.epoch(if back {
            until.saturating_sub(1 + usize::from(self.sample(at).is_some()))
        } else {
            until.min(self.samples.len())
        })
    }
}
