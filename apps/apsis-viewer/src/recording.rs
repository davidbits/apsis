//! A run as the viewer shows it: a finished one's recorded states, or what a session has published so far.

use std::sync::Arc;

use apsis_core::frame::FrameId;
use apsis_io::record::{self, Output, RecordError};
use apsis_io::scenario::{Physics, Scenario};
use apsis_sim::run::Plan;
use apsis_sim::world::{SpacecraftConfig, SpacecraftState, WorldState};
use hifitime::{Epoch, Unit};

use crate::alerts::{Alerts, HOLDS};
use crate::board::Board;
use crate::body::Body;
use crate::events::Events;
use crate::interpolate::{Drawn, world_at};
use crate::source::{self, Health, Live, Shown, State, Stretch};

/// What every row of a spacecraft holds after the plan's start, whose state is the scenario's.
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
    fn by(spans: &[Span], id: usize) -> Self {
        let every = |has: fn(&SpacecraftState) -> bool| {
            spans.iter().flat_map(|s| &s.samples).all(|world| has(&world.spacecraft[id]))
        };
        Self {
            energy: every(|s| s.subsystems.is_some_and(|z| z.energy.is_some())),
            data: every(|s| s.subsystems.is_some_and(|z| z.data.is_some())),
            temperature: every(|s| s.subsystems.is_some_and(|z| z.temperature.is_some())),
            attitude: every(|s| s.attitude.is_some()),
        }
    }
}

/// A stretch of time that one plan's states are shown in.
pub struct Span {
    /// Where they come from.
    pub state: State,
    /// Its first and last epoch.
    pub ends: (Epoch, Epoch),
    /// The plan its states came from.
    pub plan: Arc<(Plan, [u8; 32])>,
    /// The plan's states after its start, an end off the output grid included; those next to the stretch too, for
    /// what is between two.
    pub samples: Vec<WorldState>,
    /// The first of the plan's states in the stretch, the plan's start being 0, and how many there are.
    rows: (usize, usize),
    /// How many states the stretches before it have.
    before: usize,
}

impl Span {
    /// The states of `stretch`.
    #[must_use]
    pub fn new(stretch: &Stretch) -> Self {
        let (parts, plan) = (&stretch.of.parts, stretch.of.plan.clone());
        let samples: Vec<_> =
            parts.iter().flat_map(|p| p.samples.iter().chain(&p.last)).cloned().collect();
        let mut span = Self {
            state: stretch.state,
            ends: stretch.span,
            plan,
            samples,
            rows: (0, 0),
            before: 0,
        };
        let (from, to) = span.ends;
        let first = if epoch(span.world(0)) < from { span.until(from - 1 * NS) } else { 0 };
        span.rows = (first, span.until(to) - first);
        span
    }

    /// How many states the stretches before it have.
    #[must_use]
    pub fn before(&self) -> usize {
        self.before
    }

    fn world(&self, row: usize) -> &WorldState {
        row.checked_sub(1).map_or(self.plan.0.world.state(), |k| &self.samples[k])
    }

    /// How many of the plan's states are up to `at`, its start among them.
    fn until(&self, at: Epoch) -> usize {
        1 + self.samples.partition_point(|w| epoch(w) <= at)
    }
}

fn epoch(world: &WorldState) -> Epoch {
    world.spacecraft[0].orbit.epoch
}

const NS: Unit = Unit::Nanosecond;

/// The stretch shown at `at`: the last of `spans` that has begun.
fn shown(spans: &[Span], at: Epoch) -> &Span {
    let k = spans.partition_point(|s| s.ends.0 <= at);
    &spans[k.saturating_sub(1)]
}

/// Every spacecraft at `at` as `spans` show it, by id: a state, or one interpolated between two for display.
#[must_use]
pub fn world(spans: &[Span], at: Epoch) -> Vec<Drawn> {
    let span = shown(spans, at);
    world_at(&span.plan.0, &span.samples, at)
}

/// A run's states, with the central body they go around.
pub struct Recording {
    /// The scenario's file name without its extension.
    pub name: String,
    /// The spacecraft's names, by id.
    pub names: Vec<String>,
    /// The frame of every position.
    pub frame: FrameId,
    /// The body at the frame's centre.
    pub body: Arc<Body>,
    /// What happened, or will by the prediction.
    pub events: Events,
    /// The violations and the subsystem changes among them.
    pub alerts: Alerts,
    /// The constraints' least margins.
    pub board: Board,
    /// Forces, detectors and constraints.
    pub physics: Physics,
    /// Gravitational parameter of the central body, m^3/s^2; `None` for a centre without one.
    pub mu: Option<f64>,
    /// Where the states come from: what `apsis run --out` was given, or the session.
    pub file: String,
    /// What the rows of each spacecraft hold, by id.
    pub held: Vec<Held>,
    /// How the session is; `None` for a finished run.
    pub live: Option<Health>,
    /// The start of the latest plan, which is a session's now.
    pub now: Epoch,
    /// The end of the latest plan.
    pub planned: Epoch,
    /// What is shown when, in order.
    pub spans: Vec<Span>,
}

impl Recording {
    /// Reads what `apsis run --out` wrote for `scenario`; a run cut short is refused.
    ///
    /// # Panics
    /// If a plan does not serialise.
    pub fn read(name: String, scenario: Scenario, out: &Output) -> Result<Self, RecordError> {
        let (names, frame) = (record::names(&scenario), record::frame(&scenario));
        let (scene, shown) = source::files(scenario, out)?;
        let body = Arc::new(Body::new(frame, scene.ephemeris.clone()));
        Ok(Self::of((name, names), &scene, body, out.path.display().to_string(), &shown))
    }

    /// What `live` has shown since its last poll.
    #[must_use]
    pub fn live(name: String, live: &Live) -> Self {
        let (scene, frame) = (live.scene(), record::frame(live.scene()));
        let body = Arc::new(Body::new(frame, scene.ephemeris.clone()));
        let file = "a session live in this process".to_owned();
        Self::of((name, record::names(scene)), scene, body, file, &live.shown)
    }

    /// The same session, on `scene`, as it is `shown` now.
    #[must_use]
    pub fn next(&self, scene: &Scenario, shown: &Shown) -> Self {
        let names = (self.name.clone(), self.names.clone());
        Self::of(names, scene, self.body.clone(), self.file.clone(), shown)
    }

    fn of(
        (name, names): (String, Vec<String>),
        scene: &Scenario,
        body: Arc<Body>,
        file: String,
        shown: &Shown,
    ) -> Self {
        let stretches = shown.stretches();
        let mut spans: Vec<Span> = stretches.iter().map(Span::new).collect();
        let mut before = 0;
        for span in &mut spans {
            span.before = before;
            before += span.rows.1;
        }
        let physics = scene.physics.clone();
        let events = Events::new(&names, &physics, &stretches, &spans, shown);
        let held = (0..names.len()).map(|id| Held::by(&spans, id)).collect();
        let frame = record::frame(scene);
        let (now, planned) = (shown.now(), shown.plan.0.end);
        let board = Board::new(&physics, shown);
        let live = shown.live.clone();
        let alerts = Alerts::new(&events, now, HOLDS);
        Self {
            name,
            names,
            frame,
            body,
            events,
            alerts,
            board,
            physics,
            mu: scene.mu,
            file,
            held,
            live,
            now,
            planned,
            spans,
        }
    }

    /// The epochs of the states, in order, the first plan's start first.
    pub fn epochs(&self) -> impl Iterator<Item = Epoch> {
        (0..self.states()).map(|k| self.epoch(k))
    }

    /// How many states there are, the first plan's start among them.
    #[must_use]
    pub fn states(&self) -> usize {
        self.spans.last().map_or(0, |s| s.before + s.rows.1)
    }

    /// What stays the same of each spacecraft, by id.
    #[must_use]
    pub fn config(&self) -> &[SpacecraftConfig] {
        self.spans[0].plan.0.world.config()
    }

    /// Spacecraft `id` in the state `k`, the first plan's start being 0.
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

    /// The first and the last epoch there are states for.
    #[must_use]
    pub fn span(&self) -> (Epoch, Epoch) {
        (self.spans[0].ends.0, self.spans[self.spans.len() - 1].ends.1)
    }

    /// From the first epoch to the latest plan's end, or to the last state after it, s.
    #[must_use]
    pub fn length(&self) -> f64 {
        let (start, end) = self.span();
        (self.planned.max(end) - start).to_seconds()
    }

    /// The end of what the latest prediction covers.
    #[must_use]
    pub fn reach(&self) -> Epoch {
        let latest = self.spans.iter().rfind(|s| s.state != State::Outdated);
        latest.map_or(self.now, |s| s.ends.1)
    }

    /// Whether the latest prediction has got anywhere: that of a plan that cannot fork, or fails at once, has not.
    #[must_use]
    pub fn predicted(&self) -> bool {
        self.reach() > self.now
    }

    /// The stretch shown at `at`: the last that has begun.
    #[must_use]
    pub fn span_at(&self, at: Epoch) -> &Span {
        shown(&self.spans, at)
    }

    /// Where what is shown at `at` comes from; `None` after an end that a later plan's start left behind: nothing was
    /// predicted then, and the state is that end's.
    #[must_use]
    pub fn state(&self, at: Epoch) -> Option<State> {
        let span = self.span_at(at);
        (at <= span.ends.1).then_some(span.state)
    }

    /// What to say of the values at `at`: whose they are, and whether between two states.
    #[must_use]
    pub fn says(&self, at: Epoch) -> &'static str {
        match (self.state(at), self.sample(at).is_some()) {
            (Some(State::Recorded), true) => "as recorded",
            (Some(State::Recorded), false) => "interpolated",
            (Some(State::Past), true) => "as predicted then",
            (Some(State::Past), false) => "as predicted then, interpolated",
            (Some(State::Predicted), true) if at == self.now => "as estimated",
            (Some(State::Predicted), true) => "as predicted",
            (Some(State::Predicted), false) => "as predicted, interpolated",
            (Some(State::Outdated), true) => "outdated prediction",
            (Some(State::Outdated), false) => "outdated prediction, interpolated",
            (None, _) => "not predicted: the last state before",
        }
    }

    /// What has the values, for a sentence that goes on with "hold": the files or a session's predictions.
    #[must_use]
    pub fn holder(&self) -> &'static str {
        if self.live.is_some() { "the predictions" } else { "the files" }
    }

    /// The parts of the time from `from` to `to` that are in one stretch each.
    pub fn split(&self, [from, to]: [Epoch; 2]) -> impl Iterator<Item = [Epoch; 2]> {
        let parts = self.spans.iter().map(move |s| [s.ends.0.max(from), s.ends.1.min(to)]);
        parts.filter(|[from, to]| from < to)
    }

    /// Every spacecraft at `at`, by id: a state, or one interpolated between two for display.
    #[must_use]
    pub fn at(&self, at: Epoch) -> Vec<Drawn> {
        world(&self.spans, at)
    }

    /// States up to and including `at`, the first plan's start among them.
    #[must_use]
    pub fn until(&self, at: Epoch) -> usize {
        let span = self.span_at(at);
        span.before + (span.until(at) - span.rows.0.min(span.until(at))).min(span.rows.1)
    }

    /// The place among the states, from 0, of the one at `at`; `None` between two.
    #[must_use]
    pub fn sample(&self, at: Epoch) -> Option<usize> {
        let k = self.until(at).checked_sub(1)?;
        (self.epoch(k) == at).then_some(k)
    }

    fn world(&self, k: usize) -> &WorldState {
        // Of several that begin at one count all but the last are empty.
        let span = &self.spans[self.spans.partition_point(|s| s.before <= k) - 1];
        span.world(span.rows.0 + k - span.before)
    }

    fn epoch(&self, k: usize) -> Epoch {
        epoch(self.world(k))
    }

    /// The epoch of the next state after `at` or, with `back`, of the last one before it; the run's end without one.
    #[must_use]
    pub fn step(&self, at: Epoch, back: bool) -> Epoch {
        let until = self.until(at);
        self.epoch(if back {
            until.saturating_sub(1 + usize::from(self.sample(at).is_some()))
        } else {
            until.min(self.states() - 1)
        })
    }
}
