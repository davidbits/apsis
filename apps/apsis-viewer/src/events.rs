//! What happened in a run, or will by a session's prediction: the events of its plans and of its files or parts, as
//! instants and intervals in lanes. The viewer locates none itself, and a kind the run does not hold reads "not
//! computed" (ADR 0059 item 2).

use std::collections::BTreeMap;

use apsis_core::maneuver::{Axes, FiniteBurn};
use apsis_core::subsystem::{Failure, Quantity, Subsystems};
use apsis_io::scenario::{ConstraintKind, DetectorKind, Physics};
use apsis_sim::constraint::Level;
use apsis_sim::optimise::Element;
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::{run::Plan, schedule::Event as Scheduled, world::WorldState};
use hifitime::{Epoch, Unit as Of};
use nalgebra::Vector3;

use crate::board::Progress;
use crate::format;
use crate::quantity::{DEGREES, KELVIN, KM, MBIT, RATIO, SECONDS, Unit, WH};
use crate::recording::{Span, world};
use crate::source::{Shown, State, Stretch, Uncounted, least};

/// What the files do not say and the viewer reads off the plan is labelled so wherever it shows.
const DERIVED: &str = "derived from the plan";
const PLANNED: &str = "planned: past what is predicted";

/// What kind of thing happened; lanes are in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    /// An impulse.
    Maneuver,
    /// A finite burn.
    Burn,
    /// A commanded mode.
    Command,
    /// A permanent failure.
    Failure,
    /// A stretch in one mode.
    Mode,
    /// A subsystem level that filled, emptied or fired a rule.
    Level,
    /// A stretch in a shadow.
    Eclipse,
    /// A stretch in view of a ground station.
    Contact,
    /// A stretch in which two spacecraft see each other.
    Link,
    /// A stretch in which a constraint is not met.
    Violation,
}

impl Kind {
    /// All, in the lanes' order.
    const ALL: [Self; 10] = [
        Self::Maneuver,
        Self::Burn,
        Self::Command,
        Self::Failure,
        Self::Mode,
        Self::Level,
        Self::Eclipse,
        Self::Contact,
        Self::Link,
        Self::Violation,
    ];

    /// The word its lanes and its events' names have.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Maneuver => "maneuver",
            Self::Burn => "burn",
            Self::Command => "command",
            Self::Failure => "failure",
            Self::Mode => "mode",
            Self::Level => "level",
            Self::Eclipse => "eclipse",
            Self::Contact => "contact",
            Self::Link => "link",
            Self::Violation => "violation",
        }
    }
}

/// When something happened.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum When {
    /// At once.
    At(Epoch),
    /// From the first to the second; `None` where it was under way at that end of [`Event::within`].
    Between([Option<Epoch>; 2]),
}

/// One thing that happened.
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    /// Its kind.
    pub kind: Kind,
    /// The spacecraft's id; of a link the first one's.
    pub craft: usize,
    /// What tells it from others of its kind and spacecraft, with its values.
    pub what: String,
    /// When.
    pub when: When,
    /// Whether it took effect: a maneuver or a burn does not without a thruster.
    pub done: bool,
    /// A maneuver's change of velocity, m/s, or a burn's force, N, as planned, and the axes of either.
    pub push: Option<(Vector3<f64>, Axes)>,
    /// The prediction or the files that have it.
    pub state: State,
    /// The first and last epoch it was looked for in: the run's, or those of the predictions that have it.
    pub within: [Epoch; 2],
    /// Of a violation in an outdated prediction, under way where that begins to be shown; `None` for all else.
    pub cut: Option<Cut>,
}

/// What the part of a violation before a newer prediction's reach is, which only that prediction tells of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cut {
    /// What is shown before it has the violation too, still under way: they are one.
    GoesOn,
    /// What is shown before it has none under way: the outdated prediction had it begin then.
    Since(Epoch),
}

impl Event {
    /// What to say before its name: whether only an outdated prediction has it.
    #[must_use]
    pub fn outdated(&self) -> &'static str {
        if self.state == State::Outdated { "outdated prediction: " } else { "" }
    }

    /// When it begins, or was first seen under way.
    #[must_use]
    pub fn at(&self) -> Epoch {
        match self.when {
            When::At(at) => at,
            When::Between([begin, _]) => begin.unwrap_or(self.within[0]),
        }
    }

    /// When it ends, or was last seen under way.
    #[must_use]
    pub fn end(&self) -> Epoch {
        match self.when {
            When::At(at) => at,
            When::Between([_, end]) => end.unwrap_or(self.within[1]),
        }
    }
}

/// The part of an event that is at a [`Mark`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    /// All of an instant.
    Whole,
    /// An interval's begin.
    Begin,
    /// An interval's end.
    End,
}

/// An epoch at which something happened, to step to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mark {
    /// When.
    pub at: Epoch,
    /// The event's place in [`Events::all`].
    pub event: usize,
    /// Which part of it.
    pub edge: Edge,
    /// Its spacecraft then, m about the frame's centre: as the engine located it, or interpolated for display.
    pub place: Vector3<f64>,
}

/// A row of the timeline.
#[derive(Clone, Debug, PartialEq)]
pub struct Lane {
    /// Of all its events.
    pub kind: Kind,
    /// The spacecraft of all its events, by id; `None` for a kind without a lane of its own for each.
    pub craft: Option<usize>,
    /// The detector that found them, by id.
    pub detector: Option<usize>,
    /// What tells it from other lanes of its kind; empty for a kind without events.
    pub of: String,
    /// Its events' places in [`Events::all`], in time order; intervals do not overlap.
    pub events: Vec<usize>,
    /// Why there are none.
    pub note: String,
}

impl Lane {
    /// Its name. That a maneuver or a burn is derived comes before the spacecraft's name, which may be cut.
    #[must_use]
    pub fn name(&self) -> String {
        let derived = matches!(self.kind, Kind::Maneuver | Kind::Burn);
        let derived = if derived { "derived " } else { "" };
        format!("{derived}{} {}", self.kind.name(), self.of).trim_end().to_owned()
    }
}

/// Everything that happened in a run.
#[derive(Clone, Debug, Default)]
pub struct Events {
    /// The spacecraft's names, by id.
    names: Vec<String>,
    /// Every event, by lane.
    pub all: Vec<Event>,
    /// The rows; every [`Kind`] has at least one.
    pub lanes: Vec<Lane>,
    /// Every epoch of an event, in time order.
    pub marks: Vec<Mark>,
}

/// An event with the places its ends were located at and, of a violation, its worst margin if that is known.
struct Located {
    event: Event,
    places: [Option<Vector3<f64>>; 2],
    worst: Option<f64>,
}

impl From<Event> for Located {
    fn from(event: Event) -> Self {
        Self { event, places: [None; 2], worst: None }
    }
}

/// Of a lane: its kind, its detector or constraint, and its spacecraft.
type Key = (Kind, usize, usize);

/// Lanes being filled.
type Lanes = BTreeMap<Key, Vec<Located>>;

/// Where the events that are looked for come from.
struct Source<'a> {
    names: &'a [String],
    physics: &'a Physics,
    stretch: &'a Stretch,
    span: &'a Span,
    /// Whether it is where the run begins.
    first: bool,
}

/// Whether the plan has events of this kind, not the prediction.
fn scheduled(kind: Kind) -> bool {
    matches!(kind, Kind::Maneuver | Kind::Burn | Kind::Command | Kind::Failure)
}

impl Source<'_> {
    /// What of `found` is in this stretch. What the latest plan has after it is kept too.
    fn clip(&self, mut found: Located) -> Option<Located> {
        let (state, (from, to)) = (self.stretch.state, self.span.ends);
        let Event { kind, when, within, .. } = &mut found.event;
        if state == State::Recorded {
            return Some(found);
        }
        let ahead = state == State::Predicted && scheduled(*kind);
        // The schedule is the latest plan's.
        let replaced = state == State::Outdated && scheduled(*kind);
        // A failure is permanent: every later plan has it again at its start.
        let again = !self.first && *kind == Kind::Failure && *when == When::At(from);
        let (begin, end) = match *when {
            When::At(at) => (at, at),
            When::Between([begin, end]) => (begin.unwrap_or(within[0]), end.unwrap_or(within[1])),
        };
        if replaced || again || begin > to && !ahead || end < from || end == from && begin < from {
            return None;
        }
        if let When::Between([begin, end]) = when {
            *begin = begin.filter(|at| *at >= from);
            *end = end.filter(|at| *at <= to || ahead);
        }
        *within = [within[0].max(from), within[1].min(to)];
        Some(found)
    }

    /// Adds `found` to the lane `key`: an interval that was under way when a later plan began goes on in it.
    fn add(&self, lanes: &mut Lanes, key: Key, found: impl IntoIterator<Item = Located>) {
        let lane = lanes.entry(key).or_default();
        for next in found.into_iter().filter_map(|found| self.clip(found)) {
            let goes_on = |last: &&mut Located| {
                let (a, b) = (&last.event, &next.event);
                let open = matches!(
                    (a.when, b.when),
                    (When::Between([_, None]), When::Between([None, _]))
                );
                let same = key.0 == Kind::Violation || a.what == b.what;
                open && same
                    && a.state == State::Past
                    && b.state != State::Outdated
                    && b.within[0] - a.within[1] <= 1 * Of::Nanosecond
            };
            let Some(last) = lane.last_mut().filter(goes_on) else {
                lane.push(next);
                continue;
            };
            if let (When::Between([begin, _]), When::Between([_, end])) =
                (last.event.when, next.event.when)
            {
                last.event.when = When::Between([begin, end]);
            }
            last.event.within[1] = next.event.within[1];
            last.event.state = next.event.state;
            last.places[1] = next.places[1];
            last.worst = last.worst.into_iter().chain(next.worst).reduce(f64::min);
        }
    }

    /// Adds `found` to the lane `key` of a constraint. What an outdated prediction has of a violation after where the
    /// latest has got to stays an event of its own, which says what it goes on from.
    fn add_violation(&self, lanes: &mut Lanes, key: Key, found: Located) {
        let When::Between([begin, _]) = found.event.when else { return };
        let begun = begin.unwrap_or(found.event.within[0]);
        let from = self.span.ends.0;
        if self.stretch.state != State::Outdated || begun >= from {
            return self.add(lanes, key, [found]);
        }
        let last = lanes.get(&key).and_then(|lane| lane.last()).map(|last| &last.event);
        // Two: a latest plan without a prediction is shown for the one instant it starts at.
        let goes_on = last.is_some_and(|last| {
            matches!(last.when, When::Between([_, None]))
                && from - last.within[1] <= 2 * Of::Nanosecond
        });
        let cut = Some(if goes_on { Cut::GoesOn } else { Cut::Since(begun) });
        let event = Event { cut, ..found.event };
        self.add(lanes, key, [Located { event, ..found }]);
    }

    /// The plan's events and what the subsystems did.
    fn own(&self, lanes: &mut Lanes) {
        let changes = self.stretch.of.parts.iter().flat_map(|p| &p.changes);
        let changes: Vec<_> = changes.copied().collect();
        for craft in 0..self.names.len() {
            for event in Craft::new(craft, self.span, &changes).events() {
                self.add(lanes, (event.kind, 0, craft), [event.into()]);
            }
        }
    }

    /// The detectors' stretches, a lane for each detector and spacecraft.
    fn watched(&self, lanes: &mut Lanes) {
        let Self { names, physics, .. } = self;
        let mut found = BTreeMap::<_, Vec<_>>::new();
        for event in self.stretch.of.parts.iter().flat_map(|p| &p.events) {
            found.entry((event.detector, event.spacecraft.0)).or_default().push(event);
        }
        for (id, term) in (0..).zip(&physics.detectors) {
            let detector = &term.name;
            // The stretches are where the function is on the side it goes to when `rising` is `inside`.
            let (kind, inside, pair) = kind_of(&term.kind);
            let craft = match pair {
                Some([first, _]) => first.0..first.0 + 1,
                None => 0..u32::try_from(names.len()).expect("ids are u32"),
            };
            for craft in craft {
                let mut stretches = Vec::<([Option<Epoch>; 2], [Option<Vector3<f64>>; 2])>::new();
                for event in found.remove(&(id, craft)).into_iter().flatten() {
                    let (at, place) = (Some(event.state.epoch), Some(event.state.position));
                    match stretches.last_mut() {
                        _ if event.rising == inside => stretches.push(([at, None], [place, None])),
                        Some((when, places)) => (when[1], places[1]) = (at, place),
                        // Under way when the run began.
                        None => stretches.push(([None, at], [None, place])),
                    }
                }
                let craft = craft as usize;
                let what = match pair {
                    Some([_, other]) => format!("{detector} to {}", names[other.0 as usize]),
                    None => detector.clone(),
                };
                let located = stretches.into_iter().map(|(when, places)| {
                    let event = self.event(kind, craft, what.clone(), When::Between(when));
                    Located { event, places, worst: None }
                });
                self.add(lanes, (kind, id as usize, craft), located);
            }
        }
    }

    /// The constraints' violations, a lane for each constraint.
    fn constrained(&self, lanes: &mut Lanes) {
        let (from, to) = self.span.ends;
        let whole = self.stretch.state == State::Recorded;
        for (k, term) in self.physics.constraints.iter().enumerate() {
            let craft = term.spacecraft.0 as usize;
            let key = (Kind::Violation, k, craft);
            // A constraint without any has its lane too.
            lanes.entry(key).or_default();
            for v in self.stretch.of.violations().filter(|v| v.constraint == k) {
                let when = When::Between([v.start, v.end]);
                let event = self.event(Kind::Violation, craft, term.name.clone(), when);
                let worst = (whole || from <= v.at && v.at <= to).then_some(v.worst);
                self.add_violation(lanes, key, Located { event, places: [None; 2], worst });
            }
        }
    }

    fn event(&self, kind: Kind, craft: usize, what: String, when: When) -> Event {
        let (state, within) = (self.stretch.state, whole(self.span));
        Event { kind, craft, what, when, done: true, push: None, state, within, cut: None }
    }
}

/// The epochs that the plan of `span` has states for.
fn whole(span: &Span) -> [Epoch; 2] {
    let start = span.plan.0.world.state();
    [start, span.samples.last().unwrap_or(start)].map(|w| w.spacecraft[0].orbit.epoch)
}

/// The kind of a detector's stretches, the way its function goes at their begin, and the two that a link is between.
fn kind_of(kind: &DetectorKind) -> (Kind, bool, Option<[apsis_sim::world::SpacecraftId; 2]>) {
    match *kind {
        DetectorKind::Eclipse { .. } => (Kind::Eclipse, false, None),
        DetectorKind::Access(_) => (Kind::Contact, true, None),
        DetectorKind::LineOfSight { between, .. } => (Kind::Link, true, Some(between)),
    }
}

/// The violations that only the count's new start has cleared.
fn uncounted(all: &[Uncounted], physics: &Physics, spans: &[Span], lanes: &mut Lanes) {
    let origin = spans[0].ends.0;
    for Uncounted { violation: v, since } in all {
        let term = &physics.constraints[v.constraint];
        let craft = term.spacecraft.0 as usize;
        let counted = format::elapsed((*since - origin).to_seconds());
        let what = format!(
            "{}, counted since T+{counted}: the latest plan counts from its own start",
            term.name
        );
        let from = v.start.unwrap_or(*since);
        let within = [from, v.end.unwrap_or(from.max(v.at))];
        let (kind, when) = (Kind::Violation, When::Between([v.start, v.end]));
        let state = State::Outdated;
        let event =
            Event { kind, craft, what, when, done: true, push: None, state, within, cut: None };
        let found = Located { event, places: [None; 2], worst: Some(v.worst) };
        lanes.entry((kind, v.constraint, craft)).or_default().push(found);
    }
}

impl Events {
    /// The events of the run `shown`, which is in `stretches`, whose states are `spans`.
    #[must_use]
    pub fn new(
        names: &[String],
        physics: &Physics,
        stretches: &[Stretch],
        spans: &[Span],
        shown: &Shown,
    ) -> Self {
        let mut lanes = Lanes::new();
        for (k, (stretch, span)) in stretches.iter().zip(spans).enumerate() {
            let source = Source { names, physics, stretch, span, first: k == 0 };
            source.own(&mut lanes);
            source.watched(&mut lanes);
            source.constrained(&mut lanes);
        }
        uncounted(&shown.uncounted, physics, spans, &mut lanes);
        let mut events = Self { names: names.to_vec(), ..Self::default() };
        let mut found = lanes.into_iter().filter(|(key, own)| {
            // The plan's kinds are told below when there are none.
            !own.is_empty() || !own_kind(key.0)
        });
        let notes = Notes::new(physics, shown, spans);
        let mut next = found.next();
        for kind in Kind::ALL {
            let mut none = true;
            while let Some((key, own)) = next.take_if(|(key, _)| key.0 == kind) {
                events.lane(key, own, physics, &notes);
                (none, next) = (false, found.next());
            }
            if none {
                let (note, of) = (notes.absent(kind), String::new());
                let lane = Lane { kind, craft: None, detector: None, of, events: vec![], note };
                events.lanes.push(lane);
            }
        }
        let end = spans[spans.len() - 1].ends.1;
        events.marks.retain(|mark| mark.at <= end || stretches[0].state == State::Recorded);
        for mark in &mut events.marks {
            // Not located by the engine.
            if mark.place.x.is_nan() {
                let craft = events.all[mark.event].craft;
                mark.place = world(spans, mark.at)[craft].position;
            }
        }
        events.marks.sort_by_key(|mark| mark.at);
        events
    }

    /// Adds the lane `key` with the events `own`.
    fn lane(
        &mut self,
        (kind, place, craft): Key,
        mut own: Vec<Located>,
        physics: &Physics,
        notes: &Notes,
    ) {
        own.sort_by_key(|found| found.event.at());
        let first = self.all.len();
        for Located { mut event, places, worst } in own {
            if kind == Kind::Violation {
                let limit = &physics.constraints[place].kind;
                let worst = worst.map_or("not known in this part of it".to_owned(), |worst| {
                    margin(limit, worst)
                });
                // Of an outdated one too: that the begin is not known is no less so.
                let begin = match (event.when, event.cut) {
                    (_, Some(Cut::GoesOn)) => {
                        ", going on from where the newer prediction has got to".to_owned()
                    }
                    (_, Some(Cut::Since(at))) => format!(", begun at {}", notes.elapsed(at)),
                    (When::Between([None, _]), None) => {
                        let first = notes.elapsed(event.within[0]);
                        format!(", under way at {first} already: its begin is not known")
                    }
                    _ => String::new(),
                };
                event.what = format!("{}, worst margin {worst}{begin}", event.what);
            }
            let edges = match event.when {
                When::At(at) => [Some((at, Edge::Whole)), None],
                When::Between([begin, end]) => {
                    // A mode ends where the next begins.
                    let end = end.filter(|_| event.kind != Kind::Mode);
                    [begin.map(|at| (at, Edge::Begin)), end.map(|at| (at, Edge::End))]
                }
            };
            for ((at, edge), place) in
                edges.into_iter().zip(places).filter_map(|(e, p)| Some((e?, p)))
            {
                let place = place.unwrap_or(Vector3::repeat(f64::NAN));
                self.marks.push(Mark { at, event: self.all.len(), edge, place });
            }
            self.all.push(event);
        }
        let name = &self.names[craft];
        let (of, detector) = match kind {
            Kind::Eclipse | Kind::Contact | Kind::Link => {
                (format!("{} {name}", physics.detectors[place].name), Some(place))
            }
            Kind::Violation => (format!("{} {name}", physics.constraints[place].name), None),
            _ => (name.clone(), None),
        };
        let events = (first..self.all.len()).collect();
        let note = notes.of(kind, place);
        self.lanes.push(Lane { kind, craft: Some(craft), detector, of, events, note });
    }

    /// The place among these marks of the mark `k` of `before`, the same run's when it was shorter.
    #[must_use]
    pub fn mark_of(&self, before: &Self, k: usize) -> Option<usize> {
        let old = &before.marks[k];
        let was = &before.all[old.event];
        let first = self.marks.partition_point(|m| m.at < old.at);
        let same = |m: &Mark| {
            let is = &self.all[m.event];
            (m.edge, is.kind, is.craft) == (old.edge, was.kind, was.craft)
        };
        let here = self.marks[first..].iter().take_while(|m| m.at == old.at);
        let here: Vec<_> = (first..).zip(here).filter(|(_, m)| same(m)).collect();
        // Of several at one epoch, the one that is called the same.
        let named = here.iter().find(|(_, m)| self.all[m.event].what == was.what);
        named.or(here.first()).map(|(k, _)| *k)
    }

    /// The name of the event `k` of [`Events::all`], at one of its edges or as a whole.
    #[must_use]
    pub fn name(&self, k: usize, edge: Edge) -> String {
        let event = &self.all[k];
        let Event { kind, craft, what, .. } = event;
        let edge = match edge {
            Edge::Whole => "",
            Edge::Begin => " begins",
            Edge::End => " ends",
        };
        let outdated = event.outdated();
        format!("{outdated}{} of {}{edge}, {what}", kind.name(), self.names[*craft])
    }

    /// How many intervals of `lane` the latest prediction, the past and the files have, and how many more are only in
    /// outdated predictions. One that both have is one.
    #[must_use]
    pub fn tally(&self, lane: &Lane) -> [usize; 2] {
        let own = lane.events.iter().map(|k| &self.all[*k]);
        let own = own.filter(|event| event.cut != Some(Cut::GoesOn));
        let (outdated, kept): (Vec<_>, Vec<_>) = own.partition(|e| e.state == State::Outdated);
        [kept.len(), outdated.len()]
    }

    /// What happened at every mark.
    pub fn mark_names(&self) -> impl Iterator<Item = String> {
        self.marks.iter().map(|m| self.name(m.event, m.edge))
    }

    /// The interval of `lane` under way at `at`, by its place in [`Events::all`].
    #[must_use]
    pub fn current(&self, lane: &Lane, at: Epoch) -> Option<usize> {
        let begun = |k: &usize| self.all[*k].at() <= at;
        let k = lane.events[..lane.events.partition_point(begun)].last()?;
        let event = &self.all[*k];
        let lasts = |end: Option<Epoch>| end.map_or(at <= event.within[1], |end| at < end);
        matches!(event.when, When::Between([_, end]) if lasts(end)).then_some(*k)
    }

    /// The intervals of spacecraft `craft` under way at `at`, by their places in [`Events::all`], in the lanes' order.
    pub fn under_way(&self, craft: usize, at: Epoch) -> impl Iterator<Item = usize> {
        let own = self.lanes.iter().filter(move |lane| lane.craft == Some(craft));
        own.filter_map(move |lane| self.current(lane, at))
    }

    /// The marks of spacecraft `craft` about `at`, by their places in [`Events::marks`]: the last up to it and the
    /// next after it.
    #[must_use]
    pub fn about(&self, craft: usize, at: Epoch) -> [Option<usize>; 2] {
        let own = |k: &usize| self.all[self.marks[*k].event].craft == craft;
        let after = self.at(at).end;
        [(0..after).rev().find(own), (after..self.marks.len()).find(own)]
    }

    /// The places in [`Events::marks`] of those at `at`.
    #[must_use]
    pub fn at(&self, at: Epoch) -> std::ops::Range<usize> {
        let first = self.marks.partition_point(|m| m.at < at);
        first..first + self.marks[first..].partition_point(|m| m.at == at)
    }

    /// The epoch of the next event after `at` or, with `back`, of the last one before it.
    #[must_use]
    pub fn step(&self, at: Epoch, back: bool) -> Option<Epoch> {
        let here = self.at(at);
        let next = if back { here.start.checked_sub(1)? } else { here.end };
        self.marks.get(next).map(|m| m.at)
    }
}

/// One spacecraft's part of a run.
struct Craft<'a> {
    id: usize,
    plan: &'a Plan,
    samples: &'a [WorldState],
    state: State,
    within: [Epoch; 2],
    changes: Vec<&'a Change>,
    subsystems: Option<&'a Subsystems>,
    /// The mode at the start; `None` without subsystems.
    first: Option<u16>,
    /// The modes after it, from their epochs on.
    modes: Vec<(Epoch, u16)>,
    /// When its thruster failed.
    failed: Option<Epoch>,
}

impl<'a> Craft<'a> {
    fn new(id: usize, span: &'a Span, changes: &'a [Change]) -> Self {
        let (plan, samples, state) = (&span.plan.0, &*span.samples, span.state);
        let within = whole(span);
        let changes: Vec<_> = changes.iter().filter(|c| c.spacecraft.0 as usize == id).collect();
        let subsystems = plan.world.config()[id].subsystems.as_ref();
        let first = plan.world.state().spacecraft[id].subsystems.map(|s| s.mode);
        let modes = changes.iter().map(|c| (c.epoch, c.mode)).collect();
        let failed = None;
        let mut craft =
            Self { id, plan, samples, state, within, changes, subsystems, first, modes, failed };
        let own: Vec<_> = craft.scheduled().collect();
        craft.failed = own.iter().find_map(|e| match **e {
            Scheduled::Failure(_, at, Failure::Thruster) => Some(at),
            _ => None,
        });
        // ADR 0050: at one epoch the crossings come before the commands, and those before maneuvers and burns.
        craft.modes.extend(own.iter().filter_map(|e| match **e {
            Scheduled::Command(_, at, mode) => Some((at, mode)),
            _ => None,
        }));
        craft.modes.sort_by_key(|m| m.0);
        // Of several at one epoch the last holds.
        craft.modes.dedup_by(|next, kept| {
            let same = next.0 == kept.0;
            if same {
                *kept = *next;
            }
            same
        });
        craft
    }

    fn scheduled(&self) -> impl Iterator<Item = &'a Scheduled> + use<'a> {
        let id = self.id;
        self.plan.schedule.events().iter().filter(move |e| e.spacecraft().0 as usize == id)
    }

    /// Why the run skipped a maneuver or a burn at `at`, by ADR 0050; the files do not say that it did.
    fn skipped(&self, at: Epoch) -> Option<String> {
        let subsystems = self.subsystems?;
        if self.failed.is_some_and(|failed| failed <= at) {
            return Some("the thruster has failed".to_owned());
        }
        let last = self.modes.partition_point(|m| m.0 <= at).checked_sub(1);
        let mode = last.map_or(self.first, |k| Some(self.modes[k].1))?;
        let mode = subsystems.modes.get(usize::from(mode)).filter(|m| !m.thrust)?;
        Some(format!("mode {} has no thrust", mode.name))
    }

    fn event(&self, kind: Kind, what: String, when: When) -> Event {
        let Self { id: craft, state, within, .. } = *self;
        Event { kind, craft, what, when, done: true, push: None, state, within, cut: None }
    }

    /// Whether it is ahead of what is predicted yet.
    fn ahead(&self, at: Epoch) -> bool {
        self.state != State::Recorded && at > self.within[1]
    }

    /// What is said of a maneuver or a burn that has an effect.
    fn flown(&self) -> &'static str {
        if matches!(self.state, State::Recorded | State::Past) { "flown" } else { "to be flown" }
    }

    /// An instant that has no effect if there is a reason `why`; the files do not say.
    fn tried(&self, kind: Kind, what: &str, at: Epoch, why: Option<String>) -> Event {
        let (why, flown) = (why.filter(|_| !self.ahead(at)), self.flown());
        let done = why.is_none();
        let what = match why {
            None if self.ahead(at) => format!("{what} ({PLANNED})"),
            None => format!("{what} ({flown}: {DERIVED})"),
            Some(why) => format!("{what} (not {flown}: {why}; {DERIVED})"),
        };
        Event { done, ..self.event(kind, what, When::At(at)) }
    }

    /// All its events, in time order within a kind.
    fn events(&self) -> Vec<Event> {
        let mut events = self.burns();
        events.extend(self.scheduled().filter_map(|event| {
            let (kind, what) = match *event {
                Scheduled::Maneuver(_, m) => {
                    let what = format!("{:.3} m/s {}", m.delta_v.norm(), axes(m.axes));
                    let tried = self.tried(Kind::Maneuver, &what, m.epoch, self.skipped(m.epoch));
                    return Some(Event { push: Some((m.delta_v, m.axes)), ..tried });
                }
                Scheduled::Burn(..) | Scheduled::Ascent(..) => return None,
                Scheduled::Command(_, _, mode) => {
                    (Kind::Command, format!("mode {}", self.mode(mode)))
                }
                Scheduled::Failure(_, _, failure) => (
                    Kind::Failure,
                    match failure {
                        Failure::Array(x) => format!("array, {x} of its power left"),
                        Failure::Battery(x) => format!("battery, {x} of its capacity left"),
                        Failure::Transmitter => "transmitter".to_owned(),
                        Failure::Thruster => "thruster".to_owned(),
                        Failure::Wheel(i) => format!("wheel {i}"),
                        Failure::Couple(j) => format!("couple {j}"),
                    },
                ),
            };
            Some(self.event(kind, what, When::At(event.epoch())))
        }));
        events.extend(self.changes.iter().map(|change| {
            let what = match change.crossing {
                Crossing::Full(q) => format!("{} full", quantity(q)),
                Crossing::Empty(q) => format!("{} empty", quantity(q)),
                Crossing::Rule(k) => {
                    let rule = self.subsystems.and_then(|s| s.rules.get(usize::from(k)));
                    let name = rule.map_or_else(|| k.to_string(), |r| r.name.clone());
                    if rule.is_some_and(|r| r.mode.is_some()) {
                        format!("rule {name}, to mode {}", self.mode(change.mode))
                    } else {
                        format!("rule {name}")
                    }
                }
            };
            self.event(Kind::Level, what, When::At(change.epoch))
        }));
        let Some(mut mode) = self.first else { return events };
        let mut since = None;
        for &(at, next) in &self.modes {
            if next != mode {
                let when = When::Between([since, Some(at)]);
                events.push(self.event(Kind::Mode, self.mode(mode), when));
                (mode, since) = (next, Some(at));
            }
        }
        events.push(self.event(Kind::Mode, self.mode(mode), When::Between([since, None])));
        events
    }

    /// The burns, each up to where the run ended it.
    fn burns(&self) -> Vec<Event> {
        let mut flown = Vec::<(FiniteBurn, Epoch)>::new();
        let burns = self.scheduled().filter_map(|e| match e {
            Scheduled::Burn(_, burn) => Some(*burn),
            _ => None,
        });
        let event = |burn: FiniteBurn| {
            let what = format!("{:.3} N {}", burn.thrust.force.norm(), axes(burn.thrust.axes));
            let (since, held) = self.propellant(burn.start);
            // As the run has it: what was held less what burned since. A plan's burns do not overlap.
            let used = flown.iter().rev().take_while(|f| f.1 > since).map(|(before, end)| {
                before.thrust.mass_flow() * (*end - before.start.max(since)).to_seconds()
            });
            let stop = burn.stop((held - used.sum::<f64>()).max(0.0));
            let empty = || (stop <= burn.start).then(|| "no propellant".to_owned());
            if let Some(why) =
                self.skipped(burn.start).or_else(empty).filter(|_| !self.ahead(burn.start))
            {
                return self.tried(Kind::Burn, &what, burn.start, Some(why));
            }
            let end = self.failed.map_or(stop, |failed| stop.min(failed)).min(self.plan.end);
            flown.push((burn, end));
            let what = if self.ahead(burn.start) {
                format!("{what} ({PLANNED})")
            } else {
                format!("{what} ({}, and its end: {DERIVED})", self.flown())
            };
            let push = Some((burn.thrust.force, burn.thrust.axes));
            let when = When::Between([Some(burn.start), Some(end)]);
            Event { push, ..self.event(Kind::Burn, what, when) }
        };
        burns.map(event).collect()
    }

    fn mode(&self, mode: u16) -> String {
        let known = self.subsystems.and_then(|s| s.modes.get(usize::from(mode)));
        known.map_or_else(|| mode.to_string(), |mode| mode.name.clone())
    }

    /// The last recorded epoch up to `at` and the propellant held then, kg.
    fn propellant(&self, at: Epoch) -> (Epoch, f64) {
        let next = self.samples.partition_point(|w| w.spacecraft[self.id].orbit.epoch <= at);
        let world = next.checked_sub(1).map_or(self.plan.world.state(), |k| &self.samples[k]);
        let state = &world.spacecraft[self.id];
        (state.orbit.epoch, state.propellant_mass)
    }
}

fn axes(axes: Axes) -> &'static str {
    match axes {
        Axes::Inertial => "inertial",
        Axes::Rtn => "RTN",
        Axes::Body => "body axes",
    }
}

fn quantity(quantity: Quantity) -> &'static str {
    match quantity {
        Quantity::Energy => "battery",
        Quantity::Data => "data storage",
        Quantity::Temperature => "temperature",
    }
}

/// Whether a plan and its subsystems have events of this kind, which no detector finds.
fn own_kind(kind: Kind) -> bool {
    scheduled(kind) || matches!(kind, Kind::Mode | Kind::Level)
}

/// Why a lane has no events.
struct Notes {
    /// Of each constraint.
    limits: Vec<String>,
    /// Whether some spacecraft has subsystems.
    subsystems: bool,
    /// " so far" while a prediction grows, and where it ended when that is before its plan does.
    so_far: &'static str,
    /// Where the run begins.
    origin: Epoch,
}

impl Notes {
    fn new(physics: &Physics, shown: &Shown, spans: &[Span]) -> Self {
        let origin = spans[0].ends.0;
        let recorded = shown.live.is_none();
        let progress = Progress::of(shown);
        let least = least(&shown.prediction);
        let reach = format::elapsed((shown.latest().reach() - origin).to_seconds());
        let limit = |(k, term): (usize, &apsis_io::scenario::ConstraintTerm)| match least
            .get(k)
            .copied()
            .flatten()
        {
            Some((least, _)) => {
                // What is open is published up to a step later than the margin.
                let (broken, least) = (least < 0.0, margin(&term.kind, least));
                if recorded {
                    format!("met throughout, least margin {least}")
                } else if broken {
                    format!(
                        "not met up to T+{reach}, least margin {least}: when is not published yet"
                    )
                } else {
                    format!("met up to T+{reach}, least margin {least}")
                }
            }
            None if recorded => "not computed: the files hold no margin".to_owned(),
            None if progress == Progress::Stopped => "not predicted: the session ended".to_owned(),
            None if matches!(progress, Progress::Awaited | Progress::Growing) => {
                "not predicted yet".to_owned()
            }
            None => "not predicted: the prediction failed".to_owned(),
        };
        let limits = physics.constraints.iter().enumerate().map(limit).collect();
        let config = spans[0].plan.0.world.config();
        let subsystems = config.iter().any(|c| c.subsystems.is_some());
        let so_far = match progress {
            Progress::Awaited | Progress::Growing => " so far",
            Progress::Stopped | Progress::Failed(_) => " up to where the prediction stopped",
            Progress::Whole => "",
        };
        Self { limits, subsystems, so_far, origin }
    }

    /// `at` from where the run begins.
    fn elapsed(&self, at: Epoch) -> String {
        format!("T+{}", format::elapsed((at - self.origin).to_seconds()))
    }

    /// Of a lane of a detector or a constraint.
    fn of(&self, kind: Kind, place: usize) -> String {
        if kind == Kind::Violation {
            self.limits[place].clone()
        } else {
            format!("none begins or ends{}", self.so_far)
        }
    }

    /// Of a kind without a lane.
    fn absent(&self, kind: Kind) -> String {
        let detector = match kind {
            Kind::Mode | Kind::Level if !self.subsystems => {
                return "not computed: no spacecraft has subsystems".to_owned();
            }
            Kind::Level => return format!("none filled, emptied or fired a rule{}", self.so_far),
            Kind::Violation => return "not computed: the scenario has no constraints".to_owned(),
            Kind::Eclipse => "eclipse",
            Kind::Contact => "access",
            Kind::Link => "line_of_sight",
            _ => return "none scheduled".to_owned(),
        };
        format!("not computed: the scenario has no {detector} detector")
    }
}

/// The unit a constraint's margin is shown in.
#[must_use]
pub fn margin_unit(kind: &ConstraintKind) -> Unit {
    let ConstraintKind::Band(level, ..) = kind else { return SECONDS };
    match level {
        Level::Altitude(_) | Level::Range(_) | Level::Element(Element::SemiMajorAxis, _) => KM,
        Level::Element(Element::Eccentricity, _) => Unit { decimals: 6, ..RATIO },
        Level::Element(..) => DEGREES,
        Level::Subsystem(Quantity::Energy) => WH,
        Level::Subsystem(Quantity::Data) => MBIT,
        Level::Subsystem(Quantity::Temperature) => KELVIN,
    }
}

/// A constraint's margin with its unit.
fn margin(kind: &ConstraintKind, x: f64) -> String {
    margin_unit(kind).with(x).replace(" \u{b0}", "\u{b0}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::source::Predicted;
    use apsis_io::scenario::{Format, parse};
    use apsis_net::session::Parts;
    use apsis_sim::{schedule::Schedule, world::SpacecraftId};

    #[test]
    fn a_wheel_and_a_couple_failure_are_named_by_index() {
        let leo = include_str!("../../../scenarios/leo-24h.toml");
        let mut plan = parse(leo, Format::Toml).expect("valid").plan;
        let at = plan.world.state().spacecraft[0].orbit.epoch;
        plan.schedule = Schedule::new(vec![
            Scheduled::Failure(SpacecraftId(0), at, Failure::Wheel(2)),
            Scheduled::Failure(SpacecraftId(0), at, Failure::Couple(3)),
        ]);
        let plan = std::sync::Arc::new((plan, [0; 32]));
        let of = Predicted { plan, parts: Parts::default() };
        let span = Span::new(&Stretch { of, state: State::Recorded, span: (at, at) });
        let events = Craft::new(0, &span, &[]).events();
        let names: Vec<_> = events.iter().map(|e| e.what.as_str()).collect();
        assert_eq!(names, ["wheel 2", "couple 3"]);
    }
}
