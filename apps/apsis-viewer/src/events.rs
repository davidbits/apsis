//! What happened in a finished run: the events of its plan and its files, as instants and intervals in lanes. The
//! viewer locates none itself, and a kind the run does not hold reads "not computed" (ADR 0059 item 2).

use std::collections::BTreeMap;
use std::sync::Arc;

use apsis_core::maneuver::{Axes, FiniteBurn};
use apsis_core::subsystem::{Failure, Quantity, Subsystems};
use apsis_io::scenario::{ConstraintKind, DetectorKind, Physics};
use apsis_net::session::Prediction;
use apsis_sim::constraint::Level;
use apsis_sim::optimise::Element;
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::{run::Plan, schedule::Event as Scheduled, world::WorldState};
use hifitime::Epoch;
use nalgebra::Vector3;

use crate::interpolate::world_at;

/// What the files do not say and the viewer reads off the plan is labelled so wherever it shows.
const DERIVED: &str = "derived from the plan";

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
    /// From the first to the second; `None` where it was under way at that end of the run.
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

/// An event with the places its ends were located at.
type Located = (Event, [Option<Vector3<f64>>; 2]);

impl Events {
    /// The events of a run of `plan` that gave the prediction `parts`; `samples` are its states with the last.
    #[must_use]
    pub fn new(
        names: &[String],
        physics: &Physics,
        plan: &Plan,
        parts: &[Arc<Prediction>],
        samples: &[WorldState],
    ) -> Self {
        let mut events = Self { names: names.to_vec(), ..Self::default() };
        let changes: Vec<_> = parts.iter().flat_map(|p| &p.changes).copied().collect();
        events.own(names, plan, &changes, samples);
        events.watched(names, physics, parts);
        events.constrained(names, physics, parts);
        events.lanes.sort_by_key(|lane| lane.kind);
        for mark in &mut events.marks {
            // Not located by the engine.
            if mark.place.x.is_nan() {
                let craft = events.all[mark.event].craft;
                mark.place = world_at(plan, samples, mark.at)[craft].position;
            }
        }
        events.marks.sort_by_key(|mark| mark.at);
        events
    }

    fn lane(
        &mut self,
        (kind, craft): (Kind, Option<usize>),
        of: &str,
        note: impl Into<String>,
        events: Vec<Located>,
    ) {
        let first = self.all.len();
        for (event, places) in events {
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
        let (of, events) = (of.to_owned(), (first..self.all.len()).collect());
        self.lanes.push(Lane { kind, craft, detector: None, of, events, note: note.into() });
    }

    /// The plan's events and what the subsystems did.
    fn own(&mut self, names: &[String], plan: &Plan, changes: &[Change], samples: &[WorldState]) {
        let mut lanes = BTreeMap::<(Kind, usize), Vec<Located>>::new();
        for craft in 0..names.len() {
            for event in Craft::new(craft, plan, changes, samples).events() {
                lanes.entry((event.kind, craft)).or_default().push((event, [None; 2]));
            }
        }
        let subsystems = plan.world.config().iter().any(|c| c.subsystems.is_some());
        let kinds =
            [Kind::Maneuver, Kind::Burn, Kind::Command, Kind::Failure, Kind::Mode, Kind::Level];
        for kind in kinds {
            if !lanes.keys().any(|key| key.0 == kind) {
                let note = match kind {
                    Kind::Mode | Kind::Level if !subsystems => {
                        "not computed: no spacecraft has subsystems"
                    }
                    Kind::Level => "none filled, emptied or fired a rule",
                    _ => "none scheduled",
                };
                self.lane((kind, None), "", note, vec![]);
            }
        }
        for ((kind, craft), events) in lanes {
            self.lane((kind, Some(craft)), &names[craft], "", events);
        }
    }

    /// The detectors' stretches, a lane for each detector and spacecraft.
    fn watched(&mut self, names: &[String], physics: &Physics, parts: &[Arc<Prediction>]) {
        let mut found = BTreeMap::<_, Vec<_>>::new();
        for event in parts.iter().flat_map(|p| &p.events) {
            found.entry((event.detector, event.spacecraft.0)).or_default().push(event);
        }
        let mut seen = vec![];
        for (id, term) in (0..).zip(&physics.detectors) {
            let detector = &term.name;
            // The stretches are where the function is on the side it goes to when `rising` is `inside`.
            let (kind, inside, pair) = match term.kind {
                DetectorKind::Eclipse { .. } => (Kind::Eclipse, false, None),
                DetectorKind::Access(_) => (Kind::Contact, true, None),
                DetectorKind::LineOfSight { between, .. } => (Kind::Link, true, Some(between)),
            };
            seen.push(kind);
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
                let event = |(when, places)| {
                    let (what, when) = (what.clone(), When::Between(when));
                    (Event { kind, craft, what, when, done: true, push: None }, places)
                };
                let events = stretches.into_iter().map(event).collect();
                let of = format!("{detector} {}", names[craft]);
                self.lane((kind, Some(craft)), &of, "none begins or ends", events);
                if let Some(lane) = self.lanes.last_mut() {
                    lane.detector = Some(id as usize);
                }
            }
        }
        for (kind, detector) in
            [(Kind::Eclipse, "eclipse"), (Kind::Contact, "access"), (Kind::Link, "line_of_sight")]
        {
            if !seen.contains(&kind) {
                let note = format!("not computed: the scenario has no {detector} detector");
                self.lane((kind, None), "", note, vec![]);
            }
        }
    }

    /// The constraints' violations, a lane for each constraint.
    fn constrained(&mut self, names: &[String], physics: &Physics, parts: &[Arc<Prediction>]) {
        const KIND: Kind = Kind::Violation;
        if physics.constraints.is_empty() {
            self.lane((KIND, None), "", "not computed: the scenario has no constraints", vec![]);
        }
        for (k, term) in physics.constraints.iter().enumerate() {
            let craft = term.spacecraft.0 as usize;
            let violations = parts.iter().flat_map(|p| &p.violations);
            let own = violations.filter(|v| v.constraint == k).map(|v| {
                let what = format!("{}, worst margin {}", term.name, margin(&term.kind, v.worst));
                let when = When::Between([v.start, v.end]);
                (Event { kind: KIND, craft, what, when, done: true, push: None }, [None; 2])
            });
            let note = match parts.last().and_then(|p| p.least.get(k)) {
                Some(Some((least, _))) => {
                    format!("met throughout, least margin {}", margin(&term.kind, *least))
                }
                _ => "not computed: the files hold no margin".to_owned(),
            };
            let own = own.collect();
            self.lane((KIND, Some(craft)), &format!("{} {}", term.name, names[craft]), note, own);
        }
    }

    /// The name of the event `k` of [`Events::all`], at one of its edges or as a whole.
    #[must_use]
    pub fn name(&self, k: usize, edge: Edge) -> String {
        let Event { kind, craft, what, .. } = &self.all[k];
        let edge = match edge {
            Edge::Whole => "",
            Edge::Begin => " begins",
            Edge::End => " ends",
        };
        format!("{} of {}{edge}, {what}", kind.name(), self.names[*craft])
    }

    /// What happened at every mark.
    pub fn mark_names(&self) -> impl Iterator<Item = String> {
        self.marks.iter().map(|m| self.name(m.event, m.edge))
    }

    /// The interval of `lane` under way at `at`, by its place in [`Events::all`].
    #[must_use]
    pub fn current(&self, lane: &Lane, at: Epoch) -> Option<usize> {
        let begun = |k: &usize| match self.all[*k].when {
            When::At(begin) => begin <= at,
            When::Between([begin, _]) => begin.is_none_or(|begin| begin <= at),
        };
        let k = lane.events[..lane.events.partition_point(begun)].last()?;
        let lasts = |end: Option<Epoch>| end.is_none_or(|end| at < end);
        matches!(self.all[*k].when, When::Between([_, end]) if lasts(end)).then_some(*k)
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
    fn new(id: usize, plan: &'a Plan, changes: &'a [Change], samples: &'a [WorldState]) -> Self {
        let changes: Vec<_> = changes.iter().filter(|c| c.spacecraft.0 as usize == id).collect();
        let subsystems = plan.world.config()[id].subsystems.as_ref();
        let first = plan.world.state().spacecraft[id].subsystems.map(|s| s.mode);
        let modes = changes.iter().map(|c| (c.epoch, c.mode)).collect();
        let mut craft = Self { id, plan, samples, changes, subsystems, first, modes, failed: None };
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
        Event { kind, craft: self.id, what, when, done: true, push: None }
    }

    /// An instant that has no effect if there is a reason `why`; the files do not say.
    fn tried(&self, kind: Kind, what: &str, at: Epoch, why: Option<String>) -> Event {
        let done = why.is_none();
        let what = match why {
            None => format!("{what} (flown: {DERIVED})"),
            Some(why) => format!("{what} (not flown: {why}; {DERIVED})"),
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
                Scheduled::Burn(..) => return None,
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
                    format!("rule {}", rule.map_or_else(|| k.to_string(), |r| r.name.clone()))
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
            if let Some(why) = self.skipped(burn.start).or_else(empty) {
                return self.tried(Kind::Burn, &what, burn.start, Some(why));
            }
            let end = self.failed.map_or(stop, |failed| stop.min(failed)).min(self.plan.end);
            flown.push((burn, end));
            let what = format!("{what} (flown, and its end: {DERIVED})");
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

/// A constraint's margin with its unit.
fn margin(kind: &ConstraintKind, x: f64) -> String {
    match kind {
        ConstraintKind::Band(level, ..) => match level {
            Level::Altitude(_) | Level::Range(_) | Level::Element(Element::SemiMajorAxis, _) => {
                format!("{:.3} km", x / 1e3)
            }
            Level::Element(Element::Eccentricity, _) => format!("{x:.6}"),
            Level::Element(..) => format!("{:.4}\u{b0}", x.to_degrees()),
            Level::Subsystem(Quantity::Energy) => format!("{:.3} Wh", x / 3600.0),
            Level::Subsystem(Quantity::Data) => format!("{:.3} Mbit", x / 1e6),
            Level::Subsystem(Quantity::Temperature) => format!("{x:.2} K"),
        },
        _ => format!("{x:.1} s"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_io::scenario::{Format, parse};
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
        let events = Craft::new(0, &plan, &[], &[]).events();
        let names: Vec<_> = events.iter().map(|e| e.what.as_str()).collect();
        assert_eq!(names, ["wheel 2", "couple 3"]);
    }
}
