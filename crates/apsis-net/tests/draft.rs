//! Drafts in a session (ADR 0057, "Amendment: the live session", item 3). Every expected value is a plain [`Run`] of
//! the plan a [`Twin`] makes with the same edit, and every comparison is of bits (tolerance zero: ADR 0057, item 3).
//! No test waits on a clock: it waits on `drafted`, or holds a run at a detector.
//!
//! Assumed, where the ADR does not say:
//! - A draft's fork is the last sample strictly before the edit's earliest epoch, and `provenance.until` is that epoch.
//! - A draft's parts are counted from its own fork: the first holds one sample.
//! - `Drafted::plan` is the edited plan with or without its covariance.
//! - An empty edit is answered with a tail of the plan's prediction, from a fork of the implementation's choice.
//! - Every accepted input, a `Cancel` too, has each draft predicted again.
//! - Dropping a handle ends its thread after the sample under way, and the thread's end closes `drafted`, for a clone
//!   of the receiver too.
//! - `set` after the session's end does nothing.

use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::{force::Segment, propagator::EventFunction};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_net::session::{Draft, Drafted, Parts, Session, spawn};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation};
use apsis_sim::optimise::Element;
use apsis_sim::run::{Detector, Plan, Run, StateEvent};
use apsis_sim::schedule::{Event, Outcome};
use apsis_sim::snapshot::digest;
use apsis_sim::subsystem::Change;
use apsis_sim::{twin::*, world::*};
use hifitime::{Duration, Epoch, TimeScale, Unit};
use nalgebra::Vector6;
use std::{fs::File, sync::Arc};

const ID: SpacecraftId = SpacecraftId(0);

fn load(toml: &str) -> Scenario {
    parse(toml, Format::Toml).expect("valid")
}

fn scenario() -> Scenario {
    load(include_str!("../../../scenarios/leo-24h.toml"))
}

/// The start in ET, as the run counts: a sum from it is a sample's epoch.
fn start(s: &Scenario) -> Epoch {
    s.plan.world.state().spacecraft[0].orbit.epoch.to_time_scale(TimeScale::ET)
}

/// The equator crossings.
struct Node;

impl EventFunction for Node {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[2]
    }
}

fn node() -> Detector {
    Detector { id: 0, function: Box::new(Node) }
}

/// `leo-24h` with the equator crossings and a semi-major axis ceiling that its burn at 6 h breaks.
fn watched() -> Scenario {
    let level = Level::Element(Element::SemiMajorAxis, 3.986_004_418e14);
    let limit = Limit::Band(level, f64::NEG_INFINITY, 6_886_000.0);
    let constraints = vec![Constraint { spacecraft: ID, limit }];
    Scenario { constraints, detectors: vec![vec![node()]], ..scenario() }
}

/// An impulse along the velocity, `after` the start of `leo-24h`, m/s.
fn impulse(after: Duration, dv: f64) -> Event {
    let epoch = start(&scenario()) + after;
    let m = ImpulsiveManeuver { epoch, delta_v: [0.0, dv, 0.0].into(), axes: Axes::Rtn };
    Event::Maneuver(ID, m)
}

/// The burn `leo-24h` files, at 6 h.
fn filed() -> Event {
    scenario().plan.schedule.events()[0]
}

fn edit(remove: &[Event], add: &[Event]) -> Edit {
    Edit { remove: remove.to_vec(), add: add.to_vec() }
}

/// An edit that adds one impulse.
fn add(after: Duration, dv: f64) -> Edit {
    edit(&[], &[impulse(after, dv)])
}

/// The filed burn made 4 m/s.
fn resized() -> Edit {
    edit(&[filed()], &[impulse(6 * Unit::Hour, 4.0)])
}

fn earliest(e: &Edit) -> Epoch {
    e.remove.iter().chain(&e.add).map(Event::epoch).min().expect("an event")
}

fn twin(s: &Scenario) -> Twin<'_> {
    Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise)
        .with_environment(&s.environment)
}

/// The plan of `s` after `inputs`.
fn committed(s: &Scenario, inputs: &[Input]) -> Plan {
    let mut twin = twin(s);
    for input in inputs {
        twin.apply(input).expect("accepted");
    }
    twin.plan().clone()
}

/// The digest of `plan` without its covariances.
fn bare(plan: &Plan) -> [u8; 32] {
    let mut plan = plan.clone();
    for id in (0..).map(SpacecraftId).take(plan.world.state().spacecraft.len()) {
        plan.world.spacecraft_mut(id).expect("known").covariance = None;
    }
    digest(&plan, &()).expect("serialises")
}

/// What a run delivers, from one of its samples on.
#[derive(Debug, Default)]
struct Tail {
    samples: Vec<WorldState>,
    events: Vec<StateEvent>,
    violations: Vec<Violation>,
    changes: Vec<Change>,
    outcomes: Vec<Outcome>,
    least: Vec<Option<(f64, Epoch)>>,
    last: Option<WorldState>,
}

impl Tail {
    fn told(&mut self, run: &Run) {
        self.events.extend_from_slice(run.events());
        self.violations.extend_from_slice(run.violations());
        self.changes.extend_from_slice(run.changes());
        self.outcomes.extend_from_slice(run.outcomes());
    }
}

/// The plain run of `plan` under the models of `s`: its last sample before `from` and what it delivers after.
fn plain(s: &Scenario, plan: Plan, from: Epoch) -> (Option<Epoch>, Tail) {
    let (f, d, p) = (&s.forces, &s.detectors, &s.pairs);
    let mut run = Run::with_subsystems(plan, f, d, p, &s.environment, None).expect("valid");
    run.constrain(&s.constraints).expect("accepted");
    let (mut fork, mut sampled, mut tail) = (None, None, Tail::default());
    while let Some(world) = run.next_sample().expect("runs").cloned() {
        let epoch = world.spacecraft[0].orbit.epoch;
        sampled = Some(epoch);
        if epoch < from {
            fork = sampled;
        } else {
            tail.samples.push(world);
            tail.told(&run);
        }
    }
    tail.told(&run);
    tail.least = run.least();
    let end = run.world().state();
    tail.last = (Some(end.spacecraft[0].orbit.epoch) != sampled).then(|| end.clone());
    (fork, tail)
}

fn parts(d: &Drafted) -> &Parts {
    d.outcome.as_ref().expect("not refused")
}

/// The parts of a finished draft as one.
fn joined(d: &Drafted) -> Tail {
    let (end, before) = parts(d).split_last().expect("parts");
    assert!(before.iter().all(|p| p.stop.is_none() && p.last.is_none()));
    assert_eq!(end.stop, Some(Ok(())));
    let all = || parts(d).iter();
    Tail {
        samples: all().flat_map(|p| p.samples.clone()).collect(),
        events: all().flat_map(|p| p.events.clone()).collect(),
        violations: all().flat_map(|p| p.violations.clone()).collect(),
        changes: all().flat_map(|p| p.changes.clone()).collect(),
        outcomes: all().flat_map(|p| p.outcomes.clone().expect("of a run")).collect(),
        least: end.least.clone(),
        last: end.last.clone(),
    }
}

fn assert_tail(got: &Tail, want: &Tail) {
    assert_eq!(got.samples.len(), want.samples.len());
    for (k, (got, want)) in got.samples.iter().zip(&want.samples).enumerate() {
        assert_eq!(got, want, "sample {k}");
    }
    assert_eq!((&got.events, &got.violations), (&want.events, &want.violations));
    assert_eq!((&got.changes, &got.outcomes), (&want.changes, &want.outcomes));
    assert_eq!((&got.least, &got.last), (&want.least, &want.last));
}

/// Checks a finished draft against the plain run of `plan`, from the fork before its edit; returns that run.
fn assert_draft(d: &Drafted, s: &Scenario, plan: &Plan) -> Tail {
    let from = earliest(&d.edit);
    let (fork, want) = plain(s, plan.clone(), from);
    assert_ne!(want.samples.len(), 0);
    for part in parts(d).iter() {
        assert_eq!((part.provenance.origin.fork, part.provenance.until), (fork, Some(from)));
    }
    assert_eq!(bare(&d.plan), bare(plan));
    assert_tail(&joined(d), &want);
    want
}

fn block_on<T>(future: impl Future<Output = T>) -> T {
    tokio::runtime::Builder::new_current_thread().build().expect("builds").block_on(future)
}

/// The first finished answer that `wanted` accepts: a refusal, or parts up to the one with `stop`.
fn settled(draft: &mut Draft, wanted: impl Fn(&Drafted) -> bool) -> Arc<Drafted> {
    let done = |d: &Drafted| {
        d.outcome.as_ref().map_or(true, |p| p.last().is_some_and(|p| p.stop.is_some()))
    };
    let found = draft.drafted.wait_for(|d| d.as_ref().is_some_and(|d| wanted(d) && done(d)));
    block_on(found).expect("the draft lives").clone().expect("answered")
}

/// The finished answer to `e`.
fn answer(draft: &mut Draft, e: &Edit) -> Arc<Drafted> {
    draft.set(e.clone());
    settled(draft, |d| d.edit == *e)
}

fn open(s: Scenario) -> Session {
    spawn(s, File::create("/dev/null").expect("opens"))
}

fn end(session: Session) {
    drop(session.inputs);
    session.thread.join().expect("no panic").expect("recorded");
}

#[test]
fn a_draft_gives_the_committed_plans_samples_from_the_last_one_before_the_edit() {
    let cases = [
        ("the filed burn replaced", resized()),
        ("on a sample", add(3 * Unit::Hour, 2.0)),
        ("between two samples", add(5 * Unit::Hour + 30 * Unit::Second, 2.0)),
        ("before the second sample", add(30 * Unit::Second, 2.0)),
        ("a removal alone", edit(&[filed()], &[])),
        ("a burn moved later", edit(&[filed()], &[impulse(10 * Unit::Hour, 10.0)])),
        ("at the plan's end", add(scenario().plan.end - start(&scenario()), 2.0)),
    ];
    let session = open(watched());
    let mut reused = session.drafts.clone().open();
    for (name, e) in cases {
        println!("{name}");
        let plan = committed(&watched(), &[Input::Edit(e.clone())]);
        let fresh = answer(&mut session.drafts.open(), &e);
        assert_draft(&fresh, &watched(), &plan);
        // The same handle, set again: the fork it kept does not serve another epoch.
        assert_draft(&answer(&mut reused, &e), &watched(), &plan);
    }
    end(session);
}
