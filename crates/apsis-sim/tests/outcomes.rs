//! The outcome a run publishes for each maneuver and burn (ADR 0057, "Amendment: the run's files", item 1; "item 1"
//! below), with the boundary rules of ADR 0050, "Amendment: the integration", items 5 and 6.
//!
//! Expected epochs are by hand, whole nanoseconds of ET after [`T0`], and compared exactly: a scheduled epoch is one,
//! and a depletion is floored to one (ADR 0016). The call that publishes is the first whose point, k * 60 s or the
//! plan's end, reaches the outcome's end.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{Environment, Sunlight};
use apsis_sim::constraint::{Constraint, Level, Limit};
use apsis_sim::run::{Plan, Run, RunCheckpoint};
use apsis_sim::schedule::{Event, Fate, Outcome, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use std::{env, path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
/// The start of every plan, ET s.
const T0: f64 = 1e8;
/// One second in ns.
const S: i64 = 1_000_000_000;

/// The publishing call, spacecraft, index, start and end (ns after [`T0`]) and fate.
type Row = (usize, u32, usize, i64, i64, Fate);
type Forces = Vec<Vec<Box<dyn ForceModel>>>;

fn at(ns: i64) -> Epoch {
    Epoch::from_et_seconds(T0) + ns * Unit::Nanosecond
}

fn after_start(epoch: Epoch) -> i64 {
    let ns = (epoch.to_et_duration() - at(0).to_et_duration()).total_nanoseconds();
    i64::try_from(ns).expect("within the run")
}

fn row(call: usize, o: &Outcome) -> Row {
    let (start, end) = (after_start(o.start), after_start(o.end));
    (call, o.spacecraft.0, o.index, start, end, o.fate)
}

fn impulse(craft: u32, ns: i64) -> Event {
    let (epoch, delta_v) = (at(ns), Vector3::x());
    let m = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Inertial };
    Event::Maneuver(SpacecraftId(craft), m)
}

/// 29.41995 N = 3 g0 N at isp 700 s: mdot = 3 g0 / (700 g0) = 3/700 kg/s.
fn burn(craft: u32, ns: i64, duration: i64) -> Event {
    let thrust = Thrust { force: [0.0, 29.41995, 0.0].into(), isp: 700.0, axes: Axes::Rtn };
    let burn = FiniteBurn { start: at(ns), duration: duration * Unit::Nanosecond, thrust };
    Event::Burn(SpacecraftId(craft), burn)
}

/// One craft of 500 kg dry per entry of `propellant`, kg, each on its own circular orbit about the Sun-centred frame
/// with Earth's mu, from [`T0`] to `end` ns, sampled every 60 s.
fn plan(propellant: &[f64], end: i64, events: Vec<Event>) -> Plan {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 1_000_000 };
    let config = propellant.iter().map(|_| SpacecraftConfig {
        name: "s".into(),
        dry_mass: 500.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
    });
    let frame = FrameId { centre: 10, orientation: 1 };
    let mut radius = 6.878e6;
    let spacecraft = propellant.iter().map(|&propellant_mass| {
        let (position, velocity) = (Vector3::x() * radius, Vector3::y() * (MU / radius).sqrt());
        radius += 1e5;
        let orbit = CartesianState { epoch: at(0), frame, position, velocity };
        SpacecraftState {
            orbit,
            propellant_mass,
            covariance: None,
            attitude: None,
            subsystems: None,
            control: None,
        }
    });
    let state = WorldState { spacecraft: spacecraft.collect() };
    let world = World::new(config.collect::<Vec<_>>().into(), state).expect("equal lengths");
    Plan { world, end: at(end), output: Unit::Second * 60, schedule: Schedule::new(events) }
}

/// Forces and, for a plan with subsystems, environments.
fn around(plan: &Plan) -> (Forces, Vec<Environment>) {
    let config = plan.world.config();
    let forces = config.iter().map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]);
    let equipped = config.iter().filter(|c| c.subsystems.is_some()).count();
    let environment = (0..equipped).map(|_| {
        let var = |d: &str| {
            env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
        };
        let (gm, pck) = (var("GM_DE440"), var("PCK00011"));
        let e = Ephemeris::load(&[], Path::new(&gm), Path::new(&pck)).expect("kernels load");
        let sunlight = Sunlight::new(Arc::new(e), 10).expect("radius");
        Environment { sunlight, stations: vec![] }
    });
    (forces.collect(), environment.collect())
}

fn start<'a>(
    p: &Plan,
    (forces, environment): &'a (Forces, Vec<Environment>),
    from: Option<RunCheckpoint>,
) -> Run<'a> {
    Run::with_subsystems(p.clone(), forces, &[], &[], environment, from).expect("valid plan")
}

/// `outcomes()` after each `next_sample` call, to the first that returns `None`.
fn calls(run: &mut Run) -> Vec<Vec<Outcome>> {
    let mut all = vec![];
    loop {
        let done = run.next_sample().expect("propagates").is_none();
        all.push(run.outcomes().to_vec());
        if done {
            return all;
        }
    }
}

fn rows(run: &mut Run) -> Vec<Row> {
    let calls = calls(run).into_iter().enumerate();
    calls.flat_map(|(k, c)| c.into_iter().map(move |o| row(k, &o))).collect()
}

fn published(p: &Plan) -> Vec<Row> {
    let around = around(p);
    rows(&mut start(p, &around, None))
}

#[test]
fn an_impulse_is_applied_at_its_epoch() {
    let p = plan(&[1.0], 120 * S, vec![impulse(0, 70 * S + 1)]);
    assert_eq!(published(&p), [(2, 0, 0, 70 * S + 1, 70 * S + 1, Fate::Applied)]);
}

#[test]
fn an_impulse_at_the_start_is_published_by_the_first_call() {
    let p = plan(&[1.0], 120 * S, vec![impulse(0, 0)]);
    assert_eq!(published(&p), [(0, 0, 0, 0, 0, Fate::Applied)]);
}

#[test]
fn an_impulse_at_an_end_off_the_output_grid_is_published_by_the_call_that_returns_none() {
    // Samples at 0, 60 and 120 s are calls 0 to 2; call 3 reaches the end at 150.5 s and returns `None`.
    let end = 150 * S + S / 2;
    let p = plan(&[1.0], end, vec![impulse(0, end)]);
    assert_eq!(published(&p), [(3, 0, 0, end, end, Fate::Applied)]);
}

#[test]
fn a_burn_that_lasts_its_duration_is_completed_at_start_plus_duration() {
    // 100 s use 100 * 3/700 = 0.43 kg of 1 kg. It ends at 70 + 100 = 170 s, in call 3: (120, 180] s.
    let p = plan(&[1.0], 300 * S, vec![burn(0, 70 * S, 100 * S)]);
    assert_eq!(published(&p), [(3, 0, 0, 70 * S, 170 * S, Fate::Completed)]);
}

#[test]
fn a_burn_that_ends_at_the_plans_end_is_completed_not_open() {
    let p = plan(&[1.0], 180 * S, vec![burn(0, 80 * S, 100 * S)]);
    assert_eq!(published(&p), [(3, 0, 0, 80 * S, 180 * S, Fate::Completed)]);
}

#[test]
fn a_burn_that_uses_its_propellant_is_depleted_at_the_floored_nanosecond() {
    // p / mdot = 1 kg / (3/700 kg/s) = 700/3 s = 233.333333333333.. s: floor(1e9 p / mdot) = 233_333_333_333 ns, a
    // third of a ns from either neighbour. From 100 s: 333_333_333_333 ns, in call 6: (300, 360] s.
    let p = plan(&[1.0], 600 * S, vec![burn(0, 100 * S, 1000 * S)]);
    assert_eq!(published(&p), [(6, 0, 0, 100 * S, 333_333_333_333, Fate::Depleted)]);
}

#[test]
fn a_burn_under_way_at_the_plans_end_is_open_and_ends_there() {
    // On the grid, call 3 samples the end; off it, call 4 reaches it and returns `None`.
    for (end, call) in [(180 * S, 3), (200 * S + 1, 4)] {
        let p = plan(&[1.0], end, vec![burn(0, 70 * S, 1000 * S)]);
        assert_eq!(published(&p), [(call, 0, 0, 70 * S, end, Fate::Open)], "{end}");
    }
}

#[test]
fn a_burn_that_starts_at_the_plans_end_is_open_there() {
    // Under way at the plan's end with nothing flown: it has an outcome, as each burn does, and it would last 1 ns or
    // more, so it is not `Empty`.
    let p = plan(&[1.0], 150 * S, vec![burn(0, 150 * S, 10 * S)]);
    assert_eq!(published(&p), [(3, 0, 0, 150 * S, 150 * S, Fate::Open)]);
}

#[test]
fn a_burn_that_would_last_under_a_nanosecond_is_empty() {
    // A duration of 0; no propellant; and 1e-12 kg / (3/700 kg/s) = 0.23 ns.
    for (propellant, duration) in [(1.0, 0), (0.0, 10 * S), (1e-12, 10 * S)] {
        let p = plan(&[propellant], 120 * S, vec![burn(0, 70 * S, duration)]);
        assert_eq!(published(&p), [(2, 0, 0, 70 * S, 70 * S, Fate::Empty)], "{propellant}");
    }
}

#[test]
fn a_burn_with_propellant_for_over_a_nanosecond_is_flown() {
    // 1.5 ns of 3/700 kg/s: floor(1.5) = 1 ns.
    let p = plan(&[1.5e-9 * 3.0 / 700.0], 120 * S, vec![burn(0, 70 * S, 10 * S)]);
    assert_eq!(published(&p), [(2, 0, 0, 70 * S, 70 * S + 1, Fate::Depleted)]);
}

#[test]
fn outcomes_of_one_call_come_by_end_and_then_by_spacecraft() {
    // Craft 1's impulse at 10 s is before craft 0's at 20 s; at 30 s craft 0 is first though listed last. Craft 0's burn
    // from 15 s (index 0) ends at 40 s, after its impulses at 20 s (index 1) and 30 s (index 2).
    let events = vec![
        impulse(1, 30 * S),
        impulse(0, 30 * S),
        impulse(0, 20 * S),
        impulse(1, 10 * S),
        burn(0, 15 * S, 25 * S),
    ];
    let want = [
        (1, 1, 0, 10 * S, 10 * S, Fate::Applied),
        (1, 0, 1, 20 * S, 20 * S, Fate::Applied),
        (1, 0, 2, 30 * S, 30 * S, Fate::Applied),
        (1, 1, 1, 30 * S, 30 * S, Fate::Applied),
        (1, 0, 0, 15 * S, 40 * S, Fate::Completed),
    ];
    assert_eq!(published(&plan(&[1.0, 1.0], 120 * S, events)), want);
}

#[test]
fn ends_a_nanosecond_apart_that_hifitime_ties_keep_their_et_order() {
    // `Epoch`'s order is TAI's, to the ns; ET - TAI steps by 1 ns between these two (`tests/scales.rs`).
    let (a, b) = (1_629_893_951, 1_629_893_952);
    assert!(at(a).cmp(&at(b)).is_eq() && a != b);
    let p = plan(&[1.0, 1.0], 120 * S, vec![impulse(0, b), impulse(1, a)]);
    let want = [(1, 1, 0, a, a, Fate::Applied), (1, 0, 0, b, b, Fate::Applied)];
    assert_eq!(published(&p), want);
}

#[test]
fn a_burn_that_ends_comes_before_the_events_at_its_stop() {
    // The burn over [10, 30] s, then at 30 s an impulse and a burn of no duration; and a burn from 30 s to 45 s.
    for (next, fate) in [(impulse(0, 30 * S), Fate::Applied), (burn(0, 30 * S, 0), Fate::Empty)] {
        let p = plan(&[1.0], 120 * S, vec![burn(0, 10 * S, 20 * S), next]);
        let want = [(1, 0, 0, 10 * S, 30 * S, Fate::Completed), (1, 0, 1, 30 * S, 30 * S, fate)];
        assert_eq!(published(&p), want);
    }
    let p = plan(&[1.0], 120 * S, vec![burn(0, 30 * S, 15 * S), burn(0, 10 * S, 20 * S)]);
    let want =
        [(1, 0, 0, 10 * S, 30 * S, Fate::Completed), (1, 0, 1, 30 * S, 45 * S, Fate::Completed)];
    assert_eq!(published(&p), want);
}

#[test]
fn a_run_that_interleaves_its_tracks_publishes_the_same_outcomes() {
    // A range constraint steps both tracks ahead of each sample (ADR 0033), crossing boundaries there.
    let events = vec![burn(0, 70 * S, 100 * S), impulse(1, 75 * S), impulse(1, 175 * S)];
    let p = plan(&[1.0, 1.0], 300 * S, events);
    let limit = Limit::Band(Level::Range(SpacecraftId(1)), 0.0, f64::INFINITY);
    let constraints = [Constraint { spacecraft: SpacecraftId(0), limit }];
    let around = around(&p);
    let mut run = start(&p, &around, None);
    run.constrain(&constraints).expect("one frame");
    let want = [
        (2, 1, 0, 75 * S, 75 * S, Fate::Applied),
        (3, 0, 0, 70 * S, 170 * S, Fate::Completed),
        (3, 1, 1, 175 * S, 175 * S, Fate::Applied),
    ];
    assert_eq!(rows(&mut run), want);
}

#[test]
fn flown_is_true_for_the_first_five_fates_only() {
    let fates = [Fate::Applied, Fate::Completed, Fate::Depleted, Fate::Cut, Fate::Open];
    assert_eq!(fates.map(Fate::flown), [true; 5]);
    let skipped = [Fate::Failed, Fate::Mode(0), Fate::Mode(2), Fate::Empty];
    assert_eq!(skipped.map(Fate::flown), [false; 4]);
}
