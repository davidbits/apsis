//! The outcome a run publishes for each maneuver and burn (ADR 0057, "Amendment: the run's files", item 1; "item 1"
//! below), with the boundary rules of ADR 0050, "Amendment: the integration", items 5 and 6.
//!
//! Expected epochs are by hand, whole nanoseconds of ET after [`T0`], and compared exactly: a scheduled epoch is one,
//! and a depletion is floored to one (ADR 0016). The call that publishes is the first whose point, k * 60 s or the
//! plan's end, reaches the outcome's end.
//!
//! Item 1 does not say the following; the tests assume it:
//! - a burn that starts at the plan's end is `Open`, its start and end there;
//! - `outcomes()` is empty before the first call and after one that returned `None`;
//! - outcomes of one spacecraft with one end come in schedule order;
//! - a change of mode does not end a burn (ADR 0050, item 6), and a failure at a burn's stop leaves it `Completed`.
//!
//! Not asserted: whether `Empty`, `Failed` or `Mode` names a burn to which two apply, `Empty` being one, and the order
//! of an `Open` burn and a maneuver of its spacecraft at the plan's end.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{
    Battery, Environment, Failure, Mode, Quantity, Rule, SubsystemState, Subsystems, Sunlight,
};
use apsis_sim::constraint::{Constraint, Level, Limit};
use apsis_sim::run::{Plan, Run, RunCheckpoint};
use apsis_sim::schedule::{Event, Fate, Outcome, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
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
        vehicle: None,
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
            phase: Phase::Free,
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
    assert!(at(a).cmp(&at(b)).is_eq() && at(a) != at(b));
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

fn command(craft: u32, ns: i64, mode: u16) -> Event {
    Event::Command(SpacecraftId(craft), at(ns), mode)
}

fn thruster_failure(craft: u32, ns: i64) -> Event {
    Event::Failure(SpacecraftId(craft), at(ns), Failure::Thruster)
}

/// Modes 0 and 1 thrust, mode 2 does not.
fn modes() -> Subsystems {
    let mode = |thrust| {
        let (name, pointing) = (String::new(), None);
        Mode { name, load: 0.0, data: 0.0, pointing, thrust, transmit: true }
    };
    let modes = [true, true, false].map(mode).to_vec();
    Subsystems { array: None, battery: None, storage: None, thermal: None, modes, rules: vec![] }
}

/// `plan` with `parts` on every craft, in mode 0, a battery at 8e5 J.
fn equipped(mut plan: Plan, parts: &Subsystems) -> Plan {
    let mut config = plan.world.config().to_vec();
    let mut state = plan.world.state().clone();
    let energy = parts.battery.map(|_| 8e5);
    for (c, s) in config.iter_mut().zip(&mut state.spacecraft) {
        c.subsystems = Some(parts.clone());
        s.subsystems = Some(SubsystemState { mode: 0, energy, data: None, temperature: None });
    }
    plan.world = World::new(config.into(), state).expect("parts match");
    plan
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_burn_a_failure_ends_is_cut_at_the_failures_epoch() {
    // The failure at 90.25 s ends the burn that would use its 1 kg only at 70 + 700/3 s. At 90.25 s the burn's end comes
    // before the impulse there, which the dead thruster skips.
    let t = 90 * S + S / 4;
    let events = vec![burn(0, 70 * S, 1000 * S), impulse(0, t), thruster_failure(0, t)];
    let p = equipped(plan(&[1.0], 180 * S, events), &modes());
    let want = [(2, 0, 0, 70 * S, t, Fate::Cut), (2, 0, 1, t, t, Fate::Failed)];
    assert_eq!(published(&p), want);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_burn_a_failure_ends_at_the_plans_end_is_cut_not_open() {
    let events = vec![burn(0, 70 * S, 1000 * S), thruster_failure(0, 150 * S)];
    let p = equipped(plan(&[1.0], 150 * S, events), &modes());
    assert_eq!(published(&p), [(3, 0, 0, 70 * S, 150 * S, Fate::Cut)]);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_failure_at_a_burns_stop_leaves_it_completed() {
    // Item 1: `Cut` only before the stop.
    let events = vec![burn(0, 70 * S, 30 * S), thruster_failure(0, 100 * S)];
    let p = equipped(plan(&[1.0], 180 * S, events), &modes());
    assert_eq!(published(&p), [(2, 0, 0, 70 * S, 100 * S, Fate::Completed)]);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_dead_thruster_skips_maneuvers_and_burns_as_failed() {
    // The failure at the impulse's epoch applies first (ADR 0050, item 5).
    let events = vec![impulse(0, 70 * S), thruster_failure(0, 70 * S), burn(0, 130 * S, 10 * S)];
    let p = equipped(plan(&[1.0], 180 * S, events), &modes());
    let want = [(2, 0, 0, 70 * S, 70 * S, Fate::Failed), (3, 0, 1, 130 * S, 130 * S, Fate::Failed)];
    assert_eq!(published(&p), want);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_mode_without_thrust_skips_maneuvers_and_burns_with_its_index() {
    let events = vec![command(0, 70 * S, 2), impulse(0, 70 * S), burn(0, 130 * S, 10 * S)];
    let p = equipped(plan(&[1.0], 180 * S, events), &modes());
    let want =
        [(2, 0, 0, 70 * S, 70 * S, Fate::Mode(2)), (3, 0, 1, 130 * S, 130 * S, Fate::Mode(2))];
    assert_eq!(published(&p), want);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_dead_thruster_in_a_mode_without_thrust_is_named_failed() {
    let events = vec![
        command(0, 10 * S, 2),
        thruster_failure(0, 20 * S),
        impulse(0, 70 * S),
        burn(0, 130 * S, 10 * S),
    ];
    let p = equipped(plan(&[1.0], 180 * S, events), &modes());
    let want = [(2, 0, 0, 70 * S, 70 * S, Fate::Failed), (3, 0, 1, 130 * S, 130 * S, Fate::Failed)];
    assert_eq!(published(&p), want);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_burn_under_way_into_a_mode_without_thrust_is_completed() {
    // ADR 0050, item 6: only a dead thruster stops a burn. The impulse during it is skipped, and published first; the
    // burn keeps its own start across that boundary.
    let events = vec![burn(0, 70 * S, 30 * S), command(0, 80 * S, 2), impulse(0, 90 * S)];
    let p = equipped(plan(&[1.0], 180 * S, events), &modes());
    let want =
        [(2, 0, 1, 90 * S, 90 * S, Fate::Mode(2)), (2, 0, 0, 70 * S, 100 * S, Fate::Completed)];
    assert_eq!(published(&p), want);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_rule_that_fires_at_a_commands_epoch_holds_over_the_command() {
    // Item 1's tie. At 100 s a command to mode 0 and a battery that keeps half of 1e6 J: E = 8e5 J is cut to 5e5 J, under
    // the rule's 6e5 J, which enters mode 2. Changes come before a later command's mode: the run is in mode 2.
    let (name, quantity) = (String::new(), Quantity::Energy);
    let rules = vec![Rule { name, quantity, level: 6e5, rising: false, mode: Some(2) }];
    let battery = Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 });
    let parts = Subsystems { battery, rules, ..modes() };
    let failure = Event::Failure(SpacecraftId(0), at(100 * S), Failure::Battery(0.5));
    for tie in [[command(0, 100 * S, 0), failure], [failure, command(0, 100 * S, 0)]] {
        let events = [&tie[..], &[impulse(0, 100 * S), impulse(0, 200 * S)]].concat();
        let p = equipped(plan(&[1.0], 240 * S, events), &parts);
        let want = [
            (2, 0, 0, 100 * S, 100 * S, Fate::Mode(2)),
            (4, 0, 1, 200 * S, 200 * S, Fate::Mode(2)),
        ];
        assert_eq!(published(&p), want);
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn an_index_counts_its_spacecrafts_maneuvers_and_burns_in_schedule_order() {
    // Listed out of order, among a command, a failure and another craft's. The two equal impulses at 130 s are told
    // apart by their index alone.
    let events = vec![
        impulse(0, 130 * S),
        burn(0, 70 * S, 10 * S),
        impulse(1, 75 * S),
        command(0, 5 * S, 1),
        impulse(0, 10 * S),
        thruster_failure(1, 100 * S),
        impulse(0, 130 * S),
        impulse(1, 140 * S),
    ];
    let p = equipped(plan(&[1.0, 1.0], 180 * S, events), &modes());
    let want = [
        (1, 0, 0, 10 * S, 10 * S, Fate::Applied),
        (2, 1, 0, 75 * S, 75 * S, Fate::Applied),
        (2, 0, 1, 70 * S, 80 * S, Fate::Completed),
        (3, 0, 2, 130 * S, 130 * S, Fate::Applied),
        (3, 0, 3, 130 * S, 130 * S, Fate::Applied),
        (3, 1, 1, 140 * S, 140 * S, Fate::Failed),
    ];
    assert_eq!(published(&p), want);
}

/// Every fate, on three craft, to an end at 500.5 s: calls 0 to 8 sample, call 9 returns `None`.
fn every_fate() -> Plan {
    let events = vec![
        impulse(0, 0),
        burn(0, 10 * S, 40 * S),
        impulse(0, 30 * S),
        burn(0, 50 * S, 0),
        command(0, 70 * S, 2),
        impulse(0, 80 * S),
        command(0, 90 * S, 0),
        burn(0, 100 * S, 195 * S),
        command(0, 150 * S, 2),
        impulse(0, 160 * S),
        command(0, 170 * S, 0),
        burn(0, 300 * S, 10 * S),
        impulse(0, 500 * S + S / 2),
        impulse(1, 30 * S),
        burn(1, 200 * S, 100 * S),
        thruster_failure(1, 230 * S + S / 4),
        impulse(1, 300 * S),
        burn(2, 100 * S, 20 * S),
        burn(2, 420 * S, 1000 * S),
    ];
    equipped(plan(&[1.0, 100.0, 100.0], 500 * S + S / 2, events), &modes())
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn each_outcome_is_published_once_by_the_call_that_decides_it() {
    // Craft 0's first burn leaves 1 - 40 * 3/700 = 29/35 kg at 100 s, so its next lasts (29/35) / (3/700) = 580/3 s:
    // end = 100 s + 193_333_333_333 ns. Under mdot * 1 ns is left, so the burn at 300 s is `Empty`.
    let (cut, end) = (230 * S + S / 4, 500 * S + S / 2);
    let want = [
        (0, 0, 0, 0, 0, Fate::Applied),
        (1, 0, 2, 30 * S, 30 * S, Fate::Applied),
        (1, 1, 0, 30 * S, 30 * S, Fate::Applied),
        (1, 0, 1, 10 * S, 50 * S, Fate::Completed),
        (1, 0, 3, 50 * S, 50 * S, Fate::Empty),
        (2, 0, 4, 80 * S, 80 * S, Fate::Mode(2)),
        (2, 2, 0, 100 * S, 120 * S, Fate::Completed),
        (3, 0, 6, 160 * S, 160 * S, Fate::Mode(2)),
        (4, 1, 1, 200 * S, cut, Fate::Cut),
        (5, 0, 5, 100 * S, 293_333_333_333, Fate::Depleted),
        (5, 0, 7, 300 * S, 300 * S, Fate::Empty),
        (5, 1, 2, 300 * S, 300 * S, Fate::Failed),
        (9, 0, 8, end, end, Fate::Applied),
        (9, 2, 1, 420 * S, end, Fate::Open),
    ];
    let p = every_fate();
    let around = around(&p);
    let mut run = start(&p, &around, None);
    assert_eq!(run.outcomes(), []);
    assert_eq!(rows(&mut run), want);
    assert_eq!(run.next_sample().expect("done"), None);
    assert_eq!(run.outcomes(), []);
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_resume_after_any_call_publishes_the_outcomes_still_to_come() {
    // Among the checkpoints: mid-burn past an impulse's boundary, and at the sample where a burn ended.
    let p = every_fate();
    let around = around(&p);
    let whole = calls(&mut start(&p, &around, None));
    assert_eq!(whole.len(), 10);
    let mut run = start(&p, &around, None);
    for done in 0..=whole.len() {
        let mut resumed = start(&p, &around, Some(run.checkpoint()));
        assert_eq!(resumed.outcomes(), []);
        // Once the run is over, one more call still publishes nothing.
        let mut rest = whole[done..].to_vec();
        if rest.is_empty() {
            rest.push(vec![]);
        }
        assert_eq!(format!("{:?}", calls(&mut resumed)), format!("{rest:?}"), "after {done}");
        run.next_sample().expect("propagates");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn reading_the_outcomes_changes_no_bit_of_a_run() {
    let p = every_fate();
    let around = around(&p);
    let bits = |read: bool| {
        let mut run = start(&p, &around, None);
        let mut all = vec![];
        loop {
            let sample = run.next_sample().expect("propagates").cloned();
            if read {
                std::hint::black_box(run.outcomes().to_vec());
            }
            all.push(format!("{sample:?} {:?}", run.checkpoint()));
            if sample.is_none() {
                return all;
            }
        }
    };
    assert_eq!(bits(true), bits(false));
}
