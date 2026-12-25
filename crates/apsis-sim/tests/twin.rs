//! The live plan (ADR 0040): an estimate equals `Run::new` on the replaced world bit for bit, edits equal the plan
//! written so, refusals change nothing. Two spacecraft with point-mass gravity, a burn on the first and maneuvers
//! on the second; the plan spans 1500 s.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::filter::{Measurement, Observation};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Quantity, Rule, Storage, SubsystemState,
    Subsystems, Sunlight,
};
use apsis_sim::branch::BranchError::{NoSuchEvent, Outside, Spacecraft};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{digest, read, write};
use apsis_sim::subsystem::{Change, Crossing, Crossing::Empty, Crossing::Full};
use apsis_sim::twin::{Edit, Input, Twin};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix6, Vector3};
use std::{path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
const SPAN: f64 = 1500.0;

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

fn burn(start: f64, duration: f64) -> Event {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    let b = FiniteBurn { start: at(start), duration: duration * Unit::Second, thrust };
    Event::Burn(SpacecraftId(0), b)
}

fn maneuver_at(epoch: Epoch) -> Event {
    let m = ImpulsiveManeuver { epoch, delta_v: [1.0, 5.0, -4.0].into(), axes: Axes::Rtn };
    Event::Maneuver(SpacecraftId(1), m)
}

fn maneuver(s: f64) -> Event {
    maneuver_at(at(s))
}

fn plan(events: Vec<Event>) -> Plan {
    let state = |r: f64, k: f64| State {
        epoch: at(0.0),
        frame: FrameId::EARTH_J2000,
        position: Vector3::x() * r,
        velocity: Vector3::y() * k * (MU / r).sqrt(),
    };
    let covariance = Covariance::new(&(Matrix6::identity() * 1e4)).ok();
    let spacecraft = [state(6.878e6, 1.005), state(7e6, 1.1)].map(|orbit| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method, max_steps: 1_000_000 },
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let world =
        World::new([config.clone(), config].into(), WorldState { spacecraft: spacecraft.into() });
    let (end, output) = (at(SPAN), 60 * Unit::Second);
    Plan { world: world.expect("equal lengths"), end, output, schedule: Schedule::new(events) }
}

fn base() -> Plan {
    plan(vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0)])
}

fn forces() -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..2).map(|_| vec![Box::new(PointMass { mu: MU }) as _]).collect()
}

fn id(plan: &Plan) -> [u8; 32] {
    digest(plan, &MU).expect("serialises")
}

fn samples(plan: Plan, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<Option<WorldState>> {
    let mut run = Run::new(plan, forces, &[], &[]).expect("valid plan");
    let mut out = vec![];
    while out.last().is_none_or(Option::is_some) {
        out.push(run.next_sample().expect("propagates").cloned());
    }
    out
}

#[test]
fn an_estimate_equals_run_new_on_the_replaced_world_and_keeps_the_others() {
    let (f, scale) = (forces(), Matrix6::identity() * 25.0);
    // (estimate epoch, schedule of the new plan written by hand)
    let cases = [
        (0.0, vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0)]),
        (600.0, vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0)]),
        (780.0, vec![burn(780.0, 120.0), maneuver(1020.0), maneuver(1300.0)]),
        (900.0, vec![maneuver(1020.0), maneuver(1300.0)]),
        (1020.0, vec![maneuver(1300.0)]),
        (1080.0, vec![maneuver(1300.0)]),
    ];
    for (t, later) in cases {
        let kept: Vec<_> =
            base().schedule.events().iter().filter(|e| e.epoch() <= at(t)).copied().collect();
        let cut = Plan { end: at(t), schedule: Schedule::new(kept), ..base() };
        let mut world = Run::new(cut, &f, &[], &[]).expect("valid").finish().expect("propagates");
        let mut state = world.state().spacecraft[0].orbit;
        state.position += Vector3::new(100.0, -50.0, 20.0);
        let covariance = Covariance::new(&scale).expect("positive definite");
        let e = EstimatedState { state, covariance, provenance: Provenance::Given };
        let s = world.spacecraft_mut(SpacecraftId(0)).expect("two spacecraft");
        (s.orbit, s.covariance) = (state, Some(covariance));
        let hand = Plan { world, end: at(t + SPAN), schedule: Schedule::new(later), ..base() };

        let mut twin = Twin::new(base(), &f, &[], &[], &[]);
        twin.apply(&Input::Estimate(SpacecraftId(0), e)).expect("inside the plan");
        assert_eq!(id(twin.plan()), id(&hand), "plan at {t}");
        assert_eq!(samples(twin.plan().clone(), &f), samples(hand, &f), "run at {t}");
    }
}

#[test]
fn an_estimate_leaves_the_others_propagated_with_their_covariance_and_propellant() {
    let f = forces();
    let cut = Plan { end: at(780.0), schedule: Schedule::new(vec![burn(600.0, 300.0)]), ..base() };
    let old = Run::new(cut, &f, &[], &[]).expect("valid").finish().expect("propagates");
    let state = old.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    twin.apply(&Input::Estimate(
        SpacecraftId(0),
        EstimatedState { state, covariance, provenance: Provenance::Given },
    ))
    .expect("inside the plan");
    let new = twin.plan().world.state();
    assert_eq!(new.spacecraft[1], old.state().spacecraft[1]);
    assert_ne!(new.spacecraft[1].covariance, base().world.state().spacecraft[1].covariance);
    assert_eq!(new.spacecraft[0].propellant_mass, old.state().spacecraft[0].propellant_mass);
    assert!(new.spacecraft[0].propellant_mass < 200.0);
}

#[test]
fn schedule_and_cancel_give_the_plan_written_so() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let (added, last) = (maneuver(1400.0), maneuver(SPAN));
    twin.apply(&Input::Schedule(added)).expect("inside");
    twin.apply(&Input::Schedule(last)).expect("the end is inside");
    assert_eq!(
        id(twin.plan()),
        id(&plan(vec![burn(600.0, 300.0), maneuver(1020.0), maneuver(1300.0), added, last]))
    );
    twin.apply(&Input::Cancel(maneuver(1020.0))).expect("scheduled");
    twin.apply(&Input::Cancel(added)).expect("scheduled");
    twin.apply(&Input::Cancel(last)).expect("scheduled");
    assert_eq!(id(twin.plan()), id(&plan(vec![burn(600.0, 300.0), maneuver(1300.0)])));
}

#[test]
fn an_event_outside_the_span_or_not_scheduled_is_refused_and_changes_nothing() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let past_end = maneuver_at(at(SPAN) + Unit::Nanosecond);
    let refusals = [
        (Input::Schedule(maneuver(0.0)), Outside),
        (Input::Schedule(past_end), Outside),
        (Input::Cancel(maneuver(0.0)), Outside),
        (Input::Cancel(maneuver(1000.0)), NoSuchEvent),
    ];
    for (input, error) in refusals {
        assert_eq!(twin.apply(&input), Err(RunError::Branch(error)));
        assert_eq!(id(twin.plan()), before);
    }
}

#[test]
fn an_event_for_an_unknown_spacecraft_is_refused_and_the_plan_still_forks() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let Event::Maneuver(_, m) = maneuver(1400.0) else { unreachable!() };
    let unknown = Input::Schedule(Event::Maneuver(SpacecraftId(2), m));
    assert_eq!(twin.apply(&unknown), Err(RunError::Branch(Spacecraft)));
    assert_eq!(id(twin.plan()), before);
    twin.fork().expect("the plan still runs");
}

#[test]
fn an_estimate_outside_the_plan_or_of_another_spacecraft_or_frame_is_refused_and_changes_nothing() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let state = base().world.state().spacecraft[0].orbit;
    let estimate = |state| EstimatedState { state, covariance, provenance: Provenance::Given };
    let early = State { epoch: at(-1.0), ..state };
    let other_frame = State { frame: FrameId::EARTH_ITRF93, ..state };
    let refusals = [(0, early, Outside), (2, state, Spacecraft), (0, other_frame, Spacecraft)];
    for (i, state, error) in refusals {
        assert_eq!(
            twin.apply(&Input::Estimate(SpacecraftId(i), estimate(state))),
            Err(RunError::Branch(error))
        );
        assert_eq!(id(twin.plan()), before);
    }
}

fn edit(remove: &[Event], add: &[Event]) -> Input {
    Input::Edit(Edit { remove: remove.to_vec(), add: add.to_vec() })
}

#[test]
fn an_edit_gives_the_plan_written_so_and_runs_as_it() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    // The moved burn overlaps the one it replaces.
    let (remove, add) =
        ([burn(600.0, 300.0), maneuver(1300.0)], [maneuver(1400.0), burn(700.0, 300.0)]);
    twin.apply(&edit(&remove, &add)).expect("runs");
    let hand = plan(vec![burn(700.0, 300.0), maneuver(1020.0), maneuver(1400.0)]);
    assert_eq!(id(twin.plan()), id(&hand));
    assert_eq!(samples(twin.plan().clone(), &f), samples(hand, &f));
}

#[test]
fn an_edit_removes_one_of_two_equal_events() {
    let f = forces();
    let mut twin = Twin::new(plan(vec![maneuver(1020.0); 2]), &f, &[], &[], &[]);
    twin.apply(&edit(&[maneuver(1020.0)], &[])).expect("scheduled");
    assert_eq!(id(twin.plan()), id(&plan(vec![maneuver(1020.0)])));
}

#[test]
fn an_edit_with_one_refused_part_changes_nothing() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let before = id(twin.plan());
    let (ok, other) = (maneuver(1020.0), maneuver(1400.0));
    let Event::Maneuver(_, m) = other else { unreachable!() };
    let refusals: [(&[Event], &[Event], RunError); 6] = [
        (&[ok, maneuver(0.0)], &[], Outside.into()),
        (&[ok], &[other, maneuver_at(at(SPAN) + Unit::Nanosecond)], Outside.into()),
        (&[ok, ok], &[other], NoSuchEvent.into()),
        // Removals come first: the event added is not there to remove.
        (&[other], &[other], NoSuchEvent.into()),
        (&[ok], &[Event::Maneuver(SpacecraftId(2), m)], Spacecraft.into()),
        (&[ok], &[burn(700.0, 300.0)], RunError::InvalidPlan),
    ];
    for (remove, add, error) in refusals {
        assert_eq!(twin.apply(&edit(remove, add)), Err(error), "{remove:?} {add:?}");
        assert_eq!(id(twin.plan()), before, "{remove:?} {add:?}");
    }
}

#[test]
fn schedule_accepts_the_overlapping_burn_an_edit_refuses_and_an_edit_takes_it_out() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    twin.apply(&Input::Schedule(burn(700.0, 300.0))).expect("not checked");
    assert_eq!(twin.fork().err(), Some(RunError::InvalidPlan));
    twin.apply(&edit(&[burn(700.0, 300.0)], &[])).expect("the plan after it runs");
    assert_eq!(id(twin.plan()), id(&base()));
}

#[test]
fn the_inverse_of_an_edit_gives_back_the_plan() {
    let f = forces();
    let mut twin = Twin::new(base(), &f, &[], &[], &[]);
    let e =
        Edit { remove: vec![burn(600.0, 300.0)], add: vec![burn(700.0, 200.0), maneuver(60.0)] };
    twin.apply(&Input::Edit(e.clone())).expect("runs");
    assert_ne!(id(twin.plan()), id(&base()));
    twin.apply(&Input::Edit(e.inverse())).expect("runs");
    assert_eq!(id(twin.plan()), id(&base()));
}

#[test]
fn an_input_is_recorded_under_its_variant_index_and_an_edit_last() {
    // postcard writes the index, then the fields: an older record keeps its bytes only while `Edit` is last.
    let (e, f) = (maneuver(1020.0), forces());
    let bytes = |i: &Input| postcard::to_allocvec(i).expect("serialises");
    let tagged = |tag: u8, rest: Vec<u8>| [vec![tag], rest].concat();
    let event = postcard::to_allocvec(&e).expect("serialises");
    let state = base().world.state().spacecraft[0].orbit;
    let twin = Twin::new(base(), &f, &[], &[], &[]);
    assert_eq!(bytes(&estimate(state, &Matrix6::identity()))[0], 0);
    assert_eq!(bytes(&Input::Schedule(e)), tagged(1, event.clone()));
    assert_eq!(bytes(&Input::Cancel(e)), tagged(2, event.clone()));
    assert_eq!(bytes(&fix(&twin, 300.0))[0], 3);
    assert_eq!(bytes(&edit(&[e], &[])), tagged(4, [vec![1], event, vec![0]].concat()));
}

/// A twin fed three inputs with an estimate among them, and the fork it made before them.
fn fold(f: &[Vec<Box<dyn ForceModel>>]) -> (Twin<'_>, apsis_sim::branch::Provenance) {
    let state = State { epoch: at(300.0), ..base().world.state().spacecraft[0].orbit };
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let estimate = EstimatedState { state, covariance, provenance: Provenance::Given };
    let inputs = [
        Input::Schedule(maneuver(1400.0)),
        Input::Estimate(SpacecraftId(0), estimate),
        Input::Cancel(maneuver(1300.0)),
    ];
    let mut twin = Twin::new(base(), f, &[], &[], &[]);
    let fork = twin.fork().expect("plan runs").provenance();
    inputs.iter().try_for_each(|i| twin.apply(i)).expect("accepted");
    (twin, fork)
}

#[test]
fn equal_inputs_give_equal_plans() {
    let f = forces();
    assert_eq!(id(fold(&f).0.plan()), id(fold(&f).0.plan()));
}

#[test]
fn an_estimate_outdates_a_fork_of_the_old_plan() {
    let f = forces();
    let (twin, fork) = fold(&f);
    let origin = |plan: Plan| {
        let mut run = Run::new(plan, &f, &[], &[]).expect("valid");
        run.next_sample().expect("propagates");
        run.origin()
    };
    assert!(fork.current(&origin(base())));
    assert!(!fork.current(&origin(twin.plan().clone())));
    assert_eq!(twin.fork().expect("plan runs").provenance().origin, origin(twin.plan().clone()));
}

const CRAFT: SpacecraftId = SpacecraftId(0);
/// Modes 0 and 1 of [`powered`] in turn as the energy passes 1.8e5 J upwards and 1.5e5 J downwards.
const CYCLE: [(f64, bool, u16); 2] = [(1.8e5, true, 1), (1.5e5, false, 0)];

/// A station that sees every spacecraft but one at the nadir.
fn station() -> Station {
    let location = Geodetic { latitude: 0.8, longitude: 0.1, height: 0.0 };
    Station { location, mask: vec![(0.0, -1.57)], availability: None }
}

/// The Sun past the Earth, for each of the two spacecraft, and [`station`] for the first.
fn environment() -> [Environment; 2] {
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(|n| {
        std::env::var(format!("APSIS_DATASET_{n}")).expect("dataset unset: run through the gate")
    });
    let e = Ephemeris::load(&[&spk, &bpc].map(Path::new), Path::new(&gm), Path::new(&pck));
    let e = Arc::new(e.expect("kernels load"));
    [vec![Access::new(e.clone(), station())], vec![]].map(|stations| Environment {
        sunlight: Sunlight::new(e.clone(), 399).expect("radii"),
        stations,
    })
}

/// `plan(events)` whose first spacecraft has 0.3 m^2 of array facing the Sun (about 410 W), `energy` J in a battery of
/// 4e5 J, mode 0 (100 W, so it charges), mode 1 (700 W, so it discharges, and no thrust) and `rules`. Its store of
/// 1e5 bit takes 1e3 bit/s and stays empty while the transmitter sends 1e4 bit/s.
fn powered(energy: f64, rules: &[(f64, bool, u16)], events: Vec<Event>) -> Plan {
    let mode = |load, thrust| {
        let (name, pointing) = (String::new(), None);
        Mode { name, load, data: 1e3, pointing, thrust, transmit: true }
    };
    let rule = |&(level, rising, mode): &(f64, bool, u16)| {
        let (name, quantity, mode) = (String::new(), Quantity::Energy, Some(mode));
        Rule { name, quantity, level, rising, mode }
    };
    let bare = plan(events);
    let (mut config, mut state) = (bare.world.config().to_vec(), bare.world.state().clone());
    config[0].subsystems = Some(Subsystems {
        array: Some(Array { normal_body: None, area: 0.3, efficiency: 1.0 }),
        battery: Some(Battery { capacity: 4e5, charge: 0.95, discharge: 0.95 }),
        storage: Some(Storage { capacity: 1e5, rate: 1e4, power: 0.0, stations: vec![station()] }),
        thermal: None,
        modes: vec![mode(100.0, true), mode(700.0, false)],
        rules: rules.iter().map(rule).collect(),
    });
    let (energy, data) = (Some(energy), Some(0.0));
    state.spacecraft[0].subsystems =
        Some(SubsystemState { mode: 0, energy, data, temperature: None });
    Plan { world: World::new(config.into(), state).expect("parts match"), ..bare }
}

fn run<'a>(p: &Plan, f: &'a [Vec<Box<dyn ForceModel>>], env: &'a [Environment]) -> Run<'a> {
    Run::with_subsystems(p.clone(), f, &[], &[], env, None).expect("valid plan")
}

/// Every sample left in `run`, with the changes its call delivers, to the call that returns `None`.
fn calls(run: &mut Run) -> Vec<(Option<WorldState>, Vec<Change>)> {
    let mut all = vec![];
    while all.last().is_none_or(|(s, _): &(Option<_>, _)| s.is_some()) {
        let sample = run.next_sample().expect("propagates").cloned();
        all.push((sample, run.changes().to_vec()));
    }
    all
}

/// A position fix of the first spacecraft at `t` s, 37 m off `twin`'s prior there.
fn fix(twin: &Twin, t: f64) -> Input {
    let (world, _) = twin.prior(CRAFT, at(t)).expect("inside the plan");
    let r = world.state().spacecraft[0].orbit.position + Vector3::new(30.0, -20.0, 10.0);
    let measurement = Measurement::Position { r, sigma: 10.0 };
    Input::Observe(CRAFT, Observation { epoch: at(t), frame: FrameId::EARTH_J2000, measurement })
}

fn estimate(state: State, covariance: &Matrix6<f64>) -> Input {
    let covariance = Covariance::new(covariance).expect("positive definite");
    Input::Estimate(CRAFT, EstimatedState { state, covariance, provenance: Provenance::Given })
}

/// The world of `plan` run to `t` s by hand.
fn by_hand(plan: &Plan, t: f64, f: &[Vec<Box<dyn ForceModel>>], env: &[Environment]) -> World {
    let kept = plan.schedule.events().iter().filter(|e| e.epoch() <= at(t)).copied().collect();
    let cut = Plan { end: at(t), schedule: Schedule::new(kept), ..plan.clone() };
    run(&cut, f, env).finish().expect("propagates")
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_twin_without_measurements_has_the_levels_and_changes_of_the_run() {
    let (f, env, p) =
        (forces(), environment(), powered(1.6e5, &CYCLE, base().schedule.events().to_vec()));
    let twin = Twin::new(p.clone(), &f, &[], &[], &[]).with_environment(&env);
    let mut plain = run(&p, &f, &env);
    plain.next_sample().expect("propagates");
    let expected = calls(&mut plain);
    assert!(expected.iter().flat_map(|c| &c.1).count() > 5, "the rules cycle the modes");
    let mut forked = twin.fork().expect("plan runs").start().expect("valid branch");
    assert_eq!(calls(&mut forked), expected);
    let (end, _) = twin.prior(CRAFT, at(SPAN)).expect("inside the plan");
    assert_eq!(end.state(), plain.world().state());
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_update_moves_the_orbit_and_keeps_the_subsystem_state_and_the_failures() {
    // The battery charges at about 295 W from 1.5e5 J, halves at 500 s (kC = 2e5 J) and stays full until the
    // eclipse: exact bounds. A failure forgotten by an update would let it charge on past kC.
    let (f, env) = (forces(), environment());
    let failure = |epoch| Event::Failure(CRAFT, epoch, Failure::Battery(0.5));
    let p = powered(1.5e5, &[], vec![failure(at(500.0))]);
    let mut twin = Twin::new(p, &f, &[], &[], &[]).with_environment(&env);
    for (t, failed) in [(300.0, 500.0), (500.0, 500.0), (700.0, 700.0)] {
        let before = by_hand(twin.plan(), t, &f, &env).state().spacecraft[0];
        twin.apply(&fix(&twin, t)).expect("accepted");
        let after = twin.plan().world.state().spacecraft[0];
        assert!((after.orbit.position - before.orbit.position).norm() > 1.0, "orbit at {t}");
        assert_eq!(after.subsystems, before.subsystems, "subsystems at {t}");
        assert_eq!(twin.plan().schedule.events(), [failure(at(failed))], "failures at {t}");
        let samples = calls(&mut run(twin.plan(), &f, &env)).into_iter().filter_map(|c| c.0);
        let mut held = false;
        for s in samples.map(|w| w.spacecraft[0]) {
            let energy = s.subsystems.and_then(|z| z.energy).expect("a battery");
            let full = if s.orbit.epoch < at(500.0) { 4e5 } else { 2e5 };
            assert!((0.0..=full).contains(&energy), "{energy} J at {}", s.orbit.epoch);
            held |= s.orbit.epoch > at(700.0) && energy.to_bits() == full.to_bits();
        }
        assert!(held, "the bound is reached after {t}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_fork_after_an_update_predicts_the_mode_change_of_the_plain_run() {
    // At about 295 W the rule is met near 370 s. The update turns the orbit down, but until 400 s it stays over 250 km up.
    let (f, env, p) = (forces(), environment(), powered(1.5e5, &[(2.6e5, true, 1)], vec![]));
    let p = Plan { end: at(300.0), ..p };
    let mut twin = Twin::new(p.clone(), &f, &[], &[], &[]).with_environment(&env);
    let mut world = by_hand(&p, 100.0, &f, &env);
    let s = world.spacecraft_mut(CRAFT).expect("two spacecraft");
    (s.orbit.position, s.covariance) =
        (Vector3::x() * 6.9e6, Covariance::new(&Matrix6::identity()).ok());
    twin.apply(&estimate(s.orbit, &Matrix6::identity())).expect("inside the plan");
    let hand = Plan { world, end: at(400.0), ..p };
    let changes = |mut r: Run| calls(&mut r).into_iter().flat_map(|c| c.1).collect::<Vec<_>>();
    let predicted = changes(twin.fork().expect("plan runs").start().expect("valid branch"));
    assert_eq!(predicted, changes(run(&hand, &f, &env)));
    let [change] = predicted[..] else { panic!("one change, not {predicted:?}") };
    assert_eq!((change.crossing, change.mode), (Crossing::Rule(0), 1));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_twin_restored_from_its_bytes_mid_run_continues_to_those_of_the_unbroken_one() {
    let (f, env) = (forces(), environment());
    let fresh = |p| Twin::new(p, &f, &[], &[], &[]).with_environment(&env);
    let mut twin = fresh(powered(1.6e5, &CYCLE, vec![maneuver(1020.0)]));
    twin.apply(&fix(&twin, 300.0)).expect("accepted");
    let mut live = twin.fork().expect("plan runs").start().expect("valid branch");
    (0..7).for_each(|_| _ = live.next_sample().expect("propagates"));
    let p = twin.plan();
    let bytes = |run: &Run| {
        let mut out = vec![];
        write(&mut out, p, &MU, &run.checkpoint()).expect("writes to memory");
        out
    };
    let state = postcard::to_allocvec(p.world.state()).expect("serialises");
    let state = postcard::from_bytes(&state).expect("deserialises");
    let world = World::new(p.world.config().clone(), state).expect("parts match");
    let restored = fresh(Plan { world, ..p.clone() });
    let at = read(&bytes(&live)[..], restored.plan(), &MU).expect("the same plan");
    let resumed = Run::with_subsystems(restored.plan().clone(), &f, &[], &[], &env, Some(at));
    let mut resumed = resumed.expect("valid checkpoint");
    assert_eq!(calls(&mut resumed), calls(&mut live));
    assert_eq!(bytes(&resumed), bytes(&live));

    let next = fix(&twin, 900.0);
    let [a, b] = [twin, restored].map(|mut t| {
        t.apply(&next).expect("accepted");
        id(t.plan())
    });
    assert_eq!(a, b);
}

#[test]
fn a_twin_with_subsystems_and_no_environment_is_refused() {
    let f = forces();
    let twin = Twin::new(powered(1.5e5, &[], vec![]), &f, &[], &[], &[]);
    assert_eq!(twin.fork().err(), Some(RunError::InvalidPlan));
    assert_eq!(twin.prior(CRAFT, at(300.0)).err(), Some(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn updates_with_the_runs_own_state_report_no_change_of_a_failed_craft_resting_on_a_bound() {
    // After each update (sampled epochs, s) a fork has the unbroken run's changes and subsystem states to `SPAN` in every
    // bit. All fail at 100 s. Battery: the clip to kC = 2e5 J fires the rule at kC, the command undoes it, and the battery
    // refills. Array: 100 W empty the battery at about 575 s. Transmitter: 1e3 bit/s fill 1e5 bit in 100 s, in contact.
    let (f, env) = (forces(), environment());
    let fail = |failure| Event::Failure(CRAFT, at(100.0), failure);
    let clip = vec![fail(Failure::Battery(0.5)), Event::Command(CRAFT, at(100.5), 0)];
    let battery = powered(2.5e5, &[(2e5, false, 1)], clip);
    let array = powered(2e4, &[], vec![fail(Failure::Array(0.0))]);
    let transmitter = powered(4e5, &[], vec![fail(Failure::Transmitter)]);
    let cases = [
        (battery, 300.0, vec![Crossing::Rule(0), Full(Quantity::Energy)]),
        (array, 720.0, vec![Empty(Quantity::Energy)]),
        (transmitter, 300.0, vec![Full(Quantity::Data)]),
    ];
    let rest = |p: &Plan, t: f64| {
        let all = calls(&mut run(p, &f, &env)).into_iter().filter_map(|c| Some((c.0?, c.1)));
        let all = all.map(|(w, c)| (w.spacecraft[0].orbit.epoch, w.spacecraft[0].subsystems, c));
        all.filter(|s| (at(t)..=at(SPAN)).contains(&s.0)).collect::<Vec<_>>()
    };
    for (p, first, crossings) in cases {
        let found: Vec<_> = rest(&p, 0.0).iter().flat_map(|s| &s.2).map(|c| c.crossing).collect();
        assert_eq!(found, crossings, "the unbroken run");
        let mut twin = Twin::new(p.clone(), &f, &[], &[], &[]).with_environment(&env);
        for t in [first, first + 60.0, first + 120.0] {
            let (world, p0) = twin.prior(CRAFT, at(t)).expect("inside the plan");
            twin.apply(&estimate(world.state().spacecraft[0].orbit, &p0)).expect("accepted");
            let expected = rest(&p, t);
            assert!(expected.iter().all(|s| s.2.is_empty()), "at rest after {t}");
            assert_eq!(rest(twin.plan(), t), expected, "{crossings:?}, update at {t}");
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_update_continues_only_a_burn_that_still_thrusts() {
    // ADR 0050, item 6: a mode without thrust skips a burn at its start, a thruster failure ends one. The burn is from
    // 600 to 900 s, the update at 750 s.
    let (f, env) = (forces(), environment());
    let command = |t, mode| Event::Command(CRAFT, at(t), mode);
    let failure = |t| Event::Failure(CRAFT, at(t), Failure::Thruster);
    let b = burn(600.0, 300.0);
    let cases = [
        (vec![b], vec![burn(750.0, 150.0)]),
        (vec![command(100.0, 1), b, command(700.0, 0)], vec![]),
        (vec![b, failure(700.0)], vec![failure(750.0)]),
        (vec![b, command(700.0, 1), failure(720.0)], vec![failure(750.0)]),
    ];
    for (events, left) in cases {
        let p = powered(3e5, &[], events.clone());
        let mut twin = Twin::new(p, &f, &[], &[], &[]).with_environment(&env);
        twin.apply(&fix(&twin, 750.0)).expect("accepted");
        assert_eq!(twin.plan().schedule.events(), left, "{events:?}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_update_during_a_burn_whose_mode_has_stopped_thrust_is_refused_and_changes_nothing() {
    // ADR 0050, notes after the twin: the burn goes on in the run, but a new plan would skip the rest of it.
    let (f, env) = (forces(), environment());
    let p = powered(3e5, &[], vec![burn(600.0, 300.0), Event::Command(CRAFT, at(700.0), 1)]);
    let mut twin = Twin::new(p, &f, &[], &[], &[]).with_environment(&env);
    let before = id(twin.plan());
    assert_eq!(twin.apply(&fix(&twin, 750.0)), Err(RunError::Branch(Spacecraft)));
    assert_eq!(id(twin.plan()), before);
}
