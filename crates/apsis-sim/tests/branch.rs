//! Branches forked from a run (ADR 0035) equal the run itself, bit for bit, on three spacecraft with burns and a pair.

use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver as Burn};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::subsystem::Subsystems;
use apsis_core::{
    ephemeris::Ephemeris, frame::FrameId, sight::LineOfSight, state::CartesianState as State,
};
use apsis_sim::branch::{Branch, BranchError, Provenance};
use apsis_sim::run::{PairDetector, Plan, Run, RunError, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{digest, read, write};
use apsis_sim::twin::Edit;
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3};
use std::{env, path::Path, sync::Arc, thread};

const MU: f64 = 3.986004418e14;

type Call = (Option<WorldState>, Vec<StateEvent>);

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn orbit(r: f64, k: f64, deg: f64) -> State {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: start(), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

/// Three spacecraft, 6 h at 10 min output; spacecraft 0 and 2 burn off the grid.
fn plan(burn_dv: f64) -> Plan {
    let orbits = [orbit(6.878e6, 1.005, 51.6), orbit(26.56e6, 1.0, 55.0), orbit(7e6, 1.3, 63.4)];
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let one = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 1.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method, max_steps: 1_000_000 },
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let epoch = start() + 97 * Unit::Minute + 20_500 * Unit::Millisecond;
    let events = [(0, [0.0, burn_dv, 0.0]), (2, [1.0, 5.0, -4.0])].map(|(id, dv)| {
        Event::Maneuver(SpacecraftId(id), Burn { epoch, delta_v: dv.into(), axes: Axes::Rtn })
    });
    let spacecraft = orbits.map(|orbit| SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let world = World::new(vec![one; 3].into(), WorldState { spacecraft: spacecraft.into() })
        .expect("lengths");
    let end = start() + 6 * Unit::Hour;
    Plan { world, end, output: 10 * Unit::Minute, schedule: Schedule::new(events.to_vec()) }
}

fn forces() -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..3).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

fn pairs() -> Vec<PairDetector> {
    let var = |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: use the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels = [Path::new(&spk), Path::new(&bpc)];
    let e = Ephemeris::load(&kernels, Path::new(&gm), Path::new(&pck)).expect("kernels load");
    let function = LineOfSight::new(Arc::new(e), 399, 100_000.0).expect("radii known");
    vec![PairDetector { id: 0, pair: [SpacecraftId(0), SpacecraftId(1)], function }]
}

fn live<'a>(f: &'a [Vec<Box<dyn ForceModel>>], p: &'a [PairDetector]) -> Run<'a> {
    Run::new(plan(10.0), f, &[], p).expect("valid plan")
}

/// Every call of `run` up to the first `None`, then the final state; `each` sees the run after each call.
fn drain<'a>(mut run: Run<'a>, mut each: impl FnMut(&Run<'a>)) -> (Vec<Call>, WorldState) {
    let mut calls = vec![];
    while calls.last().is_none_or(|c: &Call| c.0.is_some()) {
        let sample = run.next_sample().expect("propagates").cloned();
        calls.push((sample, run.events().to_vec()));
        each(&run);
    }
    (calls, run.finish().expect("propagates").state().clone())
}

fn branch_drain(b: Branch) -> (Vec<Call>, WorldState) {
    drain(b.start().expect("valid branch"), |_| {})
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_fork_after_every_sample_gives_the_uninterrupted_runs_rest() {
    let (f, p) = (forces(), pairs());
    let mut forks = vec![];
    let (calls, end) = drain(live(&f, &p), |r| forks.extend(r.fork()));
    assert!(calls.iter().any(|c| !c.1.is_empty()), "the pair detector fires");
    assert_eq!(forks.len() + 1, calls.len());
    for (k, b) in forks.into_iter().enumerate() {
        assert_eq!(
            branch_drain(b),
            (calls[k + 1..].to_vec(), end.clone()),
            "fork after sample {k}"
        );
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_fork_of_a_resumed_run_equals_a_fork_of_the_live_run() {
    let (f, p) = (forces(), pairs());
    drain(live(&f, &p), |r| {
        let Some(fork) = r.fork() else { return };
        let (want, cp) = (branch_drain(fork), r.checkpoint());
        let mut file = vec![];
        write(&mut file, &plan(10.0), &[MU; 3], &cp).expect("writes to memory");
        let back = read(&file[..], &plan(10.0), &[MU; 3]).expect("own snapshot reads");
        for at in [cp, back] {
            let resumed = Run::resume(plan(10.0), &f, &[], &p, at).expect("valid checkpoint");
            assert_eq!(branch_drain(resumed.fork().expect("after a sample")), want);
        }
    });
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn fork_is_none_before_the_first_sample_and_after_the_run_has_ended() {
    let (f, p) = (forces(), pairs());
    let mut run = live(&f, &p);
    assert!(run.fork().is_none());
    while run.next_sample().expect("propagates").is_some() {}
    assert!(run.fork().is_none());
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn forking_and_draining_branches_leaves_the_live_run_unchanged() {
    let (f, p) = (forces(), pairs());
    let with = drain(live(&f, &p), |r| (0..3).for_each(|_| _ = r.fork().map(branch_drain)));
    assert_eq!(with, drain(live(&f, &p), |_| {}));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn provenance_is_current_for_the_live_fork_until_the_plan_or_the_changed_epoch_moves() {
    let (f, p) = (forces(), pairs());
    let mut run = live(&f, &p);
    for k in 0..4 {
        assert_eq!(run.origin().fork, (k > 0).then(|| start() + 10 * Unit::Minute * (k - 1)));
        run.next_sample().expect("propagates");
    }
    let provenance = run.fork().expect("after a sample").provenance();
    let at = run.origin();
    assert!(provenance.current(&at));
    run.next_sample().expect("propagates");
    let next = run.origin();
    assert!(provenance.current(&next) && next != at);
    let other = Run::new(plan(11.0), &f, &[], &p).expect("valid plan").origin();
    assert!(other.plan != at.plan && !provenance.current(&other));
    let until = |t| Provenance { until: Some(t), ..provenance };
    let (live, fork) = (next.fork.expect("delivered"), at.fork.expect("delivered"));
    let ns = Unit::Nanosecond;
    for (t, now, want) in [(live + ns, &next, true), (live, &next, false), (fork + ns, &at, true)] {
        assert_eq!(until(t).current(now), want);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_branch_scheduling_a_command_fails_at_start() {
    let (f, p) = (forces(), pairs());
    let mut run = live(&f, &p);
    run.next_sample().expect("propagates");
    let mut b = run.fork().expect("after a sample");
    b.schedule(Event::Command(SpacecraftId(0), start() + 2 * Unit::Hour, 1)).expect("scheduled");
    assert_eq!(b.start().err(), Some(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_branch_is_send_and_sync_and_started_on_another_thread_gives_the_same_samples() {
    fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<Branch>();
    let (f, p) = (forces(), pairs());
    let mut run = live(&f, &p);
    (0..5).for_each(|_| _ = run.next_sample().expect("propagates"));
    let (here, there) = (run.fork().expect("after a sample"), run.fork().expect("after a sample"));
    let got = thread::scope(|s| s.spawn(move || branch_drain(there)).join().expect("no panic"));
    assert_eq!(got, branch_drain(here));
}

fn props() -> MassProperties {
    MassProperties::new(Matrix3::identity(), Matrix3::identity()).expect("physical")
}

fn refused(spins: bool) -> (Result<(), BranchError>, bool) {
    let (f, mut plan) = (forces(), plan(10.0));
    if spins {
        let (mut configs, mut state) = (plan.world.config().to_vec(), plan.world.state().clone());
        configs[0].mass_properties = Some(props());
        state.spacecraft[0].attitude =
            Some(Attitude { orientation: UnitQuaternion::identity(), rate: Vector3::zeros() });
        plan.world = World::new(configs.into(), state).expect("paired");
    }
    let config = SpacecraftConfig {
        mass_properties: (!spins).then(props),
        ..plan.world.config()[0].clone()
    };
    let mut run = Run::new(plan, &f, &[], &[]).expect("valid plan");
    (0..3).for_each(|_| _ = run.next_sample().expect("propagates"));
    let (mut b, untouched) = (run.fork().expect("after a sample"), run.fork().expect("fork"));
    (b.configure(SpacecraftId(0), config, 0.0), branch_drain(b) == branch_drain(untouched))
}

#[test]
fn configure_refuses_mass_properties_added_without_an_attitude() {
    assert_eq!(refused(false), (Err(BranchError::Spacecraft), true));
}

#[test]
fn configure_refuses_mass_properties_removed_from_a_spacecraft_with_an_attitude() {
    assert_eq!(refused(true), (Err(BranchError::Spacecraft), true));
}

#[test]
fn configure_refuses_subsystems_added_without_a_state() {
    let (f, plan) = (forces(), plan(10.0));
    let subsystems = Subsystems {
        array: None,
        battery: None,
        storage: None,
        thermal: None,
        modes: vec![],
        rules: vec![],
    };
    let config =
        SpacecraftConfig { subsystems: Some(subsystems), ..plan.world.config()[0].clone() };
    let mut run = Run::new(plan, &f, &[], &[]).expect("valid plan");
    (0..3).for_each(|_| _ = run.next_sample().expect("propagates"));
    let (mut b, untouched) = (run.fork().expect("after a sample"), run.fork().expect("fork"));
    assert_eq!(b.configure(SpacecraftId(0), config, 0.0), Err(BranchError::Spacecraft));
    assert_eq!(branch_drain(b), branch_drain(untouched));
}

/// A fork of `plan` after three samples, the last at 20 min.
fn forked(plan: Plan, f: &[Vec<Box<dyn ForceModel>>]) -> Branch<'_> {
    let mut run = Run::new(plan, f, &[], &[]).expect("valid plan");
    (0..3).for_each(|_| _ = run.next_sample().expect("propagates"));
    run.fork().expect("after a sample")
}

fn impulse(at: hifitime::Duration) -> Event {
    let burn = Burn { epoch: start() + at, delta_v: [0.0, 5.0, 0.0].into(), axes: Axes::Rtn };
    Event::Maneuver(SpacecraftId(0), burn)
}

#[test]
fn an_edited_branch_is_the_run_of_the_plan_written_so_from_its_earliest_epoch() {
    let (f, base) = (forces(), plan(10.0));
    let [first, second] = base.schedule.events() else { panic!("two maneuvers") };
    let (early, late) = (impulse(30 * Unit::Minute), impulse(2 * Unit::Hour));
    let mut b = forked(base.clone(), &f);
    b.edit(&Edit { remove: vec![*first], add: vec![late, early] }).expect("inside");
    let hand = Plan { schedule: Schedule::new(vec![*second, late, early]), ..base };
    assert_eq!(digest(b.plan(), &MU).ok(), digest(&hand, &MU).ok());
    assert_eq!(b.provenance().until, Some(early.epoch()));
    assert_eq!(branch_drain(b), branch_drain(forked(hand, &f)));
}

#[test]
fn an_edit_with_one_refused_part_leaves_the_branch_unchanged() {
    let (f, base) = (forces(), plan(10.0));
    let first = base.schedule.events()[0];
    let (early, past) = (impulse(30 * Unit::Minute), impulse(7 * Unit::Hour));
    for (remove, add, error) in [
        (vec![first, early], vec![], BranchError::NoSuchEvent),
        (vec![first], vec![early, past], BranchError::Outside),
    ] {
        let mut b = forked(base.clone(), &f);
        assert_eq!(b.edit(&Edit { remove, add }), Err(error));
        assert_eq!(digest(b.plan(), &MU).ok(), digest(&base, &MU).ok());
        assert_eq!(b.provenance().until, None);
        assert_eq!(branch_drain(b), branch_drain(forked(base.clone(), &f)));
    }
}

#[test]
fn without_covariance_keeps_the_orbits_bits_through_a_maneuver() {
    let (f, mut with) = (forces(), plan(10.0));
    let mut state = with.world.state().clone();
    let covariance = Covariance::new(&(Matrix6::identity() * 1e4)).expect("positive definite");
    state.spacecraft.iter_mut().for_each(|s| s.covariance = Some(covariance));
    with.world = World::new(with.world.config().clone(), state).expect("lengths");
    let mut b = forked(with.clone(), &f);
    b.without_covariance();
    assert!(b.plan().world.state().spacecraft.iter().all(|s| s.covariance.is_none()));
    let (mut calls, mut end) = branch_drain(forked(with, &f));
    for w in calls.iter_mut().filter_map(|c| c.0.as_mut()).chain([&mut end]) {
        w.spacecraft.iter_mut().for_each(|s| assert!(s.covariance.take().is_some()));
    }
    // The samples alone do not tell: Phi integrated and unused gives the same ones.
    let mut run = b.clone().start().expect("valid branch");
    run.next_sample().expect("propagates");
    assert!(run.checkpoint().spacecraft.iter().all(|t| t.step_start.phi.is_none()));
    assert_eq!(branch_drain(b), (calls, end));
}
