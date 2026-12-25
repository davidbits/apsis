//! `predict` (ADR 0038) gives the bits of a serial loop on any thread count, keeps errors in their slot, stops
//! between samples when cancelled and re-raises a panic. The world of `branch_changes.rs` without drag and the pair, forked at 30 min.

use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver as Maneuver};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState};
use apsis_sim::branch::{Branch, BranchError, predict};
use apsis_sim::run::{Plan, Run, RunError, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};
use std::{num::NonZeroUsize, sync::LazyLock};

const MU: f64 = 3.986004418e14;
const MIN: Unit = Unit::Minute;

type Call = (Option<WorldState>, Vec<StateEvent>);
type Done = (Vec<Call>, WorldState);

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn orbit(r: f64, k: f64, deg: f64) -> CartesianState {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    let position = Vector3::x() * r;
    CartesianState { epoch: start(), frame: FrameId::EARTH_J2000, position, velocity }
}

fn config() -> SpacecraftConfig {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    SpacecraftConfig {
        name: "s".into(),
        dry_mass: 1.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    }
}

fn maneuver(id: u32, epoch: Epoch) -> Event {
    let delta_v = [1.0, 5.0, -4.0].into();
    Event::Maneuver(SpacecraftId(id), Maneuver { epoch, delta_v, axes: Axes::Rtn })
}

fn plan() -> Plan {
    let orbits = [orbit(6.878e6, 1.005, 51.6), orbit(26.56e6, 1.0, 55.0), orbit(7e6, 1.3, 63.4)];
    let spacecraft = orbits.map(|orbit| SpacecraftState {
        orbit,
        propellant_mass: 1.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let configs = vec![config(), config(), config()];
    let world =
        World::new(configs.into(), WorldState { spacecraft: spacecraft.into() }).expect("lengths");
    let schedule = Schedule::new(vec![maneuver(0, start() + 97 * MIN)]);
    Plan { world, end: start() + 6 * Unit::Hour, output: 10 * MIN, schedule }
}

fn forces() -> &'static [Vec<Box<dyn ForceModel>>] {
    static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
        LazyLock::new(|| (0..3).map(|_| vec![Box::new(PointMass { mu: MU }) as _]).collect());
    &FORCES
}

/// The live run's fork at its 4th sample, 30 min.
fn fork() -> Branch<'static> {
    let mut run = Run::new(plan(), forces(), &[], &[]).expect("valid plan");
    (0..4).for_each(|_| _ = run.next_sample().expect("propagates"));
    run.fork().expect("after a sample")
}

/// Branch k: unchanged for 0, else a maneuver off the sample grid at an epoch that grows with k.
fn branch<'a>(k: usize) -> Result<Branch<'a>, BranchError> {
    let mut b = fork();
    if k > 0 {
        let (id, at) = (u32::try_from(k % 3).expect("small"), i64::try_from(k).expect("small"));
        b.schedule(maneuver(id, start() + (30 + 5 * at) * MIN + 1 * Unit::Second))?;
    }
    Ok(b)
}

/// Every sample with its events, until `each` has seen the sample count; `Cancelled` ends it.
fn drain(mut run: Run<'_>, each: impl Fn(usize)) -> Result<Done, RunError> {
    let mut calls = vec![];
    while calls.last().is_none_or(|c: &Call| c.0.is_some()) {
        let sample = run.next_sample()?.cloned();
        calls.push((sample, run.events().to_vec()));
        each(calls.len());
    }
    Ok((calls, run.finish()?.state().clone()))
}

fn plain(_: usize, run: Run<'_>) -> Result<Done, RunError> {
    drain(run, |_| {})
}

type Results = Vec<Result<Done, RunError>>;

fn threads(n: usize) -> NonZeroUsize {
    NonZeroUsize::new(n).expect("positive")
}

fn serial<'a>(
    n: usize,
    branch: impl Fn(usize) -> Result<Branch<'a>, BranchError>,
    drain: impl Fn(usize, Run<'a>) -> Result<Done, RunError>,
) -> Results {
    (0..n).map(|k| drain(k, branch(k)?.start()?)).collect()
}

#[test]
fn results_on_any_thread_count_equal_a_serial_loop() {
    let want = serial(64, branch, plain);
    assert!(want.iter().all(Result::is_ok) && want[0] != want[1]);
    for t in [1, 2, 8] {
        let flag = AtomicBool::new(false);
        assert_eq!(predict(threads(t), 64, &flag, branch, plain), want, "{t} threads");
    }
}

#[test]
fn cancelling_in_branch_0_stops_it_between_samples_and_leaves_later_slots_cancelled_or_equal() {
    let want = serial(64, branch, plain);
    for t in [1, 8] {
        let (flag, seen) = (AtomicBool::new(false), AtomicUsize::new(0));
        let stop = |k, run| {
            drain(run, |n| {
                seen.fetch_add(usize::from(k == 0), Relaxed);
                if k == 0 && n == 3 {
                    flag.store(true, Relaxed);
                }
            })
        };
        let got = predict(threads(t), 64, &flag, branch, stop);
        assert_eq!((got[0].as_ref().err(), seen.load(Relaxed)), (Some(&RunError::Cancelled), 3));
        for (g, w) in got.iter().zip(&want).skip(1) {
            assert!(g == w || *g == Err(RunError::Cancelled), "{t} threads");
            assert!(t > 1 || *g == Err(RunError::Cancelled));
        }
    }
    let flag = AtomicBool::new(true);
    let built = AtomicUsize::new(0);
    let none = |k| {
        built.fetch_add(1, Relaxed);
        branch(k)
    };
    let got = predict(threads(8), 5, &flag, none, plain);
    let cancelled: Results = (0..5).map(|_| Err(RunError::Cancelled)).collect();
    assert_eq!((got, built.load(Relaxed)), (cancelled, 0));
}

#[test]
fn a_cancelled_run_resumes_to_the_uninterrupted_samples() {
    let flag = AtomicBool::new(false);
    let stop = |_, mut run: Run<'_>| {
        let mut calls = vec![];
        loop {
            let sample = match run.next_sample() {
                Err(RunError::Cancelled) => break Ok((calls, run.checkpoint())),
                r => r?.cloned(),
            };
            calls.push((sample, run.events().to_vec()));
            flag.store(calls.len() == 3, Relaxed);
        }
    };
    let (mut calls, at) = predict(threads(1), 1, &flag, branch, stop).remove(0).expect("cancelled");
    assert_eq!(calls.len(), 3);
    let resumed = Run::resume(plan(), forces(), &[], &[], at).expect("same plan");
    let (rest, end) = drain(resumed, |_| {}).expect("propagates");
    calls.extend(rest);
    assert_eq!(Ok((calls, end)), serial(1, branch, plain).remove(0));
}

#[test]
fn errors_fill_their_slots_and_the_others_equal_the_serial_loop() {
    let bad = |k| if k == 5 { Err(BranchError::Outside) } else { branch(k) };
    let fail = |k, run| if k == 6 { Err(RunError::InvalidPlan) } else { plain(k, run) };
    let want = serial(12, bad, fail);
    let flag = AtomicBool::new(false);
    let got = predict(threads(8), 12, &flag, bad, fail);
    assert_eq!(
        (&got[5], &got[6]),
        (&Err(BranchError::Outside.into()), &Err(RunError::InvalidPlan))
    );
    assert_eq!(got.iter().filter(|r| r.is_ok()).count(), 10);
    assert_eq!(got, want);
}

#[test]
fn a_panic_in_drain_is_raised_to_the_caller_with_its_payload() {
    let boom = |k, run| if k == 3 { panic!("branch 3 failed") } else { plain(k, run) };
    let flag = AtomicBool::new(false);
    let caught = catch_unwind(AssertUnwindSafe(|| predict(threads(2), 8, &flag, branch, boom)));
    let payload = caught.expect_err("raised");
    assert_eq!(payload.downcast_ref::<&str>(), Some(&"branch 3 failed"));
}

#[test]
fn no_branches_give_no_results_and_more_threads_than_branches_work() {
    let flag = AtomicBool::new(false);
    assert_eq!(predict(threads(4), 0, &flag, branch, plain).len(), 0);
    assert_eq!(predict(threads(8), 2, &flag, branch, plain), serial(2, branch, plain));
}
