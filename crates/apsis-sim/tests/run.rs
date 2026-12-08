//! The run loop (ADR 0011) against `kepler::propagate` chained through each burn.

use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver as Burn};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, kepler, state::CartesianState as State};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::Vector3;

const MU: f64 = 3.986004418e14;
/// The ADR 0011 prototype measured at most 1.2e-5 m at rtol = atol = 1e-13; 1e-4 m leaves a factor of 8.
const POSITION_TOL: f64 = 1e-4;
/// The prototype measured at most 1.5e-7 m/s at the looser rtol = atol = 1e-12; 1e-6 m/s leaves a factor of 6.
const VELOCITY_TOL: f64 = 1e-6;

fn secs(n: i64) -> Duration {
    n * Unit::Second
}

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

/// r = 6878 km at 1.005 times circular speed, i = 51.6 deg.
fn initial() -> State {
    let (r, i) = (6.878e6, 51.6_f64.to_radians());
    let v = 1.005 * (MU / r).sqrt();
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: start(), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn forces() -> Vec<Box<dyn ForceModel>> {
    vec![Box::new(PointMass { mu: MU })]
}

fn burn(at: Duration, axes: Axes, dv: [f64; 3]) -> Burn {
    Burn { epoch: start() + at, delta_v: dv.into(), axes }
}

/// 10 m/s transverse at 7 h 13 min 37.123456789 s, between the samples at 7:13 and 7:14.
fn prototype_burn() -> Burn {
    let at = 7 * Unit::Hour + 13 * Unit::Minute + secs(37) + 123_456_789 * Unit::Nanosecond;
    burn(at, Axes::Rtn, [0.0, 10.0, 0.0])
}

fn plan(output: Duration, end: Duration, burns: &[Burn]) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    Plan {
        initial: initial(),
        end: start() + end,
        output,
        integrator: Integrator { method, max_steps: 1_000_000 },
        schedule: Schedule::new(burns.iter().copied().map(Event::Maneuver).collect()),
    }
}

fn day_plan(output: Duration) -> Plan {
    plan(output, 24 * Unit::Hour, &[prototype_burn()])
}

fn pull(plan: Plan, forces: &[Box<dyn ForceModel>]) -> (Vec<State>, State) {
    drain(Run::new(plan, forces).expect("valid plan"))
}

fn drain(mut run: Run) -> (Vec<State>, State) {
    let mut samples = vec![];
    while let Some(s) = run.next_sample().expect("propagates") {
        samples.push(s);
    }
    (samples, run.finish().expect("propagates"))
}

/// The analytical state at `epoch`, with each burn at or before it applied to the coasting state.
fn reference(burns: &[Burn], epoch: Epoch) -> State {
    let coast = |s: &State, to: Epoch| State {
        epoch: to,
        ..kepler::propagate(s, MU, (to - s.epoch).to_seconds())
    };
    let mut s = initial();
    for b in burns.iter().filter(|b| b.epoch <= epoch) {
        s = b.apply(&coast(&s, b.epoch)).expect("burn at its epoch");
    }
    coast(&s, epoch)
}

fn matches(s: &State, burns: &[Burn]) -> bool {
    let want = reference(burns, s.epoch);
    (s.position - want.position).norm() < POSITION_TOL
        && (s.velocity - want.velocity).norm() < VELOCITY_TOL
}

fn bits(states: &[State]) -> Vec<(Epoch, Vec<u64>)> {
    let words = |s: &State| s.position.iter().chain(&s.velocity).map(|x| x.to_bits()).collect();
    states.iter().map(|s| (s.epoch, words(s))).collect()
}

/// The 11th sample of a 20 min run, which is at 10 min.
fn at_10(burns: &[Burn]) -> State {
    pull(plan(secs(60), secs(1200), burns), &forces()).0[10]
}

#[test]
fn samples_sit_on_the_grid_in_the_plan_frame_and_the_last_ends_at_or_before_end() {
    let burns = [prototype_burn()];
    for end in [24 * Unit::Hour, 24 * Unit::Hour + secs(17)] {
        let (samples, last) = pull(plan(secs(60), end, &burns), &forces());
        assert_eq!(samples.len(), 1441);
        for (k, s) in (0..).zip(&samples) {
            assert_eq!((s.epoch, s.frame), (start() + secs(60) * k, initial().frame));
        }
        assert!(last.epoch == start() + end && matches(&last, &burns));
    }
}

#[test]
fn every_sample_matches_the_chained_solution_and_the_burn_shows_in_the_later_one() {
    let (samples, last) = pull(day_plan(secs(60)), &forces());
    assert!(samples.iter().chain([&last]).all(|s| matches(s, &[prototype_burn()])));
    assert!(matches(&samples[433], &[]));
    // Over the 23 s of coasting the gravity gradient (1.2e-6 /s^2) rotates the 10 m/s by under 3e-4 m/s.
    let dv = (samples[434].velocity - reference(&[], samples[434].epoch).velocity).norm();
    assert!((dv - 10.0).abs() < 1e-2, "{dv}");
}

#[test]
fn burn_on_a_sample_epoch_is_in_that_sample_and_not_the_one_before() {
    for (k, at) in [(0, 0), (10, 600), (20, 1200)] {
        let b = burn(secs(at), Axes::Inertial, [3.0, 0.0, 4.0]);
        let (samples, last) = pull(plan(secs(60), secs(1200), &[b]), &forces());
        assert!(k == 0 || matches(&samples[k - 1], &[]), "before {at}");
        assert!(matches(&samples[k], &[b]) && matches(&last, &[b]), "at {at}");
    }
}

#[test]
fn same_epoch_burns_apply_in_input_order_each_to_the_previous_result() {
    let rtn = |dv| burn(secs(600), Axes::Rtn, dv);
    let [a, b] = [rtn([0.0, 10.0, 0.0]), rtn([0.0, 0.0, 10.0])];
    let (in_order, swapped) = (at_10(&[a, b]), at_10(&[b, a]));
    assert!(matches(&in_order, &[a, b]) && matches(&swapped, &[b, a]));
    // A radial burn would commute with the transverse one. A normal one tilts the transverse axis by
    // dv_N / v, so the orders differ by dv_T * dv_N / v = 100 / 7.6e3 = 1.3e-2 m/s; assert a tenth of it.
    assert!((in_order.velocity - swapped.velocity).norm() > 1e-3);
}

#[test]
fn two_inertial_burns_at_one_epoch_equal_one_burn_of_their_sum() {
    let [a, b] = [[1.0, 2.0, 3.0], [4.0, -5.0, 6.0]].map(|dv| burn(secs(600), Axes::Inertial, dv));
    let sum = burn(secs(600), Axes::Inertial, [5.0, -3.0, 9.0]);
    // Summing first rounds differently from adding twice: 1e-9 m/s is about 1e3 ulp of 7.6 km/s.
    assert!((at_10(&[a, b]).velocity - at_10(&[sum]).velocity).norm() < 1e-9);
}

#[test]
fn final_state_is_bit_identical_at_any_output_rate() {
    let [a, b, c] = [7, 60, 3600].map(|n| bits(&[pull(day_plan(secs(n)), &forces()).1]));
    assert!(a == b && b == c);
}

#[test]
fn resume_from_a_checkpoint_after_every_sample_is_bit_identical() {
    let (p, f) = (day_plan(secs(600)), forces());
    let (samples, last) = pull(p.clone(), &f);
    assert_eq!(bits(&pull(p.clone(), &f).0), bits(&samples), "a fresh run differs");
    // The burn at 7:13:37 lies between samples 43 and 44, so this resumes before, just before and after it.
    let mut run = Run::new(p.clone(), &f).expect("valid plan");
    let mut at = vec![run.checkpoint()];
    while run.next_sample().expect("propagates").is_some() {
        at.push(run.checkpoint());
    }
    assert_eq!(at.len(), samples.len() + 1);
    for (k, cp) in at.into_iter().enumerate() {
        let (rest, end) = drain(Run::resume(p.clone(), &f, cp).expect("valid checkpoint"));
        assert_eq!((bits(&rest), bits(&[end])), (bits(&samples[k..]), bits(&[last])), "{k}");
    }
}

#[test]
fn invalid_plans_are_rejected() {
    let inertial = |at| burn(at, Axes::Inertial, [1.0, 0.0, 0.0]);
    let cases = [
        plan(secs(60), secs(-1), &[]),
        plan(secs(0), secs(120), &[]),
        plan(secs(-60), secs(120), &[]),
        plan(secs(60), secs(120), &[inertial(-1 * Unit::Nanosecond)]),
        plan(secs(60), secs(120), &[inertial(secs(120) + Unit::Nanosecond)]),
    ];
    for (k, p) in cases.into_iter().enumerate() {
        assert_eq!(Run::new(p, &forces()).err(), Some(RunError::InvalidPlan), "case {k}");
    }
}

#[test]
fn zero_step_is_a_propagation_error() {
    let mut p = plan(secs(60), secs(120), &[]);
    p.integrator.method = Method::Rk4 { step: 0.0 };
    assert!(matches!(Run::new(p, &forces()).and_then(Run::finish), Err(RunError::Propagation(_))));
}
