//! Finite burns in the run (ADR 0016) against `propagate` chained through the same arcs.

use approx::assert_abs_diff_eq;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver as Impulse, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, propagator::propagate, state::CartesianState as State};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use std::iter::{from_fn, once};
use std::sync::Arc;

const MU: f64 = 3.986004418e14;
const DRY: f64 = 800.0;
const PROP: f64 = 200.0;
const LEO: f64 = 6.878e6;

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

/// Radius `r` m at 1.005 times circular speed, inclination 51.6 deg, velocity perpendicular to the radius.
fn orbit(r: f64) -> State {
    let (v, i) = (1.005 * (MU / r).sqrt(), 51.6_f64.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn forces(n: usize) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

fn integrator() -> Integrator {
    Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 }
}

/// ADR 0016's engine, 400 N and isp 300 s, with a radial and a normal part so the RTN rotation matters.
fn burn(start: f64, duration: f64) -> FiniteBurn {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    FiniteBurn { start: at(start), duration: duration * Unit::Second, thrust }
}

fn burn_on(id: u32, b: FiniteBurn) -> Event {
    Event::Burn(SpacecraftId(id), b)
}

/// The burn of 300 s from 600.5 s, and an impulse at 800.5 s inside it.
fn burn_and_impulse() -> (Vec<Event>, Impulse) {
    let i = Impulse { epoch: at(800.5), delta_v: [0.0, 10.0, 0.0].into(), axes: Axes::Rtn };
    (vec![burn_on(0, burn(600.5, 300.0)), Event::Maneuver(SpacecraftId(0), i)], i)
}

fn plan(orbits: &[State], dry: f64, prop: f64, end: f64, events: Vec<Event>) -> Plan {
    let config = orbits.iter().map(|_| SpacecraftConfig { name: "s".into(), dry_mass: dry });
    let spacecraft = orbits.iter().map(|&orbit| SpacecraftState { orbit, propellant_mass: prop });
    let state = WorldState { spacecraft: spacecraft.collect() };
    Plan {
        world: World::new(config.collect::<Arc<[_]>>(), state).expect("equal lengths"),
        end: at(end),
        output: 60 * Unit::Second,
        integrator: integrator(),
        schedule: Schedule::new(events),
    }
}

fn drain(mut run: Run) -> Vec<WorldState> {
    let mut states: Vec<_> = from_fn(|| run.next_sample().expect("propagates").cloned()).collect();
    states.push(run.finish().expect("propagates").state().clone());
    states
}

fn run_one(events: Vec<Event>, end: f64, prop: f64) -> Vec<WorldState> {
    drain(Run::new(plan(&[orbit(LEO)], DRY, prop, end, events), &forces(1)).expect("valid plan"))
}

fn pv(s: &State) -> Vec<u64> {
    s.position.iter().chain(&s.velocity).map(|x| x.to_bits()).collect()
}

/// Epoch, orbit and propellant bit patterns of spacecraft `i`: `==` would equate -0.0 and 0.0.
fn bits(states: &[WorldState], i: usize) -> Vec<(Epoch, Vec<u64>, u64)> {
    let word = |s: &SpacecraftState| (s.orbit.epoch, pv(&s.orbit), s.propellant_mass.to_bits());
    states.iter().map(|w| word(&w.spacecraft[i])).collect()
}

/// A sample inside a segment is dense output and the chain ends a step on its epoch, so they differ by
/// truncation error: tests/run.rs measured 1.2e-5 m and 1.5e-7 m/s for DOP853 at rtol = atol = 1e-13, and
/// ADR 0016 1.3e-6 m and 1.4e-9 m/s on this burn at 1e-12. The 1e-4 m and 1e-6 m/s are those of run.rs.
fn near(s: &State, want: &State) -> bool {
    (s.position - want.position).norm() < 1e-4 && (s.velocity - want.velocity).norm() < 1e-6
}

/// The reference, independent of the run: orbit and propellant at `to`, chained through `propagate`: coast,
/// thrust to `b.stop(PROP)` at the mass of the segment start, cut at the burn start, stop and impulse. Same
/// integrator and segment boundaries as the run, so at a segment end the states are bit-identical.
fn chain(b: &FiniteBurn, impulse: Option<Impulse>, to: Epoch) -> (State, f64) {
    let stop = b.stop(PROP);
    let mut cuts = vec![b.start, stop];
    cuts.extend(impulse.map(|i| i.epoch));
    cuts.sort();
    cuts.retain(|&c| c < to);
    cuts.push(to);
    let (mut s, mut prop) = (orbit(LEO), PROP);
    for w in once(at(0.0)).chain(cuts).collect::<Vec<_>>().windows(2) {
        let (from, until, dt) = (w[0], w[1], (w[1] - w[0]).to_seconds());
        let thrust = (b.start <= from && from < stop).then_some(b.thrust);
        let moved = propagate(&s, DRY + prop, thrust, &forces(1)[0], &integrator(), dt);
        s = State { epoch: until, ..moved.expect("valid arc") };
        if thrust.is_some() {
            prop = (prop - b.thrust.mass_flow() * dt).max(0.0);
        }
        if let Some(i) = impulse.filter(|i| i.epoch == until) {
            s = i.apply(&s).expect("at its epoch");
        }
    }
    (s, prop)
}

fn checked(events: Vec<Event>, end: f64, samples: usize) -> (Option<Epoch>, SpacecraftState) {
    let f = forces(1);
    let mut run = Run::new(plan(&[orbit(LEO)], DRY, PROP, end, events), &f).expect("valid plan");
    for _ in 0..samples {
        run.next_sample().expect("propagates");
    }
    let stop = run.checkpoint().spacecraft[0].burn_stop;
    (stop, run.finish().expect("propagates").state().spacecraft[0])
}

#[test]
fn one_burn_ends_on_the_chained_orbit_and_its_samples_follow_the_chain() {
    let b = burn(600.5, 300.0);
    let run = run_one(vec![burn_on(0, b)], 1500.0, PROP);
    let plain = run_one(vec![], 1500.0, PROP);
    // The burn only truncates the last step before 600.5 s (about 60 s long: ADR 0016 took 21 steps for
    // 1200 s), so the samples up to 360 s come from the same steps as without it.
    assert_eq!(bits(&run[..7], 0), bits(&plain[..7], 0));
    let last = &run.last().expect("final state").spacecraft[0];
    assert_eq!(pv(&last.orbit), pv(&chain(&b, None, at(1500.0)).0));
    assert_abs_diff_eq!(last.propellant_mass, PROP - b.thrust.mass_flow() * 300.0, epsilon = 1e-12);
    // Samples 11 to 15 (660 s to 900 s) lie in the thrusting segment: they hold its start propellant.
    for (k, w) in run.iter().enumerate().skip(11) {
        let s = &w.spacecraft[0];
        let (want, final_prop) = chain(&b, None, s.orbit.epoch);
        assert!(near(&s.orbit, &want), "orbit of sample {k}");
        assert_eq!(s.propellant_mass, if k < 16 { PROP } else { final_prop }, "propellant of {k}");
    }
}

#[test]
fn depletion_stops_the_burn_at_finite_burn_stop_and_empties_the_tank() {
    let b = burn(600.5, 2000.0);
    // Rocket equation, written out: |F| = sqrt(10^2 + 400^2 + 50^2) = sqrt(162600) N empties 200 kg of
    // isp 300 s in 200 * 300 * g0 / |F| = 1459.2 s, truncated to the ns below; 1 ns allows the last ulp.
    let depletion = 200.0 * 300.0 * 9.80665 / 162_600.0_f64.sqrt();
    let want = at(600.5) + (depletion * 1e9).floor() * Unit::Nanosecond;
    let (stop, last) = checked(vec![burn_on(0, b)], 3000.0, 21);
    assert!((b.stop(PROP) - want).abs() <= Unit::Nanosecond);
    assert_eq!(stop, Some(b.stop(PROP)));
    // Truncating the stop leaves (propellant - mass_flow * dt).max(0.0): zero, or less than mass_flow * 1 ns.
    let left = last.propellant_mass;
    assert!(left.is_sign_positive() && left < b.thrust.mass_flow() * 1e-9, "{left}");
    assert_eq!(pv(&last.orbit), pv(&chain(&b, None, at(3000.0)).0));
}

#[test]
fn a_maneuver_during_a_burn_splits_the_thrust_and_keeps_the_stop() {
    let b = burn(600.5, 300.0);
    let (events, i) = burn_and_impulse();
    let (stop, last) = checked(events, 1500.0, 15);
    let (want, prop) = chain(&b, Some(i), at(1500.0));
    assert_eq!(stop, Some(b.stop(PROP)));
    assert_eq!((pv(&last.orbit), last.propellant_mass), (pv(&want), prop));
}

#[test]
fn a_burn_with_no_propellant_leaves_the_run_bit_identical() {
    // At the start epoch, so that no coasting segment is split at the burn: a split would change the steps.
    let with = run_one(vec![burn_on(0, burn(0.0, 300.0))], 1200.0, 0.0);
    assert_eq!(bits(&with, 0), bits(&run_one(vec![], 1200.0, 0.0), 0));
}

#[test]
fn a_burn_cut_by_the_end_thrusts_until_it_and_writes_the_propellant_used() {
    let b = burn(600.5, 3000.0);
    let last = run_one(vec![burn_on(0, b)], 1200.0, PROP).pop().expect("final").spacecraft[0];
    let (want, prop) = chain(&b, None, at(1200.0));
    assert_eq!((pv(&last.orbit), last.propellant_mass), (pv(&want), prop));
}

#[test]
fn a_burn_starting_on_a_sample_epoch_is_not_in_that_sample() {
    let b = burn(600.0, 300.0);
    let run = run_one(vec![burn_on(0, b)], 900.0, PROP);
    assert_eq!(pv(&run[10].spacecraft[0].orbit), pv(&chain(&b, None, b.start).0));
    assert!(near(&run[11].spacecraft[0].orbit, &chain(&b, None, at(660.0)).0));
}

#[test]
fn a_spacecraft_without_the_burn_is_alone_and_resume_after_every_sample_is_bit_identical() {
    let p = plan(&[orbit(LEO), orbit(26.56e6)], DRY, PROP, 1500.0, burn_and_impulse().0);
    let (f, alone) = (forces(2), plan(&[orbit(26.56e6)], DRY, PROP, 1500.0, vec![]));
    let want = drain(Run::new(p.clone(), &f).expect("valid"));
    assert_eq!(bits(&want, 1), bits(&drain(Run::new(alone, &f[..1]).expect("valid")), 0));
    let mut run = Run::new(p.clone(), &f).expect("valid");
    let mut checkpoints = vec![run.checkpoint()];
    while run.next_sample().expect("propagates").is_some() {
        checkpoints.push(run.checkpoint());
    }
    for (k, cp) in checkpoints.into_iter().enumerate() {
        let rest = drain(Run::resume(p.clone(), &f, cp).expect("valid checkpoint"));
        for i in 0..2 {
            assert_eq!(bits(&rest, i), bits(&want[k..], i), "sample {k} of spacecraft {i}");
        }
    }
}

#[test]
fn overlapping_burns_on_one_spacecraft_and_a_massless_burner_are_invalid_plans() {
    let [a, b, c] = [burn(600.0, 300.0), burn(800.0, 300.0), burn(900.0, 300.0)];
    let cases = [
        (DRY, vec![burn_on(0, a), burn_on(0, b)], true),
        // The first burn depletes at 2059.7 s, but depletion is not considered: it asks until 2600 s.
        (DRY, vec![burn_on(0, burn(600.0, 2000.0)), burn_on(0, burn(2300.0, 100.0))], true),
        (0.0, vec![burn_on(0, a)], true),
        (DRY, vec![burn_on(0, a), burn_on(0, c)], false),
        (DRY, vec![burn_on(0, a), burn_on(1, b)], false),
    ];
    for (k, (dry, events, invalid)) in cases.into_iter().enumerate() {
        let err = Run::new(plan(&[orbit(LEO); 2], dry, PROP, 3000.0, events), &forces(2)).err();
        assert_eq!(err, invalid.then_some(RunError::InvalidPlan), "case {k}");
    }
}
