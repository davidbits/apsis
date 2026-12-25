//! Finite burns in the run (ADR 0016) against `propagate` chained through the same arcs.

use approx::assert_abs_diff_eq;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, FiniteBurn, G0, ImpulsiveManeuver as Impulse, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, propagator::propagate, state::CartesianState as State};
use apsis_sim::run::{Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use std::{
    iter::{from_fn, once},
    slice::from_ref,
};

const MU: f64 = 3.986004418e14;
const DRY: f64 = 800.0;
const PROP: f64 = 200.0;
const LEO: f64 = 6.878e6;
/// Two ulp of the total mass, 1000 kg in [512, 1024): one ulp is 512 * `f64::EPSILON` = 2^-43 kg, so 2.3e-13 kg.
/// The compared propellant is at most 200 kg, in [128, 256) where one ulp is 2^-45 kg: the bound is up to 8 of
/// its ulp. It is set on the total mass because T-0090's contract states it so; it covers the mass flow
/// differing in its last bit from the reference's (about 5e-15 kg over 300 s) and the epoch to seconds
/// conversion, and is loose enough not to fail on the run's own rounding.
const TWO_ULP: f64 = 2.0 * 512.0 * f64::EPSILON;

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
    let config = orbits.iter().map(|_| SpacecraftConfig {
        name: "s".into(),
        dry_mass: dry,
        drag: None,
        radiation: None,
        integrator: integrator(),
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    });
    let spacecraft = orbits.iter().map(|&orbit| SpacecraftState {
        orbit,
        propellant_mass: prop,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let state = WorldState { spacecraft: spacecraft.collect() };
    Plan {
        world: World::new(config.collect::<Vec<_>>().into(), state).expect("equal lengths"),
        end: at(end),
        output: 60 * Unit::Second,
        schedule: Schedule::new(events),
    }
}

fn drain(mut run: Run) -> Vec<WorldState> {
    let mut states: Vec<_> = from_fn(|| run.next_sample().expect("propagates").cloned()).collect();
    states.push(run.finish().expect("propagates").state().clone());
    states
}

fn run_one(events: Vec<Event>, end: f64, prop: f64) -> Vec<WorldState> {
    drain(
        Run::new(plan(&[orbit(LEO)], DRY, prop, end, events), &forces(1), &[], &[])
            .expect("valid plan"),
    )
}

fn pv(s: &State) -> Vec<u64> {
    s.position.iter().chain(&s.velocity).map(|x| x.to_bits()).collect()
}

/// Epoch, orbit and propellant bit patterns of spacecraft `i`: `==` would equate -0.0 and 0.0.
fn bits(states: &[WorldState], i: usize) -> Vec<(Epoch, Vec<u64>, u64)> {
    let word = |s: &SpacecraftState| (s.orbit.epoch, pv(&s.orbit), s.propellant_mass.to_bits());
    states.iter().map(|w| word(&w.spacecraft[i])).collect()
}

/// Dense output against a chain ended on the epoch differs by truncation error: tests/run.rs measured 1.2e-5 m
/// and 1.5e-7 m/s (DOP853, 1e-13), ADR 0016 1.3e-6 m and 1.4e-9 m/s on this burn at 1e-12; tolerances as run.rs.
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
    let mut run =
        Run::new(plan(&[orbit(LEO)], DRY, PROP, end, events), &f, &[], &[]).expect("valid plan");
    (0..samples).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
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
    // Samples 11 to 15 (660 s to 900 s) lie in the thrusting segment: they hold the propellant at their epoch.
    for (k, w) in run.iter().enumerate().skip(11) {
        let s = &w.spacecraft[0];
        let (want, prop) = chain(&b, None, s.orbit.epoch);
        assert!(near(&s.orbit, &want), "orbit of sample {k}");
        assert_abs_diff_eq!(s.propellant_mass, prop, epsilon = TWO_ULP);
    }
}

#[test]
fn depletion_stops_the_burn_at_finite_burn_stop_and_empties_the_tank() {
    let b = burn(600.5, 2000.0);
    // Rocket equation: |F| = sqrt(162600) N empties 200 kg of isp 300 s in 200 * 300 * g0 / |F| = 1459.2 s.
    // The stop truncates to the ns below, so it is 0 to 1 ns short; 1.1e-9 s also covers the last ulp.
    let depletion = 200.0 * 300.0 * 9.80665 / 162_600.0_f64.sqrt();
    let (stop, last) = checked(vec![burn_on(0, b)], 3000.0, 21);
    assert_abs_diff_eq!((b.stop(PROP) - at(600.5)).to_seconds(), depletion, epsilon = 1.1e-9);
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
    let want = drain(Run::new(p.clone(), &f, &[], &[]).expect("valid"));
    assert_eq!(bits(&want, 1), bits(&drain(Run::new(alone, &f[..1], &[], &[]).expect("valid")), 0));
    let mut run = Run::new(p.clone(), &f, &[], &[]).expect("valid");
    let mut checkpoints = vec![run.checkpoint()];
    while run.next_sample().expect("propagates").is_some() {
        checkpoints.push(run.checkpoint());
    }
    for (k, cp) in checkpoints.into_iter().enumerate() {
        let rest = drain(Run::resume(p.clone(), &f, &[], &[], cp).expect("valid checkpoint"));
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
        // The first burn depletes at about 2059 s, but depletion is not considered: it asks until 2600 s.
        (DRY, vec![burn_on(0, burn(600.0, 2000.0)), burn_on(0, burn(2300.0, 100.0))], true),
        (0.0, vec![burn_on(0, a)], true),
        (DRY, vec![burn_on(0, a), burn_on(0, c)], false),
        (DRY, vec![burn_on(0, a), burn_on(1, b)], false),
    ];
    for (k, (dry, events, invalid)) in cases.into_iter().enumerate() {
        let err =
            Run::new(plan(&[orbit(LEO); 2], dry, PROP, 3000.0, events), &forces(2), &[], &[]).err();
        assert_eq!(err, invalid.then_some(RunError::InvalidPlan), "case {k}");
    }
}

/// Mass flow of `burn`'s thrust: |F|^2 = 10^2 + 400^2 + 50^2 = 162600 N^2, mdot = |F| / (isp g0) kg/s.
fn mdot() -> f64 {
    162_600_f64.sqrt() / (300.0 * G0)
}

/// Propellant at the sample's epoch: `p0 - mdot (t - t_start)`, the stop expression of ADR 0016.
fn assert_on_line(w: &WorldState, b: &FiniteBurn, (p0, flow): (f64, f64)) {
    let s = &w.spacecraft[0];
    let want = p0 - flow * (s.orbit.epoch - b.start).to_seconds();
    assert_abs_diff_eq!(s.propellant_mass, want, epsilon = TWO_ULP);
}

fn propellant(states: &[WorldState], i: usize) -> Vec<f64> {
    states.iter().map(|w| w.spacecraft[i].propellant_mass).collect()
}

/// Spacecraft 1 coasts with 150 kg while spacecraft 0 burns from 600.5 s to 900.5 s.
fn two() -> Plan {
    let events = vec![burn_on(0, burn(600.5, 300.0))];
    let mut p = plan(&[orbit(LEO), orbit(26.56e6)], DRY, PROP, 1500.0, events);
    p.world.spacecraft_mut(SpacecraftId(1)).expect("in world").propellant_mass = 150.0;
    p
}

#[test]
fn samples_in_a_burn_lie_on_the_propellant_line_and_those_around_it_keep_its_ends() {
    let b = burn(600.5, 300.0);
    let run = run_one(vec![burn_on(0, b)], 1500.0, PROP);
    let prop = propellant(&run, 0);
    // Samples 0 to 10 (to 600 s) precede the burn, 11 to 15 (660 s to 900 s) are inside it, 16 to 25 follow it.
    assert!(prop[..=10].iter().all(|&p| p == PROP));
    run[11..=15].iter().for_each(|w| assert_on_line(w, &b, (PROP, mdot())));
    assert!(prop[10..=16].windows(2).all(|w| w[1] < w[0]));
    assert!(prop[16..].iter().all(|p| p.to_bits() == prop[26].to_bits()));
}

#[test]
fn an_impulse_inside_a_burn_leaves_the_propellant_on_one_line_and_the_checkpoint_at_the_break() {
    let (events, _) = burn_and_impulse();
    let b = burn(600.5, 300.0);
    let run = run_one(events.clone(), 1500.0, PROP);
    run[11..=15].iter().for_each(|w| assert_on_line(w, &b, (PROP, mdot())));
    let f = forces(1);
    let mut run =
        Run::new(plan(&[orbit(LEO)], DRY, PROP, 1500.0, events), &f, &[], &[]).expect("valid");
    (0..14).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
    // After sample 13 (780 s) the segment still starts with the burn; after sample 14 (840 s) at the impulse.
    assert_eq!(run.checkpoint().spacecraft[0].propellant, PROP);
    run.next_sample().expect("propagates");
    let at_break = run.checkpoint().spacecraft[0].propellant;
    assert_abs_diff_eq!(at_break, PROP - mdot() * 200.0, epsilon = TWO_ULP);
}

#[test]
fn a_burn_longer_than_its_propellant_reaches_exactly_zero_and_stays() {
    // The force is 0.125 isp g0 along the track, so mdot is exactly 0.125 kg/s: 200 kg last 1600 s with no
    // truncation to the nanosecond, and the tank ends at 2200.5 s on exactly 0.0.
    let force = [0.0, 0.125 * 300.0 * G0, 0.0].into();
    let b =
        FiniteBurn { thrust: Thrust { force, isp: 300.0, axes: Axes::Rtn }, ..burn(600.5, 2000.0) };
    let run = run_one(vec![burn_on(0, b)], 3000.0, PROP);
    let zero = |w: &&WorldState| w.spacecraft[0].propellant_mass.to_bits() == 0.0_f64.to_bits();
    for w in &run[11..] {
        let dt = (w.spacecraft[0].orbit.epoch - b.start).to_seconds();
        if dt < 1600.0 {
            assert!(w.spacecraft[0].propellant_mass > 0.0, "{dt} s");
            assert_on_line(w, &b, (PROP, 0.125));
        } else {
            assert!(zero(&w), "{dt} s");
        }
    }
    // Samples 37 (2220 s) to 50 (3000 s) and the final world.
    assert_eq!(run.iter().filter(zero).count(), 15);
}

#[test]
fn a_coasting_spacecraft_keeps_its_propellant_and_the_checkpoint_has_the_sample_value() {
    let f = forces(2);
    let want = drain(Run::new(two(), &f, &[], &[]).expect("valid"));
    assert!(propellant(&want, 1).iter().all(|p| p.to_bits() == 150.0_f64.to_bits()));
    let mut run = Run::new(two(), &f, &[], &[]).expect("valid");
    let start =
        |run: &Run| run.checkpoint().spacecraft.iter().map(|s| s.propellant).collect::<Vec<_>>();
    assert_eq!(start(&run), [PROP, 150.0]);
    (0..14).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
    // After sample 13 (780 s): the world holds that sample's propellant, the track the segment start's.
    let cp = run.checkpoint();
    assert_eq!(propellant(from_ref(&cp.world), 0), propellant(&want[13..14], 0));
    assert_on_line(&cp.world, &burn(600.5, 300.0), (PROP, mdot()));
    assert_eq!(start(&run), [PROP, 150.0]);
}

#[test]
fn finish_after_the_last_sample_gives_the_world_finish_alone_gives_for_a_burn_cut_by_the_end() {
    let events = vec![burn_on(0, burn(600.5, 3000.0))];
    let f = forces(1);
    let fresh = Run::new(plan(&[orbit(LEO)], DRY, PROP, 1230.0, events.clone()), &f, &[], &[]);
    let alone = fresh.expect("valid").finish().expect("propagates").state().clone();
    let mut run =
        Run::new(plan(&[orbit(LEO)], DRY, PROP, 1230.0, events), &f, &[], &[]).expect("valid");
    while run.next_sample().expect("propagates").is_some() {}
    let end = run.finish().expect("propagates").state().clone();
    assert_eq!(bits(from_ref(&end), 0), bits(from_ref(&alone), 0));
    assert_abs_diff_eq!(
        end.spacecraft[0].propellant_mass,
        PROP - mdot() * 629.5,
        epsilon = TWO_ULP
    );
}

/// Burn 1 (600.5 s to 900.5 s) with the impulse at 800.5 s, then burn 2 from 910.5 s at exactly 0.125 kg/s
/// (as in the depletion test) for 2000 s: it depletes the tank. Samples 11 to 15 (660 s to 900 s) fall in burn 1,
/// 16 (960 s) on in burn 2. Burn 1 leaves 200 - 0.1370624 * 300 = 158.8812792 kg, so burn 2 stops
/// at 910.5 + 158.8812792 / 0.125 = 910.5 + 1271.05023 = 2181.55023 s.
fn two_burns() -> (Vec<Event>, FiniteBurn) {
    let force = [0.0, 0.125 * 300.0 * G0, 0.0].into();
    let b2 =
        FiniteBurn { thrust: Thrust { force, isp: 300.0, axes: Axes::Rtn }, ..burn(910.5, 2000.0) };
    let (mut events, _) = burn_and_impulse();
    events.push(burn_on(0, b2));
    (events, b2)
}

fn left() -> f64 {
    PROP - mdot() * 300.0
}

#[test]
fn a_burn_after_samples_in_an_earlier_one_stops_by_the_propellant_it_left_and_samples_follow() {
    let (events, b2) = two_burns();
    let f = forces(1);
    let mut run = Run::new(plan(&[orbit(LEO)], DRY, PROP, 3000.0, events.clone()), &f, &[], &[])
        .expect("valid");
    (0..17).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
    let stop = run.checkpoint().spacecraft[0].burn_stop.expect("burn 2 is active");
    // The stop is the truncation to the ns below; 2 ns also covers the last bit of mdot. A stop from another
    // propellant is off by: the last sample's 158.95 kg (sample 15, 900 s), 0.0685 kg more, 0.548 s; the plan's 200 kg,
    // 328.95 s; a segment-end update from the sample 15 value, 109.1 s; from 200 kg, 219.3 s.
    let want = b2.start + (left() / 0.125 * 1e9).floor() * Unit::Nanosecond;
    assert!((stop - want).to_seconds().abs() < 2e-9, "{} s", (stop - want).to_seconds());
    // Samples 16 to 36 (to 2160 s) are on burn 2's line, 37 (2220 s) to 50 (3000 s) and the final world keep one value.
    let run = run_one(events, 3000.0, PROP);
    for w in &run[16..] {
        let dt = (w.spacecraft[0].orbit.epoch - b2.start).to_seconds();
        if dt < left() / 0.125 {
            assert!(w.spacecraft[0].propellant_mass > 0.0, "{dt} s");
            assert_on_line(w, &b2, (left(), 0.125));
        } else {
            // The stop is truncated to the ns below left / 0.125 (158.88128 / 0.125 is not a whole ns), so the tank
            // keeps between 0 and mdot * 1 ns = 1.25e-10 kg, and every later sample holds that one value.
            let kept = run.last().expect("final").spacecraft[0].propellant_mass;
            assert!((0.0..=0.125e-9).contains(&kept), "{kept}");
            assert_eq!(w.spacecraft[0].propellant_mass.to_bits(), kept.to_bits(), "{dt} s");
        }
    }
}

#[test]
fn finish_alone_and_after_every_sample_give_the_same_final_world_over_two_burns() {
    let (events, _) = two_burns();
    let f = forces(1);
    let new = || {
        Run::new(plan(&[orbit(LEO)], DRY, PROP, 3000.0, events.clone()), &f, &[], &[])
            .expect("valid")
    };
    let alone = new().finish().expect("propagates").state().clone();
    let mut run = new();
    while run.next_sample().expect("propagates").is_some() {}
    let sampled = run.finish().expect("propagates").state().clone();
    assert_eq!(bits(from_ref(&sampled), 0), bits(from_ref(&alone), 0));
}

#[test]
fn the_second_burn_accelerates_at_its_thrust_over_the_mass_burn_one_left() {
    let (b1, i) = (burn(600.5, 300.0), burn_and_impulse().1);
    let (events, b2) = two_burns();
    let run = run_one(events, 3000.0, PROP);
    // Reference: the state at 910.5 s chained through `propagate`, then 49.5 s of thrust at m = 800 + 158.88128 kg.
    // A mass of 800 + 200 kg changes the 18.98 m/s gained by 4.1 %, 0.78 m/s; a mass of 800 + 158.95 kg
    // (sample 15) changes it by 7.1e-5 of it, 1.4e-3 m/s. Both are far above the 1e-6 m/s of `near`
    // (and 1e-4 m for position).
    let (start, _) = chain(&b1, Some(i), b2.start);
    let reference =
        propagate(&start, DRY + left(), Some(b2.thrust), &forces(1)[0], &integrator(), 49.5);
    let want = State { epoch: at(960.0), ..reference.expect("valid arc") };
    assert!(near(&run[16].spacecraft[0].orbit, &want));
}
