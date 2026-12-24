//! A plan's epochs may be given in any time scale; the run orders and subtracts them in ET (ADR 0003), so it is bit for
//! bit the run of the same plan in ET. On the code before, most of these did not end: [`Bounded`] makes that a failure.

use approx::assert_relative_eq;
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{EventFunction, Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState, time::parse_utc};
use apsis_sim::run::{Detector, Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::twin::Twin;
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::TimeScale::{ET, TAI, TDB, UTC};
use hifitime::{Epoch, TimeScale, Unit};
use nalgebra::{Matrix6, Vector3, Vector6};
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

/// Earth's, m^3/s^2.
const MU: f64 = 3.986004418e14;
const ID: SpacecraftId = SpacecraftId(0);

/// A detector without roots, read on every step: it panics where a run of at most a few hundred steps goes on stepping.
struct Bounded(AtomicU32);

impl EventFunction for Bounded {
    fn value(&self, _: &Segment, _: f64, _: &Vector6<f64>) -> f64 {
        assert!(self.0.fetch_add(1, Relaxed) < 20_000, "the run does not end");
        1.0
    }
}

/// `ns` after ET 1e8 s, in `scale`.
fn at(ns: i64, scale: TimeScale) -> Epoch {
    (Epoch::from_et_seconds(1e8) + ns * Unit::Nanosecond).to_time_scale(scale)
}

/// A circular orbit of 6878 km from `start` with a covariance, RK4 of 10 s, sampled every 2 s to `end`.
fn plan(start: Epoch, end: Epoch, events: Vec<Event>) -> Plan {
    let velocity = Vector3::y() * (MU / 6.878e6).sqrt();
    let position = Vector3::x() * 6.878e6;
    let orbit = CartesianState { epoch: start, frame: FrameId::EARTH_J2000, position, velocity };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 100.0,
        drag: None,
        radiation: None,
        integrator: Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1000 },
        mass_properties: None,
        subsystems: None,
        control: None,
    };
    let state = SpacecraftState {
        orbit,
        propellant_mass: 10.0,
        covariance: Covariance::new(&Matrix6::identity()).ok(),
        attitude: None,
        subsystems: None,
        control: None,
    };
    let world = World::new([config].into(), WorldState { spacecraft: vec![state] });
    Plan {
        world: world.expect("one of each"),
        end,
        output: 2 * Unit::Second,
        schedule: Schedule::new(events),
    }
}

fn impulse(epoch: Epoch, axes: Axes, delta_v: [f64; 3]) -> Event {
    Event::Maneuver(ID, ImpulsiveManeuver { epoch, delta_v: delta_v.into(), axes })
}

/// 100 m/s out of the plane, which turns the axes of [`along`] after it.
fn across(epoch: Epoch) -> Event {
    impulse(epoch, Axes::Inertial, [0.0, 0.0, 100.0])
}

fn along(epoch: Epoch) -> Event {
    impulse(epoch, Axes::Rtn, [0.0, 100.0, 0.0])
}

/// The samples and the world at the end.
fn states(plan: Plan) -> Result<Vec<WorldState>, RunError> {
    let forces: [Vec<Box<dyn ForceModel>>; 1] = [vec![Box::new(PointMass { mu: MU })]];
    let detectors = [vec![Detector { id: 0, function: Box::new(Bounded(0.into())) }]];
    let mut run = Run::new(plan, &forces, &detectors, &[])?;
    let mut states = vec![];
    while let Some(s) = run.next_sample()? {
        states.push(s.clone());
    }
    states.push(run.finish()?.state().clone());
    Ok(states)
}

/// The end of the run from ET 1e8 s to `end`.
fn last(end: Epoch, events: Vec<Event>) -> CartesianState {
    let states = states(plan(at(0, ET), end, events)).expect("propagates");
    states.last().expect("the end").spacecraft[0].orbit
}

#[test]
fn an_event_at_the_end_in_another_scale_is_applied_once() {
    // From 2 s on, the time since the start is 1 ns less in UTC, TAI and TDB than in ET.
    let end = at(2_000_000_000, ET);
    let coast = last(end, vec![]);
    let velocity = coast.velocity + Vector3::z() * 100.0;
    for scale in [ET, UTC, TAI, TDB] {
        let got = last(end, vec![across(end.to_time_scale(scale))]);
        assert_eq!(got, CartesianState { velocity, ..coast }, "{scale:?}");
    }
}

#[test]
fn a_plan_in_mixed_scales_is_the_plan_in_et_bit_for_bit() {
    // From 80 s before 2017-01-01T00:00:00Z, over the leap second that arithmetic in UTC loses. In the 37 s before it
    // hifitime's `to_time_scale(UTC)` is 1 s off: no epoch here is given there.
    let start = parse_utc("2016-12-31T23:58:41Z").expect("valid");
    let mixed = |[a, b, c, d, e]: [TimeScale; 5]| {
        let s = |s: f64, scale| (start + s * Unit::Second).to_time_scale(scale);
        let thrust = Thrust { force: [1.0, 50.0, 3.0].into(), isp: 300.0, axes: Axes::Rtn };
        let burn = FiniteBurn { start: s(20.0, b), duration: 21 * Unit::Second, thrust };
        let events = vec![along(s(34.5, c)), Event::Burn(ID, burn), across(s(90.0, d))];
        states(plan(s(0.0, a), s(100.0, e), events)).expect("propagates")
    };
    let et = mixed([ET; 5]);
    assert_eq!(et.len(), 52);
    for scales in [[ET, UTC, TDB, UTC, ET], [TDB, ET, UTC, TAI, UTC], [UTC; 5], [TDB; 5]] {
        assert_eq!(mixed(scales), et, "{scales:?}");
    }
}

#[test]
fn events_a_nanosecond_apart_in_different_scales_keep_their_order() {
    let (t, end) = (2_000_000_000, at(2_000_000_001, ET));
    let run = |a: Event, b: Event| last(end, vec![b, a]);
    let want = run(across(at(t, ET)), along(end));
    assert_ne!(want, run(along(at(t, ET)), across(end)));
    for (a, b) in [(ET, UTC), (UTC, ET), (TDB, UTC), (UTC, TDB)] {
        let got = run(across(at(t, a)), along(at(t + 1, b)));
        assert_eq!(got, want, "{a:?} {b:?}");
    }
}

#[test]
fn events_a_nanosecond_apart_that_hifitime_ties_keep_their_order() {
    // `Epoch`'s order is TAI's, to the ns; ET - TAI steps by 1 ns between these two.
    let [a, b] = [1_629_893_951, 1_629_893_952].map(|ns| at(ns, ET));
    assert!(a.cmp(&b).is_eq() && a != b);
    let (first, second) = (across(a), along(b));
    assert_eq!(Schedule::new(vec![second, first]).events(), [first, second]);
    assert_eq!(last(b, vec![second, first]), last(b, vec![first, second]));
    // `b` is past an end at `a`, and `a` before a start at `b`.
    let refused = [(at(0, ET), a, second), (b, at(2_000_000_000, ET), first)];
    for (start, end, event) in refused {
        assert_eq!(states(plan(start, end, vec![event])), Err(RunError::InvalidPlan));
    }
}

#[test]
fn a_sample_a_nanosecond_past_the_end_that_hifitime_ties_is_not_taken() {
    let [a, b] = [1_629_893_951, 1_629_893_952].map(|ns| at(ns, ET));
    let plan = Plan { output: b - at(0, ET), ..plan(at(0, ET), a, vec![]) };
    let epochs = states(plan).expect("propagates").into_iter().map(|s| s.spacecraft[0].orbit.epoch);
    assert_eq!(epochs.collect::<Vec<_>>(), [at(0, ET), a]);
}

#[test]
fn events_at_one_instant_in_different_scales_keep_their_input_order() {
    let t = 2_000_000_000;
    let run = |a: Event, b: Event| last(at(t, ET), vec![a, b]);
    let (e, scales) = (at(t, ET), [ET, UTC, TAI, TDB]);
    let want = [run(across(e), along(e)), run(along(e), across(e))];
    assert_ne!(want[0], want[1]);
    for (a, b) in scales.iter().flat_map(|&a| scales.map(|b| (at(t, a), at(t, b)))) {
        assert_eq!([run(across(a), along(b)), run(along(a), across(b))], want, "{a:?} {b:?}");
    }
}

#[test]
fn a_twins_prior_at_an_epoch_in_another_scale_is_the_one_in_et() {
    let forces: [Vec<Box<dyn ForceModel>>; 1] = [vec![Box::new(PointMass { mu: MU })]];
    let detectors = [vec![Detector { id: 0, function: Box::new(Bounded(0.into())) }]];
    let plan = plan(at(0, ET), at(100_000_000_000, ET), vec![across(at(2_000_000_000, TDB))]);
    let twin = Twin::new(plan, &forces, &detectors, &[], &[1e-6]);
    for ns in [2_000_000_000, 45_000_000_000] {
        let want = twin.prior(ID, at(ns, ET)).expect("inside");
        for scale in [UTC, TDB] {
            let got = twin.prior(ID, at(ns, scale)).expect("inside");
            let orbit = |world: &World| world.state().spacecraft[0].orbit;
            assert_eq!(orbit(&got.0), orbit(&want.0), "{ns} {scale:?}");
            // The twin counts the noise's time in the scale given: 1 ns of 1e-6 m^2/s^3 is 1e-15 m^2/s^2 of about 1.
            assert_relative_eq!(got.1, want.1, max_relative = 1e-14);
        }
    }
}

#[test]
fn a_branch_ended_in_another_scale_is_the_one_ended_in_et() {
    let forces: [Vec<Box<dyn ForceModel>>; 1] = [vec![Box::new(PointMass { mu: MU })]];
    let mut run = Run::new(plan(at(0, ET), at(9_000_000_000, ET), vec![]), &forces, &[], &[]);
    let run = run.as_mut().expect("valid");
    (0..2).for_each(|_| assert!(run.next_sample().expect("propagates").is_some()));
    // `displace` reads Phi at 2 s from the step to the new end, 4 s, which is 1 ns shorter in UTC.
    let ended = |scale| {
        let mut branch = run.fork().expect("at a sample");
        branch.set_end(at(4_000_000_000, scale)).expect("after the fork");
        branch.displace(ID, &Vector6::repeat(1.0)).expect("no burn");
        branch.start().expect("valid").finish().expect("propagates").state().clone()
    };
    assert_eq!(ended(UTC), ended(ET));
}
