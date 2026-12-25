//! State events in the run (ADR 0021): time-only detectors with exact roots, and eclipses against `gfoclt`.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{EventFunction, Integrator, Method};
use apsis_core::{frame::FrameId, kepler, state::CartesianState as State};
use apsis_sim::run::{Detector, Plan, Run, RunCheckpoint, RunError, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Vector3, Vector6};
use std::{env, path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
/// The bounds of `tests/run.rs` for its LEO (m, m/s); these runs last minutes, not 24 h, so they are generous.
const POSITION_TOL: f64 = 1e-4;
const VELOCITY_TOL: f64 = 1e-6;
/// The reference's trust for the LEO and GEO of `apsis-core/tests/eclipse.rs` only (ADR 0018).
const ECLIPSE_TOL: f64 = 1e-5;
const LEO: [f64; 6] = [6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389];
const GEO: [f64; 6] = [42164169.6, 0.0, 0.0, 0.0, 3074.6600761238974, 0.0];

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn secs(n: f64) -> Duration {
    n * Unit::Second
}

/// Radius `r` m at `k` times circular speed, inclination `deg`, velocity perpendicular to the radius.
fn orbit(r: f64, k: f64, deg: f64) -> State {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: start(), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn three() -> [State; 3] {
    [orbit(6.878e6, 1.005, 51.6), orbit(26.56e6, 1.0, 55.0), orbit(7e6, 1.3, 63.4)]
}

/// A maneuver of spacecraft 0, `at` after `start()`.
fn impulse(at: Duration, dv: [f64; 3], axes: Axes) -> ImpulsiveManeuver {
    ImpulsiveManeuver { epoch: start() + at, delta_v: dv.into(), axes }
}

/// 60 s output, DOP853 at rtol = atol = 1e-13, ending `end` after the first orbit's epoch.
fn plan(orbits: &[State], end: Duration, events: Vec<Event>) -> Plan {
    plan_with(orbits, end, events, Method::Dop853 { rtol: 1e-13, atol: 1e-13 })
}

fn plan_with(orbits: &[State], end: Duration, events: Vec<Event>, method: Method) -> Plan {
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let config: Arc<[_]> = orbits
        .iter()
        .map(|_| SpacecraftConfig {
            name: "s".into(),
            dry_mass: 800.0,
            drag: None,
            radiation: None,
            integrator,
            mass_properties: None,
            subsystems: None,
            control: None,
            vehicle: None,
        })
        .collect();
    let spacecraft = orbits.iter().map(|&orbit| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let world = World::new(config, WorldState { spacecraft: spacecraft.collect() });
    Plan {
        world: world.expect("lengths"),
        end: orbits[0].epoch + end,
        output: secs(60.0),
        schedule: Schedule::new(events),
    }
}

fn forces(n: usize, mu: f64) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu }) as Box<dyn ForceModel>]).collect()
}

/// A function of seconds since `start()` and the state.
type Value = dyn Fn(f64, &Vector6<f64>) -> f64 + Send + Sync;
struct Func(Box<Value>);

impl EventFunction for Func {
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        (self.0)((s.epoch - start()).to_seconds() + t, y)
    }
}

fn det(id: u32, f: impl Fn(f64, &Vector6<f64>) -> f64 + Send + Sync + 'static) -> Detector {
    Detector { id, function: Box::new(Func(Box::new(f))) }
}

/// Zero exactly `at` s after `start()`, from negative if `rising`, else from positive.
fn cross(id: u32, at: f64, rising: bool) -> Detector {
    let sign = if rising { 1.0 } else { -1.0 };
    det(id, move |tau, _| sign * (tau - at))
}

type Dets = Vec<Vec<Detector>>;

/// One list per entry: `cross(id, at, rising)` of each (id, at, rising).
fn lists<const N: usize>(roots: [&[(u32, f64, bool)]; N]) -> Dets {
    roots.iter().map(|r| r.iter().map(|&(i, at, up)| cross(i, at, up)).collect()).collect()
}

struct Driven {
    calls: Vec<(Option<WorldState>, Vec<StateEvent>)>,
    /// Before the first call and after each.
    checkpoints: Vec<RunCheckpoint>,
    end: WorldState,
}

/// Calls up to the first `None`, then two more, which deliver nothing.
fn drive(plan: Plan, mu: f64, dets: &[Vec<Detector>], from: Option<RunCheckpoint>) -> Driven {
    let (f, fresh) = (forces(plan.world.state().spacecraft.len(), mu), from.is_none());
    let mut run = match from {
        None => Run::new(plan, &f, dets, &[]),
        Some(cp) => Run::resume(plan, &f, dets, &[], cp),
    }
    .expect("valid plan");
    assert!(!fresh || run.events().is_empty(), "events before the first call");
    let (mut calls, mut checkpoints) = (vec![], vec![run.checkpoint()]);
    while calls.last().is_none_or(|c: &(Option<_>, _)| c.0.is_some()) {
        calls.push((run.next_sample().expect("propagates").cloned(), run.events().to_vec()));
        checkpoints.push(run.checkpoint());
    }
    for _ in 0..2 {
        assert!(run.next_sample().expect("propagates").is_none() && run.events().is_empty());
    }
    Driven { calls, checkpoints, end: run.finish().expect("propagates").state().clone() }
}

fn samples(d: &Driven) -> Vec<&Option<WorldState>> {
    d.calls.iter().map(|c| &c.0).collect()
}

fn all_events(d: &Driven) -> Vec<&StateEvent> {
    d.calls.iter().flat_map(|c| &c.1).collect()
}

/// `want` is (spacecraft, detector, rising, root in s after `start()`) in order.
fn assert_events(got: &[StateEvent], want: &[(u32, u32, bool, f64)]) {
    let have: Vec<_> = got.iter().map(|e| (e.spacecraft.0, e.detector, e.rising)).collect();
    assert_eq!(have, want.iter().map(|w| (w.0, w.1, w.2)).collect::<Vec<_>>());
    for (e, w) in got.iter().zip(want) {
        // The epoch is the nanosecond at or below the root; 1e-12 s covers f64 rounding of seconds below 1e3.
        let below = w.3 - (e.state.epoch - start()).to_seconds();
        assert!((-1e-12..1e-9 + 1e-12).contains(&below), "root {}", w.3);
    }
}

/// The event's state is the unperturbed Kepler orbit's at its epoch, over the TT seconds elapsed (ADR 0043).
fn on_the_coasting_orbit(e: &StateEvent) -> bool {
    let from = three()[e.spacecraft.0 as usize];
    let tt = e.state.epoch.to_tt_duration() - from.epoch.to_tt_duration();
    let want = kepler::propagate(&from, MU, tt.to_seconds());
    e.state.frame == from.frame
        && (e.state.position - want.position).norm() < POSITION_TOL
        && (e.state.velocity - want.velocity).norm() < VELOCITY_TOL
}

#[test]
fn detectors_change_no_sample_checkpoint_or_final_state_with_an_impulse_and_a_burn() {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    let burn = FiniteBurn { start: start() + secs(3600.5), duration: secs(300.0), thrust };
    let at = secs(7633.0) + 123_456_789 * Unit::Nanosecond;
    let impulse = impulse(at, [0.0, 10.0, 0.0], Axes::Rtn);
    let events =
        vec![Event::Maneuver(SpacecraftId(0), impulse), Event::Burn(SpacecraftId(1), burn)];
    let p = plan(&three(), secs(43_200.0), events);
    let dets: Dets =
        (0..3).map(|i| vec![det(0, |_, y| y[2]), cross(1, 5000.5 + f64::from(i), true)]).collect();
    let (with, without) = (drive(p.clone(), MU, &dets, None), drive(p, MU, &[], None));
    assert!(all_events(&with).len() > 10, "the detectors must fire for this to test anything");
    assert_eq!(samples(&with), samples(&without));
    assert_eq!((&with.checkpoints, &with.end), (&without.checkpoints, &without.end));
}

#[test]
fn each_call_delivers_the_events_after_the_previous_call_and_at_or_before_its_own_in_order() {
    // Samples at 0 to 180 s; the end at 200 s is off the grid, so the call that returns `None` covers (180, 200].
    // Root 190.0000000007 is 0.7 ns past 190 s: truncation gives 190 s, rounding would not. Call 3 has no root.
    // Order: epoch, spacecraft, place in the list.
    #[rustfmt::skip]
    let dets = lists([
        &[(7, 30.0, true), (8, 60.0, false), (9, 100.5, true), (2, 100.5, false), (10, 190.25, false),
          (11, 200.0, true), (12, 200.5, true), (13, 190.0000000007, true)],
        &[(3, 100.5, true)],
        &[(4, 110.0, true), (1, 100.5, false)],
    ]);
    let calls = drive(plan(&three(), secs(200.0), vec![]), MU, &dets, None).calls;
    #[rustfmt::skip]
    let want = [
        vec![],
        vec![(0, 7, true, 30.0), (0, 8, false, 60.0)],
        vec![(0, 9, true, 100.5), (0, 2, false, 100.5), (1, 3, true, 100.5), (2, 1, false, 100.5),
             (2, 4, true, 110.0)],
        vec![],
        vec![(0, 13, true, 190.0000000007), (0, 10, false, 190.25), (0, 11, true, 200.0)],
    ];
    assert_eq!(calls.len(), want.len());
    for (k, (call, want)) in calls.iter().zip(&want).enumerate() {
        assert_eq!(call.0.is_some(), k < 4, "call {k}");
        assert_events(&call.1, want);
        assert!(call.1.iter().all(on_the_coasting_orbit));
    }
}

#[test]
fn a_root_at_a_maneuver_epoch_is_reported_once_with_the_state_before_it_and_a_velocity_jump_is_no_event()
 {
    // A retrograde 1000 m/s takes the speed from 7.65 to 6.65 km/s: g = speed - 7000 jumps sign, and it does not
    // come back within the 83 s to 120 s left (the speed gains about 80 m/s).
    for (at, call) in [(secs(600.0), 10), (secs(637.0) + 123_456_789 * Unit::Nanosecond, 11)] {
        let burn = impulse(at, [0.0, -1000.0, 0.0], Axes::Rtn);
        let speed = det(2, |_, y| y.fixed_rows::<3>(3).norm() - 7000.0);
        let dets =
            vec![vec![cross(1, (burn.epoch - start()).to_seconds(), true), speed], vec![], vec![]];
        let p = plan(&three(), secs(720.0), vec![Event::Maneuver(SpacecraftId(0), burn)]);
        let calls = drive(p, MU, &dets, None).calls;
        let found: Vec<_> =
            calls.iter().enumerate().flat_map(|(k, c)| c.1.iter().map(move |e| (k, e))).collect();
        let [(k, e)] = found[..] else { panic!("{at}: {} events", found.len()) };
        let sample = calls[k].0.as_ref().expect("a sample").spacecraft[0].orbit;
        assert_eq!((k, e.detector), (call, 1), "{at}");
        assert!(on_the_coasting_orbit(e), "{at}: the state before the maneuver");
        assert!((sample.velocity - e.state.velocity).norm() > 900.0, "{at}: the sample holds it");
    }
}

/// P1 of ADR 0021 with time-only detectors: a 0 m/s maneuver off the grid on spacecraft 0 (a segment restart)
/// and an end off the grid; 16 roots, one at the maneuver's epoch and two in the tail.
fn p1() -> (Plan, impl Fn() -> Dets) {
    let zero = impulse(secs(457.0) + 123_456_789 * Unit::Nanosecond, [0.0; 3], Axes::Inertial);
    let root = (zero.epoch - start()).to_seconds();
    let plan = plan(&three()[..2], secs(14_390.0), vec![Event::Maneuver(SpacecraftId(0), zero)]);
    let dets = move || {
        let first = [(0, root, true), (1, 5000.5, false), (2, 14_350.5, true), (3, 14_390.0, true)];
        let mut d = lists([&first, &[(4, root, false), (5, 9000.0, true)]]);
        d[1].extend((0..10).map(|k| cross(10 + k, 1000.25 + 1400.5 * f64::from(k), k % 2 == 0)));
        d
    };
    (plan, dets)
}

#[test]
fn resume_from_the_checkpoint_after_every_call_gives_the_same_samples_and_events() {
    let (p, dets) = p1();
    let want = drive(p.clone(), MU, &dets(), None);
    assert_eq!(all_events(&want).len(), 16, "none missing in the straight run");
    for (k, cp) in want.checkpoints.iter().take(want.calls.len()).enumerate() {
        let rest = drive(p.clone(), MU, &dets(), Some(cp.clone()));
        assert_eq!(rest.calls, want.calls[k..], "resumed before call {k}");
        assert_eq!((&rest.checkpoints[1..], &rest.end), (&want.checkpoints[k + 1..], &want.end));
    }
}

#[test]
fn resume_under_other_detectors_reports_only_events_after_the_checkpoint() {
    let other = || {
        lists([
            &[(20, 100.5, true), (21, 7000.25, false), (22, 14_000.5, true)],
            &[(23, 3000.0, true)],
        ])
    };
    let (p, dets) = p1();
    let (first, want) = (drive(p.clone(), MU, &dets(), None), drive(p.clone(), MU, &other(), None));
    assert_eq!(all_events(&want).len(), 4);
    for k in [0, 1, 60, 61, 120, 240] {
        let rest = drive(p.clone(), MU, &other(), Some(first.checkpoints[k].clone()));
        assert_eq!(rest.calls, want.calls[k..], "resumed before call {k}");
    }
}

#[test]
fn resume_after_a_last_sample_on_the_end_delivers_the_none_call_and_counts_it_once() {
    let dets = || lists([&[(1, 100.5, true), (2, 180.0, false)], &[], &[]]);
    let p = plan(&three(), secs(180.0), vec![]);
    let want = drive(p.clone(), MU, &dets(), None);
    assert_eq!(want.calls.len(), 5, "samples at 0 to 180 s, then `None`");
    let rest = drive(p, MU, &dets(), Some(want.checkpoints[4].clone()));
    assert_eq!(rest.calls, want.calls[4..]);
    assert_eq!(rest.checkpoints, want.checkpoints[4..]);
}

#[test]
fn resume_after_none_stays_at_the_end_and_delivers_nothing() {
    let dets = lists([&[(1, 100.5, true), (2, 190.5, true)], &[], &[]]);
    let p = plan(&three(), secs(200.0), vec![]);
    let mut done = drive(p.clone(), MU, &dets, None);
    let cp = done.checkpoints.pop().expect("a checkpoint");
    let f = forces(3, MU);
    let mut run = Run::resume(p, &f, &dets, &[], cp.clone()).expect("valid checkpoint");
    assert_eq!((run.checkpoint(), run.world().state()), (cp.clone(), &done.end));
    assert!(run.next_sample().expect("propagates").is_none() && run.events().is_empty());
    assert_eq!(run.checkpoint(), cp, "the counter does not grow");
}

#[test]
fn the_none_call_advances_the_world_to_the_end_as_finish_does() {
    // The burn (185 s to 195 s) ends between the last sample (180 s) and the end (200 s), where a maneuver acts.
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    let burn = FiniteBurn { start: start() + secs(185.0), duration: secs(10.0), thrust };
    let last = Event::Maneuver(SpacecraftId(0), impulse(secs(200.0), [0.0, 10.0, 0.0], Axes::Rtn));
    let p = plan(&three(), secs(200.0), vec![Event::Burn(SpacecraftId(0), burn), last]);
    let f = forces(3, MU);
    let want = Run::new(p.clone(), &f, &[], &[]).and_then(Run::finish).expect("valid plan");
    let mut run = Run::new(p.clone(), &f, &[], &[]).expect("valid plan");
    while let Some(sample) = run.next_sample().expect("propagates").cloned() {
        assert_eq!(run.world().state(), &sample);
    }
    let orbit = want.state().spacecraft[0];
    assert!(
        orbit.orbit.epoch == p.end && orbit.propellant_mass < 200.0,
        "the end world has the burn"
    );
    assert_eq!(run.world().state(), want.state());
    assert_eq!(run.checkpoint().world, *want.state());
    let cp = run.checkpoint();
    assert!(run.next_sample().expect("propagates").is_none());
    assert_eq!((run.world().state(), run.checkpoint()), (want.state(), cp));
}

#[test]
fn step_start_is_the_start_of_the_step_that_holds_the_last_sample() {
    // Rk4 at 25 s: steps end at 25, 50, 75, ... A sample is read from the first step ending at or after it, and
    // `step_start` is that step's start: 60 in [50, 75] gives 50; 120 in [100, 125] gives 100; 180 in [175, 200]
    // gives 175; 240 in [225, 250] gives 225. Spacecraft 1 restarts at its maneuver at 100 s, so local time is
    // t - 100: 120 is local 20, in [0, 25], gives 0; 180 is local 80, in [75, 100], gives 75.
    let kick = impulse(secs(100.0), [0.0, 1.0, 0.0], Axes::Rtn);
    let events = vec![Event::Maneuver(SpacecraftId(1), kick)];
    let p = plan_with(&three()[..2], secs(300.0), events, Method::Rk4 { step: 25.0 });
    let f = forces(2, MU);
    let mut run = Run::new(p, &f, &[], &[]).expect("valid plan");
    let step_start = |run: &Run, i: usize| run.checkpoint().spacecraft[i].step_start;
    let bits = |x: f64| x.to_bits();
    assert_eq!(bits(step_start(&run, 0).t), bits(0.0));
    let mut seen = vec![];
    for _ in 0..5 {
        assert!(run.next_sample().expect("propagates").is_some());
        let epoch = run.checkpoint().spacecraft[1].segment.epoch;
        seen.push((step_start(&run, 0), step_start(&run, 1).t, epoch));
    }
    assert_eq!((bits(seen[0].0.t), bits(seen[0].1)), (bits(0.0), bits(0.0)), "after sample 0");
    let own: Vec<_> = seen[1..].iter().map(|s| (bits(s.0.t), bits(s.0.h))).collect();
    let want = [(50.0, 25.0), (100.0, 25.0), (175.0, 25.0), (225.0, 25.0)];
    assert_eq!(own, want.map(|(t, h)| (bits(t), bits(h))));
    assert_eq!((bits(seen[2].1), bits(seen[3].1)), (bits(0.0), bits(75.0)));
    assert_eq!(seen[2].2, start() + secs(100.0), "the new segment starts at the maneuver");
}

#[test]
fn detectors_that_are_not_one_list_per_spacecraft_are_an_invalid_plan() {
    let (p, f) = (plan(&three(), secs(120.0), vec![]), forces(3, MU));
    let cp = Run::new(p.clone(), &f, &[], &[]).expect("valid plan").checkpoint();
    for n in [1, 2, 4] {
        let dets: Dets = (0..n).map(|_| vec![]).collect();
        let (new, resumed) = (
            Run::new(p.clone(), &f, &dets, &[]),
            Run::resume(p.clone(), &f, &dets, &[], cp.clone()),
        );
        assert_eq!(
            [new.err(), resumed.err()],
            [Some(RunError::InvalidPlan), Some(RunError::InvalidPlan)]
        );
    }
    assert!(Run::new(p, &f, &(0..3).map(|_| vec![]).collect::<Dets>(), &[]).is_ok());
}

const EVENTS: &str = include_str!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../apsis-core/tests/data/eclipse_events.csv"
));

/// Exit (`true`, rising) or entry (`false`) and time, s after the epoch, of `shadow` for `case`, apparent Sun.
fn fixture(case: &str, shadow: &str) -> Vec<(bool, f64)> {
    let key = format!("{case},apparent,{shadow},");
    let rows = EVENTS.lines().filter_map(|l| l.strip_prefix(&key)?.split_once(','));
    rows.map(|(edge, t)| (edge == "exit", t.parse().expect("number"))).collect()
}

#[test]
#[ignore = "dataset: de440s"]
fn leo_and_geo_eclipses_in_one_run_match_gfoclt_and_leave_the_samples_unchanged() {
    let var =
        |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate");
    let [spk, gm, pck] = ["DE440S", "GM_DE440", "PCK00011"].map(var);
    let loaded = Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), Path::new(&pck));
    let e = Arc::new(loaded.expect("kernels load"));
    let (epoch, frame) =
        (Epoch::from_et_seconds(795_700_800.0), FrameId { centre: 399, orientation: 1 });
    let at = |y: [f64; 6]| {
        let v = |r: std::ops::Range<usize>| Vector3::from_column_slice(&y[r]);
        State { epoch, frame, position: v(0..3), velocity: v(3..6) }
    };
    let p = plan(&[at(LEO), at(GEO)], 24 * Unit::Hour, vec![]);
    let shadows = || [Shadow::Umbra, Shadow::Penumbra].into_iter().zip(0..);
    let eclipse = |s| Box::new(Eclipse::new(e.clone(), 399, s).expect("radius known"));
    let dets: Dets = (0..2)
        .map(|_| shadows().map(|(s, id)| Detector { id, function: eclipse(s) }).collect())
        .collect();
    let mu = e.gm(399).expect("GM");
    let (with, without) = (drive(p.clone(), mu, &dets, None), drive(p, mu, &[], None));
    assert_eq!(samples(&with), samples(&without));
    for (sc, case) in ["leo", "geo"].into_iter().enumerate() {
        for ((_, id), shadow) in shadows().zip(["umbra", "penumbra"]) {
            let mine = |e: &&StateEvent| (e.spacecraft.0 as usize, e.detector) == (sc, id);
            let got: Vec<_> = all_events(&with).into_iter().filter(mine).collect();
            let want = fixture(case, shadow);
            assert_eq!(got.len(), want.len(), "{case} {shadow}");
            for (g, (rising, time)) in got.iter().zip(&want) {
                // The event epoch is up to 1 ns below the root, far inside the tolerance.
                let found = (g.state.epoch - epoch).to_seconds();
                assert_eq!(g.rising, *rising, "{case} {shadow} at {time}");
                assert!(
                    (found - time).abs() < ECLIPSE_TOL,
                    "{case} {shadow}: {found}, gfoclt {time}"
                );
            }
        }
    }
}
