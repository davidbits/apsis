//! Changes to a branch (ADR 0035) equal the run with the change written in, bit for bit: three spacecraft with
//! burns, drag on the first and a pair, forked at 30 min.

use apsis_core::atmosphere::{Drag, DragArea, Exponential};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver as Maneuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{
    ephemeris::Ephemeris, frame::FrameId, sight::LineOfSight, state::CartesianState as State,
};
use apsis_sim::branch::Branch;
use apsis_sim::run::{PairDetector, Plan, Run, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Vector3, Vector6};
use std::{env, path::Path, sync::Arc, sync::LazyLock};

const MU: f64 = 3.986004418e14;
const FORK: usize = 3;
const MIN: Unit = Unit::Minute;

type Call = (Option<WorldState>, Vec<StateEvent>);
type Env = (Vec<Vec<Box<dyn ForceModel>>>, Vec<PairDetector>);

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn orbit(r: f64, k: f64, deg: f64) -> State {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: start(), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn config(drag: Option<DragArea>) -> SpacecraftConfig {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    SpacecraftConfig { name: "s".into(), dry_mass: 1.0, drag, radiation: None, integrator }
}

fn maneuver(id: u32, epoch: Epoch) -> Event {
    let delta_v = [1.0, 5.0, -4.0].into();
    Event::Maneuver(SpacecraftId(id), Maneuver { epoch, delta_v, axes: Axes::Rtn })
}

fn burn(id: u32, start: Epoch, minutes: i64, force: [f64; 3]) -> Event {
    let thrust = Thrust { force: force.into(), isp: 300.0, axes: Axes::Rtn };
    Event::Burn(SpacecraftId(id), FiniteBurn { start, duration: minutes * MIN, thrust })
}

fn heavy(coefficient: f64) -> SpacecraftConfig {
    SpacecraftConfig { dry_mass: 2.0, ..config(Some(DragArea { coefficient, area: 10.0 })) }
}

fn events() -> [Event; 3] {
    let off = start() + 97 * MIN + 20_500 * Unit::Millisecond;
    [maneuver(0, off), maneuver(2, off), burn(2, start() + 130 * MIN, 20, [0.05, 0.0, 0.0])]
}

fn plan(add: &[Event], remove: &[Event]) -> Plan {
    let kept = events().into_iter().filter(|e| !remove.contains(e));
    let orbits = [orbit(6.878e6, 1.005, 51.6), orbit(26.56e6, 1.0, 55.0), orbit(7e6, 1.3, 63.4)];
    let spacecraft = orbits.map(|orbit| SpacecraftState { orbit, propellant_mass: 1.0 });
    let drag = Some(DragArea { coefficient: 2.2, area: 10.0 });
    let configs = vec![config(drag), config(None), config(None)];
    let world =
        World::new(configs.into(), WorldState { spacecraft: spacecraft.into() }).expect("lengths");
    let schedule = Schedule::new(kept.chain(add.iter().copied()).collect());
    Plan { world, end: start() + 6 * Unit::Hour, output: 10 * MIN, schedule }
}

fn env() -> &'static Env {
    static ENV: LazyLock<Env> = LazyLock::new(load);
    &ENV
}

fn load() -> Env {
    let var = |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: use the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels = [Path::new(&spk), Path::new(&bpc)];
    let e = Ephemeris::load(&kernels, Path::new(&gm), Path::new(&pck)).expect("kernels load");
    let e = Arc::new(e);
    let point = || Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>;
    let drag = Box::new(Drag::new(Arc::new(Exponential), e.clone())) as _;
    let function = LineOfSight::new(e, 399, 100_000.0).expect("radii known");
    let pair = PairDetector { id: 0, pair: [SpacecraftId(0), SpacecraftId(1)], function };
    (vec![vec![point(), drag], vec![point()], vec![point()]], vec![pair])
}

fn live(samples: usize) -> Run<'static> {
    let (f, p) = env();
    let mut run = Run::new(plan(&[], &[]), f, &[], p).expect("valid plan");
    (0..samples).for_each(|_| _ = run.next_sample().expect("propagates"));
    run
}

fn fork() -> Branch<'static> {
    live(FORK + 1).fork().expect("after a sample")
}

fn drain(mut run: Run<'_>) -> (Vec<Call>, WorldState) {
    let mut calls = vec![];
    while calls.last().is_none_or(|c: &Call| c.0.is_some()) {
        let sample = run.next_sample().expect("propagates").cloned();
        calls.push((sample, run.events().to_vec()));
    }
    (calls, run.finish().expect("propagates").state().clone())
}

fn rest(b: Branch<'_>) -> (Vec<Call>, WorldState) {
    drain(b.start().expect("valid branch"))
}

/// The rest of `b` against the uninterrupted run of `plan` from its call `skip` on.
fn assert_same(b: Branch<'_>, plan: Plan, skip: usize) {
    let (f, p) = env();
    let (calls, end) = drain(Run::new(plan, f, &[], p).expect("valid plan"));
    assert_eq!(rest(b), (calls[skip..].to_vec(), end));
}

fn only(calls: &[Call], i: usize) -> Vec<Option<SpacecraftState>> {
    calls.iter().map(|c| c.0.as_ref().map(|w| w.spacecraft[i])).collect()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_scheduled_maneuver_equals_the_plan_written_with_it() {
    let cases = [
        (0, start() + 50 * MIN),
        (1, start() + 63 * MIN + 7250 * Unit::Millisecond),
        (1, start() + 30 * MIN + 1 * Unit::Second),
        (1, start() + 141 * MIN),
    ];
    for (id, at) in cases {
        let (mut b, m) = (fork(), maneuver(id, at));
        b.schedule(m).expect("inside the span");
        assert_same(b, plan(&[m], &[]), FORK + 1);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_scheduled_burn_and_a_cancelled_maneuver_or_burn_equal_the_plan_written_so() {
    let new = burn(0, start() + 200 * MIN, 15, [0.0, 0.1, 0.0]);
    let cases: [(&[Event], &[Event]); 3] =
        [(&[new], &[]), (&[], &events()[..1]), (&[], &events()[2..])];
    for (add, cancel) in cases {
        let mut b = fork();
        add.iter().try_for_each(|m| b.schedule(*m)).expect("inside the span");
        cancel.iter().try_for_each(|m| b.cancel(m)).expect("scheduled");
        assert_same(b, plan(add, cancel), FORK + 1);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_new_end_or_output_equals_the_plan_written_so() {
    let (end, output) = (start() + 6 * Unit::Hour, 10 * MIN);
    let cases = [
        (start() + 4 * Unit::Hour, output, FORK + 1),
        (start() + 8 * Unit::Hour, output, FORK + 1),
        (end, 5 * MIN, 7),
        (end, 15 * MIN, 3),
    ];
    for (end, output, skip) in cases {
        let mut b = fork();
        b.set_end(end).expect("after the events");
        b.set_output(output).expect("t0 on the grid");
        assert_same(b, Plan { end, output, ..plan(&[], &[]) }, skip);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_configured_or_displaced_spacecraft_equals_a_run_from_t0_and_the_others_are_unchanged() {
    let by = Vector6::new(100.0, -50.0, 20.0, 0.1, -0.05, 0.02);
    let (unchanged, _) = rest(fork());
    let cases = [(0, Some((heavy(3.0), 0.5)), None), (1, None, Some(by))];
    for (i, configured, displaced) in cases {
        let (mut b, id) = (fork(), SpacecraftId(u32::try_from(i).expect("small")));
        let world = live(FORK + 1).world().clone();
        let (mut configs, mut state) = (world.config().to_vec(), world.state().clone());
        if let Some((c, propellant)) = configured {
            b.configure(id, c.clone(), propellant).expect("no area added or dropped");
            (configs[i], state.spacecraft[i].propellant_mass) = (c, propellant);
        }
        if let Some(by) = displaced {
            b.displace(id, &by).expect("not burning at t0");
            state.spacecraft[i].orbit.position += by.fixed_rows::<3>(0);
            state.spacecraft[i].orbit.velocity += by.fixed_rows::<3>(3);
        }
        let (calls, end) = rest(b);
        let world = World::new(configs.into(), state).expect("lengths");
        let run =
            Run::new(Plan { world, ..plan(&[], &[]) }, &env().0, &[], &[]).expect("valid plan");
        let (new, new_end) = drain(run);
        assert_eq!(only(&calls, i), only(&new[1..], i), "samples of {i}");
        assert_eq!(end.spacecraft[i], new_end.spacecraft[i], "final state of {i}");
        assert_ne!(only(&calls, i), only(&unchanged, i), "{i} changed");
        for j in (0..3).filter(|&j| j != i) {
            assert_eq!(only(&calls, j), only(&unchanged, j), "{j} unchanged by {i}");
        }
    }
}
