//! Mission constraints on subsystem levels (ADR 0054, task T8; "Amendment: the tally", items 2, 3, 8) against
//! closed forms. Every test is dataset-gated: an [`Environment`] needs a [`Sunlight`], so an ephemeris, whatever
//! the craft's parts. g = min(q - min, max - q). A least is found to 1e-3 s (ADR 0054), so at a kink its value is
//! off by at most the slope times 1e-3 s. Times are s past `T0`; the Turin orbit is lit until 2450 s.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Quantity, Rule, Storage, SubsystemState,
    Subsystems, Sunlight, Thermal,
};
use apsis_core::{kepler, propagator::Integrator, propagator::Method, state::CartesianState};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation};
use apsis_sim::run::{Plan, Run, RunCheckpoint, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::subsystem::Change;
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::{env, path::Path, slice, sync::Arc};

const EARTH: FrameId = FrameId::EARTH_J2000;
/// The Turin craft of `passes.rs`: r, m, and v, m/s.
const R: Vector3<f64> = Vector3::new(5896957.499957076, 3404609.9999999995, 0.0);
const V: Vector3<f64> = Vector3::new(-2388.063276978523, 4136.246927416231, 6025.971999802136);
const T0: f64 = 802_048_000.0;
const ID: SpacecraftId = SpacecraftId(0);
const INF: f64 = f64::INFINITY;
const PASSES: &str = include_str!("../../apsis-core/tests/data/access_passes.csv");
const NONE: SubsystemState =
    SubsystemState { mode: 0, energy: None, data: None, temperature: None };
const EMPTY: Subsystems = Subsystems {
    array: None,
    battery: None,
    storage: None,
    thermal: None,
    modes: Vec::new(),
    rules: Vec::new(),
};

type Craft = (CartesianState, Option<(Subsystems, SubsystemState)>);

fn ephemeris(kernels: &[&str]) -> Arc<Ephemeris> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let spk: Vec<_> = kernels.iter().map(|k| var(k)).collect();
    let paths: Vec<_> = spk.iter().map(Path::new).collect();
    let loaded = Ephemeris::load(&paths, Path::new(&var("GM_DE440")), Path::new(&var("PCK00011")));
    Arc::new(loaded.expect("kernels load"))
}

fn after(t: f64) -> Epoch {
    Epoch::from_et_seconds(T0) + Duration::from_seconds(t)
}

fn orbit(et: f64) -> CartesianState {
    CartesianState { epoch: Epoch::from_et_seconds(et), frame: EARTH, position: R, velocity: V }
}

fn turin() -> Station {
    let (latitude, longitude) = (45.0_f64.to_radians(), 7.5_f64.to_radians());
    let location = Geodetic { latitude, longitude, height: 300.0 };
    Station { location, mask: vec![(0.0, 0.0)], availability: None }
}

fn environment(e: &Arc<Ephemeris>, stations: &[Station]) -> Environment {
    let stations = stations.iter().map(|s| Access::new(e.clone(), s.clone())).collect();
    Environment { sunlight: Sunlight::new(e.clone(), 399).expect("radii"), stations }
}

fn forces(e: &Ephemeris, n: usize) -> Vec<Vec<Box<dyn ForceModel>>> {
    let mu = e.gm(399).expect("GM");
    (0..n).map(|_| vec![Box::new(PointMass { mu }) as Box<dyn ForceModel>]).collect()
}

fn plan(crafts: &[Craft], end: f64, events: Vec<Event>) -> Plan {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 };
    let config = crafts.iter().map(|(_, s)| SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: s.as_ref().map(|s| s.0.clone()),
        control: None,
        vehicle: None,
    });
    let spacecraft = crafts.iter().map(|&(orbit, ref s)| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: s.as_ref().map(|s| s.1),
        control: None,
        phase: Phase::Free,
    });
    let state = WorldState { spacecraft: spacecraft.collect() };
    let world = World::new(config.collect(), state).expect("parts match their states");
    let end = crafts[0].0.epoch + Duration::from_seconds(end);
    Plan { world, end, output: Duration::from_seconds(60.0), schedule: Schedule::new(events) }
}

/// The level of `q` in [min, max] on spacecraft `id`.
fn band(id: u32, q: Quantity, min: f64, max: f64) -> Constraint {
    Constraint { spacecraft: SpacecraftId(id), limit: Limit::Band(Level::Subsystem(q), min, max) }
}

type Least = Vec<Option<(f64, Epoch)>>;
/// What one `next_sample` call delivered, and the checkpoint after it, which holds the tallies.
type Call = (Option<WorldState>, Vec<Change>, Vec<Violation>, Least, RunCheckpoint);

fn calls(mut run: Run) -> Vec<Call> {
    let mut out: Vec<Call> = vec![];
    while out.last().is_none_or(|c| c.0.is_some()) {
        let sample = run.next_sample().expect("propagates").cloned();
        let (changes, violations) = (run.changes().to_vec(), run.violations().to_vec());
        out.push((sample, changes, violations, run.least(), run.checkpoint()));
    }
    out
}

/// A mode that thrusts and transmits.
fn mode(load: f64, data: f64, pointing: Option<Vector3<f64>>) -> Mode {
    Mode { name: "m".into(), load, data, pointing, thrust: true, transmit: true }
}

fn craft(subsystems: Subsystems, z: SubsystemState) -> Craft {
    (orbit(T0), Some((subsystems, z)))
}

/// The violations and the first constraint's least of the one-craft plan `p` under `cs`.
fn watch(e: &Arc<Ephemeris>, p: Plan, cs: &[Constraint]) -> (Vec<Violation>, Option<(f64, Epoch)>) {
    let store = p.world.config()[0].subsystems.as_ref().and_then(|s| s.storage.as_ref());
    let env = [environment(e, store.map_or(&[], |s| &s.stations))];
    let f = forces(e, 1);
    let mut run = Run::with_subsystems(p, &f, &[], &[], &env, None).expect("valid plan");
    run.constrain(cs).expect("the craft has the part");
    let all = calls(run);
    let least = all.last().expect("calls").3[0];
    (all.into_iter().flat_map(|c| c.2).collect(), least)
}

/// `p` with its first craft's orbit on RK4 steps of `step` s.
fn rk4(mut p: Plan, step: f64) -> Plan {
    let mut config = p.world.config().to_vec();
    config[0].integrator.method = Method::Rk4 { step };
    p.world = World::new(config.into(), p.world.state().clone()).expect("the same parts");
    p
}

/// An empty store of 8e9 bit that downlinks 1e7 bit/s to Turin, its modes producing `data` bit/s.
fn stored(data: &[f64]) -> Craft {
    let storage = Some(Storage { capacity: 8e9, rate: 1e7, power: 30.0, stations: vec![turin()] });
    let modes = data.iter().map(|&d| mode(0.0, d, None)).collect();
    let z = SubsystemState { data: Some(0.0), ..NONE };
    craft(Subsystems { storage, modes, ..EMPTY }, z)
}

/// The ends of Turin's first pass in `access_passes.csv` (CSPICE gfposc), s; trusted to 1e-6 s (ADR 0026).
fn pass() -> (f64, f64) {
    let row = PASSES.lines().find_map(|l| l.strip_prefix("399901.0,0.0,")).expect("a pass");
    let (p, q) = row.split_once(',').expect("two ends");
    (p.parse().expect("start"), q.parse().expect("end"))
}

fn near(got: Option<Epoch>, want: Option<f64>, tol: f64) {
    match (got, want) {
        (Some(g), Some(w)) => {
            let off = (g - after(w)).to_seconds();
            assert!(off.abs() <= tol, "{off} s off {w}");
        }
        _ => assert!(got.is_none() && want.is_none(), "{got:?} against {want:?}"),
    }
}

/// `v.worst` within `tol` of `worst`, reached within 1e-3 s of `at`.
fn worst(v: &Violation, worst: f64, tol: f64, at: f64) {
    assert!((v.worst - worst).abs() <= tol, "{v:?} against {worst}");
    near(Some(v.at), Some(at), 1e-3);
}

/// An array of 0.3 m^2 (eta 1) and a battery of `capacity` J with `discharge` efficiency (charge 1) holding
/// 4e5 J. Mode 0 draws `load` W with the array along the orbit normal N, which faces away from this Sun
/// (N . s = -0.22), so it gives exactly nothing; mode 1 draws nothing and faces the Sun.
fn powered(capacity: f64, discharge: f64, load: f64, rules: Vec<Rule>) -> Craft {
    let array = Some(Array { normal_body: None, area: 0.3, efficiency: 1.0 });
    let battery = Some(Battery { capacity, charge: 1.0, discharge });
    let modes = vec![mode(load, 0.0, Some(Vector3::z())), mode(0.0, 0.0, None)];
    let z = SubsystemState { energy: Some(4e5), ..NONE };
    craft(Subsystems { array, battery, modes, rules, ..EMPTY }, z)
}

/// When [`powered`]'s mode 1, entered at `from` s, has gained `need` J: the mean of P over [from, t] by Simpson,
/// P = `Array::power` of the Sun less the Kepler position. The run's Sun is as far from the Earth's centre but its
/// direction is one light time (499 s) old, 1.1e-4 rad at most: |s| differs by 6878 km x 1.1e-4 = 760 m in
/// 1.47e11, 1.1e-8 of P, 8e-6 s over the longest charge, 756 s. One Simpson panel over P's orbital variation
/// (9.4e-5 at n = 1.1e-3 rad/s) errs by 756^5 x 9.4e-5 n^4 / 2880 = 1.3e-5 s: [`CHARGE`] bounds their sum.
fn charged(e: &Ephemeris, from: f64, need: f64) -> f64 {
    let mu = e.gm(399).expect("GM");
    let power = |t: f64| {
        let sun = e.state(10, EARTH, after(t)).expect("Sun").position;
        let s = sun - kepler::propagate(&orbit(T0), mu, t).position;
        Array { normal_body: None, area: 0.3, efficiency: 1.0 }.power(&s.normalize(), &s, 1.0)
    };
    (0..4).fold(from, |t, _| {
        let mean = (power(from) + 4.0 * power(f64::midpoint(from, t)) + power(t)) / 6.0;
        from + need / mean
    })
}

/// s, from the error of [`charged`].
const CHARGE: f64 = 3e-5;

#[test]
#[ignore = "dataset: de440s"]
fn energy_follows_battery() {
    // 100 W, eta_d 0.8: E = 4e5 - 125 t leaves min = 300 001 J at 99 999 / 125 = 799.992 s (1e-6 s, ADR 0054). A
    // Command at 1000 s (E = 275 000 J) to the charging mode: worst 275 000 - 300 001 = -25 001 J there, and the end
    // when 25 001 J are back. Worst within 397 W x 1e-3 s = 0.4 J.
    let e = ephemeris(&["DE440S"]);
    let command = Event::Command(ID, after(1000.0), 1);
    let cs = [band(0, Quantity::Energy, 300_001.0, INF)];
    let (got, least) =
        watch(&e, plan(&[powered(1e6, 0.8, 100.0, vec![])], 1400.0, vec![command]), &cs);
    assert_eq!(got.len(), 1, "{got:?}");
    near(got[0].start, Some(799.992), 1e-6);
    near(got[0].end, Some(charged(&e, 1000.0, 25_001.0)), CHARGE);
    worst(&got[0], -25_001.0, 0.4, 1000.0);
    assert_eq!(least, Some((got[0].worst, got[0].at)));
}

#[test]
#[ignore = "dataset: de440s"]
fn temperature_follows_cooling() {
    // A sun area of 1e-30 m^2 absorbs nothing: T' = -K T^4, K = 0.8 sigma 1.5 / 2e4, T(t) = (300^-3 + 3 K t)^(-1/3),
    // below min = 290 K at (290^-3 - 300^-3) / (3 K) = 388.5 s. RK4 at 60 s substeps from 300 K (bus.rs's leading
    // error T0 a^4 (1 - u^-3) u^(-4/3) / 216, a = K T0^3 60, u = 1 + 3 K T0^3 t) is 4e-10 K there, at 0.024 K/s
    // 1.7e-8 s: bound 1e-6 s, under the Decision's 1e-3 s. Open at the end, 900 s: worst T(900) - 290, within
    // 0.024 K/s x 1e-3 s = 3e-5 K.
    let thermal = Some(Thermal {
        capacity: 2e4,
        absorptance: 0.3,
        emissivity: 0.8,
        sun_area: 1e-30,
        area: 1.5,
    });
    let z = SubsystemState { temperature: Some(300.0), ..NONE };
    let node = craft(Subsystems { thermal, modes: vec![mode(0.0, 0.0, None)], ..EMPTY }, z);
    let cs = [band(0, Quantity::Temperature, 290.0, INF)];
    let (got, _) = watch(&ephemeris(&["DE440S"]), plan(&[node], 900.0, vec![]), &cs);
    let k = 0.8 * 5.670374419e-8 * 1.5 / 2e4;
    assert_eq!(got.len(), 1, "{got:?}");
    near(got[0].start, Some((290f64.powi(-3) - 300f64.powi(-3)) / (3.0 * k)), 1e-6);
    near(got[0].end, None, 0.0);
    worst(&got[0], (300f64.powi(-3) + 2700.0 * k).powf(-1.0 / 3.0) - 290.0, 3e-5, 900.0);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn data_filling_through_max_is_violated_until_a_pass_drains_it() {
    // D = 2e5 t bit passes max = 8e7 at 400 s. In Turin's first pass of `access_passes.csv` (CSPICE gfposc), from p,
    // D' = 2e5 - 1e7 bit/s: back at max (2e5 p - 8e7) / 9.8e6 s after p. The edge is trusted to 1e-6 s (ADR 0026),
    // which moves the end by 1.02e-6 s: bound 2e-6 s. Worst 8e7 - 2e5 p at p, within 9.8e6 bit/s x 1e-3 s = 1e4 bit.
    let (p, _) = pass();
    let cs = [band(0, Quantity::Data, 0.0, 8e7)];
    let (got, _) =
        watch(&ephemeris(&["DE440S", "EARTH_BPC"]), plan(&[stored(&[2e5])], 900.0, vec![]), &cs);
    assert_eq!(got.len(), 1, "{got:?}");
    near(got[0].start, Some(400.0), 1e-6);
    near(got[0].end, Some(p + (2e5 * p - 8e7) / 9.8e6), 2e-6);
    worst(&got[0], 8e7 - 2e5 * p, 1e4, p);
}

#[test]
#[ignore = "dataset: de440s"]
fn a_full_battery_on_max_is_met_and_one_over_max_is_not() {
    // 500 W from 4e5 J, kC = 5e5 J: below min = 300 001 J from 99 999 / 500 = 199.998 s until the Command at 400 s
    // (E = 2e5, worst -100 001 J) has brought it back. It then fills to kC and is held there: with max = kC, g = 0,
    // which is met; with max = 499 000 J it is violated from the 299 000 J epoch to the end, worst -1000 J, dated
    // when E first reaches kC, 300 000 J after 400 s.
    let e = ephemeris(&["DE440S"]);
    for max in [5e5, 499_000.0] {
        let command = Event::Command(ID, after(400.0), 1);
        let cs = [band(0, Quantity::Energy, 300_001.0, max)];
        let (got, least) =
            watch(&e, plan(&[powered(5e5, 1.0, 500.0, vec![])], 1800.0, vec![command]), &cs);
        assert_eq!(got.len(), if max < 5e5 { 2 } else { 1 }, "max {max}: {got:?}");
        near(got[0].start, Some(199.998), 1e-6);
        near(got[0].end, Some(charged(&e, 400.0, 100_001.0)), CHARGE);
        worst(&got[0], -100_001.0, 0.5, 400.0);
        assert_eq!(least, Some((got[0].worst, got[0].at)));
        if let Some(over) = got.get(1) {
            near(over.start, Some(charged(&e, 400.0, 299_000.0)), CHARGE);
            near(over.end, None, 0.0);
            assert!((over.worst + 1000.0).abs() < 1e-6, "{over:?}");
            near(Some(over.at), Some(charged(&e, 400.0, 300_000.0)), CHARGE);
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_worst_held_flat_is_dated_when_it_is_first_reached() {
    // Ties keep the first (item 3). From 4e5 J, E = 4e5 - load t is empty and held from 4e5 / load: 400 s at 1000 W,
    // 363.636 s at 1100 W; min = 1e5, violated from 3e5 / load, worst -1e5 J. With no load, a Command at 100 s charges
    // (E under 6.1e5 J) until Battery(0.25) at 605 s cuts it to kC = 2.5e5 J, held: min = 2e5, never violated, least
    // 5e4 J from 605 s. Epochs to 1e-3 s (ADR 0054); the values are bounds and constants, to 1e-6 J.
    let e = ephemeris(&["DE440S"]);
    let cut = vec![
        Event::Command(ID, after(100.0), 1),
        Event::Failure(ID, after(605.0), Failure::Battery(0.25)),
    ];
    let rows = [
        (1000.0, 1e5, vec![], -1e5, 400.0),
        (1100.0, 1e5, vec![], -1e5, 4e5 / 1100.0),
        (0.0, 2e5, cut, 5e4, 605.0),
    ];
    for (load, min, events, low, at) in rows {
        let cs = [band(0, Quantity::Energy, min, INF)];
        let (got, least) = watch(&e, plan(&[powered(1e6, 1.0, load, vec![])], 900.0, events), &cs);
        assert_eq!(got.len(), usize::from(low < 0.0), "{load} W: {got:?}");
        let (value, epoch) = least.expect("pieces");
        assert!((value - low).abs() < 1e-6, "{load} W: least {value}");
        near(Some(epoch), Some(at), 1e-3);
        if let Some(v) = got.first() {
            near(v.start, Some((4e5 - min) / load), 1e-6);
            near(v.end, None, 0.0);
            worst(v, low, 1e-6, at);
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_battery_failure_that_jumps_the_energy_across_a_bound_does_so_at_its_epoch() {
    // 100 W from 4e5 J of 1e6: E = 4e5 - 100 t. Battery(0.25) at 600.5 s cuts E from 339 950 to kC = 250 000 J.
    // min = 3e5: the violation starts at the act (chosen), to the ns; 250 000 - 100 (1200 - 600.5) = 190 050 J at the
    // end, worst -109 950 J (0.1 J: 100 W x 1e-3 s). [1e5, 3e5]: over max from the start (no start), ended by the act.
    let e = ephemeris(&["DE440S"]);
    let act = Event::Failure(ID, after(600.5), Failure::Battery(0.25));
    let rows = [
        (3e5, INF, Some(600.5), None, -109_950.0, 1200.0),
        (1e5, 3e5, None, Some(600.5), -1e5, 0.0),
    ];
    for (min, max, start, end, low, at) in rows {
        let cs = [band(0, Quantity::Energy, min, max)];
        let (got, _) = watch(&e, plan(&[powered(1e6, 1.0, 100.0, vec![])], 1200.0, vec![act]), &cs);
        assert_eq!(got.len(), 1, "{got:?}");
        assert_eq!((got[0].start, got[0].end), (start.map(after), end.map(after)));
        worst(&got[0], low, 0.1, at);
    }
}

/// [`powered`] at 500 W under min = 350 001 J, switched to the charging mode at 200 s by `rules` or `events`.
fn switched(e: &Arc<Ephemeris>, rules: Vec<Rule>, events: Vec<Event>) -> Violation {
    let cs = [band(0, Quantity::Energy, 350_001.0, INF)];
    let (got, _) = watch(e, plan(&[powered(1e6, 1.0, 500.0, rules)], 600.0, events), &cs);
    assert_eq!(got.len(), 1, "{got:?}");
    got[0]
}

/// A falling rule into mode 1 at 3e5 J: E = 4e5 - 500 t reaches it at 200 s.
fn low() -> Vec<Rule> {
    let name = "low".into();
    vec![Rule { name, quantity: Quantity::Energy, level: 3e5, rising: false, mode: Some(1) }]
}

#[test]
#[ignore = "dataset: de440s"]
fn a_rule_inside_a_violation_ends_it_on_the_new_slope() {
    // Below 350 001 J from 49 999 / 500 = 99.998 s. The rule at 200 s (E = 3e5, worst -50 001 J) turns the fall into
    // a charge: the end is when 50 001 J are back.
    let e = ephemeris(&["DE440S"]);
    let got = switched(&e, low(), vec![]);
    near(got.start, Some(99.998), 1e-6);
    near(got.end, Some(charged(&e, 200.0, 50_001.0)), CHARGE);
    worst(&got, -50_001.0, 0.5, 200.0);
}

#[test]
#[ignore = "dataset: de440s"]
fn a_rule_gives_the_violations_of_a_command_at_its_epoch() {
    // The rule's epoch is 200 s in closed form: ends within 1e-6 s of the plan with the Command there.
    let e = ephemeris(&["DE440S"]);
    let rule = switched(&e, low(), vec![]);
    let command = switched(&e, vec![], vec![Event::Command(ID, after(200.0), 1)]);
    for (a, b) in [(rule.start, command.start), (rule.end, command.end)] {
        let off = a.zip(b).map(|(a, b)| (a - b).to_seconds().abs());
        assert!(off.is_some_and(|off| off <= 1e-6), "{rule:?} against {command:?}");
    }
    worst(&command, rule.worst, 0.5, 200.0);
}

/// Every part, rules that cycle a nadir-pointing mode and a Sun-pointing one on the energy, and Turin.
fn rich() -> Craft {
    let modes = vec![mode(300.0, 2e5, Some(-Vector3::x())), mode(100.0, 0.0, None)];
    let rule = |level, rising, mode| Rule {
        name: "r".into(),
        quantity: Quantity::Energy,
        level,
        rising,
        mode: Some(mode),
    };
    let subs = Subsystems {
        array: Some(Array { normal_body: None, area: 0.3, efficiency: 1.0 }),
        battery: Some(Battery { capacity: 4e5, charge: 0.95, discharge: 0.95 }),
        storage: Some(Storage { capacity: 8e9, rate: 1e7, power: 30.0, stations: vec![turin()] }),
        thermal: Some(Thermal {
            capacity: 2e4,
            absorptance: 0.3,
            emissivity: 0.8,
            sun_area: 1.5,
            area: 1.5,
        }),
        modes,
        rules: vec![rule(1.5e5, false, 1), rule(1.8e5, true, 0)],
    };
    let z =
        SubsystemState { mode: 0, energy: Some(2e5), data: Some(0.0), temperature: Some(290.0) };
    craft(subs, z)
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn subsystem_constraints_change_no_bit_and_survive_resume_and_fork() {
    // ADR 0054: with constraints the samples, changes and checkpoints but `constraints` are those without. Resumed after every
    // sample and forked there (no `Branch::constrain`, which counts afresh), the later calls, with violations, least
    // and tallies, are those of the unbroken run. Each constraint is violated, so none of this is vacuous.
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[turin()])]);
    let events = vec![
        Event::Command(ID, after(1000.0), 1),
        Event::Failure(ID, after(1500.0), Failure::Battery(0.5)),
    ];
    let p = plan(&[rich()], 3000.0, events);
    let cs = [
        band(0, Quantity::Energy, 1.6e5, INF),
        band(0, Quantity::Data, -INF, 1e7),
        band(0, Quantity::Temperature, -INF, 291.0),
    ];
    let start = |at| Run::with_subsystems(p.clone(), &f, &[], &[], &env, at).expect("valid plan");
    let watched = |at| {
        let mut run = start(at);
        run.constrain(&cs).expect("the craft has the parts");
        run
    };
    let (all, bare) = (calls(watched(None)), calls(start(None)));
    let motion = |c: &[Call]| -> Vec<_> {
        let cp = |c: &Call| RunCheckpoint { constraints: vec![], ..c.4.clone() };
        c.iter().map(|c| (c.0.clone(), c.1.clone(), cp(c))).collect()
    };
    assert_eq!(motion(&all), motion(&bare));
    assert!(all.iter().any(|c| !c.1.is_empty()), "no rule fired");
    for k in 0..cs.len() {
        assert!(all.iter().flat_map(|c| &c.2).any(|v| v.constraint == k), "{k} is met");
    }
    let mut run = watched(None);
    for j in 0..all.len() - 1 {
        run.next_sample().expect("propagates");
        let resumed = calls(watched(Some(run.checkpoint())));
        assert_eq!(resumed, all[j + 1..], "resumed after sample {j}");
        let forked = calls(run.fork().expect("after a sample").start().expect("starts"));
        assert_eq!(forked, all[j + 1..], "forked after sample {j}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn constrain_accepts_a_subsystem_level_only_on_a_craft_with_its_part() {
    // Amendment item 8. Craft 0 has a battery, 1 a thermal node, 2 a store, 3 no subsystems; each refused row alone.
    let e = ephemeris(&["DE440S"]);
    let part =
        |parts: Subsystems, z| craft(Subsystems { modes: vec![mode(0.0, 0.0, None)], ..parts }, z);
    let battery = Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 });
    let storage = Some(Storage { capacity: 1e6, rate: 0.0, power: 0.0, stations: vec![] });
    let thermal = rich().1.expect("subsystems").0.thermal;
    let crafts = [
        part(Subsystems { battery, ..EMPTY }, SubsystemState { energy: Some(0.0), ..NONE }),
        part(Subsystems { thermal, ..EMPTY }, SubsystemState { temperature: Some(1.0), ..NONE }),
        part(Subsystems { storage, ..EMPTY }, SubsystemState { data: Some(0.0), ..NONE }),
        (orbit(T0), None),
    ];
    let (energy, data, temperature) = (Quantity::Energy, Quantity::Data, Quantity::Temperature);
    let refused = [
        ("energy without a battery", band(1, energy, 0.0, 1.0)),
        ("data without a store", band(0, data, 0.0, 1.0)),
        ("temperature without a node", band(0, temperature, 0.0, 1.0)),
        ("no subsystems", band(3, energy, 0.0, 1.0)),
        ("unknown spacecraft", band(4, energy, 0.0, 1.0)),
        ("min equals max", band(0, energy, 1.0, 1.0)),
        ("min over max", band(0, energy, 2.0, 1.0)),
        ("NaN min", band(0, energy, f64::NAN, 1.0)),
        ("both infinite", band(0, energy, -INF, INF)),
    ];
    let accepted =
        [band(0, energy, 0.0, INF), band(1, temperature, -INF, 1.0), band(2, data, 0.0, 1.0)];
    let (f, env) = (forces(&e, 4), [0; 4].map(|_| environment(&e, &[])));
    let p = plan(&crafts, 600.0, vec![]);
    let new = || Run::with_subsystems(p.clone(), &f, &[], &[], &env, None).expect("valid plan");
    assert_eq!(new().constrain(&accepted), Ok(()), "the control");
    for (name, c) in &refused {
        assert_eq!(new().constrain(slice::from_ref(c)), Err(RunError::InvalidPlan), "{name}");
    }
    let mut plain = Run::new(plan(&crafts[3..], 600.0, vec![]), &f[..1], &[], &[]).expect("valid");
    assert_eq!(plain.constrain(&accepted[..1]), Err(RunError::InvalidPlan), "from `Run::new`");
}

#[test]
#[ignore = "dataset: de440s"]
fn a_lost_sun_is_met_and_leaves_the_least_finite() {
    // de440s ends at ET 4 735 368 000 s, 500 s after the start, so the sky, and with it E, is finite up to 500 s and
    // NaN after. RK4 orbit steps of 30 s, each one substep (< 60 s), start at 0, .., 480, 510 s; the output does not
    // move them. An array of 1e-30 m^2 gives nothing: E = 4e5 - 100 t. max = 3e5: violated from the start, worst
    // -1e5 J there. The step from 480 s ends on NaN, which is no cut (`roots`), so the run goes on; the step from
    // 510 s starts on NaN, which is met (item 3): the end is that step start. min = 1e5: no violation, and the least
    // is E - 1e5 between E(500), the last finite E, and E(480), a step's end: [250 000, 252 000] J, to 1e-6 J.
    let e = ephemeris(&["DE440S"]);
    let t0 = 4_735_368_000.0 - 500.0;
    let mut full = powered(4e5, 1.0, 100.0, vec![]);
    full.0 = orbit(t0);
    full.1.as_mut().expect("subsystems").0.array =
        Some(Array { normal_body: None, area: 1e-30, efficiency: 1.0 });
    let p = rk4(plan(&[full], 1000.0, vec![]), 30.0);
    let end = Epoch::from_et_seconds(t0) + Duration::from_seconds(510.0);
    let cs = [band(0, Quantity::Energy, -INF, 3e5)];
    let (got, least) = watch(&e, p.clone(), &cs);
    assert_eq!(got.len(), 1, "{got:?}");
    assert_eq!((got[0].start, got[0].end, got[0].worst), (None, Some(end), -1e5));
    assert_eq!(least.map(|l| l.0), Some(-1e5));
    let cs = [band(0, Quantity::Energy, 1e5, INF)];
    let (got, least) = watch(&e, p, &cs);
    assert_eq!(got, []);
    let (low, high) = (250_000.0 - 1e-6, 252_000.0 + 1e-6);
    assert!(least.is_some_and(|l| (low..=high).contains(&l.0)), "{least:?}");
}

// A level resting on a bound: g = 0 is met, and neither reaching the bound nor leaving it starts or ends anything.
// Every rest here is longer than 60 s: shorter ones may merge (ADR 0054's sampling limit). `off` moves the bound
// that is rested on 1 J or 1 bit off the physical one, where g never touches zero: the control.

/// [`powered`] starting in its charging mode.
fn charging(capacity: f64, load: f64) -> Craft {
    let mut full = powered(capacity, 1.0, load, vec![]);
    full.1.as_mut().expect("subsystems").1.mode = 1;
    full
}

#[test]
#[ignore = "dataset: de440s"]
fn a_drain_after_a_rest_at_capacity_is_violated_from_the_lower_bound() {
    // kC = 420 000 J is full 20 000 J after the start (about 50 s) and rests until the Command at 190 s to 1000 W:
    // E = 420 000 - 1000 (t - 190) leaves X = 389 999 J at 220.001 s. Open at 300 s: E = 310 000, worst -79 999 J.
    // Also with one 300 s orbit step, so fill, rest and drain fall in one step.
    let e = ephemeris(&["DE440S"]);
    for (step, off) in [(None, 0.0), (None, 1.0), (Some(300.0), 0.0), (Some(300.0), 1.0)] {
        let command = Event::Command(ID, after(190.0), 0);
        let p = plan(&[charging(4.2e5, 1000.0)], 300.0, vec![command]);
        let p = match step {
            Some(h) => rk4(p, h),
            None => p,
        };
        let cs = [band(0, Quantity::Energy, 389_999.0, 4.2e5 + off)];
        let (got, least) = watch(&e, p, &cs);
        assert_eq!(got.len(), 1, "{step:?} {off}: {got:?}");
        near(got[0].start, Some(220.001), 1e-6);
        near(got[0].end, None, 0.0);
        worst(&got[0], -79_999.0, 1e-6, 300.0);
        assert_eq!(least, Some((got[0].worst, got[0].at)));
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_fill_after_a_rest_at_empty_is_violated_from_the_upper_bound() {
    // D = 2e5 t passes Y = 2e4 bit at 0.1 s; in the pass [p, q] it loses 9.8e6 bit/s, is back at Y
    // (2e5 p - 2e4) / 9.8e6 s after p, and rests at 0 from about p + 11 s to q. It passes Y again 0.1 s after q,
    // close enough for the step that leaves 0 to hold the crossing; open at 1300 s. Worst 2e4 - 2e5 p at p (1e4 bit:
    // 9.8e6 bit/s x 1e-3 s), then 2e4 - 2e5 (1300 - q) at the end (1 bit: q's 1e-6 s is 0.2 bit).
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let (p, q) = pass();
    for off in [0.0, 1.0] {
        let cs = [band(0, Quantity::Data, -off, 2e4)];
        let (got, least) = watch(&e, plan(&[stored(&[2e5])], 1300.0, vec![]), &cs);
        assert_eq!(got.len(), 2, "{off}: {got:?}");
        near(got[0].start, Some(0.1), 1e-6);
        near(got[0].end, Some(p + (2e5 * p - 2e4) / 9.8e6), 2e-6);
        worst(&got[0], 2e4 - 2e5 * p, 1e4, p);
        near(got[1].start, Some(q + 0.1), 2e-6);
        near(got[1].end, None, 0.0);
        worst(&got[1], 2e4 - 2e5 * (1300.0 - q), 1.0, 1300.0);
        assert_eq!(least, Some((got[0].worst, got[0].at)));
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_battery_kept_full_is_violated_only_while_it_is_not() {
    // min = kC = E = 4e5 J, charging. To 180 s nothing happens: least exactly 0 (`off`), from the start. A Command
    // at 200 s draws 500 W and one at 300 s charges again, from 350 000 J: violated from 200 s + off / 500 until
    // 50 000 J - off are back. Worst off - 50 000 J at 300 s (0.5 J: 500 W x 1e-3 s).
    let e = ephemeris(&["DE440S"]);
    for off in [0.0, 1.0] {
        let cs = [band(0, Quantity::Energy, 4e5 - off, INF)];
        let (got, least) = watch(&e, plan(&[charging(4e5, 500.0)], 180.0, vec![]), &cs);
        assert_eq!((got, least.map(|l| l.0)), (vec![], Some(off)));
        near(least.map(|l| l.1), Some(0.0), 1e-3);
        let events = vec![Event::Command(ID, after(200.0), 0), Event::Command(ID, after(300.0), 1)];
        let (got, least) = watch(&e, plan(&[charging(4e5, 500.0)], 600.0, events), &cs);
        assert_eq!(got.len(), 1, "{off}: {got:?}");
        near(got[0].start, Some(200.0 + off / 500.0), 1e-6);
        near(got[0].end, Some(charged(&e, 300.0, 50_000.0 - off)), CHARGE);
        worst(&got[0], off - 50_000.0, 0.5, 300.0);
        assert_eq!(least, Some((got[0].worst, got[0].at)));
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_store_kept_empty_is_violated_only_while_it_is_not() {
    // max = D = 0. To 180 s nothing is produced: least exactly 0 (`off`), from the start. A Command at 200 s
    // produces 2e5 bit/s: violated from 200 s + off / 2e5. The pass from p drains 2e5 (p - 200) bit at 9.8e6 bit/s,
    // back at off bit (2e5 (p - 200) - off) / 9.8e6 s after p, and D rests at 0. Worst off - 2e5 (p - 200) at p.
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let (p, _) = pass();
    for off in [0.0, 1.0] {
        let cs = [band(0, Quantity::Data, -INF, off)];
        let (got, least) = watch(&e, plan(&[stored(&[0.0, 2e5])], 180.0, vec![]), &cs);
        assert_eq!((got, least.map(|l| l.0)), (vec![], Some(off)));
        near(least.map(|l| l.1), Some(0.0), 1e-3);
        let command = Event::Command(ID, after(200.0), 1);
        let (got, least) = watch(&e, plan(&[stored(&[0.0, 2e5])], 900.0, vec![command]), &cs);
        assert_eq!(got.len(), 1, "{off}: {got:?}");
        near(got[0].start, Some(200.0 + off / 2e5), 1e-6);
        near(got[0].end, Some(p + (2e5 * (p - 200.0) - off) / 9.8e6), 2e-6);
        worst(&got[0], off - 2e5 * (p - 200.0), 1e4, p);
        assert_eq!(least, Some((got[0].worst, got[0].at)));
    }
}
