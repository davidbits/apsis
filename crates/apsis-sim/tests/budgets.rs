//! Mission constraints on subsystem levels (ADR 0054, task T8; "Amendment: the tally", items 2, 3, 8) against
//! closed forms. Every test is dataset-gated: an [`Environment`] needs a [`Sunlight`], so an ephemeris, whatever
//! the craft's parts. g = min(q - min, max - q). A least is found to 1e-3 s (ADR 0054), so at a kink its value is
//! off by at most the slope times 1e-3 s. Times are s past `T0`; the Turin orbit is lit until 2450 s.

use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::subsystem::{
    Array, Battery, Environment, Mode, Quantity, Rule, Storage, SubsystemState, Subsystems,
    Sunlight, Thermal,
};
use apsis_core::{kepler, propagator::Integrator, propagator::Method, state::CartesianState};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation};
use apsis_sim::run::{Plan, Run, RunCheckpoint};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::subsystem::Change;
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::{env, path::Path, sync::Arc};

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
    });
    let spacecraft = crafts.iter().map(|&(orbit, ref s)| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: s.as_ref().map(|s| s.1),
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

/// The violations and the first constraint's least of `craft`'s run to `end` under `cs`.
fn watch(
    e: &Arc<Ephemeris>,
    craft: Craft,
    end: f64,
    events: Vec<Event>,
    cs: &[Constraint],
) -> (Vec<Violation>, Option<(f64, Epoch)>) {
    let (f, env) = (forces(e, 1), [environment(e, &[turin()])]);
    let stations = craft.1.as_ref().is_some_and(|c| c.0.storage.is_some());
    let dark = [environment(e, &[])];
    let env = if stations { &env } else { &dark };
    let p = plan(&[craft], end, events);
    let mut run = Run::with_subsystems(p, &f, &[], &[], env, None).expect("valid plan");
    run.constrain(cs).expect("the craft has the part");
    let all = calls(run);
    let least = all.last().expect("calls").3[0];
    (all.into_iter().flat_map(|c| c.2).collect(), least)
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
    let array = Some(Array { area: 0.3, efficiency: 1.0 });
    let battery = Some(Battery { capacity, charge: 1.0, discharge });
    let modes = vec![mode(load, 0.0, Some(Vector3::z())), mode(0.0, 0.0, None)];
    let z = SubsystemState { energy: Some(4e5), ..NONE };
    craft(Subsystems { array, battery, modes, rules, ..EMPTY }, z)
}

/// When [`powered`]'s mode 1, entered at `from` s, has gained `need` J: the mean of P over [from, t] by Simpson,
/// P = `Array::power` of the Sun less the Kepler position. The Sun is geometric, the run's one light time (499 s)
/// old: at most 500 m/s x 499 s = 2.5e5 m in 1.5e11, 3.4e-6 of P, so 2.6e-3 s over the longest charge, 756 s.
fn charged(e: &Ephemeris, from: f64, need: f64) -> f64 {
    let mu = e.gm(399).expect("GM");
    let power = |t: f64| {
        let sun = e.state(10, EARTH, after(t)).expect("Sun").position;
        let s = sun - kepler::propagate(&orbit(T0), mu, t).position;
        Array { area: 0.3, efficiency: 1.0 }.power(&s.normalize(), &s, 1.0)
    };
    (0..4).fold(from, |t, _| {
        let mean = (power(from) + 4.0 * power(f64::midpoint(from, t)) + power(t)) / 6.0;
        from + need / mean
    })
}

/// s, from the error of [`charged`].
const CHARGE: f64 = 5e-3;

#[test]
#[ignore = "dataset: de440s"]
fn energy_follows_battery() {
    // 100 W, eta_d 0.8: E = 4e5 - 125 t leaves min = 300 001 J at 99 999 / 125 = 799.992 s (1e-6 s, ADR 0054). A
    // Command at 1000 s (E = 275 000 J) to the charging mode: worst 275 000 - 300 001 = -25 001 J there, and the end
    // when 25 001 J are back. Worst within 397 W x 1e-3 s = 0.4 J.
    let e = ephemeris(&["DE440S"]);
    let command = Event::Command(ID, after(1000.0), 1);
    let cs = [band(0, Quantity::Energy, 300_001.0, INF)];
    let (got, least) = watch(&e, powered(1e6, 0.8, 100.0, vec![]), 1400.0, vec![command], &cs);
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
    let (got, _) = watch(&ephemeris(&["DE440S"]), node, 900.0, vec![], &cs);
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
    let row = PASSES.lines().find_map(|l| l.strip_prefix("399901.0,0.0,")).expect("a pass");
    let p: f64 = row.split(',').next().expect("start").parse().expect("number");
    let storage = Some(Storage { capacity: 8e9, rate: 1e7, power: 30.0, stations: vec![turin()] });
    let z = SubsystemState { data: Some(0.0), ..NONE };
    let modes = vec![mode(0.0, 2e5, None)];
    let store = craft(Subsystems { storage, modes, ..EMPTY }, z);
    let cs = [band(0, Quantity::Data, 0.0, 8e7)];
    let (got, _) = watch(&ephemeris(&["DE440S", "EARTH_BPC"]), store, 900.0, vec![], &cs);
    assert_eq!(got.len(), 1, "{got:?}");
    near(got[0].start, Some(400.0), 1e-6);
    near(got[0].end, Some(p + (2e5 * p - 8e7) / 9.8e6), 2e-6);
    worst(&got[0], 8e7 - 2e5 * p, 1e4, p);
}
