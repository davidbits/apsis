//! Subsystems in the run (ADR 0050, "Amendment: the integration", items 3 and 5 to 8; "item n" below) against
//! Basilisk, CSPICE `gfposc`, closed forms and the run without them. The pure core is tested by `bus.rs`.

use approx::assert_abs_diff_eq;
use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Storage, SubsystemState, Subsystems, Sunlight,
    Thermal,
};
use apsis_sim::run::{Plan, Run, RunCheckpoint, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::subsystem::Change;
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::{env, path::Path, sync::Arc};

const EARTH: FrameId = FrameId::EARTH_J2000;
// ADR 0018's LEO and the passes' craft (`passes.rs`, `access_reference.py`).
const LEO: [f64; 6] = [6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389];
const TURIN: [f64; 6] = [
    5896957.499957076,
    3404609.9999999995,
    0.0,
    -2388.063276978523,
    4136.246927416231,
    6025.971999802136,
];
const BSK: &str = include_str!("data/subsystems_bsk.csv");
const PASSES: &str = include_str!("../../apsis-core/tests/data/access_passes.csv");

/// One spacecraft: its orbit and, if it has subsystems, their configuration and state.
type Craft = (State, Option<(Subsystems, SubsystemState)>);
/// What `next_sample` gave, and `changes()` after it.
type Call = (Option<WorldState>, Vec<Change>);

fn ephemeris(kernels: &[&str]) -> Arc<Ephemeris> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let spk: Vec<_> = kernels.iter().map(|k| var(k)).collect();
    let paths: Vec<_> = spk.iter().map(Path::new).collect();
    let loaded = Ephemeris::load(&paths, Path::new(&var("GM_DE440")), Path::new(&var("PCK00011")));
    Arc::new(loaded.expect("kernels load"))
}

fn state(et: f64, y: [f64; 6]) -> State {
    let v = |r: std::ops::Range<usize>| Vector3::from_column_slice(&y[r]);
    State { epoch: Epoch::from_et_seconds(et), frame: EARTH, position: v(0..3), velocity: v(3..6) }
}

/// A mask-0 station at Turin, 45 N 7.5 E, 300 m (`access_reference.py`).
fn turin() -> Station {
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    Station { location, mask: vec![(0.0, 0.0)], availability: None }
}

/// The environment of one craft: the Sun seen from the Earth, and one `Access` per station.
fn environment(e: &Arc<Ephemeris>, stations: &[Station]) -> Environment {
    let access = stations.iter().map(|s| Access::new(e.clone(), s.clone())).collect();
    Environment { sunlight: Sunlight::new(e.clone(), 399).expect("radii"), stations: access }
}

/// Point-mass Earth for `n` spacecraft.
fn forces(e: &Ephemeris, n: usize) -> Vec<Vec<Box<dyn ForceModel>>> {
    let mu = e.gm(399).expect("GM");
    (0..n).map(|_| vec![Box::new(PointMass { mu }) as Box<dyn ForceModel>]).collect()
}

/// `crafts` (dry mass 800 kg, 200 kg of propellant, DOP853 at rtol = atol = 1e-13) from the first one's epoch for
/// `end` s, sampled every `output` s.
fn plan(crafts: &[Craft], end: f64, output: f64, events: Vec<Event>) -> Plan {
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
    let world = World::new(config.collect(), WorldState { spacecraft: spacecraft.collect() });
    let start = crafts[0].0.epoch;
    Plan {
        world: world.expect("parts match their states"),
        end: start + Duration::from_seconds(end),
        output: Duration::from_seconds(output),
        schedule: Schedule::new(events),
    }
}

fn run_of<'a>(
    p: &Plan,
    f: &'a [Vec<Box<dyn ForceModel>>],
    env: &'a [Environment],
    at: Option<RunCheckpoint>,
) -> Result<Run<'a>, RunError> {
    Run::with_subsystems(p.clone(), f, &[], &[], env, at)
}

/// Every call of `run.next_sample()` to the one that returns `None`, with `changes()` after each.
fn calls(run: &mut Run) -> Vec<Call> {
    let mut all = vec![];
    loop {
        let sample = run.next_sample().expect("propagates").cloned();
        let done = sample.is_none();
        all.push((sample, run.changes().to_vec()));
        if done {
            return all;
        }
    }
}

fn samples(calls: Vec<Call>) -> Vec<WorldState> {
    calls.into_iter().filter_map(|c| c.0).collect()
}

fn table(csv: &str, key: &str) -> Vec<(f64, f64)> {
    let rows = csv.lines().filter_map(|l| l.strip_prefix(key)?.split_once(','));
    rows.map(|(a, b)| (a.parse().expect("number"), b.parse().expect("number"))).collect()
}

#[test]
#[ignore = "dataset: de440s"]
fn eclipse_orbit_matches_basilisk() {
    // Basilisk 2.12.2 (`data/subsystems_bsk.py`): ADR 0018's LEO from ET `et0` for 6000 s, panel A eta S = 0.3 m^2 x
    // L / (4 pi au^2) = 408 W lit, load 150 W, 1 MJ of 4 MJ, eta_c = eta_d = 1; a 10 kg node of 2e4 J/K, alpha 0.3,
    // eps 0.8, 1.5 m^2 both ways, 290 K; the array and node face the Sun. Euler steps extrapolated to zero (x = 2 x(0.05
    // s) - x(0.1 s); the three-step check gave 0.02 J, 1e-6 K). Its Sun is geometric, Apsis's one light time old: an
    // edge differs by 0.080 s (ADR 0050), so 0.080 s x 408 W = 33 J an edge, 65 J for the two edges of the 6000 s, under
    // the ADR's 70 J; the node by 0.080 s x (alpha A S + 0 = 612 W) / 2e4 J/K = 2.4 mK an edge, 4.9 mK, under its
    // 0.01 K. Without the eclipse E differs by 1.6e5 J and T by 20 K at the end: the bounds separate.
    let e = ephemeris(&["DE440S"]);
    let et0: f64 =
        BSK.lines().find_map(|l| l.strip_prefix("# et0 ")).expect("et0").parse().expect("number");
    let rows: Vec<Vec<f64>> = (BSK.lines().filter(|l| !l.starts_with(['#', 't'])))
        .map(|l| l.split(',').map(|x| x.parse().expect("number")).collect())
        .collect();
    let subs = Subsystems {
        array: Some(Array { area: 0.3, efficiency: 1.0 }),
        battery: Some(Battery { capacity: 4e6, charge: 1.0, discharge: 1.0 }),
        thermal: Some(Thermal {
            capacity: 2e4,
            absorptance: 0.3,
            emissivity: 0.8,
            sun_area: 1.5,
            area: 1.5,
        }),
        modes: vec![Mode { load: 150.0, ..mode(true) }],
        ..empty()
    };
    let z = SubsystemState { mode: 0, energy: Some(1e6), data: None, temperature: Some(290.0) };
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let p = plan(&[(state(et0, LEO), Some((subs, z)))], 6000.0, 60.0, vec![]);
    let got = samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")));
    assert_eq!(got.len(), rows.len());
    for (s, row) in got.iter().zip(&rows) {
        let z = s.spacecraft[0].subsystems.expect("subsystems");
        assert_abs_diff_eq!(z.energy.expect("energy"), row[1], epsilon = 70.0);
        assert_abs_diff_eq!(z.temperature.expect("temperature"), row[2], epsilon = 0.01);
    }
}

/// No parts, no modes, no rules.
fn empty() -> Subsystems {
    Subsystems {
        array: None,
        battery: None,
        storage: None,
        thermal: None,
        modes: vec![],
        rules: vec![],
    }
}

/// A mode of no load that thrusts or not.
fn mode(thrust: bool) -> Mode {
    Mode { name: "m".into(), load: 0.0, data: 0.0, pointing: None, thrust, transmit: true }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn storage_follows_gfposc_passes() {
    // Turin's mask-0 passes of `access_passes.csv` over 24 h (CSPICE gfposc). A store of 8e9 bit fills at the mode's 2e5
    // bit/s and, in a pass, loses (2e5 - 1e7) bit/s down to 0, where it stays. Closed form D(t): add 2e5 per s in a
    // gap up to 8e9, add -9.8e6 per s in a pass down to 0. The first six passes (581 s or more, from under 1.1e9 bit)
    // empty it. The 49 318 s gap before the seventh fills it, so does the next one, and both of those passes (97.5 s,
    // 644 s) end with data left. Bound 20 bit: an edge is trusted to 1e-6 s (ADR 0026) and moves D by 1e-6 s x 9.8e6
    // bit/s = 9.8 bit in a pass; a full or empty store forgets the error, so a sample sees at most a pass's start and
    // end edges, 19.6 bit, and 0.2 bit of a gap's edge.
    let (e, t0) = (ephemeris(&["DE440S", "EARTH_BPC"]), 802_048_000.0);
    let (data, rate) = (2e5, 1e7);
    let passes = table(PASSES, "399901.0,0.0,");
    let closed_form = |t: f64| {
        let edges = passes.iter().flat_map(|p| [p.0, p.1]).chain([f64::INFINITY]);
        let (mut d, mut from, mut contact) = (0.0, 0.0, false);
        for edge in edges {
            let len = edge.min(t) - from;
            d = if contact {
                f64::max(0.0, d + (data - rate) * len)
            } else {
                (d + data * len).min(8e9)
            };
            (from, contact) = (edge, !contact);
            if edge >= t {
                break;
            }
        }
        d
    };
    let storage = Storage { capacity: 8e9, rate, power: 30.0, stations: vec![turin()] };
    let subs =
        Subsystems { storage: Some(storage), modes: vec![Mode { data, ..mode(true) }], ..empty() };
    let z = SubsystemState { mode: 0, energy: None, data: Some(0.0), temperature: None };
    let (f, env) = (forces(&e, 1), [environment(&e, &[turin()])]);
    let p = plan(&[(state(t0, TURIN), Some((subs, z)))], 86_400.0, 60.0, vec![]);
    let got = samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")));
    assert_eq!(got.len(), 1441);
    for (k, s) in got.iter().enumerate() {
        let d = s.spacecraft[0].subsystems.expect("subsystems").data.expect("data");
        assert_abs_diff_eq!(d, closed_form(60.0 * k as f64), epsilon = 20.0);
    }
}

fn after(t: f64) -> Epoch {
    Epoch::from_et_seconds(802_048_000.0) + Duration::from_seconds(t)
}

#[test]
#[ignore = "dataset: de440s"]
fn samples_read_the_state_after_the_acts_at_their_epoch() {
    // Item 8's sample: `Bus::at` after the acts at the epoch. No array: the rates are constant, so the integration is
    // exact and E, D have closed forms to rounding (1e-6 J, 1e-6 bit are 1e5 times the ulp of 8e5 J). Battery of 1e6 J,
    // eta_d 0.8, from 8e5 J; mode 0: 100 W, 1e3 bit/s into a 1e6 bit store, mode 1: 200 W, none. A Command to mode 1
    // at 100 s and Battery(0.5) at 150 s, samples every 25 s so both fall on a sample and the rest inside a 60 s substep.
    // E' = -load / 0.8: -125 W to 100 s: E = 8e5 - 125 t, 787 500 J at 100 s; -250 W after: 775 000 J at 150 s, which the
    // failure takes to k C = 5e5 J; then 5e5 - 250 (t - 150). D = 1e3 t to 1e5 bit at 100 s, then constant.
    let e = ephemeris(&["DE440S"]);
    let modes =
        vec![Mode { load: 100.0, data: 1e3, ..mode(true) }, Mode { load: 200.0, ..mode(true) }];
    let subs = Subsystems {
        battery: Some(Battery { capacity: 1e6, charge: 1.0, discharge: 0.8 }),
        storage: Some(Storage { capacity: 1e6, rate: 0.0, power: 0.0, stations: vec![] }),
        modes,
        ..empty()
    };
    let z = SubsystemState { mode: 0, energy: Some(8e5), data: Some(0.0), temperature: None };
    let id = SpacecraftId(0);
    let events = vec![
        Event::Command(id, after(100.0), 1),
        Event::Failure(id, after(150.0), Failure::Battery(0.5)),
    ];
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let p = plan(&[(state(802_048_000.0, LEO), Some((subs, z)))], 200.0, 25.0, events);
    let got = samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")));
    assert_eq!(got.len(), 9);
    for (k, s) in got.iter().enumerate() {
        let (t, z) = (25.0 * k as f64, s.spacecraft[0].subsystems.expect("subsystems"));
        let energy = match t {
            t if t <= 100.0 => 8e5 - 125.0 * t,
            t if t < 150.0 => 787_500.0 - 250.0 * (t - 100.0),
            t => 5e5 - 250.0 * (t - 150.0),
        };
        assert_eq!(z.mode, u16::from(t >= 100.0), "mode at {t}");
        assert_abs_diff_eq!(z.energy.expect("energy"), energy, epsilon = 1e-6);
        assert_abs_diff_eq!(z.data.expect("data"), 1e3 * t.min(100.0), epsilon = 1e-6);
    }
}
