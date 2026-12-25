//! Subsystems in the run (ADR 0050, "Amendment: the integration", items 3 and 5 to 8; "item n" below) against
//! Basilisk, CSPICE `gfposc`, closed forms and the run without them. The pure core is tested by `bus.rs`.

use approx::assert_abs_diff_eq;
use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::maneuver::{Axes, FiniteBurn, G0, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Quantity, Rule, Storage, SubsystemState,
    Subsystems, Sunlight, Thermal,
};
use apsis_sim::branch::BranchError;
use apsis_sim::run::{Plan, Run, RunCheckpoint, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::{Vector3, Vector6};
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
/// The start of the run tests, ET s (`access_passes.csv`).
const T0: f64 = 802_048_000.0;
const ID: SpacecraftId = SpacecraftId(0);
const OTHER: SpacecraftId = SpacecraftId(1);
const NONE: SubsystemState =
    SubsystemState { mode: 0, energy: None, data: None, temperature: None };
const BSK: &str = include_str!("data/subsystems_bsk.csv");
const PASSES: &str = include_str!("../../apsis-core/tests/data/access_passes.csv");

/// One spacecraft: its orbit and, if it has subsystems, their configuration and state.
type Craft = (State, Option<(Subsystems, SubsystemState)>);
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

fn advance(run: &mut Run, n: usize) {
    (0..n).for_each(|_| {
        run.next_sample().expect("propagates");
    });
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
    // Basilisk 2.12.2 (`data/subsystems_bsk.py`): ADR 0018's LEO from `et0` for 6000 s, panel 0.3 m^2 x L / (4 pi au^2) =
    // 408 W lit, load 150 W, 1 MJ of 4 MJ, eta 1; a node of 2e4 J/K, alpha 0.3, eps 0.8, 1.5 m^2, 290 K; both face the Sun.
    // Euler 0.1 and 0.05 s extrapolated (the three-step check: 0.02 J, 1e-6 K). Its Sun is geometric, Apsis's one light time
    // old: 0.080 s an edge, so 0.080 s x 408 W = 33 J, 65 J for two edges, under 70 J; the node 0.080 s x 612 W / 2e4 J/K
    // = 2.4 mK an edge, 4.9 mK, under 0.01 K. Without the eclipse E differs by 1.6e5 J and T by 20 K.
    let e = ephemeris(&["DE440S"]);
    let et0: f64 =
        BSK.lines().find_map(|l| l.strip_prefix("# et0 ")).expect("et0").parse().expect("number");
    let rows: Vec<Vec<f64>> = (BSK.lines().filter(|l| !l.starts_with(['#', 't'])))
        .map(|l| l.split(',').map(|x| x.parse().expect("number")).collect())
        .collect();
    let subs = Subsystems {
        array: Some(array(0.3, 1.0)),
        battery: Some(battery(4e6, 1.0, 1.0)),
        thermal: Some(thermal(2e4, 0.3, 0.8, 1.5)),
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

fn battery(capacity: f64, charge: f64, discharge: f64) -> Battery {
    Battery { capacity, charge, discharge }
}

fn array(area: f64, efficiency: f64) -> Array {
    Array { normal_body: None, area, efficiency }
}

fn storage(capacity: f64, rate: f64, power: f64) -> Storage {
    Storage { capacity, rate, power, stations: vec![turin()] }
}

/// A node of `capacity` J/K that faces the Sun with `area` m^2 and radiates with as much.
fn thermal(capacity: f64, absorptance: f64, emissivity: f64, area: f64) -> Thermal {
    Thermal { capacity, absorptance, emissivity, sun_area: area, area }
}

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
    // Turin's mask-0 passes of `access_passes.csv` (CSPICE gfposc), 24 h. A store of 8e9 bit fills at 2e5 bit/s and in a
    // pass loses 9.8e6 bit/s down to 0. Closed form D(t): +2e5 per s in a gap up to 8e9, -9.8e6 per s in a pass down to 0.
    // The first six passes empty it; the 49 318 s gap fills it, so does the next, and the last two passes end with data
    // left. Bound 20 bit: an edge is trusted to 1e-6 s (ADR 0026) = 9.8 bit in a pass; a full or empty store forgets the
    // error, so a sample sees a pass's two edges, 19.6 bit, and 0.2 bit of a gap's.
    let (e, t0) = (ephemeris(&["DE440S", "EARTH_BPC"]), T0);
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
    let subs = Subsystems {
        storage: Some(storage(8e9, rate, 30.0)),
        modes: vec![Mode { data, ..mode(true) }],
        ..empty()
    };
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
    Epoch::from_et_seconds(T0) + Duration::from_seconds(t)
}

#[test]
#[ignore = "dataset: de440s"]
fn samples_read_the_state_after_the_acts_at_their_epoch() {
    // Item 8's sample: `Bus::at` after the acts at the epoch. No array: constant rates, so E, D have closed forms to
    // rounding (1e-6 J is 8.6e3 ulps of 8e5 J). Battery 1e6 J, eta_d 0.8, from 8e5 J; mode 0: 100 W, 1e3 bit/s into 1e6 bit,
    // mode 1: 200 W. Command to mode 1 at 100 s, Battery(0.5) at 150 s; samples every 25 s. E' = -load / 0.8: E = 8e5 -
    // 125 t to 787 500 J at 100 s; -250 W: 775 000 J at 150 s, cut to kC = 5e5 J; then 5e5 - 250 (t - 150). D = 1e3 t to
    // 1e5 bit at 100 s, then constant.
    let e = ephemeris(&["DE440S"]);
    let modes =
        vec![Mode { load: 100.0, data: 1e3, ..mode(true) }, Mode { load: 200.0, ..mode(true) }];
    let subs = Subsystems {
        battery: Some(battery(1e6, 1.0, 0.8)),
        storage: Some(Storage { capacity: 1e6, rate: 0.0, power: 0.0, stations: vec![] }),
        modes,
        ..empty()
    };
    let z = SubsystemState { mode: 0, energy: Some(8e5), data: Some(0.0), temperature: None };
    let events = vec![
        Event::Command(ID, after(100.0), 1),
        Event::Failure(ID, after(150.0), Failure::Battery(0.5)),
    ];
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let p = plan(&[(state(T0, LEO), Some((subs, z)))], 200.0, 25.0, events);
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

fn rule(level: f64, rising: bool, mode: Option<u16>) -> Rule {
    Rule { name: "r".into(), quantity: Quantity::Energy, level, rising, mode }
}

fn burn(t: f64, duration: f64) -> Event {
    let thrust = Thrust { force: Vector3::y() * 20.0, isp: 300.0, axes: Axes::Rtn };
    let start = after(t);
    Event::Burn(ID, FiniteBurn { start, duration: Duration::from_seconds(duration), thrust })
}

fn maneuver(t: f64, delta_v: Vector3<f64>, axes: Axes) -> Event {
    Event::Maneuver(ID, ImpulsiveManeuver { epoch: after(t), delta_v, axes })
}

fn zero(t: f64) -> Event {
    maneuver(t, Vector3::zeros(), Axes::Inertial)
}

fn coaster(modes: Vec<Mode>) -> Craft {
    (state(T0, TURIN), Some((Subsystems { modes, ..empty() }, NONE)))
}

/// The orbit and propellant of spacecraft 0 at each sample: equal bits, as no orbit holds a NaN or a -0.
fn motion(samples: &[WorldState]) -> Vec<(State, f64)> {
    samples.iter().map(|w| (w.spacecraft[0].orbit, w.spacecraft[0].propellant_mass)).collect()
}

fn plain(p: &Plan, f: &[Vec<Box<dyn ForceModel>>]) -> Vec<WorldState> {
    samples(calls(&mut Run::new(p.clone(), f, &[], &[]).expect("valid plan")))
}

/// The craft of the long runs: every part, a nominal mode that points the array at the nadir and a Sun-pointing safe
/// one, two rules that cycle them on the energy, and Turin to downlink to. All modes thrust.
fn rich() -> Craft {
    let nominal = Mode { load: 300.0, data: 2e5, pointing: Some(-Vector3::x()), ..mode(true) };
    let subs = Subsystems {
        array: Some(array(0.3, 1.0)),
        battery: Some(battery(4e5, 0.95, 0.95)),
        storage: Some(storage(8e9, 1e7, 30.0)),
        thermal: Some(thermal(2e4, 0.3, 0.8, 1.5)),
        modes: vec![nominal, Mode { load: 100.0, ..mode(true) }],
        rules: vec![rule(1.5e5, false, Some(1)), rule(1.8e5, true, Some(0))],
    };
    let z =
        SubsystemState { mode: 0, energy: Some(2e5), data: Some(0.0), temperature: Some(290.0) };
    (state(T0, TURIN), Some((subs, z)))
}

fn rich_motion() -> Vec<Event> {
    vec![burn(1000.0, 200.0), maneuver(2500.0, Vector3::new(0.5, 0.0, 0.2), Axes::Rtn)]
}

fn rich_acts() -> Vec<Event> {
    let failure = |t, f| Event::Failure(ID, after(t), f);
    vec![
        Event::Command(ID, after(3000.0), 1),
        failure(4000.0, Failure::Array(0.5)),
        failure(800.0, Failure::Transmitter),
        failure(5500.0, Failure::Battery(0.8)),
    ]
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn subsystems_never_move_the_orbit() {
    // ADR 0050: z is not in the orbit's state. Turin's craft for 6000 s with a burn and a maneuver, once with every
    // part, rules, a command and the three failures that are not the thruster's, once with nothing: the orbit and the
    // propellant are the same bits. The rules fire (a run with no change would prove nothing) and the energy moves.
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[turin()])]);
    let p = plan(&[rich()], 6000.0, 60.0, [rich_motion(), rich_acts()].concat());
    let with = calls(&mut run_of(&p, &f, &env, None).expect("valid plan"));
    let bare = plan(&[(state(T0, TURIN), None)], 6000.0, 60.0, rich_motion());
    assert!(with.iter().any(|c| !c.1.is_empty()), "no rule fired");
    let with = samples(with);
    assert_ne!(with[0].spacecraft[0].subsystems, with[100].spacecraft[0].subsystems);
    assert_eq!(motion(&with), motion(&plain(&bare, &f)));
}

/// `event` under a mode that does not thrust is the zero maneuver at its epoch, with the propellant untouched; under one
/// that does, it is not (the control: the comparison can fail).
fn skipped(event: Event) {
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let with = |thrust| {
        let p = plan(&[coaster(vec![mode(thrust)])], 1800.0, 60.0, vec![event]);
        samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")))
    };
    let bare = plan(&[(state(T0, TURIN), None)], 1800.0, 60.0, vec![zero(600.0)]);
    let (skipped, applied, reference) = (with(false), with(true), plain(&bare, &f));
    assert_eq!(motion(&skipped), motion(&reference));
    let kept: Vec<_> = skipped.iter().map(|s| s.spacecraft[0].propellant_mass).collect();
    assert_eq!(kept, vec![200.0; skipped.len()]);
    assert_ne!(motion(&applied).last(), motion(&reference).last());
}

#[test]
#[ignore = "dataset: de440s"]
fn no_thrust_skips_a_burn() {
    // Item 6: at the boundary at 600 s the mode does not thrust, so the burn is skipped and still ends the segment: the
    // orbit is bit for bit that of a zero inertial maneuver at 600 s (Lead decision), and no propellant leaves.
    skipped(burn(600.0, 300.0));
}

#[test]
#[ignore = "dataset: de440s"]
fn no_thrust_skips_a_maneuver() {
    // Item 6, as for the burn: 1 m/s along T at 600 s is skipped.
    skipped(maneuver(600.0, Vector3::y(), Axes::Rtn));
}

/// `acts` then a 1 m/s maneuver at 600 s: skipped, so the orbit is that of `zero(600)`; the maneuver alone applies.
fn acts_skip_the_maneuver(modes: &[Mode], acts: &[Event]) {
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let shove = maneuver(600.0, Vector3::y(), Axes::Rtn);
    let with = |events| {
        let p = plan(&[coaster(modes.to_vec())], 1800.0, 60.0, events);
        samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")))
    };
    let bare = plan(&[(state(T0, TURIN), None)], 1800.0, 60.0, vec![zero(600.0)]);
    assert_eq!(motion(&with([acts.to_owned(), vec![shove]].concat())), motion(&plain(&bare, &f)));
    assert_ne!(motion(&with(vec![shove])), motion(&plain(&bare, &f)));
}

#[test]
#[ignore = "dataset: de440s"]
fn a_command_to_no_thrust_before_the_event_skips_it() {
    // Item 6: the boundary reads z(t_b), not z at the segment's start: nothing changes the mode inside the coast
    // from 0 to 600 s but this Command at 300 s, to a mode that does not thrust.
    let modes = vec![mode(true), mode(false)];
    acts_skip_the_maneuver(&modes, &[Event::Command(ID, after(300.0), 1)]);
}

#[test]
#[ignore = "dataset: de440s"]
fn a_thruster_failure_in_a_coast_skips_a_later_maneuver() {
    // Item 6: `Health::thruster` is false from 300 s, so the maneuver at 600 s is skipped (no burn is cut here).
    acts_skip_the_maneuver(&[mode(true)], &[Event::Failure(ID, after(300.0), Failure::Thruster)]);
}

#[test]
#[ignore = "dataset: de440s"]
fn thruster_failure_cuts_burn() {
    // Items 5, 6: a 600 s burn from 300 s, 20 N at 300 s of isp (flow 20 / (300 G0) kg/s), and the thruster fails at 500
    // s. The burn ends there: the segment's end after the 480 s sample is 500 s, the propellant is 200 - flow x 200 s,
    // and the orbit is bit for bit that of a burn of 200 s. A burn from 1200 s is skipped: the reference has a zero
    // inertial maneuver there. The segment after the failure runs to the next event or the end.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let failure = Event::Failure(ID, after(500.0), Failure::Thruster);
    let rows = [
        (vec![burn(300.0, 600.0), failure], vec![burn(300.0, 200.0)], 2000.0),
        (
            vec![burn(300.0, 600.0), failure, burn(1200.0, 300.0)],
            vec![burn(300.0, 200.0), zero(1200.0)],
            1200.0,
        ),
    ];
    for (events, reference, next) in rows {
        let p = plan(&[coaster(vec![mode(true)])], 2000.0, 60.0, events);
        let mut run = run_of(&p, &f, &env, None).expect("valid plan");
        let (mut got, mut ends) = (vec![], vec![]);
        while let Some(s) = run.next_sample().expect("propagates") {
            got.push(s.clone());
            ends.push(run.checkpoint().spacecraft[0].segment_end);
        }
        let bare = plan(&[(state(T0, TURIN), None)], 2000.0, 60.0, reference);
        assert_eq!(motion(&got), motion(&plain(&bare, &f)));
        assert_eq!((ends[8], ends[9]), (after(500.0), after(next)));
        let flow = 20.0 / (300.0 * G0);
        assert_abs_diff_eq!(
            got[9].spacecraft[0].propellant_mass,
            200.0 - flow * 200.0,
            epsilon = 1e-9
        );
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_mode_change_does_not_stop_a_burn() {
    // Item 6 (chosen): a Command to a mode that does not thrust, at 500 s in a burn from 300 s to 900 s, ends no
    // segment and not the burn: the orbit and propellant are bit for bit those of the burn alone.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let events = vec![burn(300.0, 600.0), Event::Command(ID, after(500.0), 1)];
    let p = plan(&[coaster(vec![mode(true), mode(false)])], 1800.0, 60.0, events);
    let got = samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")));
    let bare = plan(&[(state(T0, TURIN), None)], 1800.0, 60.0, vec![burn(300.0, 600.0)]);
    assert_eq!(motion(&got), motion(&plain(&bare, &f)));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn resume_after_every_sample() {
    // Item 7: `rich` (about 30 changes, an eclipse from 2450 s that empties the battery, a burn, a maneuver, a command, three
    // failures), 101 samples. A run resumed after each sample and a fork there give the later calls of the unbroken run bit
    // for bit: samples with subsystem states and `changes()`, so a change at or before the last delivery is not repeated.
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[turin()])]);
    // Second plan: a 600 s burn cut by a thruster failure at 1100 s (its `segment_end` and the health are re-derived
    // on resume), then a burn and a maneuver, both skipped.
    let cut =
        vec![burn(1000.0, 600.0), maneuver(2500.0, Vector3::y(), Axes::Rtn), burn(1800.0, 100.0)];
    let cut = [cut, vec![Event::Failure(ID, after(1100.0), Failure::Thruster)]].concat();
    for (n, events) in [[rich_motion(), rich_acts()].concat(), cut].into_iter().enumerate() {
        let p = plan(&[rich()], 6000.0, 60.0, events);
        let mut run = run_of(&p, &f, &env, None).expect("valid plan");
        let (mut all, mut resume_at) = (vec![], vec![]);
        loop {
            let sample = run.next_sample().expect("propagates").cloned();
            let done = sample.is_none();
            all.push((sample, run.changes().to_vec()));
            if done {
                break;
            }
            resume_at.push((run.checkpoint(), run.fork().expect("a sample was delivered")));
        }
        assert!(all.iter().map(|c| c.1.len()).sum::<usize>() >= 10, "few changes: {all:?}");
        // The transmitter fails at 800 s, in the pass of 537 to 1205 s. The nominal mode, 2e5 bit/s, runs from about 876
        // to 972 s (the run's rules): by 960 s D is about 1.7e7 bit, where a downlink would hold it at 0.
        let d = all[16].0.as_ref().map(|w| w.spacecraft[0].subsystems.expect("z").data);
        assert!(n == 1 || d.flatten().expect("data") > 1e6, "downlink after the failure");
        for (k, (checkpoint, branch)) in resume_at.into_iter().enumerate() {
            let resumed = calls(&mut run_of(&p, &f, &env, Some(checkpoint)).expect("resumes"));
            assert_eq!(resumed, all[k + 1..], "plan {n} resumed after sample {k}");
            assert_eq!(
                calls(&mut branch.start().expect("starts")),
                all[k + 1..],
                "plan {n} fork at {k}"
            );
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn resume_and_fork_inside_a_substep_with_a_kink() {
    // A nadir array turns edge-on where r . (Sun - r) = 0, in sunlight (|r x s| = |r| above the Earth's radius), inside
    // a substep of at most 60 s. Sampled every 5 s: resumed and forked after each of the 25 samples within 60 s of the
    // first such turn, the later calls are those of the unbroken run bit for bit.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let subs = Subsystems {
        array: Some(array(0.3, 1.0)),
        battery: Some(battery(1e6, 0.95, 0.9)),
        modes: vec![Mode { load: 100.0, pointing: Some(-Vector3::x()), ..mode(true) }],
        ..empty()
    };
    let z = SubsystemState { energy: Some(5e5), ..NONE };
    let p = plan(&[(state(T0, TURIN), Some((subs, z)))], 3600.0, 5.0, vec![]);
    let all = calls(&mut run_of(&p, &f, &env, None).expect("valid plan"));
    let facing = |w: &WorldState| {
        let orbit = w.spacecraft[0].orbit;
        let sun = e.state(10, EARTH, orbit.epoch).expect("Sun").position;
        orbit.position.dot(&(sun - orbit.position)) > 0.0
    };
    let turn = all.windows(2).position(|w| {
        let [a, b] = [&w[0], &w[1]].map(|c| c.0.as_ref().map(&facing));
        a != b
    });
    let turn = turn.expect("an edge-on turn");
    assert!(turn >= 12 && turn + 13 < all.len() - 1, "turn at sample {turn}");
    let mut run = run_of(&p, &f, &env, None).expect("valid plan");
    advance(&mut run, turn - 12);
    for k in turn - 12..=turn + 12 {
        advance(&mut run, 1);
        let resumed = calls(&mut run_of(&p, &f, &env, Some(run.checkpoint())).expect("resumes"));
        assert_eq!(resumed, all[k + 1..], "resumed after sample {k}");
        let forked = calls(&mut run.fork().expect("after a sample").start().expect("starts"));
        assert_eq!(forked, all[k + 1..], "forked after sample {k}");
    }
}

/// A craft with only a battery of 1 MJ, eta 1, holding `energy` J, in `orbit`.
fn cell(orbit: State, modes: Vec<Mode>, rules: Vec<Rule>, energy: f64) -> Craft {
    let battery = Some(battery(1e6, 1.0, 1.0));
    let z = SubsystemState { energy: Some(energy), ..NONE };
    (orbit, Some((Subsystems { battery, modes, rules, ..empty() }, z)))
}

#[test]
#[ignore = "dataset: de440s"]
fn changes_then_acts_then_maneuvers_then_the_sample_at_one_epoch() {
    // Item 5. 100 W, no array, eta_d 1: E = 2e5 - 100 t, 1.4e5 J at 600 s, 8e4 J at the end. A falling rule on 1.4e5 + 4e-7 J
    // fires 4 ns before 600 s, into mode 1 (no thrust); a Command at 600 s sets mode 2 (thrust); a 1 m/s maneuver and the
    // sample are at 600 s. Changes, acts, maneuvers, sample: the sample's mode is 2 and the maneuver sees mode 2 and applies
    // (seeing mode 1 it would be skipped): the orbit is that of the plan without subsystems, wherever the events stand.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let modes = [true, false, true].map(|thrust| Mode { load: 100.0, ..mode(thrust) }).to_vec();
    let rules = vec![rule(2e5 - 600.0 * 100.0 + 4e-7, false, Some(1))];
    let (command, shove) =
        (Event::Command(ID, after(600.0), 2), maneuver(600.0, Vector3::y(), Axes::Rtn));
    let bare = plan(&[(state(T0, TURIN), None)], 1200.0, 60.0, vec![shove]);
    for events in [vec![shove, command], vec![command, shove]] {
        let craft = cell(state(T0, TURIN), modes.clone(), rules.clone(), 2e5);
        let all = calls(
            &mut run_of(&plan(&[craft], 1200.0, 60.0, events), &f, &env, None).expect("valid plan"),
        );
        let changes: Vec<_> = all.iter().flat_map(|c| &c.1).collect();
        let before = after(600.0) - Duration::from_seconds(1e-6);
        assert!(
            matches!(changes[..], [c] if c.crossing == Crossing::Rule(0) && c.mode == 1 && before < c.epoch && c.epoch <= after(600.0)),
            "{changes:?}"
        );
        let got = samples(all);
        let modes: Vec<_> =
            got.iter().map(|s| s.spacecraft[0].subsystems.expect("z").mode).collect();
        assert_eq!(modes, (0..21).map(|k| if k < 10 { 0 } else { 2 }).collect::<Vec<_>>());
        assert_eq!(motion(&got), motion(&plain(&bare, &f)));
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn changes_are_the_last_calls_by_epoch_then_spacecraft() {
    // Item 8, two spacecraft with the same orbit, 100 W and 113 000 J (no array, eta_d 1), so their roots are the same bits:
    // rule 1 on 106 000 J on both falls at 70 s on both (the tie). Rule 0 is 1e5 J on the first, at 130 s, and 103 000 J on
    // the second, at 100 s. The call to 250 s holds the four by epoch then id, not id or rule order; the call to 500 s
    // none. Bound 1e-6 s (ADR 0050).
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 2), [environment(&e, &[]), environment(&e, &[])]);
    let craft = |level| {
        let rules = vec![rule(level, false, None), rule(106_000.0, false, None)];
        cell(state(T0, TURIN), vec![Mode { load: 100.0, ..mode(true) }], rules, 113_000.0)
    };
    let p = plan(&[craft(1e5), craft(103_000.0)], 500.0, 250.0, vec![]);
    let all = calls(&mut run_of(&p, &f, &env, None).expect("valid plan"));
    let want = [(70.0, 0, 1), (70.0, 1, 1), (100.0, 1, 0), (130.0, 0, 0)];
    assert_eq!(all.len(), 4);
    assert!(all[0].1.is_empty() && all[2].1.is_empty() && all[3].1.is_empty());
    assert_eq!(all[1].1.len(), want.len());
    for (c, &(t, id, rule)) in all[1].1.iter().zip(&want) {
        assert_eq!((c.spacecraft, c.crossing, c.mode), (SpacecraftId(id), Crossing::Rule(rule), 0));
        assert_abs_diff_eq!((c.epoch - after(0.0)).to_seconds(), t, epsilon = 1e-6);
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn one_level_rules_end_in_mode_loop() {
    // Item 4: two falling rules on 4e4 J fire at one epoch (E = 1e5 - 100 t, 600 s), into modes 1 and 2: `next_sample`
    // gives `ModeLoop`, at the sample that reaches 600 s, within the 21 of the plan.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let rules = vec![rule(4e4, false, Some(1)), rule(4e4, false, Some(2))];
    let craft = cell(state(T0, TURIN), vec![Mode { load: 100.0, ..mode(true) }; 3], rules, 1e5);
    let mut run =
        run_of(&plan(&[craft], 1200.0, 60.0, vec![]), &f, &env, None).expect("valid plan");
    assert_eq!((0..21).find_map(|_| run.next_sample().err()), Some(RunError::ModeLoop(ID)));
}

/// Item 8's plan: `rich` and an unequipped craft, a command and a failure after the start, and their environments.
#[derive(Clone)]
struct Case {
    orbit: State,
    subs: Subsystems,
    z: SubsystemState,
    events: Vec<Event>,
    stations: Vec<usize>,
    output: f64,
}

fn fail(f: Failure) -> Event {
    Event::Failure(ID, after(180.0), f)
}

type Edit = fn(&mut Case);

fn refused(c: &Case, e: &Arc<Ephemeris>) -> Option<RunError> {
    let crafts = [(c.orbit, Some((c.subs.clone(), c.z))), (state(T0, LEO), None)];
    let env: Vec<_> = c.stations.iter().map(|&n| environment(e, &vec![turin(); n])).collect();
    let f = forces(e, 2);
    run_of(&plan(&crafts, 600.0, c.output, c.events.clone()), &f, &env, None).err()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
#[expect(clippy::too_many_lines, reason = "one table row per clause of item 8")]
fn with_subsystems_refuses_each_clause_of_item_8() {
    // Item 8's `InvalidPlan` clauses, each row the valid plan with that clause broken: theirs, the environments (3), the
    // stations (2), `Sunlight::at` at the start, a mode out of range (2), a command at the start, an act on a craft without
    // subsystems or a part (6 with it), a rule on an absent part (3), the level order (2), |p| (2), the file's numbers (25),
    // the state's (6).
    use Failure::{Array as A, Battery as B};
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let (orbit, (subs, z)) = (state(T0, TURIN), rich().1.expect("subsystems"));
    let events = vec![Event::Command(ID, after(60.0), 1), Event::Failure(ID, after(120.0), A(0.5))];
    let base = Case { orbit, subs, z, events, stations: vec![1, 0], output: 60.0 };
    let rows: &[(&str, Edit)] = &[
        ("output 0", |c| c.output = 0.0),
        ("one environment", |c| c.stations = vec![1]),
        ("three environments", |c| c.stations = vec![1, 0, 0]),
        ("no environment", |c| c.stations = vec![]),
        ("too few stations", |c| c.stations = vec![0, 0]),
        ("too many stations", |c| c.stations = vec![2, 0]),
        ("no Sun at the start", |c| c.orbit.frame = FrameId { centre: 10, orientation: 1 }),
        ("rule mode", |c| c.subs.rules[0].mode = Some(2)),
        ("command mode", |c| c.events.push(Event::Command(ID, after(180.0), 2))),
        ("command at start", |c| c.events.push(Event::Command(ID, after(0.0), 1))),
        ("command on bare", |c| c.events.push(Event::Command(OTHER, after(180.0), 0))),
        ("array failure, no array", |c| c.subs.array = None),
        ("battery failure, no battery", |c| {
            (c.subs.battery, c.z.energy, c.subs.rules, c.events) =
                (None, None, vec![], vec![fail(B(0.5))]);
        }),
        ("transmitter failure, no storage", |c| {
            (c.subs.storage, c.z.data, c.stations, c.events) =
                (None, None, vec![0, 0], vec![fail(Failure::Transmitter)]);
        }),
        ("data rule, no storage", |c| {
            (c.subs.storage, c.z.data, c.stations, c.subs.rules) = (
                None,
                None,
                vec![0, 0],
                vec![Rule { quantity: Quantity::Data, ..rule(1.0, true, None) }],
            );
        }),
        ("temperature rule, no node", |c| {
            (c.subs.thermal, c.z.temperature, c.subs.rules) = (
                None,
                None,
                vec![Rule { quantity: Quantity::Temperature, ..rule(300.0, false, None) }],
            );
        }),
        ("energy rule, no battery", |c| (c.subs.battery, c.z.energy) = (None, None)),
        ("above below the below", |c| c.subs.rules[1].level = 1.4e5),
        ("above on the below", |c| c.subs.rules[1].level = 1.5e5),
        ("pointing 1 + 1e-11", |c| c.subs.modes[0].pointing = Some(-Vector3::x() * (1.0 + 1e-11))),
        ("pointing 0", |c| c.subs.modes[0].pointing = Some(Vector3::zeros())),
        ("array area 0", |c| c.subs.array = Some(array(0.0, 1.0))),
        ("array efficiency 0", |c| c.subs.array = Some(array(1.0, 0.0))),
        ("array efficiency 2", |c| c.subs.array = Some(array(1.0, 2.0))),
        ("battery capacity 0", |c| {
            (c.subs.battery, c.z.energy) = (Some(battery(0.0, 1.0, 1.0)), Some(0.0));
        }),
        ("charge efficiency 0", |c| c.subs.battery = Some(battery(4e5, 0.0, 1.0))),
        ("discharge efficiency 2", |c| c.subs.battery = Some(battery(4e5, 1.0, 2.0))),
        ("storage capacity 0", |c| {
            (c.subs.storage, c.z.data) = (Some(storage(0.0, 1.0, 1.0)), Some(0.0));
        }),
        ("storage rate -1", |c| c.subs.storage = Some(storage(8e9, -1.0, 1.0))),
        ("storage power -1", |c| c.subs.storage = Some(storage(8e9, 1.0, -1.0))),
        ("thermal capacity 0", |c| c.subs.thermal = Some(thermal(0.0, 0.3, 0.8, 1.0))),
        ("absorptance 0", |c| c.subs.thermal = Some(thermal(1.0, 0.0, 0.8, 1.0))),
        ("emissivity 2", |c| c.subs.thermal = Some(thermal(1.0, 0.3, 2.0, 1.0))),
        ("thermal sun area 0", |c| {
            c.subs.thermal = Some(Thermal {
                capacity: 1.0,
                absorptance: 0.3,
                emissivity: 0.8,
                sun_area: 0.0,
                area: 1.0,
            });
        }),
        ("thermal area 0", |c| {
            c.subs.thermal = Some(Thermal {
                capacity: 1.0,
                absorptance: 0.3,
                emissivity: 0.8,
                sun_area: 1.0,
                area: 0.0,
            });
        }),
        ("array area NaN", |c| c.subs.array = Some(array(f64::NAN, 1.0))),
        ("charge efficiency 2", |c| c.subs.battery = Some(battery(4e5, 2.0, 1.0))),
        ("discharge efficiency 0", |c| c.subs.battery = Some(battery(4e5, 1.0, 0.0))),
        ("absorptance 2", |c| c.subs.thermal = Some(thermal(1.0, 2.0, 0.8, 1.0))),
        ("emissivity 0", |c| c.subs.thermal = Some(thermal(1.0, 0.3, 0.0, 1.0))),
        ("battery fraction -0.1", |c| c.events.push(fail(B(-0.1)))),
        ("failure on bare", |c| {
            c.events.push(Event::Failure(OTHER, after(180.0), Failure::Thruster));
        }),
        ("mode load -1", |c| c.subs.modes[1].load = -1.0),
        ("mode data -1", |c| c.subs.modes[1].data = -1.0),
        ("array fraction 1", |c| c.events[1] = fail(A(1.0))),
        ("array fraction -0.1", |c| c.events[1] = fail(A(-0.1))),
        ("battery fraction 1", |c| c.events.push(fail(B(1.0)))),
        ("energy over kC", |c| c.z.energy = Some(4e5 + 1.0)),
        ("energy -1", |c| c.z.energy = Some(-1.0)),
        ("data over C", |c| c.z.data = Some(8e9 + 1.0)),
        ("stored data -1", |c| c.z.data = Some(-1.0)),
        ("temperature 0", |c| c.z.temperature = Some(0.0)),
        ("temperature -1", |c| c.z.temperature = Some(-1.0)),
    ];
    assert_eq!(refused(&base, &e), None, "the valid plan");
    for (name, edit) in rows {
        let mut c = base.clone();
        edit(&mut c);
        assert_eq!(refused(&c, &e), Some(RunError::InvalidPlan), "{name}");
    }
    let valid: &[Edit] = &[
        |c| c.subs.modes[0].pointing = Some(-Vector3::x() * (1.0 + 1e-13)),
        |c| c.subs.rules[1] = rule(1e5, true, None),
    ];
    for (k, edit) in valid.iter().enumerate() {
        let mut c = base.clone();
        edit(&mut c);
        assert_eq!(refused(&c, &e), None, "valid plan {k}");
    }

    let p = plan(&[rich()], 600.0, 60.0, vec![]);
    assert_eq!(Run::new(p, &forces(&e, 1), &[], &[]).err(), Some(RunError::InvalidPlan));
}

#[test]
#[ignore = "dataset: de440s"]
fn a_failure_at_the_start_is_in_force_once_from_the_first_substep() {
    // ADR 0050, notes after the twin; in the Sun, at most 410 W. Battery(0.5) of 1e6 J: E fills to exactly kC = 5e5 J, not
    // to 1e6 J (never applied) nor 2.5e5 J (twice). Array(0.0) with 100 W at eta 1: E = 8e5 - 100 t, and a run where it
    // failed at 60 s goes on so from its state at 120 s (1e-6 J: 8.6e3 ulps). Thruster: a burn at the start is skipped.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let craft = |orbit, energy| {
        let (array, battery) = (Some(array(0.3, 1.0)), Some(battery(1e6, 1.0, 1.0)));
        let modes = vec![Mode { load: 100.0, ..mode(true) }];
        let z = SubsystemState { energy: Some(energy), ..NONE };
        (orbit, Some((Subsystems { array, battery, modes, ..empty() }, z)))
    };
    let run = |craft, end, events| {
        let p = plan(&[craft], end, 60.0, events);
        let all = samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")));
        all.into_iter().map(|w| w.spacecraft[0]).collect::<Vec<_>>()
    };
    let energy = |s: &SpacecraftState| s.subsystems.and_then(|z| z.energy).expect("energy");
    let failure = |t, f| Event::Failure(ID, after(t), f);
    let from = |energy, events| run(craft(state(T0, TURIN), energy), 900.0, events);
    let half = from(4e5, vec![failure(0.0, Failure::Battery(0.5))]);
    assert_eq!([&half[0], &half[15]].map(|s| energy(s).to_bits()), [4e5, 5e5].map(f64::to_bits));
    // Charging, then full: a second clip, to 2.5e5 J, shows as a fall, though E refills to kC by 900 s.
    let e_half: Vec<_> = half.iter().map(energy).collect();
    assert!(e_half.is_sorted(), "{e_half:?}");

    let dead = |t| vec![failure(t, Failure::Array(0.0))];
    for (k, s) in from(8e5, dead(0.0)).iter().enumerate() {
        assert_abs_diff_eq!(energy(s), 8e5 - 6000.0 * k as f64, epsilon = 1e-6);
    }
    let whole = from(8e5, dead(60.0));
    let later = run(craft(whole[2].orbit, energy(&whole[2])), 780.0, dead(120.0));
    assert_eq!(later.len(), 14);
    for (a, b) in later.iter().zip(&whole[2..]) {
        assert_abs_diff_eq!(energy(a), energy(b), epsilon = 1e-6);
    }

    let burnt = from(4e5, vec![failure(0.0, Failure::Thruster), burn(0.0, 300.0)]);
    assert!(burnt.iter().all(|s| s.propellant_mass.to_bits() == 200.0_f64.to_bits()));
}

#[test]
#[ignore = "dataset: de440s"]
fn branch_commands_and_failures_change_the_run_from_their_epoch() {
    // Item 7: a branch forked after sample 3 (180 s) that schedules a Command to a 200 W mode at 600 s, or a
    // Battery(0.5) failure at 480 s (E from 8e5 J, 100 W: 752 000 J, taken to 5e5 J), or cancels one the plan has, gives
    // the later calls of the plan that has or lacks it from the start, bit for bit; unlike the live run, which goes on
    // without the change; and its provenance lowers to the event's epoch.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let modes = vec![Mode { load: 100.0, ..mode(true) }, Mode { load: 200.0, ..mode(true) }];
    let plan_with =
        |events| plan(&[cell(state(T0, TURIN), modes.clone(), vec![], 8e5)], 1200.0, 60.0, events);
    let events = [
        Event::Command(ID, after(600.0), 1),
        Event::Failure(ID, after(480.0), Failure::Battery(0.5)),
    ];
    for event in events {
        for (live, changed) in [(vec![], vec![event]), (vec![event], vec![])] {
            let mut run = run_of(&plan_with(live), &f, &env, None).expect("valid plan");
            for _ in 0..4 {
                run.next_sample().expect("propagates");
            }
            let mut branch = run.fork().expect("forked");
            let edited =
                if changed.is_empty() { branch.cancel(&event) } else { branch.schedule(event) };
            edited.expect("inside the run");
            assert_eq!(branch.provenance().until, Some(event.epoch()));
            let from_start =
                calls(&mut run_of(&plan_with(changed), &f, &env, None).expect("valid plan"));
            assert_eq!(calls(&mut branch.start().expect("starts")), from_start[4..]);
            assert_ne!(calls(&mut run), from_start[4..]);
        }
    }
    let with = plan_with(vec![]);
    let bare = plan(&[(state(T0, TURIN), None)], 1200.0, 60.0, vec![]);
    let (mut a, mut b) = (
        run_of(&with, &f, &env, None).expect("valid"),
        Run::new(bare, &f, &[], &[]).expect("valid"),
    );
    let (config_with, config_bare) = (a.world().config()[0].clone(), b.world().config()[0].clone());
    a.next_sample().expect("propagates");
    b.next_sample().expect("propagates");
    let dropped = SpacecraftConfig { subsystems: None, ..config_with.clone() };
    let added = SpacecraftConfig { subsystems: config_with.subsystems, ..config_bare };
    let configure = |run: &Run, config| run.fork().expect("forked").configure(ID, config, 200.0);
    assert_eq!(configure(&a, dropped), Err(BranchError::Spacecraft));
    assert_eq!(configure(&b, added), Err(BranchError::Spacecraft));
}

#[test]
#[ignore = "dataset: de440s"]
fn a_branch_checks_the_state_it_holds_not_the_plans_start() {
    // Item 8 (lead): with a checkpoint `with_subsystems` checks the state of `at`, the plan's start only without one.
    // `configure` keeps the parts, so it is allowed. Forked at 180 s (sample 3):
    // (a) charging: an array of 0.3 m^2 on the Sun (about 396 W, lit before 2450 s), no load, eta 1, from E0 = 2e5 J holds
    //     E1 = 2e5 + 396 x 180 = 2.71e5 J. 2.4e5 J is above E0, below E1: refused (a check of E0 alone would start it).
    // (b) draining: 100 W from E0 = 8e5 J holds E1 = 8e5 - 100 x 180 = 7.82e5 J. 7.9e5 J is below E0, above E1: it starts.
    // (c) controls: 9e5 J is above E0 and E1 in both: they start.
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let drain =
        |energy| cell(state(T0, TURIN), vec![Mode { load: 100.0, ..mode(true) }], vec![], energy);
    let mut charge = drain(2e5);
    if let Some((subs, _)) = charge.1.as_mut() {
        (subs.array, subs.modes[0].load) = (Some(array(0.3, 1.0)), 0.0);
    }
    let rows = [
        (&charge, 2.4e5, false),
        (&drain(8e5), 7.9e5, true),
        (&charge, 9e5, true),
        (&drain(8e5), 9e5, true),
    ];
    for (craft, capacity, starts) in rows {
        let p = plan(std::slice::from_ref(craft), 600.0, 60.0, vec![]);
        let mut run = run_of(&p, &f, &env, None).expect("valid plan");
        advance(&mut run, 4);
        let mut config = run.world().config()[0].clone();
        config.subsystems.as_mut().expect("subsystems").battery = Some(battery(capacity, 1.0, 1.0));
        let mut branch = run.fork().expect("forked");
        branch.configure(ID, config, 200.0).expect("same parts");
        assert_eq!(branch.start().err(), (!starts).then_some(RunError::InvalidPlan), "{capacity}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_lost_sun_gives_nan_values_and_the_orbit_goes_on() {
    // Lead decision: `Sunlight::at` `None` after the start gives NaN values, not darkness. de440s ends at ET 4735368000
    // s; the run starts 500 s before, samples every 60 s: k <= 8 (480 s) is finite, k >= 9 (540 s) reads the sky outside
    // the coverage, so E (a full battery too) and T are NaN. The start is covered; the orbit is that of the run without.
    let e = ephemeris(&["DE440S"]);
    let t0 = 4_735_368_000.0 - 500.0;
    let subs = Subsystems {
        array: Some(array(0.3, 1.0)),
        battery: Some(battery(4e5, 1.0, 1.0)),
        thermal: Some(thermal(2e4, 0.3, 0.8, 1.5)),
        modes: vec![Mode { load: 100.0, ..mode(true) }],
        ..empty()
    };
    let z = SubsystemState { mode: 0, energy: Some(4e5), data: None, temperature: Some(290.0) };
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    let p = plan(&[(state(t0, LEO), Some((subs, z)))], 1000.0, 60.0, vec![]);
    let got = samples(calls(&mut run_of(&p, &f, &env, None).expect("the start is covered")));
    let bare = plain(&plan(&[(state(t0, LEO), None)], 1000.0, 60.0, vec![]), &f);
    assert_eq!(motion(&got), motion(&bare));
    for (k, s) in got.iter().enumerate() {
        let (orbit, z) = (s.spacecraft[0].orbit, s.spacecraft[0].subsystems.expect("z"));
        assert!(orbit.position.iter().chain(orbit.velocity.iter()).all(|x| x.is_finite()));
        let nan = (z.energy.expect("E").is_nan(), z.temperature.expect("T").is_nan());
        assert_eq!(nan, (k >= 9, k >= 9), "sample {k}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn samples_never_exceed_the_battery_and_a_fork_there_starts() {
    // `Bus::at` clamps to [0, kC] (decided). Turin's craft, an array of 0.3 m^2 (eta 1) with its normal along +R, 100 W,
    // from 1000 J, 5 s samples to 2100 s. My two-body emulation (apparent Sun, no eclipse before 2450 s) peaks at 385 284 J
    // at 1839 s, good to some tens of J, so the capacities are 3 to 150 J under it: where the peak falls in a 60 s substep
    // decides if the unclamped value overshoots. Every sample is at most kC; a fork at the most energetic one starts after
    // `displace` by zero (it restarts the track and checks its state).
    let e = ephemeris(&["DE440S"]);
    let (f, env) = (forces(&e, 1), [environment(&e, &[])]);
    for capacity in [-150.0, -100.0, -60.0, -30.0, -10.0, -3.0].map(|d| 385_284.0 + d) {
        let mode = Mode { load: 100.0, pointing: Some(Vector3::x()), ..mode(true) };
        let subs = Subsystems {
            array: Some(array(0.3, 1.0)),
            battery: Some(battery(capacity, 1.0, 1.0)),
            modes: vec![mode],
            ..empty()
        };
        let z = SubsystemState { energy: Some(1000.0), ..NONE };
        let p = plan(&[(state(T0, TURIN), Some((subs, z)))], 2100.0, 5.0, vec![]);
        let energy = |w: &WorldState| w.spacecraft[0].subsystems.expect("z").energy.expect("E");
        let got = samples(calls(&mut run_of(&p, &f, &env, None).expect("valid plan")));
        assert!(got.iter().all(|w| energy(w) <= capacity), "above {capacity}");
        let top = (0..got.len()).max_by(|&a, &b| energy(&got[a]).total_cmp(&energy(&got[b])));
        let mut run = run_of(&p, &f, &env, None).expect("valid plan");
        for _ in 0..=top.expect("samples") {
            run.next_sample().expect("propagates");
        }
        let mut branch = run.fork().expect("forked");
        branch.displace(ID, &Vector6::zeros()).expect("a zero displacement");
        assert!(branch.start().is_ok(), "start at {capacity}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_checkpoint_must_match_the_config() {
    // Item 8 (reviewer): with a checkpoint, each track's `subsystems` has the config's parts and a mode in range. Spacecraft
    // 0 is `rich` (every part, 2 modes), 1 has modes only, 2 has no subsystems; a real checkpoint after sample 2, one
    // thing changed in each row: `InvalidPlan`. The unchanged checkpoint resumes.
    fn z_of(c: &mut RunCheckpoint, i: usize) -> &mut SubsystemState {
        c.spacecraft[i].subsystems.as_mut().expect("equipped")
    }
    type Break = fn(&mut RunCheckpoint);
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let crafts = [rich(), coaster(vec![mode(true)]), (state(T0, LEO), None)];
    let env = [environment(&e, &[turin()]), environment(&e, &[]), environment(&e, &[])];
    let (f, p) = (forces(&e, 3), plan(&crafts, 600.0, 60.0, vec![]));
    let mut run = run_of(&p, &f, &env, None).expect("valid plan");
    advance(&mut run, 3);
    let rows: &[(&str, Break)] = &[
        ("none on an equipped craft", |c| c.spacecraft[0].subsystems = None),
        ("some on a bare craft", |c| c.spacecraft[2].subsystems = Some(NONE)),
        ("mode 2 of 2", |c| z_of(c, 0).mode = 2),
        ("no energy with a battery", |c| z_of(c, 0).energy = None),
        ("no data with a store", |c| z_of(c, 0).data = None),
        ("data without a store", |c| z_of(c, 1).data = Some(1.0)),
        ("no temperature with a node", |c| z_of(c, 0).temperature = None),
        ("energy without a battery", |c| z_of(c, 1).energy = Some(1.0)),
        ("temperature without a node", |c| z_of(c, 1).temperature = Some(290.0)),
    ];
    let resume = |c: RunCheckpoint| run_of(&p, &f, &env, Some(c)).err();
    assert_eq!(resume(run.checkpoint()), None, "the unchanged checkpoint");
    for (name, edit) in rows {
        let mut c = run.checkpoint();
        edit(&mut c);
        assert_eq!(resume(c), Some(RunError::InvalidPlan), "{name}");
    }
}
