//! A constraint's margin and a craft's power evaluated from a recorded row (ADR 0057, "Amendment: the run's files",
//! item 3) against closed forms, CSPICE `gfposc` passes and the runs that make the rows. The models are ADR 0050's
//! and ADR 0054's.

use approx::{assert_abs_diff_eq, assert_relative_eq};
use apsis_core::access::{Access, Station};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Quantity, Storage, SubsystemState, Subsystems,
    Sunlight,
};
use apsis_sim::constraint::{self, Constraint, Level, Limit};
use apsis_sim::optimise::Element;
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::subsystem::{Power, power};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::{env, path::Path, sync::Arc};

const EARTH: FrameId = FrameId::EARTH_J2000;
/// J2000 axes about the Sun, NAIF 10: the Sun is at -r, unshadowed.
const SUN_CENTRED: FrameId = FrameId { centre: 10, orientation: 1 };
/// IAU 2012 Resolution B2, m.
const AU: f64 = 149_597_870_700.0;
/// The flux at 1 AU, W/m^2: 3.828e26 W (IAU 2015 B3) / (4 pi AU^2).
const FLUX: f64 = 1_361.166_465_408_575_3;
/// An array of 2 m^2 and eta 0.3 facing the Sun at 1 AU, W: eta A `FLUX` = 0.3 x 2 = 0.6 `FLUX`, 816.699879245145.
const P: f64 = 0.6 * FLUX;
/// The start of the runs, ET s (`access_passes.csv`).
const T0: f64 = 802_048_000.0;
const ID: SpacecraftId = SpacecraftId(0);
const OTHER: SpacecraftId = SpacecraftId(1);
const PASSES: &str = include_str!("../../apsis-core/tests/data/access_passes.csv");
/// The passes' craft (`access_reference.py`).
const TURIN: [f64; 6] = [
    5_896_957.499_957_076,
    3_404_609.999_999_999_5,
    0.0,
    -2_388.063_276_978_523,
    4_136.246_927_416_231,
    6_025.971_999_802_136,
];

fn after(t: f64) -> Epoch {
    Epoch::from_et_seconds(T0) + Duration::from_seconds(t)
}

fn state(t: f64, frame: FrameId, position: [f64; 3], velocity: [f64; 3]) -> State {
    State { epoch: after(t), frame, position: position.into(), velocity: velocity.into() }
}

fn turin_orbit() -> State {
    let [x, y, z, u, v, w] = TURIN;
    state(0.0, EARTH, [x, y, z], [u, v, w])
}

/// A recorded row of a craft: its orbit and, if it has subsystems, their state.
fn row(orbit: State, subsystems: Option<SubsystemState>) -> SpacecraftState {
    SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems,
        control: None,
        phase: Phase::Free,
    }
}

/// A plan from `T0` for `end` s, sampled every `output` s, of one craft per row (DOP853 at rtol = atol = 1e-13).
fn plan(
    crafts: &[(Option<Subsystems>, SpacecraftState)],
    end: f64,
    output: f64,
    events: Vec<Event>,
) -> Plan {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 };
    let config = crafts.iter().map(|(subsystems, _)| SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: subsystems.clone(),
        control: None,
        vehicle: None,
    });
    let spacecraft = crafts.iter().map(|c| c.1).collect();
    let world = World::new(config.collect(), WorldState { spacecraft });
    Plan {
        world: world.expect("parts match their states"),
        end: after(end),
        output: Duration::from_seconds(output),
        schedule: Schedule::new(events),
    }
}

fn point_mass(mu: f64) -> Vec<Vec<Box<dyn ForceModel>>> {
    vec![vec![Box::new(PointMass { mu })]]
}

/// The rows of a run of one craft around the Earth.
fn rows(e: &Ephemeris, plan: &Plan, env: &[Environment]) -> Vec<SpacecraftState> {
    let forces = point_mass(e.gm(399).expect("GM"));
    let run = Run::with_subsystems(plan.clone(), &forces, &[], &[], env, None);
    let (mut run, mut rows) = (run.expect("valid plan"), vec![]);
    while let Some(world) = run.next_sample().expect("propagates") {
        rows.push(world.spacecraft[0]);
    }
    rows
}

fn ephemeris(kernels: &[&str]) -> Arc<Ephemeris> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let spk: Vec<_> = kernels.iter().map(|k| var(k)).collect();
    let paths: Vec<_> = spk.iter().map(Path::new).collect();
    let loaded = Ephemeris::load(&paths, Path::new(&var("GM_DE440")), Path::new(&var("PCK00011")));
    Arc::new(loaded.expect("kernels load"))
}

fn turin() -> Station {
    let location = Geodetic {
        latitude: 45.0_f64.to_radians(),
        longitude: 7.5_f64.to_radians(),
        height: 300.0,
    };
    Station { location, mask: vec![(0.0, 0.0)], availability: None }
}

fn environment(e: &Arc<Ephemeris>, centre: i32, stations: &[Station]) -> Environment {
    let access = stations.iter().map(|s| Access::new(e.clone(), s.clone())).collect();
    Environment { sunlight: Sunlight::new(e.clone(), centre).expect("radii"), stations: access }
}

fn mode(load: f64, pointing: Option<Vector3<f64>>) -> Mode {
    Mode { name: "m".into(), load, data: 0.0, pointing, thrust: true, transmit: true }
}

fn parts(array: Option<Array>, battery: Option<Battery>, modes: Vec<Mode>) -> Subsystems {
    Subsystems { array, battery, storage: None, thermal: None, modes, rules: vec![] }
}

/// 2 m^2 at eta 0.3: `P` W at 1 AU.
const ARRAY: Array = Array { normal_body: None, area: 2.0, efficiency: 0.3 };

/// Charges at 0.9, discharges at 0.8.
fn battery(capacity: f64) -> Battery {
    Battery { capacity, charge: 0.9, discharge: 0.8 }
}

fn energy(joules: f64) -> SubsystemState {
    SubsystemState { mode: 0, energy: Some(joules), data: None, temperature: None }
}

/// `radius` m from the Sun along +y, moving along -x: R = +y, T = -x, N = +z, the Sun along -R.
fn heliocentric(t: f64, radius: f64) -> State {
    state(t, SUN_CENTRED, [0.0, radius, 0.0], [-3e4, 0.0, 0.0])
}

/// `power` of a craft with `c`, its row `z` at 1 AU and `t` s, in a plan with the failures `events`.
fn at_one_au(
    env: &Environment,
    c: &Subsystems,
    events: &[Event],
    t: f64,
    z: SubsystemState,
) -> Power {
    let start = row(heliocentric(0.0, AU), Some(z));
    let p = plan(&[(Some(c.clone()), start)], 1e4, 60.0, events.to_vec());
    power(&p, ID, env, &row(heliocentric(t, AU), Some(z))).expect("subsystems")
}

#[test]
#[ignore = "dataset: de440s"]
fn array_power_is_the_flux_times_eta_area_and_the_cosine_to_the_sun() {
    // P_a = eta A L / (4 pi d^2) max(0, cos) (ADR 0050). About the Sun d = |r| and the craft is lit. `None` tracks
    // the Sun; else the normal is in RTN, here R = +y, T = -x, N = +z with the Sun along -R: -R faces it, (-1/2,
    // sqrt(3)/2, 0) is 60 degrees off, +R is behind, T and N are edge-on. Twice as far gives a quarter. P's rounding:
    // 1e-12 relative; 1e-9 W for a zero.
    let env = environment(&ephemeris(&["DE440S"]), 10, &[]);
    let sixty = Vector3::new(-0.5, 0.75_f64.sqrt(), 0.0);
    let cases = [
        (AU, None, P),
        (AU, Some(-Vector3::x()), P),
        (AU, Some(sixty), P / 2.0),
        (AU, Some(Vector3::x()), 0.0),
        (AU, Some(Vector3::y()), 0.0),
        (AU, Some(Vector3::z()), 0.0),
        (2.0 * AU, None, P / 4.0),
    ];
    for (radius, pointing, expected) in cases {
        let c = parts(Some(ARRAY), None, vec![mode(100.0, pointing)]);
        let z = SubsystemState { energy: None, ..energy(0.0) };
        let s = row(heliocentric(0.0, radius), Some(z));
        let p = plan(&[(Some(c), s)], 1e4, 60.0, vec![]);
        let got = power(&p, ID, &env, &s).expect("subsystems").array.expect("an array");
        assert_relative_eq!(got, expected, max_relative = 1e-12, epsilon = 1e-9);
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn in_the_umbra_the_array_gives_nothing_and_the_battery_discharges() {
    // 7000 km from the Earth's centre along the line to the Sun, behind it: the whole disc is covered, P_a = 0 and
    // E' = -100 / 0.8 = -125 W. In front of the Earth, the control: 0.6 FLUX (AU / d)^2 with d the geometric distance,
    // good to 1e-6 relative against the apparent Sun's.
    let e = ephemeris(&["DE440S"]);
    let env = environment(&e, 399, &[]);
    let sun = e.state(10, EARTH, after(0.0)).expect("Sun").position;
    let side = sun.cross(&Vector3::z()).normalize() * 7.5e3;
    let c = parts(Some(ARRAY), Some(battery(1e6)), vec![mode(100.0, None)]);
    let at = |along: f64| {
        let r: [f64; 3] = (sun.normalize() * along).into();
        let s = row(state(0.0, EARTH, r, side.into()), Some(energy(5e5)));
        let p = plan(&[(Some(c.clone()), s)], 1e4, 60.0, vec![]);
        power(&p, ID, &env, &s).expect("subsystems")
    };
    let dark = at(-7e6);
    assert_eq!(dark.array, Some(0.0));
    assert_abs_diff_eq!(dark.battery.expect("a battery"), -125.0, epsilon = 1e-9);
    let d = sun.norm() - 7e6;
    assert_relative_eq!(
        at(7e6).array.expect("an array"),
        P * (AU / d).powi(2),
        max_relative = 1e-6
    );
}

#[test]
#[ignore = "dataset: de440s"]
fn array_failures_at_or_before_the_rows_epoch_scale_its_power() {
    // ADR 0050 item 8: a row reads the state after the failures at its epoch. The craft keeps 1/2 at 1000 s, 1/2 of
    // that at 2000 s and nothing at 3000 s; another craft's failure at 500 s is not its own. With nothing left the
    // battery gives the 100 W load: -125 W.
    let env = environment(&ephemeris(&["DE440S"]), 10, &[]);
    let fail = |id, t, f| Event::Failure(id, after(t), Failure::Array(f));
    let events = vec![
        fail(OTHER, 500.0, 0.0),
        fail(ID, 1000.0, 0.5),
        fail(ID, 2000.0, 0.5),
        fail(ID, 3000.0, 0.0),
    ];
    let c = parts(Some(ARRAY), Some(battery(1e6)), vec![mode(100.0, None)]);
    let s = row(heliocentric(0.0, AU), Some(energy(5e5)));
    let p = plan(&[(Some(c.clone()), s), (Some(c), s)], 1e4, 60.0, events);
    let cases = [(999.0, 1.0), (1000.0, 0.5), (1999.0, 0.5), (2000.0, 0.25), (3000.0, 0.0)];
    for (t, left) in cases {
        let got = power(&p, ID, &env, &row(heliocentric(t, AU), s.subsystems)).expect("subsystems");
        assert_relative_eq!(got.array.expect("an array"), left * P, max_relative = 1e-12);
    }
    let last = power(&p, ID, &env, &row(heliocentric(3000.0, AU), s.subsystems));
    let rate = last.and_then(|x| x.battery).expect("a battery");
    assert_abs_diff_eq!(rate, -125.0, epsilon = 1e-9);
}

#[test]
#[ignore = "dataset: de440s"]
fn battery_rate_is_that_of_the_rows_mode_and_zero_held_at_a_bound() {
    // P_n = P - load; E' = 0.9 P_n, or P_n / 0.8 below 0; 0 at a bound it would pass, not at one it leaves (ADR 0050).
    // Mode 0, 100 W: 0.9 x 716.699879245145 = 645.029891320631 W. Mode 1, 1000 W: -183.300120754855 / 0.8 =
    // -229.125150943569 W. C = 1 MJ. P's rounding of 1e-12 relative: 2e-9 W.
    let env = environment(&ephemeris(&["DE440S"]), 10, &[]);
    let c = parts(Some(ARRAY), Some(battery(1e6)), vec![mode(100.0, None), mode(1000.0, None)]);
    let (charge, drain) = (645.029_891_320_631, -229.125_150_943_569);
    let cases = [
        (0, 5e5, charge),
        (0, 1e6, 0.0),
        (0, 0.0, charge),
        (1, 5e5, drain),
        (1, 0.0, 0.0),
        (1, 1e6, drain),
    ];
    for (mode, joules, expected) in cases {
        let got = at_one_au(&env, &c, &[], 0.0, SubsystemState { mode, ..energy(joules) });
        let rate = got.battery.expect("a battery");
        assert_abs_diff_eq!(rate, expected, epsilon = 2e-9);
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_failed_battery_is_full_at_the_capacity_it_keeps() {
    // 1 MJ keeps 1/2 from 1000 s: 5e5 J charges before, 0.9 x (P - 100) = 645.029891320631 W, and is full from then
    // on. Keeping nothing, E = 0 is both bounds: neither charge nor, with no array left, discharge.
    let env = environment(&ephemeris(&["DE440S"]), 10, &[]);
    let c = parts(Some(ARRAY), Some(battery(1e6)), vec![mode(100.0, None)]);
    let fail = |f| Event::Failure(ID, after(1000.0), f);
    let half = [fail(Failure::Battery(0.5))];
    let rate = |events: &[Event], t, joules| {
        at_one_au(&env, &c, events, t, energy(joules)).battery.expect("a battery")
    };
    assert_abs_diff_eq!(rate(&half, 999.0, 5e5), 645.029_891_320_631, epsilon = 2e-9);
    assert_abs_diff_eq!(rate(&half, 1000.0, 5e5), 0.0);
    let none = fail(Failure::Battery(0.0));
    assert_abs_diff_eq!(rate(&[none], 1000.0, 0.0), 0.0);
    assert_abs_diff_eq!(rate(&[none, fail(Failure::Array(0.0))], 1000.0, 0.0), 0.0);
}

#[test]
#[ignore = "dataset: de440s"]
fn a_part_the_craft_lacks_has_no_power() {
    // An array alone: `P` W at 1 AU. A battery alone: -100 / 0.8 = -125 W. Neither: subsystems all the same.
    let env = environment(&ephemeris(&["DE440S"]), 10, &[]);
    let modes = || vec![mode(100.0, None)];
    let bare = SubsystemState { energy: None, ..energy(0.0) };
    let got = at_one_au(&env, &parts(Some(ARRAY), None, modes()), &[], 0.0, bare);
    assert_eq!(got.battery, None);
    assert_relative_eq!(got.array.expect("an array"), P, max_relative = 1e-12);
    let got = at_one_au(&env, &parts(None, Some(battery(1e6)), modes()), &[], 0.0, energy(5e5));
    assert_eq!(got.array, None);
    assert_abs_diff_eq!(got.battery.expect("a battery"), -125.0, epsilon = 1e-9);
    let got = at_one_au(&env, &parts(None, None, modes()), &[], 0.0, bare);
    assert_eq!(got, Power { array: None, battery: None });
}

#[test]
#[ignore = "dataset: de440s"]
fn a_craft_without_subsystems_or_unknown_has_no_power() {
    let env = environment(&ephemeris(&["DE440S"]), 10, &[]);
    let c = parts(Some(ARRAY), Some(battery(1e6)), vec![mode(100.0, None)]);
    let equipped = row(heliocentric(0.0, AU), Some(energy(5e5)));
    let bare = row(heliocentric(0.0, AU), None);
    let p = plan(&[(Some(c), equipped), (None, bare)], 1e4, 60.0, vec![]);
    assert_eq!(power(&p, OTHER, &env, &bare), None);
    assert_eq!(power(&p, SpacecraftId(2), &env, &equipped), None);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn battery_rate_includes_the_transmitter_only_while_it_downlinks() {
    // No array, load 100 W, transmitter 30 W, eta_d 0.8: -162.5 W in a contact of a working transmitter in a mode that
    // transmits, else -125 W. Turin's first mask-0 pass is CSPICE gfposc's (`access_passes.csv`), 537.2 to 1205.2 s;
    // rows every 60 s to 1200 s. A command at 700 s sets a silent mode; in the other plan the transmitter fails at
    // 800 s.
    let e = ephemeris(&["DE440S", "EARTH_BPC"]);
    let env = [environment(&e, 399, &[turin()])];
    let pass = PASSES.lines().find_map(|l| l.strip_prefix("399901.0,0.0,")).expect("a pass");
    let (rise, set) = pass.split_once(',').expect("two edges");
    let [rise, set] = [rise, set].map(|x| x.parse::<f64>().expect("number"));
    let modes = vec![mode(100.0, None), Mode { transmit: false, ..mode(100.0, None) }];
    let storage = Storage { capacity: 8e9, rate: 1e5, power: 30.0, stations: vec![turin()] };
    let c = Subsystems { storage: Some(storage), ..parts(None, Some(battery(4e6)), modes) };
    let z = SubsystemState { data: Some(0.0), ..energy(2e6) };
    for (event, stops) in [
        (Event::Command(ID, after(700.0), 1), 700.0),
        (Event::Failure(ID, after(800.0), Failure::Transmitter), 800.0),
    ] {
        let p = plan(&[(Some(c.clone()), row(turin_orbit(), Some(z)))], 1200.0, 60.0, vec![event]);
        let rows = rows(&e, &p, &env);
        assert_eq!(rows.len(), 21);
        for (k, s) in rows.iter().enumerate() {
            let t = 60.0 * f64::from(u8::try_from(k).expect("21 rows"));
            let on = rise < t && t < set && t < stops;
            let got = power(&p, ID, &env[0], s).expect("subsystems").battery.expect("a battery");
            assert_abs_diff_eq!(got, if on { -162.5 } else { -125.0 }, epsilon = 1e-9);
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_runs_full_and_empty_rows_have_no_battery_power() {
    // A Sun-tracking array of 0.3 m^2 (eta 1, about 408 W), load 100 W, for 6000 s with an eclipse from about 2450 s;
    // 100 kJ, of which 1/2 is kept from 1000 s. The run holds E at exactly kC or 0, where the net power would pass
    // the bound; elsewhere E' = 0.9 P_n, or P_n / 0.8 below 0, P_n = the row's array power - 100 W.
    let e = ephemeris(&["DE440S"]);
    let env = [environment(&e, 399, &[])];
    let array = Some(Array { normal_body: None, area: 0.3, efficiency: 1.0 });
    let c = parts(array, Some(battery(1e5)), vec![mode(100.0, None)]);
    let failure = Event::Failure(ID, after(1000.0), Failure::Battery(0.5));
    let p = plan(&[(Some(c), row(turin_orbit(), Some(energy(5e4))))], 6000.0, 60.0, vec![failure]);
    let (mut full, mut empty, mut dark) = (0, 0, 0);
    for s in rows(&e, &p, &env) {
        let capacity = if s.orbit.epoch < after(1000.0) { 1e5 } else { 5e4 };
        let joules = s.subsystems.and_then(|z| z.energy).expect("energy");
        let got = power(&p, ID, &env[0], &s).expect("subsystems");
        let [array, rate] = [got.array, got.battery].map(|x| x.expect("both parts"));
        let net = array - 100.0;
        let expected = if joules >= capacity && net > 0.0 {
            full += 1;
            0.0
        } else if joules <= 0.0 && net < 0.0 {
            empty += 1;
            0.0
        } else if net < 0.0 {
            net / 0.8
        } else {
            net * 0.9
        };
        dark += u32::from(array <= 0.0);
        assert_abs_diff_eq!(rate, expected, epsilon = 1e-9);
    }
    assert!(full >= 20 && empty >= 5 && dark >= 20, "{full} full, {empty} empty, {dark} dark");
}

#[test]
#[ignore = "dataset: de440s"]
fn energy_slope_between_rows_is_the_battery_power_at_them() {
    // An array of 0.3 m^2 (eta 1) facing the zenith, load 100 W, E from 1 MJ of 4 MJ, rows every h = 5 s to 2400 s,
    // before the eclipse. Pairs of rows with cos = r . s / |r||s| above 0.5 at both (charging, about 408 cos - 100 W) or
    // below -0.01 (the array behind, -125 W) hold no kink and no bound. (E1 - E0) / h against (E'0 + E'1) / 2: the
    // trapezoid's h^2 / 12 max|E'''| with E''' = the second derivative of E', at most 0.9 x 408.4 n^2 = 4.5e-4 W/s^2
    // (n^2 = mu / a^3 = 1.23e-6 s^-2): 9.4e-4 W. Each E has Simpson's error of the run's substep of at most 60 s,
    // 60^5 / 2880 x 0.9 x 408.4 n^4 = 1.5e-4 J, 6e-5 W over 5 s. Sum 1e-3 W.
    // The array itself, where charging: 0.3 FLUX (AU / d)^2 cos with the geometric Sun; the apparent one is turned by
    // v / c = 1e-4 rad, at cos 0.5 a change of 1e-4 tan 60 = 1.7e-4: 3e-4 relative.
    let e = ephemeris(&["DE440S"]);
    let env = [environment(&e, 399, &[])];
    let array = Some(Array { normal_body: None, area: 0.3, efficiency: 1.0 });
    let c = parts(array, Some(battery(4e6)), vec![mode(100.0, Some(Vector3::x()))]);
    let p = plan(&[(Some(c), row(turin_orbit(), Some(energy(1e6))))], 2400.0, 5.0, vec![]);
    let read: Vec<_> = rows(&e, &p, &env)
        .iter()
        .map(|s| {
            let sun = e.state(10, EARTH, s.orbit.epoch).expect("Sun").position - s.orbit.position;
            let cos = s.orbit.position.normalize().dot(&sun.normalize());
            let joules = s.subsystems.and_then(|z| z.energy).expect("energy");
            let got = power(&p, ID, &env[0], s).expect("subsystems");
            if cos > 0.5 {
                let expected = 0.3 * FLUX * (AU / sun.norm()).powi(2) * cos;
                assert_relative_eq!(got.array.expect("array"), expected, max_relative = 3e-4);
            }
            (cos, joules, got.battery.expect("a battery"))
        })
        .collect();
    let (mut charging, mut behind) = (0, 0);
    for pair in read.windows(2) {
        let [(c0, e0, p0), (c1, e1, p1)] = [pair[0], pair[1]];
        if c0.min(c1) > 0.5 {
            charging += 1;
        } else if c0.max(c1) < -0.01 {
            behind += 1;
        } else {
            continue;
        }
        assert_abs_diff_eq!((e1 - e0) / 5.0, f64::midpoint(p0, p1), epsilon = 1e-3);
    }
    assert!(charging >= 100 && behind >= 10, "{charging} charging, {behind} behind");
}

/// Craft 0 far from the origin and craft 1 with its position `r` m and its velocity `v` m/s.
fn world(r: [f64; 3], v: [f64; 3], z: Option<SubsystemState>) -> WorldState {
    let other = state(0.0, EARTH, [2e7, 0.0, 0.0], [0.0, 4e3, 0.0]);
    let own = state(0.0, EARTH, r, v);
    WorldState { spacecraft: vec![row(other, None), row(own, z)] }
}

/// The margin of craft 1 in bands about its level's value `q`: inside, on and outside each bound, and one-sided.
fn check_bands(level: Level, world: &WorldState, q: f64, d: f64, tolerance: f64) {
    let cases = [
        (q - 2.0 * d, q + 3.0 * d, 2.0 * d),
        (q - 3.0 * d, q + 2.0 * d, 2.0 * d),
        (q, q + d, 0.0),
        (q - d, q, 0.0),
        (q + d, q + 3.0 * d, -d),
        (q - 3.0 * d, q - d, -d),
        (f64::NEG_INFINITY, q + d, d),
        (f64::NEG_INFINITY, q - d, -d),
        (q - d, f64::INFINITY, d),
        (q + d, f64::INFINITY, -d),
    ];
    for (min, max, expected) in cases {
        let got = constraint::margin(&level, min, max, OTHER, world).expect("a value");
        assert!((got - expected).abs() <= tolerance, "{level:?} [{min}, {max}]: {got}, {expected}");
    }
}

#[test]
fn altitude_margin_is_the_distance_to_the_nearer_bound() {
    // |r| = 1.4e6 |(3, 4, 0)| = 7e6 m, exact in f64; above 6e6 m: q = 1e6 m, and every difference is exact.
    let w = world([4.2e6, 5.6e6, 0.0], [0.0, 0.0, 7.5e3], None);
    check_bands(Level::Altitude(6e6), &w, 1e6, 1e5, 0.0);
}

#[test]
fn element_margins_are_of_the_osculating_orbit() {
    // At perigee, r = rp on x and v normal to it, v^2 = mu (1 + e) / rp, tilted by i about x: a = rp / (1 - e) =
    // 7e6 / 0.9 = 7 777 777.777... m, e = 0.1, i = pi / 6. Rounding: a few ulps of a (1e-9 m), e and i (1e-16).
    let (mu, rp, ecc) = (3.986_004_418e14_f64, 7e6, 0.1);
    let speed = (mu * (1.0 + ecc) / rp).sqrt();
    let (sin, cos) = std::f64::consts::FRAC_PI_6.sin_cos();
    let w = world([rp, 0.0, 0.0], [0.0, speed * cos, speed * sin], None);
    let level = |element| Level::Element(element, mu);
    check_bands(level(Element::SemiMajorAxis), &w, 7e7 / 9.0, 1e3, 1e-6);
    check_bands(level(Element::Eccentricity), &w, ecc, 0.01, 1e-12);
    check_bands(level(Element::Inclination), &w, std::f64::consts::FRAC_PI_6, 0.01, 1e-12);
}

#[test]
fn range_margin_is_of_the_distance_to_the_named_craft() {
    // Craft 1 less craft 0 at (2e7, 0, 0) is (3, 4, 12) km: 13 km, exact in f64.
    let w = world([2.0003e7, 4e3, 1.2e4], [0.0, 4e3, 0.0], None);
    check_bands(Level::Range(ID), &w, 1.3e4, 100.0, 0.0);
}

#[test]
fn subsystem_margins_are_of_the_rows_stored_quantities() {
    let z =
        SubsystemState { mode: 0, energy: Some(5e5), data: Some(2e6), temperature: Some(290.0) };
    let w = world([7e6, 0.0, 0.0], [0.0, 7.5e3, 0.0], Some(z));
    check_bands(Level::Subsystem(Quantity::Energy), &w, 5e5, 1e3, 0.0);
    check_bands(Level::Subsystem(Quantity::Data), &w, 2e6, 1e3, 0.0);
    check_bands(Level::Subsystem(Quantity::Temperature), &w, 290.0, 5.0, 0.0);
}

#[test]
fn a_margin_of_what_the_world_lacks_is_none() {
    // Craft 0 has no subsystems, craft 1 a battery only; there is no craft 2.
    let w = world([7e6, 0.0, 0.0], [0.0, 7.5e3, 0.0], Some(energy(5e5)));
    let (mu, absent) = (3.986_004_418e14, SpacecraftId(2));
    let stored = Level::Subsystem;
    let cases = [
        (Level::Altitude(6.4e6), absent),
        (Level::Element(Element::Eccentricity, mu), absent),
        (Level::Range(ID), absent),
        (Level::Range(absent), OTHER),
        (stored(Quantity::Energy), absent),
        (stored(Quantity::Energy), ID),
        (stored(Quantity::Data), OTHER),
        (stored(Quantity::Temperature), OTHER),
    ];
    for (level, own) in cases {
        assert_eq!(constraint::margin(&level, 0.0, 1.0, own, &w), None, "{level:?} of {own:?}");
    }
}

#[test]
fn a_runs_rows_are_below_their_band_bound_exactly_during_its_violation() {
    // Two-body, a = rp / 0.9, e = 0.1, from perigee. Altitude above 6.4e6 m at most 1e6 m: |r| passes 7.4e6 m at
    // cos E = (1 - r / a) / e, t = (E - e sin E) sqrt(a^3 / mu) = 1060.6087 s, and is above it until past the end at
    // 3000 s (apogee 3413 s). Rows every 60 s: 1020 s is before, 1080 s after. 1e-3 s: the integrator's 1e-13.
    let mu = 3.986_004_418e14_f64;
    let speed = (mu * 1.1 / 7e6).sqrt();
    let orbit = state(0.0, EARTH, [7e6, 0.0, 0.0], [0.0, speed, 0.0]);
    let p = plan(&[(None, row(orbit, None))], 3000.0, 60.0, vec![]);
    let (level, min, max) = (Level::Altitude(6.4e6), 0.0, 1e6);
    let constraints = [Constraint { spacecraft: ID, limit: Limit::Band(level, min, max) }];
    let forces = point_mass(mu);
    let mut run = Run::new(p, &forces, &[], &[]).expect("valid plan");
    run.constrain(&constraints).expect("valid constraint");
    let (mut margins, mut violations) = (vec![], vec![]);
    loop {
        let sample = run.next_sample().expect("propagates").cloned();
        violations.extend(run.violations().to_vec());
        let Some(world) = sample else { break };
        let got = constraint::margin(&level, min, max, ID, &world).expect("a value");
        margins.push((world.spacecraft[0].orbit.epoch, got));
    }
    assert_eq!(violations.len(), 1);
    let start = violations[0].start.expect("starts inside the run");
    assert_abs_diff_eq!((start - after(0.0)).to_seconds(), 1_060.608_7, epsilon = 1e-3);
    assert_eq!((margins.len(), violations[0].end), (51, None));
    for (k, &(epoch, got)) in margins.iter().enumerate() {
        assert_eq!(got < 0.0, epoch > start, "row {k}: {got}");
        assert!(got.abs() > 0.0, "row {k}: {got}");
    }
}
