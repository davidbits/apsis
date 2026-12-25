//! Subsystems in the scenario file against ADR 0050: values, refusals, round trip and `leo-power.toml` run.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::access::Station;
use apsis_core::frame::Geodetic;
use apsis_core::subsystem::{
    Array, Battery, Failure, Mode, Quantity, Rule, Storage, SubsystemState, Subsystems, Thermal,
};
use apsis_core::time::parse_utc;
use apsis_io::scenario::{Format, Scenario, ScenarioError, parse};
use apsis_sim::constraint::{Level, Limit};
use apsis_sim::run::Run;
use apsis_sim::schedule::Event;
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::world::SpacecraftId;
use hifitime::Epoch;
use nalgebra::Vector3;

const FILE: &str = include_str!("../../../scenarios/leo-power.toml");
const LEO: &str = include_str!("../../../scenarios/leo-24h.toml");

fn edited(text: &str, edits: &[(&str, &str)]) -> String {
    edits.iter().fold(text.to_owned(), |text, (from, to)| {
        assert!(text.contains(from), "{from}");
        text.replacen(from, to, 1)
    })
}

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn refusal(text: &str) -> ScenarioError {
    parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}"))
}

fn turin() -> Station {
    let (latitude, longitude) = (45.0_f64.to_radians(), 7.5_f64.to_radians());
    let location = Geodetic { latitude, longitude, height: 300.0 };
    Station { location, mask: vec![(0.0, 5.0_f64.to_radians())], availability: None }
}

fn mode(name: &str, load: f64, data: f64) -> Mode {
    let name = name.to_owned();
    Mode { name, load, data, pointing: None, thrust: true, transmit: true }
}

fn rule(name: &str, level: f64, rising: bool, mode: u16) -> Rule {
    let name = name.to_owned();
    Rule { name, quantity: Quantity::Energy, level, rising, mode: Some(mode) }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_example_loads_to_its_subsystems_state_and_environment() {
    let s = ok(FILE);
    // 1 Wh = 3600 J: 150, 45 and 120 Wh are exactly 540 000, 162 000 and 432 000 J.
    let want = Subsystems {
        array: Some(Array { normal_body: None, area: 1.0, efficiency: 0.3 }),
        battery: Some(Battery { capacity: 540_000.0, charge: 0.95, discharge: 0.95 }),
        storage: Some(Storage { capacity: 8e9, rate: 1e7, power: 30.0, stations: vec![turin()] }),
        thermal: Some(Thermal {
            capacity: 1e4,
            absorptance: 0.3,
            emissivity: 0.8,
            sun_area: 1.0,
            area: 1.0,
        }),
        modes: vec![
            Mode { pointing: Some(-Vector3::x()), ..mode("nominal", 150.0, 2e5) },
            Mode { thrust: false, transmit: false, ..mode("safe", 60.0, 0.0) },
        ],
        rules: vec![rule("low", 162_000.0, false, 1), rule("charged", 432_000.0, true, 0)],
    };
    assert_eq!(s.plan.world.config()[0].subsystems, Some(want));
    let state = SubsystemState {
        mode: 0,
        energy: Some(540_000.0),
        data: Some(0.0),
        temperature: Some(290.0),
    };
    assert_eq!(s.plan.world.state().spacecraft[0].subsystems, Some(state));
    assert_eq!(s.environment.iter().map(|e| e.stations.len()).collect::<Vec<_>>(), [1]);
    assert_eq!(s.physics.subsystem_stations, [vec![turin()]]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_craft_without_subsystems_beside_one_with_them_gets_an_environment_without_stations() {
    let (head, craft) = FILE.split_once("[[spacecraft]]").expect("tables");
    let bare = craft.split_once("[spacecraft.subsystems]").expect("table").0;
    let bare = bare.replace("\"leo\"", "\"bare\"");
    let s = ok(&format!("{head}[[spacecraft]]{bare}[[spacecraft]]{craft}"));
    assert_eq!(s.plan.world.config()[0].subsystems, None);
    assert_eq!(s.plan.world.state().spacecraft[0].subsystems, None);
    assert_eq!(s.environment.iter().map(|e| e.stations.len()).collect::<Vec<_>>(), [0, 1]);
    assert_eq!(s.physics.subsystem_stations, [vec![], vec![turin()]]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn parts_left_out_have_no_state_and_a_pointing_is_normalised() {
    let edits = [
        ("array = {", "# {"),
        ("battery = {", "# {"),
        ("storage = {", "# {"),
        ("thermal = {", "# {"),
        ("[-1.0, 0.0, 0.0]", "[0.0, 3.0, 4.0]"),
    ];
    let text = edited(FILE, &edits);
    let s = ok(text.split_once("rules = [").expect("key").0);
    let got = s.plan.world.config()[0].subsystems.clone().expect("subsystems");
    assert_eq!((got.array, got.battery, got.storage, got.thermal), (None, None, None, None));
    assert_eq!(got.rules, []);
    assert_eq!(got.modes[0].pointing, Some(Vector3::new(0.0, 0.6, 0.8)));
    let state = SubsystemState { mode: 0, energy: None, data: None, temperature: None };
    assert_eq!(s.plan.world.state().spacecraft[0].subsystems, Some(state));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_file_written_back_as_json_loads_equal() {
    let value: toml::Value = toml::from_str(FILE).expect("toml");
    let json = serde_json::to_string(&value).expect("json");
    let (a, b) = (ok(FILE), parse(&json, Format::Json).expect("reloads"));
    assert_eq!(a.plan.world.config(), b.plan.world.config());
    assert_eq!(a.plan.world.state(), b.plan.world.state());
    assert_eq!(a.physics, b.physics);
    assert_eq!(a.environment.len(), b.environment.len());
}

#[test]
fn a_scenario_without_subsystems_has_no_environment_and_serialises_as_before() {
    let s = ok(LEO);
    assert!(s.environment.is_empty() && s.physics.subsystem_stations.is_empty());
    let text = serde_json::to_string(&s.physics).expect("serialises");
    assert!(!text.contains("subsystem"), "{text}");
}

/// `FILE` without its ephemeris, so no dataset is read: valid numbers reach the ephemeris refusal.
fn offline() -> String {
    let edits = [
        ("ephemeris = {", "# {"),
        ("naif_id = 399 }", "naif_id = 399, mu_m3_s2 = 3.986004418e14 }"),
    ];
    edited(FILE, &edits)
}

fn at(utc: &str) -> Epoch {
    parse_utc(utc).expect("utc")
}

/// `FILE` with `keys` added to its spacecraft.
fn with(keys: &str) -> String {
    edited(FILE, &[("[spacecraft.subsystems]", &format!("{keys}\n[spacecraft.subsystems]"))])
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn commands_and_failures_load_to_events_in_epoch_order() {
    let keys = r#"commands = [{ epoch_utc = "2025-03-20T03:00:00Z", mode = "safe" },
  { epoch_utc = "2025-03-20T01:00:00Z", mode = "nominal" }]
failures = [{ epoch_utc = "2025-03-20T05:00:00Z", array_fraction = 0.5 },
  { epoch_utc = "2025-03-20T04:00:00Z", battery_fraction = 0.0 },
  { epoch_utc = "2025-03-20T02:00:00Z", off = "transmitter" },
  { epoch_utc = "2025-03-20T03:00:00Z", off = "thruster" },
  { epoch_utc = "2025-03-20T06:00:00Z", off = "thruster" }]"#;
    // In ET, 06:00 UTC is not 21 600 s after the start to the nanosecond: the run is made to end there.
    let length = (at("2025-03-20T06:00:00Z") - at("2025-03-20T00:00:00Z")).to_seconds();
    let text = edited(&with(keys), &[("21600.0", &format!("{length:?}"))]);
    let id = SpacecraftId(0);
    let hour = |h| at(&format!("2025-03-20T0{h}:00:00Z"));
    let want = [
        Event::Command(id, hour(1), 0),
        Event::Failure(id, hour(2), Failure::Transmitter),
        Event::Command(id, hour(3), 1),
        Event::Failure(id, hour(3), Failure::Thruster),
        Event::Failure(id, hour(4), Failure::Battery(0.0)),
        Event::Failure(id, hour(5), Failure::Array(0.5)),
        Event::Failure(id, hour(6), Failure::Thruster),
    ];
    let s = ok(&text);
    assert_eq!(s.plan.end, hour(6));
    assert_eq!(s.plan.schedule.events(), want);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_loaded_command_changes_the_sampled_mode_at_its_epoch() {
    let s = ok(&with(r#"commands = [{ epoch_utc = "2025-03-20T00:10:00Z", mode = "safe" }]"#));
    let run = Run::with_subsystems(s.plan.clone(), &s.forces, &[], &[], &s.environment, None);
    let mut run = run.expect("valid plan");
    let command = at("2025-03-20T00:10:00Z");
    loop {
        let sample = run.next_sample().expect("propagates").expect("before the command").clone();
        let craft = &sample.spacecraft[0];
        let after = craft.orbit.epoch >= command;
        assert_eq!(craft.subsystems.expect("state").mode, u16::from(after));
        if after {
            break;
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_failure_at_the_start_is_in_force_from_the_first_step() {
    // In sunlight, the array tracking the Sun with no load: E - E0 = eta_c P t, so half the array stores half.
    let edits = [
        ("storage = {", "# {"),
        ("energy_wh = 150.0", "energy_wh = 75.0"),
        ("load_w = 150.0", "load_w = 0.0"),
        (", pointing_rtn = [-1.0, 0.0, 0.0]", ""),
    ];
    let keys = r#"failures = [{ epoch_utc = "2025-03-20T00:00:00Z", array_fraction = 0.5 }]"#;
    let gained = |s: &Scenario| {
        let run = Run::with_subsystems(s.plan.clone(), &s.forces, &[], &[], &s.environment, None);
        let mut run = run.expect("valid plan");
        let mut energy = || {
            let sample = run.next_sample().expect("propagates").expect("a sample");
            sample.spacecraft[0].subsystems.and_then(|z| z.energy).expect("a battery")
        };
        let first = energy();
        energy() - first
    };
    let (whole, half) = (ok(&edited(FILE, &edits)), ok(&edited(&with(keys), &edits)));
    let want = Event::Failure(SpacecraftId(0), at("2025-03-20T00:00:00Z"), Failure::Array(0.5));
    assert_eq!(half.plan.schedule.events(), [want]);
    let full = gained(&whole);
    assert!(full > 0.0, "{full} J");
    let ratio = gained(&half) / full;
    assert!((ratio - 0.5).abs() <= 1e-9, "{ratio}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_battery_failure_at_the_start_that_just_holds_the_energy_loads() {
    // Half of 150 Wh is the 75 Wh held.
    let keys = r#"failures = [{ epoch_utc = "2025-03-20T00:00:00Z", battery_fraction = 0.5 }]"#;
    ok(&edited(&with(keys), &[("energy_wh = 150.0", "energy_wh = 75.0")]));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_command_is_not_counted_as_a_maneuver_of_a_campaign() {
    let text = with(r#"commands = [{ epoch_utc = "2025-03-20T00:10:00Z", mode = "safe" }]"#);
    let variation = r#"{ spacecraft = "leo", maneuver = 0, vary = "magnitude", sigma = 0.1 }"#;
    let text = format!("{text}\n[monte_carlo]\nseed = 1\nvariations = [{variation}]\n");
    let ScenarioError::Invalid { key, reason } = refusal(&text) else { panic!("not Invalid") };
    assert_eq!((&*key, reason), ("monte_carlo.variations[0].maneuver", "is out of range"));
}

/// `FILE` for half an hour with a battery alone under a constant load, and an energy constraint.
fn draining() -> String {
    let edits = [
        ("duration_s = 21600.0", "duration_s = 1800.0"),
        ("array = {", "# {"),
        ("storage = {", "# {"),
    ];
    let limit = "[[constraints]]\nenergy = { name = \"reserve\", spacecraft = \"leo\", at_least_wh = 100.0 }";
    format!("{}\n{limit}\n", edited(FILE, &edits))
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_energy_constraint_in_wh_reaches_the_run_in_j() {
    let s = ok(&draining());
    let Limit::Band(Level::Subsystem(Quantity::Energy), least, most) = s.constraints[0].limit
    else {
        panic!("not an energy band")
    };
    // 1 Wh = 3600 J.
    assert_eq!((least.to_bits(), most), (360_000.0_f64.to_bits(), f64::INFINITY));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_energy_violation_starts_when_the_load_has_drained_to_the_bound() {
    let s = ok(&draining());
    let run = Run::with_subsystems(s.plan.clone(), &s.forces, &[], &[], &s.environment, None);
    let mut run = run.expect("valid plan");
    run.constrain(&s.constraints).expect("the craft has a battery");
    let mut violations = vec![];
    while run.next_sample().expect("propagates").is_some() {
        violations.extend_from_slice(run.violations());
    }
    violations.extend_from_slice(run.violations());
    // E = E0 - P t / eta_d: (540 000 - 360 000) J at 150 W / 0.95 lasts 1140 s.
    let start = violations[0].start.expect("starts inside the run");
    let off = (start - s.plan.world.state().spacecraft[0].orbit.epoch).to_seconds() - 1140.0;
    assert!(off.abs() <= 1e-6, "{off} s");
}

type Edits = &'static [(&'static str, &'static str)];
type Row = (&'static str, Edits, &'static str);

// Each row: its case, the edits of `offline`, the key refused.
#[rustfmt::skip]
const REFUSALS: [Row; 57] = [
    ("no ephemeris", &[], "spacecraft[0].subsystems"),
    ("a body normal", &[("efficiency = 0.3", "efficiency = 0.3, normal_body = [1, 0, 0]")], "spacecraft[0].subsystems.array.normal_body"),
    ("no array area", &[("area_m2 = 1.0, eff", "area_m2 = 0.0, eff")], "spacecraft[0].subsystems.array.area_m2"),
    ("array efficiency above 1", &[("efficiency = 0.3", "efficiency = 1.5")], "spacecraft[0].subsystems.array.efficiency"),
    ("no battery capacity", &[("capacity_wh = 150.0", "capacity_wh = 0.0")], "spacecraft[0].subsystems.battery.capacity_wh"),
    ("no charge efficiency", &[(" charge_efficiency = 0.95", " charge_efficiency = 0.0")], "spacecraft[0].subsystems.battery.charge_efficiency"),
    ("discharge efficiency above 1", &[("discharge_efficiency = 0.95", "discharge_efficiency = 1.5")], "spacecraft[0].subsystems.battery.discharge_efficiency"),
    ("negative energy", &[("energy_wh = 150.0", "energy_wh = -1.0")], "spacecraft[0].subsystems.battery.energy_wh"),
    ("energy above capacity", &[("energy_wh = 150.0", "energy_wh = 151.0")], "spacecraft[0].subsystems.battery.energy_wh"),
    ("no data capacity", &[("capacity_bit = 8e9", "capacity_bit = 0.0")], "spacecraft[0].subsystems.storage.capacity_bit"),
    ("negative rate", &[("rate_bit_s = 1e7", "rate_bit_s = -1.0")], "spacecraft[0].subsystems.storage.rate_bit_s"),
    ("infinite transmitter power", &[("power_w = 30.0", "power_w = inf")], "spacecraft[0].subsystems.storage.power_w"),
    ("negative data", &[("data_bit = 0.0", "data_bit = -1.0")], "spacecraft[0].subsystems.storage.data_bit"),
    ("data above capacity", &[("data_bit = 0.0", "data_bit = 9e9")], "spacecraft[0].subsystems.storage.data_bit"),
    ("an unknown station", &[("stations = [\"turin\"]", "stations = [\"rome\"]")], "spacecraft[0].subsystems.storage.stations"),
    ("a repeated station", &[("stations = [\"turin\"]", "stations = [\"turin\", \"turin\"]")], "spacecraft[0].subsystems.storage.stations"),
    ("no heat capacity", &[("capacity_j_k = 1e4", "capacity_j_k = 0.0")], "spacecraft[0].subsystems.thermal.capacity_j_k"),
    ("no absorptance", &[("absorptance = 0.3", "absorptance = 0.0")], "spacecraft[0].subsystems.thermal.absorptance"),
    ("emissivity above 1", &[("emissivity = 0.8", "emissivity = 2.0")], "spacecraft[0].subsystems.thermal.emissivity"),
    ("no Sun area", &[("sun_area_m2 = 1.0", "sun_area_m2 = 0.0")], "spacecraft[0].subsystems.thermal.sun_area_m2"),
    ("negative radiating area", &[(" area_m2 = 1.0, temp", " area_m2 = -1.0, temp")], "spacecraft[0].subsystems.thermal.area_m2"),
    ("no temperature", &[("temperature_k = 290.0", "temperature_k = 0.0")], "spacecraft[0].subsystems.thermal.temperature_k"),
    ("a repeated mode", &[("name = \"safe\"", "name = \"nominal\"")], "spacecraft[0].subsystems.modes[1].name"),
    ("a mode name with a space", &[("name = \"safe\"", "name = \"safe mode\"")], "spacecraft[0].subsystems.modes[1].name"),
    ("negative load", &[("load_w = 60.0", "load_w = -1.0")], "spacecraft[0].subsystems.modes[1].load_w"),
    ("data rate not a number", &[("data_bit_s = 2e5", "data_bit_s = nan")], "spacecraft[0].subsystems.modes[0].data_bit_s"),
    ("zero pointing", &[("[-1.0, 0.0, 0.0]", "[0.0, 0.0, 0.0]")], "spacecraft[0].subsystems.modes[0].pointing_rtn"),
    ("infinite pointing", &[("[-1.0, 0.0, 0.0]", "[-inf, 0.0, 0.0]")], "spacecraft[0].subsystems.modes[0].pointing_rtn"),
    ("a repeated rule", &[("name = \"charged\"", "name = \"low\"")], "spacecraft[0].subsystems.rules[1].name"),
    ("an empty rule name", &[("name = \"low\"", "name = \"\"")], "spacecraft[0].subsystems.rules[0].name"),
    ("an unknown mode", &[("mode = \"safe\"", "mode = \"sleep\"")], "spacecraft[0].subsystems.rules[0].mode"),
    ("below and above", &[("energy_wh = 45.0 }", "energy_wh = 45.0 }, above = { energy_wh = 46.0 }")], "spacecraft[0].subsystems.rules[0].below"),
    ("neither below nor above", &[("below = { energy_wh = 45.0 }, ", "")], "spacecraft[0].subsystems.rules[0].below"),
    ("energy without a battery", &[("battery = {", "# {")], "spacecraft[0].subsystems.rules[0].below.energy_wh"),
    ("data without storage", &[("storage = {", "# {"), ("energy_wh = 45.0", "data_bit = 45.0")], "spacecraft[0].subsystems.rules[0].below.data_bit"),
    ("temperature without a node", &[("thermal = {", "# {"), ("energy_wh = 45.0", "temperature_k = 45.0")], "spacecraft[0].subsystems.rules[0].below.temperature_k"),
    ("a negative level", &[("energy_wh = 45.0", "energy_wh = -1.0")], "spacecraft[0].subsystems.rules[0].below.energy_wh"),
    ("no gap between the levels", &[("energy_wh = 120.0", "energy_wh = 45.0")], "spacecraft[0].subsystems.rules[1].above"),
    ("commands without subsystems", &[("name = \"leo\"", "name = \"bare\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.0\ninitial_state.cartesian = { position_m = [7e6, 0, 0], velocity_m_s = [0, 7500, 0] }\ncommands = []\n[[spacecraft]]\nname = \"leo\"")], "spacecraft[0].commands"),
    ("failures without subsystems", &[("name = \"leo\"", "name = \"bare\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.0\ninitial_state.cartesian = { position_m = [7e6, 0, 0], velocity_m_s = [0, 7500, 0] }\nfailures = []\n[[spacecraft]]\nname = \"leo\"")], "spacecraft[0].failures"),
    ("a command before the start", &[("[spacecraft.subsystems]", "commands = [{ epoch_utc = \"2025-03-19T23:59:59Z\", mode = \"safe\" }]\n[spacecraft.subsystems]")], "spacecraft[0].commands[0].epoch_utc"),
    ("a command at the start", &[("[spacecraft.subsystems]", "commands = [{ epoch_utc = \"2025-03-20T00:00:00Z\", mode = \"safe\" }]\n[spacecraft.subsystems]")], "spacecraft[0].commands[0].epoch_utc"),
    ("a battery failure at the start below the energy held", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T00:00:00Z\", battery_fraction = 0.5 }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0].battery_fraction"),
    ("two battery failures at the start that together leave too little", &[("energy_wh = 150.0", "energy_wh = 75.0"), ("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T00:00:00Z\", battery_fraction = 0.6 }, { epoch_utc = \"2025-03-20T00:00:00Z\", battery_fraction = 0.6 }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[1].battery_fraction"),
    ("a failure before the start", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-19T23:59:59Z\", off = \"thruster\" }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0].epoch_utc"),
    ("a failure after the end", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T06:00:01Z\", off = \"thruster\" }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0].epoch_utc"),
    ("two commands at one epoch", &[("[spacecraft.subsystems]", "commands = [{ epoch_utc = \"2025-03-20T03:00:00Z\", mode = \"safe\" }, { epoch_utc = \"2025-03-20T03:00:00Z\", mode = \"nominal\" }]\n[spacecraft.subsystems]")], "spacecraft[0].commands[1].epoch_utc"),
    ("a command to an unknown mode", &[("[spacecraft.subsystems]", "commands = [{ epoch_utc = \"2025-03-20T03:00:00Z\", mode = \"sleep\" }]\n[spacecraft.subsystems]")], "spacecraft[0].commands[0].mode"),
    ("an unknown part", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", off = \"array\" }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0].off"),
    ("no transmitter to lose", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", off = \"transmitter\" }]\n[spacecraft.subsystems]"), ("storage = {", "# {")], "spacecraft[0].failures[0].off"),
    ("no array to fail", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", array_fraction = 0.5 }]\n[spacecraft.subsystems]"), ("array = {", "# {")], "spacecraft[0].failures[0].array_fraction"),
    ("no battery to fail", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", battery_fraction = 0.5 }]\n[spacecraft.subsystems]"), ("battery = {", "# {"), ("below = { energy_wh = 45.0 }", "below = { temperature_k = 45.0 }"), ("above = { energy_wh = 120.0 }", "above = { temperature_k = 120.0 }")], "spacecraft[0].failures[0].battery_fraction"),
    ("no failure", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\" }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0]"),
    ("two failures in one entry", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", array_fraction = 0.5, off = \"thruster\" }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0]"),
    ("both fractions", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", array_fraction = 0.5, battery_fraction = 0.5 }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0]"),
    ("a whole array left", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", array_fraction = 1.0 }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0].array_fraction"),
    ("a negative battery fraction", &[("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"2025-03-20T03:00:00Z\", battery_fraction = -0.1 }]\n[spacecraft.subsystems]")], "spacecraft[0].failures[0].battery_fraction"),
];

#[test]
fn each_refusal_is_at_its_key() {
    for (case, edits, key) in REFUSALS {
        let text = edited(&offline(), edits);
        let ScenarioError::Invalid { key: got, .. } = refusal(&text) else {
            panic!("{case}: not Invalid")
        };
        assert_eq!(got, key, "{case}");
    }
    let base = offline();
    let (head, tail) = base.split_once("modes = [").expect("modes");
    let rules = tail.split_once("# A rule").expect("comment").1;
    let ScenarioError::Invalid { key, .. } = refusal(&format!("{head}modes = []\n# A rule{rules}"))
    else {
        panic!("no modes: not Invalid")
    };
    assert_eq!(key, "spacecraft[0].subsystems.modes");
}

// `<stem>.changes.csv` is the changes file, as `<stem>.events.csv` is the events'.
#[test]
fn a_spacecraft_named_changes_is_refused_with_or_without_subsystems() {
    let text = edited(LEO, &[("name = \"leo\"", "name = \"changes\"")]);
    let ScenarioError::Invalid { key, .. } = refusal(&text) else { panic!("not Invalid") };
    assert_eq!(key, "spacecraft[0].name");
}

#[test]
fn a_malformed_epoch_is_a_time_error_at_its_key() {
    let keys = r#"commands = [{ epoch_utc = "noon", mode = "safe" }]
[spacecraft.subsystems]"#;
    let text = edited(&offline(), &[("[spacecraft.subsystems]", keys)]);
    let ScenarioError::Time { key, .. } = refusal(&text) else { panic!("not Time") };
    assert_eq!(key, "spacecraft[0].commands[0].epoch_utc");
}

#[test]
fn unknown_keys_are_refused_by_name() {
    #[rustfmt::skip]
    let rows = [
        ("[spacecraft.subsystems]", "[spacecraft.subsystems]\nstations = [\"turin\"]", "stations"),
        ("efficiency = 0.3", "efficiency = 0.3, x = 1", "x"),
        ("capacity_wh", "capacity_j = 1, capacity_wh", "capacity_j"),
        ("rate_bit_s", "x = 1, rate_bit_s", "x"),
        ("absorptance", "x = 1, absorptance", "x"),
        ("load_w = 150.0", "load = 1, load_w = 150.0", "load"),
        ("mode = \"safe\"", "mode = \"safe\", x = 1", "x"),
        ("energy_wh = 45.0", "energy_j = 45.0", "energy_j"),
        ("[spacecraft.subsystems]", "commands = [{ epoch_utc = \"\", mode = \"safe\", x = 1 }]\n[spacecraft.subsystems]", "x"),
        ("[spacecraft.subsystems]", "failures = [{ epoch_utc = \"\", of = \"thruster\" }]\n[spacecraft.subsystems]", "of"),
    ];
    for (from, to, key) in rows {
        let ScenarioError::Toml(e) = refusal(&edited(&offline(), &[(from, to)])) else {
            panic!("{to}: not a parse error")
        };
        assert!(e.to_string().contains(&format!("`{key}`")), "{e}");
    }
}

// de440s ends in 2150 and `earth_bpc` covers 1970 to 2120 here; pck00011 has no radii for the barycentre 5.
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_ephemeris_must_cover_the_run_and_the_centre_have_radii() {
    #[rustfmt::skip]
    let rows: [Row; 4] = [
        ("a run past the kernels", &[("duration_s = 21600.0", "duration_s = 5e9"), ("stations = [\"turin\"]", "stations = []")], "spacecraft[0].subsystems"),
        ("a run before the orientation", &[("2025-03-20", "1960-03-20")], "spacecraft[0].subsystems.storage.stations"),
        ("a run past the orientation", &[("duration_s = 21600.0", "duration_s = 3.5e9")], "spacecraft[0].subsystems.storage.stations"),
        ("a centre without radii", &[("naif_id = 399", "naif_id = 5")], "spacecraft[0].subsystems"),
    ];
    for (case, edits, key) in rows {
        let ScenarioError::Invalid { key: got, .. } = refusal(&edited(FILE, edits)) else {
            panic!("{case}: not Invalid")
        };
        assert_eq!(got, key, "{case}");
    }
}

// 1960 is inside de440s and before `earth_bpc`: only a station needs the Earth's orientation.
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_craft_without_stations_loads_where_the_earth_orientation_is_unknown() {
    let edits = [("2025-03-20", "1960-03-20"), ("stations = [\"turin\"] }", "stations = [] }")];
    assert_eq!(ok(&edited(FILE, &edits)).environment[0].stations.len(), 0);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_example_enters_safe_mode_and_recovers() {
    let s = ok(FILE);
    let plan = s.plan.clone();
    let run = Run::with_subsystems(plan, &s.forces, &[], &[], &s.environment, None);
    let mut run = run.expect("valid plan");
    let mut changes: Vec<Change> = vec![];
    // Stops at the second: levels set too close would chatter for the rest of the run.
    while changes.len() < 2 && run.next_sample().expect("propagates").is_some() {
        let rules = run.changes().iter().filter(|c| matches!(c.crossing, Crossing::Rule(_)));
        changes.extend(rules.copied());
    }
    let got: Vec<_> = changes.iter().take(2).map(|c| (c.crossing, c.mode)).collect();
    assert_eq!(got, [(Crossing::Rule(0), 1), (Crossing::Rule(1), 0)]);
}
