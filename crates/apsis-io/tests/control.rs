//! `[spacecraft.control]` in the scenario file against ADR 0053: its Decision's block ("the block"), "Amendment: the
//! controller" item 1 and "Amendment: the loop" item 3. A value in other units than the file's is compared to 1e-14
//! relative: a conversion rounds each of its two or three operations by at most 1.1e-16.
//!
//! Where the ADR names no key or rule, these tests assume, as the lead decided (T-0406):
//! - the `"mode"` target is `target = { mode = [axis, to] }`, its second axis written as one of `align`'s;
//! - the array's normal is `array = { .., normal_body = [x, y, z] }`;
//! - a refusal's key is `spacecraft[0].control` followed by the file's path: `.law.*`, `.sensors.*`, `.wheels[i].*`,
//!   `.couples[j].*`, `.rcs_propellant_kg`, `.dump.*` or `.target`; a failure's is `spacecraft[0].failures[0].wheel`
//!   or `.couple`;
//! - a control without an ephemeris is refused at `control`;
//! - |`speed0_rpm`| over `speed_rpm` is over its limit;
//! - a wheel's initial momentum is h = `J_s (speed0 + g . w0)`, its speed being relative to the body;
//! - degrees become radians by `f64::to_radians`, which the comparison bit for bit with a plan built in code needs.
//!
//! Tests that read the ephemeris are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::access::Station;
use apsis_core::control::{
    Axis, Control, ControlState, Couple, Direction, Dump, Law, Sensors, Target, Wheel,
};
use apsis_core::frame::Geodetic;
use apsis_core::subsystem::Failure;
use apsis_core::time::parse_utc;
use apsis_io::scenario::{Format, Scenario, ScenarioError, parse, rewrite};
use apsis_sim::optimise::{Solution, Status};
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::Event;
use apsis_sim::snapshot::digest;
use apsis_sim::world::{SpacecraftId, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use std::f64::consts::PI;

const ID: SpacecraftId = SpacecraftId(0);
const HEAD: &str = r#"schema = 2
epoch_utc = "2025-03-20T00:00:00Z"
duration_s = 600.0
output_step_s = 60.0
frame_orientation = 1
central_body = { naif_id = 399 }
forces = ["point_mass"]
ephemeris = { kernels = ["de440s", "earth_bpc"], gm = "gm_de440", pck = "pck00011" }
stations = [{ name = "turin", latitude_deg = 45.0, longitude_deg = 7.5, height_m = 300.0, min_elevation_deg = 5.0 }]
integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }
"#;
const CRAFT: &str = r#"[[spacecraft]]
name = "leo"
dry_mass_kg = 500.0
propellant_mass_kg = 0.0
initial_state.keplerian = { semi_major_axis_m = 6878000.0, eccentricity = 0.0, inclination_deg = 51.6,
  raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }
inertia_kg_m2 = [[100.0, 0.0, 0.0], [0.0, 150.0, 0.0], [0.0, 0.0, 200.0]]
attitude = { quaternion = [0.0, 0.0, 0.0, 1.0], rate_deg_s = [0.0, 0.0, 0.0] }
"#;
/// Three wheels on `rtn` with noise: the whole control of the run compared with one built in code.
const WHEELED: &str = r"[spacecraft.control]
law = { period_s = 0.5, regulator = { bandwidth_rad_s = 0.05, damping = 0.7 } }
target = { rtn = [0.0, 0.0, 0.0, 1.0] }
sensors = { attitude_deg = 0.001, rate_deg_s = 1e-4, bias_deg_s = [0.01, -0.02, 0.03], seed = 7 }
wheels = [
  { axis = [1.0, 0.0, 0.0], inertia_kg_m2 = 0.05, torque_n_m = 0.2, speed_rpm = 6000, speed0_rpm = 0 },
  { axis = [0.0, 1.0, 0.0], inertia_kg_m2 = 0.04, torque_n_m = 0.3, speed_rpm = 5000, speed0_rpm = 0 },
  { axis = [0.0, 0.0, 1.0], inertia_kg_m2 = 0.03, torque_n_m = 0.4, speed_rpm = 3000, speed0_rpm = 0 },
]
rcs_propellant_kg = 0.0
";
/// Added to [`WHEELED`]: couples of 1 N m about z, -z, x, -x, y and -y, and dumping by them.
const THRUSTERS: &str = r"couples = [
  { position_m = [0.5, 0.0, 0.0], force_n = [0.0, 1.0, 0.0], isp_s = 220.0, min_on_ms = 20 },
  { position_m = [0.0, 0.5, 0.0], force_n = [1.0, 0.0, 0.0], isp_s = 220.0, min_on_ms = 20 },
  { position_m = [0.0, 0.5, 0.0], force_n = [0.0, 0.0, 1.0], isp_s = 220.0, min_on_ms = 20 },
  { position_m = [0.0, 0.0, 0.5], force_n = [0.0, 1.0, 0.0], isp_s = 220.0, min_on_ms = 20 },
  { position_m = [0.0, 0.0, 0.5], force_n = [1.0, 0.0, 0.0], isp_s = 220.0, min_on_ms = 20 },
  { position_m = [0.5, 0.0, 0.0], force_n = [0.0, 0.0, 1.0], isp_s = 220.0, min_on_ms = 20 },
]
dump = { above = 0.8, below = 0.2, gain_s = 0.01 }
";
const RTN: &str = "target = { rtn = [0.0, 0.0, 0.0, 1.0] }";
const REGULATOR: &str = "regulator = { bandwidth_rad_s = 0.05, damping = 0.7 }";

fn edited(text: &str, edits: &[(&str, &str)]) -> String {
    edits.iter().fold(text.to_owned(), |text, (from, to)| {
        assert!(text.contains(from), "fixture lacks `{from}`");
        text.replacen(from, to, 1)
    })
}

/// One craft with three wheels.
fn wheeled() -> String {
    format!("{HEAD}{CRAFT}{WHEELED}")
}

/// One craft with three wheels, six couples and dumping, holding 5 kg for them.
fn full() -> String {
    let fuelled = WHEELED.replace("rcs_propellant_kg = 0.0", "rcs_propellant_kg = 5.0");
    format!("{HEAD}{CRAFT}{fuelled}{THRUSTERS}")
}

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn control(s: &Scenario) -> Control {
    s.plan.world.config()[0].control.clone().expect("a control")
}

fn start_state(s: &Scenario) -> ControlState {
    s.plan.world.state().spacecraft[0].control.expect("a control state")
}

#[track_caller]
fn close(got: f64, want: f64) {
    assert!((got - want).abs() <= 1e-14 * want.abs(), "{got} is not {want}");
}

#[track_caller]
fn close_vector(got: Vector3<f64>, want: [f64; 3]) {
    let off = (got - Vector3::from(want)).norm();
    assert!(off <= 1e-14 * Vector3::from(want).norm(), "{got:?} is not {want:?}");
}

/// `q` as the block orders it, [qx, qy, qz, qw], to the rounding of a normalisation.
#[track_caller]
fn close_quaternion(got: UnitQuaternion<f64>, [x, y, z, w]: [f64; 4]) {
    let off = (got.into_inner() - Quaternion::new(w, x, y, z)).norm();
    assert!(off <= 1e-14, "{got:?} is not {:?}", [x, y, z, w]);
}

fn turin() -> Station {
    let (latitude, longitude) = (45.0_f64.to_radians(), 7.5_f64.to_radians());
    let location = Geodetic { latitude, longitude, height: 300.0 };
    Station { location, mask: vec![(0.0, 5.0_f64.to_radians())], availability: None }
}

fn at(utc: &str) -> Epoch {
    parse_utc(utc).expect("utc")
}

fn target(line: &str) -> Target {
    control(&ok(&edited(&wheeled(), &[(RTN, line)]))).target
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_regulator_law_keeps_its_period_bandwidth_and_damping() {
    let got = control(&ok(&wheeled()));
    assert_eq!(got.period, Duration::from_seconds(0.5));
    assert_eq!(got.law, Law::Regulator { bandwidth: 0.05, damping: 0.7 });
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_damper_law_keeps_its_gain() {
    let edits = [("period_s = 0.5", "period_s = 2.0"), (REGULATOR, "damper = { gain_s = 0.1 }")];
    let got = control(&ok(&edited(&wheeled(), &edits)));
    assert_eq!((got.period, got.law), (Duration::from_seconds(2.0), Law::Damper { gain: 0.1 }));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_rtn_and_an_inertial_target_read_the_quaternion_scalar_last() {
    let Target::Rtn(q) = target("target = { rtn = [0.36, 0.48, 0.0, 0.8] }") else {
        panic!("not Rtn")
    };
    close_quaternion(q, [0.36, 0.48, 0.0, 0.8]);
    let Target::Inertial(q) = target("target = { inertial = [0.0, 0.6, 0.0, 0.8] }") else {
        panic!("not Inertial")
    };
    close_quaternion(q, [0.0, 0.6, 0.0, 0.8]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_slew_keeps_both_ends_its_utc_epoch_and_its_duration_in_s() {
    let line = "target = { slew = [[0.36, 0.48, 0.0, 0.8], [0.0, 0.6, 0.0, 0.8], \
                \"2025-03-20T00:01:00Z\", 90.0] }";
    let Target::Slew([from, to], start, duration) = target(line) else { panic!("not Slew") };
    close_quaternion(from, [0.36, 0.48, 0.0, 0.8]);
    close_quaternion(to, [0.0, 0.6, 0.0, 0.8]);
    assert_eq!((start, duration), (at("2025-03-20T00:01:00Z"), Duration::from_seconds(90.0)));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn align_keeps_both_axes_in_order_toward_each_kind_of_direction() {
    let align = |a: &str, b: &str| {
        let line =
            format!("target = {{ align = [[[1.0, 0.0, 0.0], {a}], [[0.0, 0.6, 0.8], {b}]] }}");
        let Target::Align(a, b) = target(&line) else { panic!("not Align") };
        close_vector(a.body, [1.0, 0.0, 0.0]);
        close_vector(b.body, [0.0, 0.6, 0.8]);
        (a.to, b.to)
    };
    let (sun, frame) = align("\"sun\"", "[0.6, 0.0, 0.8]");
    let Direction::Frame(u) = frame else { panic!("not Frame: {frame:?}") };
    close_vector(u, [0.6, 0.0, 0.8]);
    assert_eq!(sun, Direction::Sun);
    let (rtn, station) = align("{ rtn = [0.0, 0.8, 0.6] }", "{ station = \"turin\" }");
    let Direction::Rtn(u) = rtn else { panic!("not Rtn: {rtn:?}") };
    close_vector(u, [0.0, 0.8, 0.6]);
    assert_eq!(station, Direction::Station(turin()));
}

/// A craft whose array normal is +z, with one mode; `mode` names the second axis as `align` names one.
fn pointed() -> String {
    let subsystems = "[spacecraft.subsystems]\n\
         array = { area_m2 = 1.0, efficiency = 0.3, normal_body = [0.0, 0.0, 1.0] }\n\
         modes = [{ name = \"nominal\", pointing_rtn = [-1.0, 0.0, 0.0] }]\n";
    let mode = "target = { mode = [[1.0, 0.0, 0.0], \"sun\"] }";
    format!("{}{subsystems}", edited(&wheeled(), &[(RTN, mode)]))
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn mode_takes_the_arrays_body_normal_and_its_own_second_axis() {
    let axis = Axis { body: Vector3::x(), to: Direction::Sun };
    assert_eq!(control(&ok(&pointed())).target, Target::Mode(Vector3::z(), axis));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn sensors_are_read_in_radians_with_their_seed_and_stream_zero() {
    let Sensors { attitude, rate, bias, seed, stream } = control(&ok(&wheeled())).sensors;
    close(attitude, 0.001 * PI / 180.0);
    close(rate, 1e-4 * PI / 180.0);
    close_vector(bias, [0.01 * PI / 180.0, -0.02 * PI / 180.0, 0.03 * PI / 180.0]);
    assert_eq!((seed, stream), (7, 0));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn wheels_are_read_in_order_with_their_speed_limit_in_rad_s() {
    let got = control(&ok(&wheeled())).wheels;
    // 6000, 5000 and 3000 rpm.
    let want = [
        (Vector3::x(), 0.05, 0.2, 200.0 * PI),
        (Vector3::y(), 0.04, 0.3, 500.0 * PI / 3.0),
        (Vector3::z(), 0.03, 0.4, 100.0 * PI),
    ];
    assert_eq!(got.len(), want.len());
    for (Wheel { axis, inertia, torque, speed }, w) in got.into_iter().zip(want) {
        assert_eq!((axis, inertia, torque), (w.0, w.1, w.2));
        close(speed, w.3);
    }
}

// Omega_i = h_i / J_s - g_i . w (the Decision), so h_i = J_s (Omega_i + g_i . w).
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn speed0_is_the_wheels_speed_relative_to_the_turning_body() {
    let edits = [
        ("rate_deg_s = [0.0, 0.0, 0.0] }", "rate_deg_s = [1.0, -2.0, 3.0] }"),
        ("speed_rpm = 6000, speed0_rpm = 0", "speed_rpm = 6000, speed0_rpm = 300"),
        ("speed_rpm = 5000, speed0_rpm = 0", "speed_rpm = 5000, speed0_rpm = -600"),
    ];
    let got = start_state(&ok(&edited(&wheeled(), &edits)));
    let want = [
        0.05 * (10.0 * PI + PI / 180.0),
        0.04 * (-20.0 * PI - 2.0 * PI / 180.0),
        0.03 * (3.0 * PI / 180.0),
    ];
    for (got, want) in got.momentum.iter().zip(want) {
        close(*got, want);
    }
    assert_eq!((&got.momentum[3..], got.dumping), (&[0.0; 3][..], false));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn couples_are_read_in_order_with_min_on_in_s() {
    let got = control(&ok(&full())).couples;
    assert_eq!(got.len(), 6);
    for (j, position, force) in [
        (0, Vector3::x(), Vector3::y()),
        (2, Vector3::y(), Vector3::z()),
        (5, Vector3::x(), Vector3::z()),
    ] {
        let Couple { position: r, force: f, isp, min_on } = got[j];
        assert_eq!((r, f, isp), (position * 0.5, force, 220.0), "couple {j}");
        close(min_on, 0.020);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn the_rcs_propellant_and_dump_thresholds_are_read() {
    let s = ok(&full());
    assert_eq!(control(&s).dump, Some(Dump { above: 0.8, below: 0.2, gain: 0.01 }));
    assert_eq!(start_state(&s).propellant.to_bits(), 5.0_f64.to_bits());
    assert_eq!(control(&ok(&wheeled())).dump, None);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn couples_alone_load_without_wheels() {
    let (head, _) = WHEELED.split_once("wheels = [").expect("wheels");
    let couples = THRUSTERS.split_once("dump = ").expect("dump").0;
    let s = ok(&format!("{HEAD}{CRAFT}{head}rcs_propellant_kg = 1.0\n{couples}"));
    assert_eq!((control(&s).wheels.len(), control(&s).couples.len()), (0, 6));
}

/// `text` with `failures` on its craft.
fn failing(text: &str, failures: &str) -> String {
    let line = format!("failures = [{failures}]\n[spacecraft.control]");
    edited(text, &[("[spacecraft.control]", &line)])
}

// "Amendment: the loop", item 3: a craft with a control takes these two failures, with subsystems or without.
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn wheel_and_couple_failures_load_to_events_by_index() {
    let failures = "{ epoch_utc = \"2025-03-20T00:05:00Z\", couple = 5 }, \
                    { epoch_utc = \"2025-03-20T00:01:00Z\", wheel = 2 }";
    let want = [
        Event::Failure(ID, at("2025-03-20T00:01:00Z"), Failure::Wheel(2)),
        Event::Failure(ID, at("2025-03-20T00:05:00Z"), Failure::Couple(5)),
    ];
    let bare = failing(&full(), failures);
    let equipped = format!("{bare}[spacecraft.subsystems]\nmodes = [{{ name = \"n\" }}]\n");
    for text in [bare, equipped] {
        assert_eq!(ok(&text).plan.schedule.events(), want, "{text}");
    }
}

/// Each output sample's world, and the hold in force at the last, as bytes.
fn track(s: &Scenario, plan: Plan) -> (Vec<Vec<u8>>, Vec<u8>, u64, ControlState) {
    let run = Run::with_subsystems(plan, &s.forces, &[], &[], &s.environment, None);
    let mut run = run.expect("valid plan");
    let mut samples = vec![];
    while let Some(world) = run.next_sample().expect("propagates") {
        samples.push(postcard::to_allocvec(world).expect("serialises"));
    }
    let held = run.held(ID).expect("a hold");
    let bytes = postcard::to_allocvec(held).expect("serialises");
    (samples, bytes, held.next, held.state)
}

/// [`WHEELED`] written in code.
fn wheeled_in_code() -> Control {
    let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
    // The speed limits, 6000, 5000 and 3000 rpm, do not bind in 600 s: their rounding changes no bit.
    let limits = [(0.05, 0.2, 200.0), (0.04, 0.3, 500.0 / 3.0), (0.03, 0.4, 100.0)];
    let wheels = axes.into_iter().zip(limits).map(|(axis, (inertia, torque, turns))| {
        let speed = turns * PI;
        Wheel { axis, inertia, torque, speed }
    });
    Control {
        period: Duration::from_seconds(0.5),
        law: Law::Regulator { bandwidth: 0.05, damping: 0.7 },
        target: Target::Rtn(UnitQuaternion::identity()),
        sensors: Sensors {
            attitude: 0.001_f64.to_radians(),
            rate: 1e-4_f64.to_radians(),
            bias: Vector3::new(0.01, -0.02, 0.03).map(f64::to_radians),
            seed: 7,
            stream: 0,
        },
        wheels: wheels.collect(),
        couples: vec![],
        dump: None,
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_controlled_file_runs_to_the_bits_of_the_plan_built_in_code() {
    let file = ok(&wheeled());
    // The same craft without the block, with the control put on it here.
    let mut plan = ok(&format!("{HEAD}{CRAFT}")).plan;
    let mut config = plan.world.config().to_vec();
    let mut spacecraft = plan.world.state().spacecraft.clone();
    config[0].control = Some(wheeled_in_code());
    spacecraft[0].control =
        Some(ControlState { momentum: [0.0; 6], propellant: 0.0, dumping: false });
    plan.world = World::new(config.into(), WorldState { spacecraft }).expect("a world");
    let (samples, held, next, state) = track(&file, file.plan.clone());
    let (want_samples, want_held, ..) = track(&file, plan);
    // 600 s of 0.5 s holds, with the wheels turned: the loop ran.
    assert!(next >= 1200 && state.momentum.iter().any(|&h| h != 0.0), "{next} {state:?}");
    assert_eq!(samples.len(), 11);
    assert_eq!(samples, want_samples);
    assert_eq!(held, want_held);
}

/// The text in TOML and as its JSON twin.
fn formats(toml: &str) -> [(String, Format); 2] {
    let json = serde_json::to_string(&toml::from_str::<toml::Value>(toml).expect("toml"));
    [(toml.to_owned(), Format::Toml), (json.expect("json"), Format::Json)]
}

fn assert_same_plan(a: &Scenario, b: &Scenario) {
    let (a, b) = (&a.plan, &b.plan);
    assert_eq!((a.world.config(), a.world.state()), (b.world.config(), b.world.state()));
    assert_eq!((a.end, a.output, &a.schedule), (b.end, b.output, &b.schedule));
}

/// [`full`] toward each kind of direction, with a failure.
fn aligned() -> String {
    let align = "target = { align = [[[1.0, 0.0, 0.0], { station = \"turin\" }], \
                 [[0.0, 0.0, 1.0], { rtn = [0.0, 0.0, 1.0] }]] }";
    let failure = "{ epoch_utc = \"2025-03-20T00:01:00Z\", wheel = 1 }";
    failing(&edited(&full(), &[(RTN, align)]), failure)
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_controlled_scenario_in_json_gives_the_toml_plan() {
    let slew = "target = { slew = [[0.0, 0.0, 0.0, 1.0], [0.0, 0.6, 0.0, 0.8], \
                \"2025-03-20T00:01:00Z\", 90.0] }";
    for text in [aligned(), pointed(), edited(&wheeled(), &[(RTN, slew)])] {
        let [toml, json] = formats(&text).map(|(t, f)| parse(&t, f).expect("parses"));
        assert!(toml.plan.world.config()[0].control.is_some());
        assert_same_plan(&toml, &json);
    }
}

/// `text` with a maneuver and an `[optimise]` table over its epoch: what `rewrite` needs.
fn optimisable(text: &str) -> String {
    let maneuver = "maneuvers = [{ epoch_utc = \"2025-03-20T00:02:00Z\", axes = \"rtn\", \
                    delta_v_m_s = [0.0, 1.0, 0.0] }]\n[spacecraft.control]";
    format!(
        "{}[optimise]\nepoch_utc = \"2025-03-20T00:05:00Z\"\nobjective = \"none\"\nconditions = []\n\
         variables = [{{ spacecraft = \"leo\", maneuver = 0, control = \"epoch\", min = -1.0, max = 1.0 }}]\n",
        edited(text, &[("[spacecraft.control]", maneuver)])
    )
}

/// `rewrite` of `text` with its own events.
fn rewritten(text: &str, format: Format) -> String {
    let events = parse(text, format).expect("parses").plan.schedule.events().to_vec();
    let (status, x, values, violated) = (Status::Converged, vec![], vec![], vec![]);
    let solution = Solution { status, x, values, violated, delta_v: 0.0, evaluations: 0, events };
    rewrite(text, format, &solution).expect("writes")
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn rewrite_keeps_every_control_key_and_the_plan() {
    for (text, format) in formats(&optimisable(&aligned())) {
        let new = rewritten(&text, format);
        let keys = |t: &str| -> serde_json::Value {
            let file: serde_json::Value = match format {
                Format::Toml => toml::from_str(t).expect("toml"),
                Format::Json => serde_json::from_str(t).expect("json"),
            };
            let craft = &file["spacecraft"][0];
            serde_json::json!([craft["control"], craft["failures"]])
        };
        assert!(keys(&text)[0].is_object());
        assert_eq!(keys(&new), keys(&text), "{new}");
        let load = |t: &str| parse(t, format).expect("loads");
        assert_same_plan(&load(&new), &load(&text));
    }
}

/// `text` is `Invalid` at `key`, or at something inside it.
#[track_caller]
fn refused(case: &str, text: &str, key: &str) {
    let error = parse(text, Format::Toml).err().unwrap_or_else(|| panic!("{case}: accepted"));
    let ScenarioError::Invalid { key: got, .. } = &error else { panic!("{case}: {error}") };
    let inside = got.strip_prefix(key).is_some_and(|r| r.is_empty() || r.starts_with(['.', '[']));
    assert!(inside, "{case}: refused at {got}, not {key}");
}

/// Each row: its case, one edit of `base`, the key refused under `spacecraft[0].control`.
fn each_refused(base: &str, rows: &[(&str, &str, &str, &str)]) {
    ok(base);
    for &(case, from, to, key) in rows {
        let key = format!("spacecraft[0].control.{key}");
        refused(case, &edited(base, &[(from, to)]), &key);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_law_or_sensor_number_that_is_not_finite_or_of_the_wrong_sign_is_refused_at_its_key() {
    let regulated = format!("period_s = 0.5, {REGULATOR}");
    #[rustfmt::skip]
    each_refused(&full(), &[
        ("no period", "period_s = 0.5", "period_s = 0.0", "law.period_s"),
        ("negative period", "period_s = 0.5", "period_s = -0.5", "law.period_s"),
        ("period nan", "period_s = 0.5", "period_s = nan", "law.period_s"),
        ("infinite period", &regulated, "period_s = inf, damper = { gain_s = 0.1 }", "law.period_s"),
        ("no bandwidth", "bandwidth_rad_s = 0.05", "bandwidth_rad_s = 0.0", "law.regulator.bandwidth_rad_s"),
        ("bandwidth nan", "bandwidth_rad_s = 0.05", "bandwidth_rad_s = nan", "law.regulator.bandwidth_rad_s"),
        ("negative damping", "damping = 0.7", "damping = -0.7", "law.regulator.damping"),
        ("no damper gain", REGULATOR, "damper = { gain_s = 0.0 }", "law.damper.gain_s"),
        ("negative attitude noise", "attitude_deg = 0.001", "attitude_deg = -0.001", "sensors.attitude_deg"),
        ("infinite attitude noise", "attitude_deg = 0.001", "attitude_deg = inf", "sensors.attitude_deg"),
        ("negative rate noise", "rate_deg_s = 1e-4", "rate_deg_s = -1e-4", "sensors.rate_deg_s"),
        ("bias nan", "[0.01, -0.02, 0.03]", "[0.01, nan, 0.03]", "sensors.bias_deg_s"),
    ]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_actuator_number_that_is_not_finite_of_the_wrong_sign_or_over_its_limit_is_refused() {
    let wheel = "speed_rpm = 6000, speed0_rpm = 0";
    #[rustfmt::skip]
    each_refused(&full(), &[
        ("no wheel inertia", "inertia_kg_m2 = 0.05", "inertia_kg_m2 = 0.0", "wheels[0].inertia_kg_m2"),
        ("negative torque", "torque_n_m = 0.2", "torque_n_m = -0.2", "wheels[0].torque_n_m"),
        ("no speed limit", "speed_rpm = 6000", "speed_rpm = 0", "wheels[0].speed_rpm"),
        ("speed0 over the limit", wheel, "speed_rpm = 6000, speed0_rpm = 6001", "wheels[0].speed0_rpm"),
        ("speed0 under minus the limit", wheel, "speed_rpm = 6000, speed0_rpm = -6001", "wheels[0].speed0_rpm"),
        ("speed0 nan", wheel, "speed_rpm = 6000, speed0_rpm = nan", "wheels[0].speed0_rpm"),
        ("wheel axis nan", "axis = [1.0, 0.0, 0.0]", "axis = [nan, 0.0, 0.0]", "wheels[0].axis"),
        ("position nan", "position_m = [0.5, 0.0, 0.0]", "position_m = [nan, 0.0, 0.0]", "couples[0].position_m"),
        ("infinite force", "force_n = [0.0, 1.0, 0.0]", "force_n = [0.0, inf, 0.0]", "couples[0].force_n"),
        ("no isp", "isp_s = 220.0", "isp_s = 0.0", "couples[0].isp_s"),
        ("negative min_on", "min_on_ms = 20", "min_on_ms = -1", "couples[0].min_on_ms"),
        ("negative propellant", "rcs_propellant_kg = 5.0", "rcs_propellant_kg = -1.0", "rcs_propellant_kg"),
        ("propellant nan", "rcs_propellant_kg = 5.0", "rcs_propellant_kg = nan", "rcs_propellant_kg"),
        ("no dump gain", "gain_s = 0.01", "gain_s = 0.0", "dump.gain_s"),
    ]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_bandwidth_over_half_a_radian_a_period_and_unordered_dump_levels_are_refused() {
    let levels = "above = 0.8, below = 0.2";
    #[rustfmt::skip]
    each_refused(&full(), &[
        ("0.5005 rad a period", "bandwidth_rad_s = 0.05", "bandwidth_rad_s = 1.001", "law"),
        ("below zero", levels, "above = 0.8, below = 0.0", "dump"),
        ("below equals above", levels, "above = 0.8, below = 0.8", "dump"),
        ("below over above", levels, "above = 0.2, below = 0.8", "dump"),
        ("above over 1", levels, "above = 1.1, below = 0.2", "dump"),
        ("above nan", levels, "above = nan, below = 0.2", "dump"),
    ]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn an_axis_off_unit_a_quaternion_off_unit_and_parallel_align_axes_are_refused() {
    let align = |a: &str, b: &str| format!("target = {{ align = [[{a}], [{b}]] }}");
    let (x, z) = ("[1.0, 0.0, 0.0], \"sun\"", "[0.0, 0.0, 1.0], \"sun\"");
    #[rustfmt::skip]
    let targets = [
        ("body axis", align("[1.000000002, 0.0, 0.0], \"sun\"", z)),
        ("frame direction", align(x, "[0.0, 0.0, 1.0], [0.0, 0.000000002, 1.000000002]")),
        ("rtn direction", align(x, "[0.0, 0.0, 1.0], { rtn = [0.0, 0.0, 0.999999998] }")),
        ("axes 1e-7 apart", align(x, "[1.0, 1e-7, 0.0], \"sun\"")),
        ("rtn quaternion", "target = { rtn = [0.0, 0.0, 0.0, 1.000002] }".to_owned()),
        ("inertial quaternion", "target = { inertial = [0.0, 0.0, 0.0, 0.999998] }".to_owned()),
        ("quaternion nan", "target = { inertial = [nan, 0.0, 0.0, 1.0] }".to_owned()),
        ("slew's second end", "target = { slew = [[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.000002], \"2025-03-20T00:01:00Z\", 90.0] }".to_owned()),
    ];
    for (case, target) in targets {
        each_refused(&full(), &[(case, RTN, &target, "target")]);
    }
    let wheel = "axis = [1.0, 0.0, 0.0]";
    let long = "axis = [1.000000002, 0.0, 0.0]";
    each_refused(&full(), &[("wheel axis", wheel, long, "wheels[0].axis")]);
}

/// `text` up to its wheels.
fn before_wheels(text: &str) -> &str {
    text.split_once("wheels = [").expect("wheels").0
}

/// The `wheels` or `couples` list of [`full`] with its first `n` lines, taken round again if `n` exceeds them.
fn listed(key: &str, n: usize) -> String {
    let text = full();
    let body = text.split_once(&format!("{key} = [\n")).expect("list").1;
    let lines: Vec<_> = body.split_once("\n]").expect("end").0.lines().collect();
    let new: Vec<_> = lines.iter().cycle().take(n).copied().collect();
    edited(&text, &[(&lines.join("\n"), &new.join("\n"))])
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_seventh_wheel_a_thirteenth_couple_and_no_actuator_are_refused() {
    ok(&listed("wheels", 6));
    ok(&listed("couples", 12));
    refused("7 wheels", &listed("wheels", 7), "spacecraft[0].control.wheels");
    refused("13 couples", &listed("couples", 13), "spacecraft[0].control.couples");
    let none = format!("{}rcs_propellant_kg = 0.0\n", before_wheels(&full()));
    refused("no actuator", &none, "spacecraft[0].control");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn actuators_spanning_under_three_axes_are_refused() {
    let z = "axis = [0.0, 0.0, 1.0]";
    let coplanar = edited(&wheeled(), &[(z, "axis = [0.6, 0.8, 0.0]")]);
    refused("three wheels in a plane", &coplanar, "spacecraft[0].control");
    let line = wheeled().lines().find(|l| l.contains(z)).expect("the z wheel").to_owned();
    refused("two wheels", &edited(&wheeled(), &[(&line, "")]), "spacecraft[0].control");
    // The first two couples turn about z and -z only.
    let couples: Vec<_> = THRUSTERS.lines().take(3).collect();
    let (head, couples) = (before_wheels(&wheeled()).to_owned(), couples.join("\n"));
    let flat = format!("{head}rcs_propellant_kg = 1.0\n{couples}\n]\n");
    refused("couples about one axis", &flat, "spacecraft[0].control");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_wheel_holding_more_than_the_dry_inertia_is_refused() {
    // I_dry,x is 100 kg m^2.
    let heavy = ("inertia_kg_m2 = 0.05", "inertia_kg_m2 = 101.0");
    refused("I - S", &edited(&wheeled(), &[heavy]), "spacecraft[0].control");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_dump_without_both_wheels_and_couples_is_refused() {
    let dump = "dump = { above = 0.8, below = 0.2, gain_s = 0.01 }\n";
    refused("no couples", &format!("{}{dump}", wheeled()), "spacecraft[0].control.dump");
    let text = full();
    let (head, tail) = text.split_once("wheels = [").expect("wheels");
    let couples = tail.split_once("\n]\n").expect("end").1;
    refused("no wheels", &format!("{head}{couples}"), "spacecraft[0].control.dump");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_slew_outside_the_run_is_refused() {
    let slew = |start: &str, s: &str| {
        let q = "[0.0, 0.0, 0.0, 1.0], [0.0, 0.6, 0.0, 0.8]";
        format!("target = {{ slew = [{q}, \"{start}\", {s}] }}")
    };
    // The run is 00:00:00 to 00:10:00.
    ok(&edited(&wheeled(), &[(RTN, &slew("2025-03-20T00:00:00Z", "599.0"))]));
    #[rustfmt::skip]
    let rows = [
        ("starts before", slew("2025-03-19T23:59:59Z", "90.0")),
        ("ends after", slew("2025-03-20T00:09:00Z", "61.0")),
        ("starts after", slew("2025-03-20T00:10:01Z", "90.0")),
        ("no duration", slew("2025-03-20T00:01:00Z", "0.0")),
        ("duration nan", slew("2025-03-20T00:01:00Z", "nan")),
    ];
    for (case, target) in rows {
        each_refused(&wheeled(), &[(case, RTN, &target, "target")]);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_station_the_scenario_lacks_is_refused() {
    let lacking = "target = { align = [[[1.0, 0.0, 0.0], { station = \"rome\" }], [[0.0, 0.0, 1.0], \"sun\"]] }";
    each_refused(&wheeled(), &[("rome", RTN, lacking, "target")]);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn mode_without_the_arrays_body_normal_is_refused() {
    let bare = edited(&pointed(), &[(", normal_body = [0.0, 0.0, 1.0]", "")]);
    refused("an array without it", &bare, "spacecraft[0].control.target");
    let mode = "target = { mode = [[1.0, 0.0, 0.0], \"sun\"] }";
    let none = edited(&wheeled(), &[(RTN, mode)]);
    refused("no subsystems", &none, "spacecraft[0].control.target");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_control_without_inertia_and_attitude_is_refused() {
    let inertia = "inertia_kg_m2 = [[100.0, 0.0, 0.0], [0.0, 150.0, 0.0], [0.0, 0.0, 200.0]]\n";
    let attitude =
        "attitude = { quaternion = [0.0, 0.0, 0.0, 1.0], rate_deg_s = [0.0, 0.0, 0.0] }\n";
    let neither = edited(&wheeled(), &[(inertia, ""), (attitude, "")]);
    refused("neither", &neither, "spacecraft[0].control");
}

// The controller reads the ephemeris: without one the run would refuse the plan with no key.
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_control_without_an_ephemeris_is_refused() {
    let kernels = "ephemeris = { kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }";
    let edits = [(kernels, ""), ("naif_id = 399 }", "naif_id = 399, mu_m3_s2 = 3.986004418e14 }")];
    ok(&edited(&format!("{HEAD}{CRAFT}"), &edits));
    refused("no ephemeris", &edited(&wheeled(), &edits), "spacecraft[0].control");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_failure_of_an_actuator_the_craft_lacks_is_refused() {
    let entry = |keys: &str| format!("{{ epoch_utc = \"2025-03-20T00:01:00Z\", {keys} }}");
    let key = |k: &str| format!("spacecraft[0].failures[0]{k}");
    ok(&failing(&full(), &entry("wheel = 0")));
    refused("wheel 3 of 3", &failing(&full(), &entry("wheel = 3")), &key(".wheel"));
    refused("couple 6 of 6", &failing(&full(), &entry("couple = 6")), &key(".couple"));
    refused("no couples", &failing(&wheeled(), &entry("couple = 0")), &key(".couple"));
    let subsystems = "[spacecraft.subsystems]\nmodes = [{ name = \"n\" }]\n";
    let uncontrolled = format!("{HEAD}{CRAFT}failures = [{}]\n{subsystems}", entry("wheel = 0"));
    refused("no control", &uncontrolled, &key(".wheel"));
    refused("two in one entry", &failing(&full(), &entry("wheel = 0, couple = 0")), &key(""));
}

// "Amendment: the loop", item 3: the two actuator failures are the only acts without subsystems.
#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_controlled_craft_without_subsystems_takes_no_other_act() {
    let thruster = "{ epoch_utc = \"2025-03-20T00:01:00Z\", off = \"thruster\" }";
    refused("a part's failure", &failing(&wheeled(), thruster), "spacecraft[0].failures");
    let command =
        "commands = [{ epoch_utc = \"2025-03-20T00:01:00Z\", mode = \"n\" }]\n[spacecraft.control]";
    let commanded = edited(&wheeled(), &[("[spacecraft.control]", command)]);
    refused("a command", &commanded, "spacecraft[0].commands");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn values_at_their_limits_load() {
    let wheel = "speed_rpm = 6000, speed0_rpm = 0";
    #[rustfmt::skip]
    let edits = [
        ("bandwidth_rad_s = 0.05", "bandwidth_rad_s = 1.0"),
        ("attitude_deg = 0.001", "attitude_deg = 0.0"),
        ("rate_deg_s = 1e-4", "rate_deg_s = 0.0"),
        ("min_on_ms = 20", "min_on_ms = 0"),
        ("rcs_propellant_kg = 5.0", "rcs_propellant_kg = 0.0"),
        ("above = 0.8", "above = 1.0"),
        (wheel, "speed_rpm = 6000, speed0_rpm = -6000"),
        ("axis = [0.0, 1.0, 0.0]", "axis = [0.0, 1.0000000005, 0.0]"),
        (RTN, "target = { rtn = [0.0, 0.0, 0.0, 1.0000005] }"),
    ];
    ok(&edited(&full(), &edits));
    let near = "target = { align = [[[1.0, 0.0, 0.0], \"sun\"], [[1.0, 1e-5, 0.0], \"sun\"]] }";
    ok(&edited(&wheeled(), &[(RTN, near)]));
}

// SHA-256 of `snapshot::digest(plan, physics)` of leo-24h.toml, as `scenario.rs` pins it.
const LEO_DIGEST: [u8; 32] = [
    169, 88, 32, 135, 164, 143, 138, 85, 57, 238, 92, 141, 237, 132, 78, 81, 49, 56, 140, 73, 139,
    67, 218, 124, 193, 88, 244, 35, 33, 34, 152, 98,
];

#[test]
fn a_scenario_without_a_control_keeps_its_digest_and_gets_none() {
    let s = ok(include_str!("../../../scenarios/leo-24h.toml"));
    assert_eq!(digest(&s.plan, &s.physics).expect("serialises"), LEO_DIGEST);
    assert_eq!(s.plan.world.config()[0].control, None);
    assert_eq!(s.plan.world.state().spacecraft[0].control, None);
    assert!(s.environment.is_empty());
}

// The expected files are `rewrite`'s own output on data/optimise.toml before the control's keys existed (commit
// a20a30c5): a snapshot of a file format, not of a physical value.
#[test]
fn rewrite_of_a_scenario_without_a_control_keeps_its_bytes() {
    let want =
        [include_str!("data/control_rewritten.toml"), include_str!("data/control_rewritten.json")];
    for ((text, format), want) in formats(include_str!("data/optimise.toml")).iter().zip(want) {
        assert_eq!(rewritten(text, *format), want);
    }
}
