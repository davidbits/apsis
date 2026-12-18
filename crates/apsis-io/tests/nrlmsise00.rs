//! NRLMSISE-00 in the scenario file against ADR 0029: the run against forces built by hand, the parsed term,
//! the datasets, one edit per refusal, and the step counts across a 3-hour slot boundary.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::atmosphere::{Activity, Drag, Nrlmsise00, Weather};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::propagator::{Checkpoint, PropagationError, Propagator};
use apsis_core::space_weather::SpaceWeather;
use apsis_io::dataset::{locate, manifest};
use apsis_io::scenario::{AtmosphereModel, ForceTerm, Format, Scenario, ScenarioError, parse};
use apsis_sim::run::{Plan, Run};
use apsis_sim::world::WorldState;
use std::sync::Arc;
use std::{fs::File, io::BufReader};

const CONSTANTS: Activity = Activity { f107: 180.0, f107_average: 140.0, ap: 27.0 };
const CONSTANT_DRAG: &str =
    "{ drag = { model = \"nrlmsise00\", f107 = 180.0, f107_average = 140.0, ap = 27.0 } }";
const RECORD_DRAG: &str = "{ drag = { model = \"nrlmsise00\" } }";
const EXPONENTIAL: &str = "{ drag = { model = \"exponential\" } }";
const INTEGRATOR: &str = "dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1_000_000 }";
const NEEDS: [&str; 3] = [
    "needs f107: give f107, f107_average and ap, or none",
    "needs f107_average: give f107, f107_average and ap, or none",
    "needs ap: give f107, f107_average and ap, or none",
];
const KERNELS: [&str; 4] = ["de440s", "earth_bpc", "gm_de440", "pck00011"];

/// One 400 km spacecraft from `epoch` for `duration_s`, under the point mass and `drag`.
fn text(epoch: &str, duration_s: f64, drag: &str) -> String {
    format!(
        "schema = 2\nepoch_utc = \"{epoch}\"\nduration_s = {duration_s:?}\noutput_step_s = 600.0\n\
         frame_orientation = 1\ncentral_body = {{ naif_id = 399 }}\n\
         ephemeris = {{ kernels = [\"de440s\", \"earth_bpc\"], gm = \"gm_de440\", pck = \"pck00011\" }}\n\
         forces = [\"point_mass\", {drag}]\nintegrator.{INTEGRATOR}\n{SPACECRAFT}"
    )
}

const SPACECRAFT: &str = "[[spacecraft]]\nname = \"a\"\ndry_mass_kg = 500.0\npropellant_mass_kg = 0.0\n\
    drag_coefficient = 2.2\ndrag_area_m2 = 10.0\n\
    initial_state.keplerian = { semi_major_axis_m = 6778137.0, eccentricity = 0.0, inclination_deg = 51.6, \
    raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }\n";

const STORM: &str = "2024-05-10T16:30:00Z";

fn ok(text: &str) -> Scenario {
    parse(text, Format::Toml).unwrap_or_else(|e| panic!("{e}\n{text}"))
}

fn refused(text: &str) -> ScenarioError {
    parse(text, Format::Toml).err().unwrap_or_else(|| panic!("accepted\n{text}"))
}

/// The text must be refused as `Invalid` with exactly `key` and `reason`.
fn refused_at(text: &str, key: &str, reason: &str) {
    let ScenarioError::Invalid { key: got, reason: why } = refused(text) else {
        panic!("not Invalid\n{text}")
    };
    assert_eq!((got.as_str(), why), (key, reason), "{text}");
}

fn ephemeris() -> Arc<Ephemeris> {
    let path = |name| locate(name).expect("dataset cached: run `cargo xtask fetch`");
    let [spk, bpc, gm, pck] = KERNELS.map(path);
    Arc::new(Ephemeris::load(&[spk.as_path(), bpc.as_path()], &gm, &pck).expect("kernels load"))
}

fn record() -> Arc<SpaceWeather> {
    let file = File::open(locate("space_weather").expect("dataset cached")).expect("opens");
    Arc::new(SpaceWeather::read_cssi(BufReader::new(file)).expect("reads"))
}

/// The scenario's plan run with `PointMass` and `Drag` of `weather`, built by hand, and the scenario's own run.
fn both(s: &Scenario, weather: Weather) -> (Vec<WorldState>, Vec<WorldState>) {
    let e = ephemeris();
    let drag = Drag::new(Arc::new(Nrlmsise00::new(weather)), e.clone());
    let by_hand: Vec<Vec<Box<dyn ForceModel>>> =
        vec![vec![Box::new(PointMass { mu: e.gm(399).expect("gm") }), Box::new(drag)]];
    (samples(&s.plan, &by_hand), samples(&s.plan, &s.forces))
}

fn samples(plan: &Plan, forces: &[Vec<Box<dyn ForceModel>>]) -> Vec<WorldState> {
    let mut run = Run::new(plan.clone(), forces, &[], &[]).expect("run starts");
    std::iter::from_fn(|| run.next_sample().expect("steps").cloned()).collect()
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn constants_run_as_the_hand_built_nrlmsise00_with_the_same_activity_bit_for_bit() {
    let s = ok(&text("2025-06-01T12:00:00Z", 7200.0, CONSTANT_DRAG));
    let (hand, run) = both(&s, Weather::Constant(CONSTANTS));
    assert!(run.len() >= 12, "{} samples", run.len());
    assert_eq!(run, hand);
    let other = both(&s, Weather::Constant(Activity { ap: 5.0, ..CONSTANTS })).0;
    assert_ne!(run, other, "the run depends on the activity");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn the_record_runs_as_the_hand_built_nrlmsise00_on_the_pinned_dataset_bit_for_bit() {
    let s = ok(&text("2024-05-10T12:00:00Z", 7200.0, RECORD_DRAG));
    let (hand, run) = both(&s, Weather::Record(record()));
    assert!(run.len() >= 12, "{} samples", run.len());
    assert_eq!(run, hand);
    assert_ne!(run, both(&s, Weather::Constant(CONSTANTS)).0, "the record is not the constants");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn toml_and_json_parse_to_equal_physics_with_the_pinned_term_of_each_kind() {
    let json = |drag: &str| {
        format!(
            r#"{{"schema":2,"epoch_utc":"2025-06-01T12:00:00Z","duration_s":7200.0,"output_step_s":600.0,
  "frame_orientation":1,"central_body":{{"naif_id":399}},"forces":["point_mass",{{"drag":{drag}}}],
  "ephemeris":{{"kernels":["de440s","earth_bpc"],"gm":"gm_de440","pck":"pck00011"}},
  "integrator":{{"dop853":{{"rtol":1e-12,"atol":1e-12,"max_steps":1000000}}}},"spacecraft":[{{"name":"a",
  "dry_mass_kg":500.0,"propellant_mass_kg":0.0,"drag_coefficient":2.2,"drag_area_m2":10.0,
  "initial_state":{{"keplerian":{{"semi_major_axis_m":6778137.0,"eccentricity":0.0,"inclination_deg":51.6,
  "raan_deg":30.0,"arg_periapsis_deg":0.0,"true_anomaly_deg":0.0}}}}}}]}}"#
        )
    };
    let constants = r#"{"model":"nrlmsise00","f107":180.0,"f107_average":140.0,"ap":27.0}"#;
    let record = r#"{"model":"nrlmsise00"}"#;
    let cases = [
        (
            CONSTANT_DRAG,
            constants,
            Some(CONSTANTS),
            r#"{"Drag":{"model":"nrlmsise00","activity":{"f107":180.0,"f107_average":140.0,"ap":27.0}}}"#,
        ),
        (RECORD_DRAG, record, None, r#"{"Drag":{"model":"nrlmsise00","activity":null}}"#),
    ];
    for (toml, json_drag, activity, pinned) in cases {
        let t = ok(&text("2025-06-01T12:00:00Z", 7200.0, toml));
        let j = parse(&json(json_drag), Format::Json).expect("parses");
        let term = ForceTerm::Drag { model: AtmosphereModel::Nrlmsise00, activity };
        assert_eq!(t.physics.forces[0][1], term);
        assert_eq!(serde_json::to_string(&term).unwrap(), pinned);
        assert_eq!(j.physics, t.physics);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn the_space_weather_hash_follows_egm2008s_with_the_record_and_is_absent_otherwise() {
    let sha = |names: &[&str]| -> Vec<String> {
        names.iter().map(|n| manifest()[*n].sha256.clone()).collect()
    };
    let datasets = |drag: &str| ok(&text("2025-06-01T12:00:00Z", 7200.0, drag)).physics.datasets;
    assert_eq!(
        datasets(RECORD_DRAG),
        sha(&[KERNELS[0], KERNELS[1], KERNELS[2], KERNELS[3], "space_weather"])
    );
    for drag in [CONSTANT_DRAG, EXPONENTIAL] {
        assert_eq!(datasets(drag), sha(&KERNELS), "{drag}");
    }
    let field = text("2025-06-01T12:00:00Z", 7200.0, RECORD_DRAG)
        .replace("\"point_mass\",", "\"point_mass\", { gravity_field = { degree = 8 } },");
    let names = [KERNELS[0], KERNELS[1], KERNELS[2], KERNELS[3], "egm2008", "space_weather"];
    assert_eq!(ok(&field).physics.datasets, sha(&names));
    // Only a profile the spacecraft uses has the record.
    let profile = format!(
        "profiles = [{{ name = \"p\", forces = [\"point_mass\", {RECORD_DRAG}], integrator.{INTEGRATOR} }}]\n"
    );
    let base = text("2025-06-01T12:00:00Z", 7200.0, EXPONENTIAL)
        .replace("[[spacecraft]]", &format!("{profile}[[spacecraft]]"));
    assert_eq!(ok(&base).physics.datasets, sha(&KERNELS));
    let used = base.replace("name = \"a\"", "name = \"a\"\nprofile = \"p\"");
    assert_eq!(
        ok(&used).physics.datasets,
        sha(&[KERNELS[0], KERNELS[1], KERNELS[2], KERNELS[3], "space_weather"])
    );
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn each_refusal_is_at_its_key_with_its_text() {
    let at = |drag: &str| text("2025-06-01T12:00:00Z", 7200.0, drag);
    let model = "model = \"nrlmsise00\"";
    let partial = [
        ("f107 = 150.0", NEEDS[1]),
        ("f107_average = 150.0", NEEDS[0]),
        ("ap = 4.0", NEEDS[0]),
        ("f107 = 150.0, ap = 4.0", NEEDS[1]),
        ("f107 = 150.0, f107_average = 150.0", NEEDS[2]),
    ];
    for (keys, reason) in partial {
        refused_at(&at(&format!("{{ drag = {{ {model}, {keys} }} }}")), "forces[1].drag", reason);
    }
    let constants = |f107: &str, average: &str, ap: &str| {
        at(&format!(
            "{{ drag = {{ {model}, f107 = {f107}, f107_average = {average}, ap = {ap} }} }}"
        ))
    };
    for bad in ["0.0", "-1.0", "nan", "inf"] {
        refused_at(
            &constants(bad, "150.0", "4.0"),
            "forces[1].drag.f107",
            "must be finite and positive",
        );
        refused_at(
            &constants("150.0", bad, "4.0"),
            "forces[1].drag.f107_average",
            "must be finite and positive",
        );
    }
    for bad in ["-0.5", "400.5", "nan", "inf"] {
        refused_at(&constants("150.0", "150.0", bad), "forces[1].drag.ap", "must be in 0..=400");
    }
    for edge in ["0.0", "400.0"] {
        ok(&constants("150.0", "150.0", edge));
    }
    for (key, keys) in
        [("f107", "f107 = 150.0"), ("f107_average", "f107_average = 150.0"), ("ap", "ap = 4.0")]
    {
        refused_at(
            &at(&format!("{{ drag = {{ model = \"exponential\", {keys} }} }}")),
            &format!("forces[1].drag.{key}"),
            "needs model nrlmsise00",
        );
    }
    let profile = at(EXPONENTIAL).replace(
        "[[spacecraft]]",
        &format!("profiles = [{{ name = \"p\", forces = [\"point_mass\", {{ drag = {{ {model}, ap = 500.0, f107 = 1.0, f107_average = 1.0 }} }}], integrator.{INTEGRATOR} }}]\n[[spacecraft]]"),
    );
    refused_at(&profile, "profiles[0].forces[1].drag.ap", "must be in 0..=400");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn a_run_outside_the_record_is_refused_naming_the_span_and_the_constant_keys() {
    let span = "the space-weather record covers 1957-11-10T00:00:00.000000000Z to 2026-10-26T00:00:00.000000000Z (end excluded); give f107, f107_average and ap to run outside it";
    let cases = [
        // Ends a day after the record; ends one second past its excluded end; starts before 1957-11-10.
        ("2026-10-25T12:00:00Z", 86400.0),
        ("2026-10-25T12:00:00Z", 43201.0),
        ("1957-11-09T12:00:00Z", 7200.0),
        ("2027-01-01T00:00:00Z", 7200.0),
    ];
    for (epoch, duration) in cases {
        let text = text(epoch, duration, RECORD_DRAG);
        let ScenarioError::WeatherSpan { key, .. } = refused(&text) else { panic!("{epoch}") };
        assert_eq!(key, "forces[1].drag");
        assert_eq!(refused(&text).to_string(), format!("forces[1].drag: {span}"), "{epoch}");
    }
    // One second inside the end (`span` is read from an f64 MJD, good to a microsecond, so the end itself is not probed), and the same run with constants far outside, are accepted.
    ok(&text("2026-10-25T12:00:00Z", 43199.0, RECORD_DRAG));
    ok(&text("2026-10-25T12:00:00Z", 86400.0, CONSTANT_DRAG));
}

/// Accepted steps over the scenario's first spacecraft's whole run, from its own forces.
fn accepted_steps(s: &Scenario) -> Result<usize, PropagationError> {
    let orbit = s.plan.world.state().spacecraft[0].orbit;
    let c = &s.plan.world.config()[0];
    let dt = (s.plan.end - orbit.epoch).to_seconds();
    let (epoch, frame, mass) = (orbit.epoch, orbit.frame, c.dry_mass);
    let segment = Segment {
        epoch,
        frame,
        mass,
        thrust: None,
        drag: c.drag,
        radiation: c.radiation,
        inertia: None,
        flight: None,
    };
    let at = Checkpoint { t: 0.0, y: orbit.to_vector(), h: 0.0, phi: None, attitude: None };
    let mut p = Propagator::restore(segment, &s.forces[0], &c.integrator, dt, at)?;
    let mut accepted = 1;
    while !p.step()? {
        accepted += 1;
    }
    Ok(accepted)
}

// 2024-05-10T18:00 UTC: ap steps from 207 to 400. At 400 km, DOP853 at 1e-12 took 114 accepted steps with
// the record and 106 with constants (1823 and 1593 force evaluations: 3 + 15 per accepted + 11 per rejected
// attempt gives 10 and 0 rejected), so no step is cut at the boundary and none is needed.
#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn a_run_across_the_slot_boundary_at_400_km_completes_in_a_comparable_number_of_steps() {
    let count = |drag| accepted_steps(&ok(&text(STORM, 10800.0, drag))).expect("completes");
    let (record, constants) = (count(RECORD_DRAG), count(CONSTANT_DRAG));
    assert!(record <= 10 * constants, "{record} accepted steps against {constants}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011, space_weather"]
fn a_profile_no_spacecraft_uses_gets_its_keys_checked_but_neither_the_record_nor_the_span() {
    let outside = "2027-01-01T00:00:00Z";
    let with_default = |default: &str| {
        let profile = format!(
            "profiles = [{{ name = \"p\", forces = [\"point_mass\", {CONSTANT_DRAG}], integrator.{INTEGRATOR} }}]\n"
        );
        text(outside, 7200.0, default)
            .replace("[[spacecraft]]", &format!("{profile}[[spacecraft]]"))
            .replace("name = \"a\"", "name = \"a\"\nprofile = \"p\"")
    };
    let s = ok(&with_default(RECORD_DRAG));
    assert_eq!(s.physics.datasets.len(), KERNELS.len());
    let bad =
        "{ drag = { model = \"nrlmsise00\", f107 = 150.0, f107_average = 150.0, ap = 500.0 } }";
    refused_at(&with_default(bad), "forces[1].drag.ap", "must be in 0..=400");
}
