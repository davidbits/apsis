//! A scenario's epochs are compared in ET, as the run compares them (ADR 0003): hifitime's own order, TAI's to the ns,
//! ties some ET epochs 1 ns apart.

use apsis_core::time::parse_utc;
use apsis_io::scenario::{Format, ScenarioError, parse};
use hifitime::{Duration, Epoch, Unit};

/// Image of a UTC label at ET 1e8 s + 1 629 893 951 ns; 1 ns later is no label's and ties with it.
const LOW: &str = "2003-03-03T21:45:37.444472424Z";
/// A UTC label whose ET epoch ties with the one 1 ns before it, which is no label's.
const HIGH: &str = "2004-03-07T21:45:40.383924611Z";

fn utc(text: &str) -> Epoch {
    parse_utc(text).expect("valid")
}

/// The seconds from `start` that give `end` exactly.
fn seconds(start: Epoch, end: Epoch) -> f64 {
    let s = (end - start).to_seconds();
    assert_eq!(start + Duration::from_seconds(s), end);
    s
}

/// A spacecraft running from `start` for `duration_s` with these lines; `tail` follows it.
fn scenario(start: &str, duration_s: f64, lines: &str, tail: &str) -> String {
    format!(
        r#"schema = 2
epoch_utc = "{start}"
duration_s = {duration_s:?}
output_step_s = 1.0
frame_orientation = 1
central_body = {{ naif_id = 399, mu_m3_s2 = 3.986004418e14 }}
forces = ["point_mass"]
integrator = {{ dop853 = {{ rtol = 1e-12, atol = 1e-12, max_steps = 1000 }} }}

[[spacecraft]]
name = "s"
dry_mass_kg = 100.0
propellant_mass_kg = 10.0
initial_state.cartesian = {{ position_m = [6878000.0, 0.0, 0.0], velocity_m_s = [0.0, 7600.0, 0.0] }}
{lines}
{tail}"#
    )
}

fn refused(text: &str, want: (&str, &str)) {
    match parse(text, Format::Toml) {
        Err(ScenarioError::Invalid { key, reason }) => assert_eq!((&*key, reason), want),
        other => panic!("{want:?}: {:?}", other.map(|s| s.plan.end)),
    }
}

/// The start of the runs that end 1 ns before [`HIGH`].
const START: &str = "2004-03-07T21:45:38Z";

/// The seconds from [`START`] to 1 ns before [`HIGH`].
fn to_high() -> f64 {
    let high = utc(HIGH);
    let end = high - 1 * Unit::Nanosecond;
    assert!(end.cmp(&high).is_eq() && end != high);
    seconds(utc(START), end)
}

#[test]
#[ignore = "dataset: de440s"]
fn a_failure_a_nanosecond_past_the_end_is_refused_though_hifitime_ties_them() {
    let lines = format!(
        r#"subsystems.modes = [{{ name = "n" }}]
failures = [{{ epoch_utc = "{HIGH}", off = "thruster" }}]"#
    );
    let text = scenario(START, to_high(), &lines, "")
        .replace(", mu_m3_s2 = 3.986004418e14", "")
        .replace(
            "forces = ",
            "ephemeris = { kernels = [\"de440s\"], gm = \"gm_de440\", pck = \"pck00011\" }\nforces = ",
        );
    let want = ("spacecraft[0].failures[0].epoch_utc", "must be within the run");
    refused(&text, want);
}

#[test]
fn what_is_a_nanosecond_past_the_end_is_outside_the_run_though_hifitime_ties_them() {
    let duration = to_high();
    let maneuver = format!(
        r#"maneuvers = [{{ epoch_utc = "{HIGH}", axes = "rtn", delta_v_m_s = [0.0, 1.0, 0.0] }}]"#
    );
    let optimise = format!(
        r#"[optimise]
epoch_utc = "{HIGH}"
objective = "delta_v"
variables = [{{ spacecraft = "s", maneuver = 0, control = "delta_v", axis = 1, min = -10.0, max = 10.0 }}]
conditions = []"#
    );
    let early = r#"maneuvers = [{ epoch_utc = "2004-03-07T21:45:39Z", axes = "rtn", delta_v_m_s = [0.0, 1.0, 0.0] }]"#;
    for (lines, tail, key, reason) in [
        (&*maneuver, "", "spacecraft[0].maneuvers[0].epoch_utc", "is outside the run"),
        (early, &optimise, "optimise.epoch_utc", "must be after the start, within the run"),
    ] {
        refused(&scenario(START, duration, lines, tail), (key, reason));
    }
}

#[test]
fn burns_that_overlap_by_a_nanosecond_that_hifitime_ties_are_refused_at_the_later_one() {
    let (start, low) = ("2003-03-03T21:45:35Z", utc(LOW));
    let stop = low + 1 * Unit::Nanosecond;
    assert!(stop.cmp(&low).is_eq() && stop != low);
    let burn = |from: &str, s: f64| {
        format!(
            r#"{{ start_utc = "{from}", duration_s = {s:?}, axes = "rtn", thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }}"#
        )
    };
    let burns = format!("burns = [{}, {}]", burn(start, seconds(utc(start), stop)), burn(LOW, 1.0));
    let text = scenario(start, 10.0, &burns, "");
    refused(&text, ("spacecraft[0].burns[1]", "overlaps an earlier burn"));
}
