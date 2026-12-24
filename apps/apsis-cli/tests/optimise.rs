//! `apsis optimise` (ADR 0052): the shipped rendezvous through the binary, thread count, the formats, the
//! refusals, a spent budget, a constraint's margin, the help and a relative kernel path.

use apsis_io::{dataset::sha256, scenario, trajectory};
use std::{ffi::OsString, fs, path::Path, path::PathBuf, process::Command, process::Output};

const RENDEZVOUS: &str =
    concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-rendezvous.toml");
const MARGIN: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/lunar-margin.toml");
const KERNEL: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../crates/apsis-core/tests/data/minor_bodies_type13.bsp"
);
/// One impulse, three components free, for a semi-major axis of 7100 km at the least delta-v.
const RAISE: &str = r#"schema = 2
epoch_utc = "2025-06-01T12:00:00Z"
duration_s = 1800.0
output_step_s = 600.0
frame_orientation = 1
forces = ["point_mass"]
central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }
integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }

[[spacecraft]]
name = "s"
dry_mass_kg = 500.0
propellant_mass_kg = 0.0
initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }
maneuvers = [{ epoch_utc = "2025-06-01T12:10:00Z", axes = "rtn", delta_v_m_s = [0.0, 10.0, 0.0] }]

[optimise]
epoch_utc = "2025-06-01T12:20:00Z"
objective = "delta_v"
variables = [
  { spacecraft = "s", maneuver = 0, control = "delta_v", axis = 0, min = -1e3, max = 1e3 },
  { spacecraft = "s", maneuver = 0, control = "delta_v", axis = 1, min = -1e3, max = 1e3 },
  { spacecraft = "s", maneuver = 0, control = "delta_v", axis = 2, min = -1e3, max = 1e3 }]
conditions = [{ spacecraft = "s", quantity = "semi_major_axis_m", equal = 7.1e6, tolerance = 1e-3 }]
"#;
const RAISE_JSON: &str = r#"{"schema": 2, "epoch_utc": "2025-06-01T12:00:00Z", "duration_s": 1800.0,
"output_step_s": 600.0, "frame_orientation": 1, "forces": ["point_mass"],
"central_body": {"naif_id": 399, "mu_m3_s2": 3.986004418e14},
"integrator": {"dop853": {"rtol": 1e-12, "atol": 1e-12, "max_steps": 1000}},
"spacecraft": [{"name": "s", "dry_mass_kg": 500.0, "propellant_mass_kg": 0.0,
  "initial_state": {"cartesian": {"position_m": [7.0e6, 0.0, 0.0], "velocity_m_s": [0.0, 7.5e3, 0.0]}},
  "maneuvers": [{"epoch_utc": "2025-06-01T12:10:00Z", "axes": "rtn", "delta_v_m_s": [0.0, 10.0, 0.0]}]}],
"optimise": {"epoch_utc": "2025-06-01T12:20:00Z", "objective": "delta_v",
  "variables": [{"spacecraft": "s", "maneuver": 0, "control": "delta_v", "axis": 1, "min": -1e3, "max": 1e3}],
  "conditions": [{"spacecraft": "s", "quantity": "semi_major_axis_m", "equal": 7.1e6, "tolerance": 1e-3}]}}"#;

/// A fresh directory under the workspace `target/`, one per test.
fn dir(name: &str) -> PathBuf {
    let path = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    let _ = fs::remove_dir_all(&path);
    fs::create_dir_all(path.join("out")).expect("create test directory");
    path
}

fn write(path: &Path, text: &str) -> String {
    fs::write(path, text).expect("write scenario");
    path.to_string_lossy().into_owned()
}

/// Runs `apsis` with `words`; its stdout, or the error text.
fn apsis(words: &[&str]) -> Result<String, String> {
    let mut stdout = vec![];
    let args = ["apsis"].iter().chain(words).map(OsString::from);
    apsis_cli::execute(args, &mut stdout).map_err(|e| format!("{e:#}"))?;
    Ok(String::from_utf8(stdout).expect("utf-8"))
}

/// The binary with `words`, run in `cwd`: its exit code, stdout and stderr.
fn binary(cwd: &Path, words: &[&str]) -> (Option<i32>, String, String) {
    let Output { status, stdout, stderr } = Command::new(env!("CARGO_BIN_EXE_apsis"))
        .current_dir(cwd)
        .args(words)
        .output()
        .expect("spawn");
    let text = |b| String::from_utf8(b).expect("utf-8");
    (status.code(), text(stdout), text(stderr))
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_shipped_rendezvous_converges_and_its_file_run_ends_on_the_target() {
    let d = dir("opt_rendezvous");
    let (code, stdout, stderr) =
        binary(&d, &["optimise", RENDEZVOUS, "--out", "solved.toml", "--threads", "8"]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(stdout.starts_with("status Converged\n"), "{stdout}");
    assert!(!stdout.contains("violated"), "{stdout}");
    // ADR 0052's prototype of this case: 990.320441 m/s.
    let dv = stdout.lines().find_map(|l| l.strip_prefix("delta_v_m_s ")).expect("delta-v line");
    let dv: f64 = dv.parse().expect("number");
    assert!((dv - 990.320_441).abs() < 1e-3, "{dv}");

    let (code, _, stderr) = binary(&d, &["run", "solved.toml", "--out", "t.csv"]);
    assert_eq!(code, Some(0), "{stderr}");
    let [chaser, target] = ["t.chaser.csv", "t.target.csv"].map(|f| {
        let file = fs::File::open(d.join(f)).expect("track");
        trajectory::read_csv(file).expect("reads").pop().expect("samples").orbit
    });
    assert_eq!(chaser.epoch, target.epoch);
    // The conditions' tolerances: 40 s after matched states, nothing has had time to drift.
    let miss = chaser.to_vector() - target.to_vector();
    assert!(miss.iter().take(3).all(|x| x.abs() <= 1e-3), "{miss}");
    assert!(miss.iter().skip(3).all(|x| x.abs() <= 1e-6), "{miss}");
}

/// Solves the shipped lunar margin case into `dir`'s `solved.toml`; its stdout.
fn lift_perilune(dir: &Path) -> String {
    let (code, stdout, stderr) = binary(dir, &["optimise", MARGIN, "--out", "solved.toml"]);
    assert_eq!(code, Some(0), "{stderr}");
    stdout
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_shipped_margin_case_converges_on_the_vis_viva_delta_v() {
    let stdout = lift_perilune(&dir("opt_margin"));
    // ADR 0054, margin amendment, item 6: by vis-viva, at the floor.
    let dv = stdout.lines().find_map(|l| l.strip_prefix("delta_v_m_s ")).expect("delta-v line");
    let dv: f64 = dv.parse().expect("number");
    assert!((dv - 6.349_342_470_805).abs() < 1e-6, "{dv}");
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn the_solved_margin_case_runs_without_violating_the_floor() {
    let d = dir("opt_margin_run");
    lift_perilune(&d);
    let (code, stdout, stderr) = binary(&d, &["run", "solved.toml", "--out", "t.csv"]);
    assert_eq!(code, Some(0), "{stderr}");
    assert!(stdout.ends_with("\n0 violations\n"), "{stdout}");
}

#[test]
fn one_thread_eight_threads_and_a_repeat_give_equal_files_and_stdout() {
    let d = dir("opt_threads");
    let path = write(&d.join("s.toml"), RAISE);
    let out = d.join("out/solved.toml");
    let out_text = out.to_str().expect("utf-8");
    let seen = ["1", "8", "8"].map(|threads| {
        let words = ["optimise", &path, "--out", out_text, "--threads", threads];
        (apsis(&words).expect("converges"), fs::read(&out).expect("written"))
    });
    assert!(seen[0] == seen[1] && seen[1] == seen[2]);
    assert!(seen[0].0.ends_with(&format!("wrote {out_text}\n")), "{}", seen[0].0);
}

#[test]
fn the_written_file_has_the_format_of_the_input_without_the_table() {
    let d = dir("opt_formats");
    for (name, text) in [("toml", RAISE), ("json", RAISE_JSON)] {
        let path = write(&d.join(format!("s.{name}")), text);
        let out = d.join(format!("out/solved.{name}"));
        let stdout = apsis(&["optimise", &path, "--out", out.to_str().expect("utf-8")]);
        assert!(stdout.expect("converges").starts_with("status Converged\n"));
        let written = fs::read_to_string(&out).expect("written");
        assert_eq!(written.starts_with('{'), name == "json", "{written}");
        let s = scenario::load(&out).expect("loads");
        assert_eq!(s.optimise, None);
        assert_ne!(s.plan.schedule, scenario::load(Path::new(&path)).expect("loads").plan.schedule);
    }
    assert_eq!(fs::read_dir(d.join("out")).expect("dir").count(), 2, "no file is left over");
}

#[test]
fn each_refusal_creates_no_file() {
    let d = dir("opt_refused");
    let toml = write(&d.join("s.toml"), RAISE);
    let json = write(&d.join("s.json"), RAISE_JSON);
    let plain = write(&d.join("plain.toml"), RAISE.split_once("\n[optimise]").expect("table").0);
    let cases = [
        (&toml, "solved.json", "--out must have the scenario's extension .toml"),
        (&json, "solved.toml", "--out must have the scenario's extension .json"),
        (&toml, "solved", "--out must have the scenario's extension .toml"),
        (&plain, "solved.toml", "the scenario has no [optimise] table"),
    ];
    for (path, out, needle) in cases {
        let out = d.join("out").join(out);
        let err = apsis(&["optimise", path, "--out", out.to_str().expect("utf-8")]);
        let err = err.expect_err("refused");
        assert!(err.contains(needle), "{out:?}: {err}");
    }
    assert_eq!(fs::read_dir(d.join("out")).expect("dir").count(), 0);
}

#[test]
fn a_file_at_the_temporary_path_is_refused_and_left_as_it_is() {
    let d = dir("opt_partial");
    // A user's own file there, and the input itself there.
    for (input, other) in [("s.toml", Some("plan.partial.toml")), ("plan.partial.toml", None)] {
        let path = write(&d.join(input), RAISE);
        let taken = d.join(other.unwrap_or(input));
        let before = other.map_or(RAISE, |_| "mine");
        write(&taken, before);
        let (code, stdout, stderr) =
            binary(&d, &["optimise", &path, "--out", d.join("plan.toml").to_str().expect("utf-8")]);
        assert_eq!((code, stdout.as_str()), (Some(1), ""), "{stderr}");
        assert!(stderr.contains("plan.partial.toml: "), "{stderr}");
        assert_eq!(fs::read_to_string(&taken).expect("kept"), before);
        assert!(!d.join("plan.toml").exists());
        fs::remove_file(taken).expect("remove");
    }
}

#[test]
fn a_spent_budget_exits_1_prints_the_violation_and_still_writes_the_plan() {
    let d = dir("opt_budget");
    let text = RAISE.replace("[optimise]", "[optimise]\nmax_evaluations = 4");
    let path = write(&d.join("s.toml"), &text);
    let (code, stdout, stderr) = binary(&d, &["optimise", &path, "--out", "solved.toml"]);
    assert_eq!(code, Some(1));
    assert!(stdout.starts_with("status Budget\ndelta_v_m_s 10\nevaluations 4\n"), "{stdout}");
    let line = stdout.lines().find(|l| l.starts_with("violated ")).expect("violation");
    assert!(line.starts_with("violated 0 value "), "{line}");
    assert!(line.ends_with(" bound Equal(7100000.0) tolerance 0.001"), "{line}");
    assert!(stderr.contains("solved.toml holds the last plan, not a solution"), "{stderr}");
    scenario::load(&d.join("solved.toml")).expect("loads");
}

#[test]
fn the_help_carries_the_three_limits() {
    let help = apsis(&["optimise", "--help"]).expect_err("clap returns the help as an error");
    for needle in [
        "local optimum from the plan as written, not a global one",
        "put such limits in the variable's `min`/`max`",
        "`Stalled` and `Budget` are not solutions",
    ] {
        assert!(help.contains(needle), "{needle}: {help}");
    }
}

#[test]
fn the_help_names_ties_and_the_sampling_cost() {
    let help = apsis(&["optimise", "--help"]).expect_err("clap returns the help as an error");
    for needle in ["a tie (two passes, a band's two sides, a segment edge)", "costs 25 times"] {
        assert!(help.contains(needle), "{needle}: {help}");
    }
}

/// `rewrite` reads a relative kernel path from the current directory, `load` from the file's.
#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011"]
fn a_relative_kernel_path_is_solved_only_from_and_into_the_scenarios_directory() {
    let d = dir("opt_kernel");
    fs::copy(KERNEL, d.join("t13.bsp")).expect("copy kernel");
    let sha = sha256(Path::new(KERNEL)).expect("hashes");
    let ephemeris = format!(
        "central_body = {{ naif_id = 399 }}\nephemeris = {{ kernels = [\"de440s\", \
         {{ path = \"t13.bsp\", sha256 = \"{sha}\" }}], gm = \"gm_de440\", pck = \"pck00011\" }}"
    );
    let text =
        RAISE.replace("central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }", &ephemeris);
    let path = write(&d.join("s.toml"), &text);
    let refused = |cwd: &Path, out: &str, needle: &str| {
        let (code, stdout, stderr) = binary(cwd, &["optimise", &path, "--out", out]);
        // The status and evaluations are printed once the search has run.
        assert_eq!((code, stdout.as_str()), (Some(1), ""), "{stderr}");
        assert!(stderr.contains(needle), "{stderr}");
        assert!(stderr.contains("ephemeris.kernels[1].path"), "{stderr}");
    };

    let elsewhere = d.join("out");
    refused(&elsewhere, "../solved.toml", "run from the scenario's directory");
    assert!(!d.join("solved.toml").exists());

    refused(&d, "out/solved.toml", "--out in the scenario's directory");
    assert_eq!(fs::read_dir(&elsewhere).expect("dir").count(), 0);

    let (code, _, stderr) = binary(&d, &["optimise", "s.toml", "--out", "solved.toml"]);
    assert_eq!(code, Some(0), "{stderr}");
    scenario::load(&d.join("solved.toml")).expect("loads");
}
