//! The first vertical slice (ADR 0012): `scenarios/leo-24h.toml` through the CLI against `kepler::propagate`.

use apsis_core::{kepler, maneuver::ImpulsiveManeuver, state::CartesianState as State};
use apsis_io::{scenario, trajectory};
use apsis_sim::{run::Run, schedule::Event, world::SpacecraftState};
use hifitime::{Epoch, Unit};
use std::{ffi::OsString, fs, io::ErrorKind, path::Path, path::PathBuf, process::Command};

const SCENARIOS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios");
const SCENARIO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
const MU: f64 = 3.986004418e14;
/// ADR 0011 measured 6.9e-5 m before and 1.5e-4 m after the burn over 24 h at DOP853 rtol = atol = 1e-12.
const POSITION_TOL: f64 = 1e-3;
/// The velocity error is the position error times the mean motion, about 1e-3 /s, so 1e-6 m/s is generous.
const VELOCITY_TOL: f64 = 1e-6;
const SHORT: &str = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 2.0\noutput_step_s = 1.0\n\
    frame_orientation = 1\nforces = [\"point_mass\"]\ncentral_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
    integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n[[spacecraft]]\nname = \"s\"\n\
    dry_mass_kg = 1.0\npropellant_mass_kg = 0.0\ninitial_state.keplerian = { semi_major_axis_m = 6878000.0,\n\
    eccentricity = 0.01, inclination_deg = 51.6, raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }\n";

fn tmp(name: &str) -> PathBuf {
    Path::new(env!("CARGO_TARGET_TMPDIR")).join(name)
}

fn write_scenario(name: &str, text: &str) -> anyhow::Result<PathBuf> {
    let path = tmp(name);
    fs::write(&path, text)?;
    Ok(path)
}

/// The file `apsis run` writes for spacecraft `name`: `.name` before the extension.
fn named(out: &Path, name: &str) -> PathBuf {
    let ext = out.extension().and_then(|e| e.to_str()).unwrap_or_default();
    out.with_extension(format!("{name}.{ext}"))
}

/// Runs `apsis run <scenario> --out <out> [extra]` in process; returns what it printed.
fn run(scenario: &Path, out: &Path, extra: &[&str]) -> anyhow::Result<Vec<u8>> {
    let mut args: Vec<OsString> =
        vec!["apsis".into(), "run".into(), scenario.into(), "--out".into(), out.into()];
    args.extend(extra.iter().map(OsString::from));
    let mut stdout = vec![];
    apsis_cli::execute(args, &mut stdout)?;
    Ok(stdout)
}

fn initial_and_burn(s: &scenario::Scenario) -> anyhow::Result<(State, ImpulsiveManeuver)> {
    let Event::Maneuver(_, burn) = s.plan.schedule.events()[0] else {
        anyhow::bail!("no maneuver")
    };
    Ok((s.plan.world.state().spacecraft[0].orbit, burn))
}

/// The analytical state at `epoch`: coast from the initial state, through the scenario's burn once reached.
/// The orbit is Earth-centred, so it advances over the TT seconds elapsed (ADR 0043).
fn reference(s: &scenario::Scenario, epoch: Epoch) -> anyhow::Result<State> {
    let coast = |from: &State, to: Epoch| State {
        epoch: to,
        ..kepler::propagate(
            from,
            MU,
            (to.to_tt_duration() - from.epoch.to_tt_duration()).to_seconds(),
        )
    };
    let (initial, burn) = initial_and_burn(s)?;
    let before =
        if epoch >= burn.epoch { burn.apply(&coast(&initial, burn.epoch))? } else { initial };
    Ok(coast(&before, epoch))
}

fn samples(out: &Path) -> anyhow::Result<Vec<SpacecraftState>> {
    Ok(trajectory::read_csv(fs::File::open(named(out, "leo"))?)?)
}

fn bits(states: &[SpacecraftState]) -> Vec<(Epoch, Vec<u64>)> {
    let words = |s: &SpacecraftState| {
        let (p, v) = (s.orbit.position.iter(), s.orbit.velocity.iter());
        p.chain(v).chain([&s.propellant_mass]).map(|x| x.to_bits()).collect()
    };
    states.iter().map(|s| (s.orbit.epoch, words(s))).collect()
}

fn binary(args: &[&str]) -> anyhow::Result<std::process::Output> {
    Ok(Command::new(env!("CARGO_BIN_EXE_apsis")).args(args).output()?)
}

#[test]
fn csv_run_matches_the_chained_kepler_reference_and_the_burn_is_in_its_sample() -> anyhow::Result<()>
{
    let (path, out) = (Path::new(SCENARIO), tmp("csv_run.csv"));
    let removed = fs::remove_file(&out).map_err(|e| e.kind());
    assert!(matches!(removed, Ok(()) | Err(ErrorKind::NotFound)), "{removed:?}");
    let stdout = run(path, &out, &[])?;
    let (s, got) = (scenario::load(path)?, samples(&out)?);
    assert!(stdout.starts_with(b"1441 samples\nfinal leo 2025-06-02T12:00:00."));
    assert!(!out.exists(), "only the per-spacecraft file is written");
    let (initial, burn) = initial_and_burn(&s)?;
    let start = initial.epoch;
    assert_eq!(got.len(), 1441);
    for (k, g) in (0..).zip(got.iter().map(|g| g.orbit)) {
        assert_eq!(
            (g.epoch, g.frame.centre, g.frame.orientation),
            (start + 60 * k * Unit::Second, 399, 1)
        );
        let want = reference(&s, g.epoch)?;
        assert!((g.position - want.position).norm() < POSITION_TOL, "position {k}");
        assert!((g.velocity - want.velocity).norm() < VELOCITY_TOL, "velocity {k}");
    }
    // ADR 0009: the UTC burn lands 5.9 us before sample 360, so that sample already holds the 10 m/s,
    // and gravity bends it by only n^2 dv t = 6e-11 m/s over the coast.
    let burn = burn.epoch;
    let (before, after) = (got[359].orbit, got[360].orbit);
    assert!(before.epoch < burn && burn < after.epoch);
    assert!(after.epoch - burn < 10 * Unit::Microsecond);
    let tt = after.epoch.to_tt_duration() - start.to_tt_duration();
    let unburnt = kepler::propagate(&initial, MU, tt.to_seconds());
    assert!(((after.velocity - unburnt.velocity).norm() - 10.0).abs() < VELOCITY_TOL);
    Ok(())
}

#[test]
fn binary_samples_equal_csv_samples_bit_for_bit() -> anyhow::Result<()> {
    let (csv, bin) = (tmp("formats.csv"), tmp("formats.bin"));
    run(Path::new(SCENARIO), &csv, &[])?;
    run(Path::new(SCENARIO), &bin, &[])?;
    let binary = trajectory::read_binary(fs::File::open(named(&bin, "leo"))?)?;
    assert_eq!(bits(&binary), bits(&samples(&csv)?));
    Ok(())
}

#[test]
fn two_runs_give_identical_files_and_stdout_that_names_the_sample_count() -> anyhow::Result<()> {
    let [a, b] = ["det_a", "det_b"].map(|n| tmp(&format!("{n}.bin")));
    let (out_a, out_b) = (run(Path::new(SCENARIO), &a, &[])?, run(Path::new(SCENARIO), &b, &[])?);
    assert_eq!(fs::read(named(&a, "leo"))?, fs::read(named(&b, "leo"))?);
    assert_eq!(out_a, out_b);
    assert!(String::from_utf8(out_a)?.contains("1441"));
    Ok(())
}

#[test]
fn pacing_does_not_change_the_output() -> anyhow::Result<()> {
    let short = write_scenario("short_pacing.toml", SHORT)?;
    let [fast, paced] = ["pace_fast", "pace_slow"].map(|n| tmp(&format!("{n}.csv")));
    let (out_fast, out_paced) =
        (run(&short, &fast, &[])?, run(&short, &paced, &["--speed", "1000"])?);
    assert_eq!(fs::read(named(&fast, "s"))?, fs::read(named(&paced, "s"))?);
    assert_eq!(out_fast, out_paced);
    Ok(())
}

#[test]
fn validate_prints_ok_and_the_binary_writes_the_bytes_execute_writes() -> anyhow::Result<()> {
    let ok = binary(&["validate", SCENARIO])?;
    assert_eq!((ok.status.code(), ok.stdout), (Some(0), format!("ok {SCENARIO}\n").into_bytes()));
    let [lib, bin] = ["bin_lib", "bin_bin"].map(|n| tmp(&format!("{n}.csv")));
    run(Path::new(SCENARIO), &lib, &[])?;
    let ran = binary(&["run", SCENARIO, "--out", bin.to_str().unwrap_or_default()])?;
    assert_eq!(ran.status.code(), Some(0));
    assert_eq!(fs::read(named(&lib, "leo"))?, fs::read(named(&bin, "leo"))?);
    Ok(())
}

#[test]
fn schema_1_exits_1_with_the_schema_error_and_writes_nothing() -> anyhow::Result<()> {
    let bad = write_scenario("schema1.toml", "schema = 1\n")?;
    let out = tmp("schema1.csv");
    let _ = fs::remove_file(&out);
    let (bad, out_arg) = (bad.to_str().unwrap_or_default(), out.to_str().unwrap_or_default());
    for args in [vec!["validate", bad], vec!["run", bad, "--out", out_arg]] {
        let o = binary(&args)?;
        assert_eq!(o.status.code(), Some(1), "{args:?}");
        assert!(
            String::from_utf8(o.stderr)?
                .contains("schema 1 is not supported: this build reads schema 2"),
            "{args:?}"
        );
    }
    assert!(!out.exists() && !named(&out, "s").exists());
    Ok(())
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_pair_validates_and_writes_one_file_per_spacecraft_equal_to_the_library_run()
-> anyhow::Result<()> {
    for file in ["leo-24h.toml", "geo-pair.toml", "geo-pair.json"] {
        let path = format!("{SCENARIOS}/{file}");
        let validated = binary(&["validate", &path])?;
        assert_eq!(validated.status.code(), Some(0), "{file}");
        assert_eq!(validated.stdout, format!("ok {path}\n").into_bytes());
    }
    let (path, out) = (PathBuf::from(format!("{SCENARIOS}/geo-pair.toml")), tmp("geo.bin"));
    let stdout = String::from_utf8(run(&path, &out, &[])?)?;
    let (first, second) = (stdout.find("\nfinal geo-a "), stdout.find("\nfinal geo-b "));
    assert!(stdout.starts_with("1009 samples\n") && first.is_some() && first < second);
    assert!(!out.exists());
    let s = scenario::load(&path)?;
    let (mut run, mut want) =
        (Run::new(s.plan.clone(), &s.forces, &[], &[])?, vec![vec![], vec![]]);
    while let Some(sample) = run.next_sample()? {
        for (w, sc) in want.iter_mut().zip(&sample.spacecraft) {
            w.push(*sc);
        }
    }
    for (name, want) in ["geo-a", "geo-b"].into_iter().zip(want) {
        let got = trajectory::read_binary(fs::File::open(named(&out, name))?)?;
        assert_eq!(bits(&got), bits(&want), "{name}");
    }
    Ok(())
}

#[test]
fn every_sample_carries_the_scenarios_constant_propellant() -> anyhow::Result<()> {
    // leo-24h has none and its maneuver is impulsive; the edited short scenario has 12.5 kg and no burn.
    let heavy = SHORT.replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 12.5");
    let heavy = write_scenario("propellant_heavy.toml", &heavy)?;
    let (leo, short) = (tmp("propellant_leo.csv"), tmp("propellant_short.csv"));
    run(Path::new(SCENARIO), &leo, &[])?;
    run(&heavy, &short, &[])?;
    let short = trajectory::read_csv(fs::File::open(named(&short, "s"))?)?;
    for (track, kg) in [(samples(&leo)?, 0.0), (short, 12.5)] {
        assert!(track.len() > 2);
        assert!(track.iter().all(|s| s.propellant_mass.to_bits() == f64::to_bits(kg)), "{kg}");
    }
    Ok(())
}

/// Total mass of geo-a, kg, at 1024 <= m < 2048: one ulp is 2^-52 * 1024.
const ULP_1800: f64 = f64::EPSILON * 1024.0;

#[test]
#[ignore = "dataset: de440s"]
fn geo_pair_propellant_follows_the_finite_burn() -> anyhow::Result<()> {
    // geo-a: dry 1500 kg, propellant 300 kg, 10 N at isp 300 s for 1200 s; mdot = F / (isp g0).
    let (dry, p0, mdot) = (1500.0, 300.0, 10.0 / (300.0 * 9.80665));
    let text = fs::read_to_string(format!("{SCENARIOS}/geo-pair.toml"))?
        .replace("duration_s = 604800.0", "duration_s = 172800.0")
        .replace("output_step_s = 600.0", "output_step_s = 60.0");
    let (path, out) = (write_scenario("geo_burn.toml", &text)?, tmp("geo_burn.csv"));
    run(&path, &out, &[])?;
    let s = scenario::load(&path)?;
    let Some(Event::Burn(_, burn)) =
        s.plan.schedule.events().iter().copied().find(|e| matches!(e, Event::Burn(..)))
    else {
        anyhow::bail!("no burn")
    };
    let end = burn.start + burn.duration;
    let on_the_line =
        |kg: f64, seconds: f64| ((dry + kg) - (dry + p0 - mdot * seconds)).abs() <= 2.0 * ULP_1800;
    let track = trajectory::read_csv(fs::File::open(named(&out, "geo-a"))?)?;
    let (mut inside, mut previous, mut after) = (0, p0, vec![]);
    for s in &track {
        let (t, kg) = (s.orbit.epoch, s.propellant_mass);
        if t <= burn.start {
            assert_eq!(kg.to_bits(), p0.to_bits(), "before the burn");
        } else if t < end {
            inside += 1;
            assert!(on_the_line(kg, (t - burn.start).to_seconds()), "{t}: {kg}");
            assert!(kg < previous, "{t}: not decreasing");
            previous = kg;
        } else {
            after.push(kg);
        }
    }
    assert!(inside >= 18 && after.len() > 100, "{inside} inside, {} after", after.len());
    assert!(after.iter().all(|k| k.to_bits() == after[0].to_bits()));
    assert!(on_the_line(after[0], burn.duration.to_seconds()));
    let b = trajectory::read_csv(fs::File::open(named(&out, "geo-b"))?)?;
    assert!(b.iter().all(|s| s.propellant_mass.to_bits() == 0.0_f64.to_bits()));
    Ok(())
}

#[test]
fn usage_errors_exit_2() -> anyhow::Result<()> {
    let txt = tmp("usage.txt");
    let txt = txt.to_str().unwrap_or_default();
    for args in [vec!["run", SCENARIO, "--out", txt], vec!["run", SCENARIO], vec!["frobnicate"]] {
        assert_eq!(binary(&args)?.status.code(), Some(2), "{args:?}");
    }
    Ok(())
}

#[test]
fn execute_fails_for_a_missing_scenario_and_an_unwritable_output() -> anyhow::Result<()> {
    let short = write_scenario("short_errors.toml", SHORT)?;
    assert!(run(&tmp("no_such_scenario.toml"), &tmp("missing.csv"), &[]).is_err());
    assert!(run(&short, &tmp("no_such_dir").join("out.csv"), &[]).is_err());
    Ok(())
}
