//! The `apsis` command line (ADR 0012): `validate` and `run` over a scenario file.
//!
//! ```
//! let mut out = vec![];
//! let scenario = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
//! apsis_cli::execute(["apsis", "validate", scenario].map(Into::into), &mut out)?;
//! assert!(out.starts_with(b"ok "));
//! # Ok::<(), anyhow::Error>(())
//! ```
use apsis_io::{scenario, trajectory};
use apsis_sim::clock::ClockMode;
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use clap::{Parser, Subcommand};
use std::{ffi::OsString, fs::File, io::Write, path::Path, path::PathBuf, time::Instant};

#[derive(Parser)]
#[command(name = "apsis", version)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Check that a scenario file loads.
    Validate { scenario: PathBuf },
    /// Propagate a scenario and write its trajectory.
    Run {
        scenario: PathBuf,
        /// Output file: `.csv` or `.bin`.
        #[arg(long, value_parser = output_format)]
        out: Output,
        /// Pace the run at this many simulated seconds per wall second.
        #[arg(long)]
        speed: Option<f64>,
    },
}

#[derive(Clone)]
struct Output {
    path: PathBuf,
    binary: bool,
}

fn output_format(path: &str) -> Result<Output, String> {
    let binary = match path.rsplit_once('.') {
        Some((_, "csv")) => false,
        Some((_, "bin")) => true,
        _ => return Err("the output extension must be .csv or .bin".into()),
    };
    Ok(Output { path: path.into(), binary })
}

/// Runs the command line `args` (the program name first), writing the deterministic summary to `stdout`.
///
/// A usage error is returned as a `clap::Error` inside the `anyhow::Error`.
pub fn execute(
    args: impl IntoIterator<Item = OsString>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    match Cli::try_parse_from(args)?.command {
        Command::Validate { scenario } => {
            scenario::load(&scenario)?;
            writeln!(stdout, "ok {}", scenario.display())?;
        }
        Command::Run { scenario, out, speed } => run(&scenario, &out, speed, stdout)?,
    }
    Ok(())
}

fn run(
    path: &Path,
    out: &Output,
    speed: Option<f64>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    let forces = [s.force_models()];
    let (start, frame) = (s.initial.epoch, s.initial.frame);
    let name = path.file_stem().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    let config = [SpacecraftConfig { name, dry_mass: 1.0 }];
    let orbit = SpacecraftState { orbit: s.initial, propellant_mass: 0.0 };
    let plan = Plan {
        world: World::new(config.into(), WorldState { spacecraft: vec![orbit] })?,
        end: start + s.duration,
        output: s.output_step,
        integrator: s.integrator,
        schedule: Schedule::new(
            s.maneuvers.iter().map(|m| Event::Maneuver(SpacecraftId(0), *m)).collect(),
        ),
    };
    let clock = speed.map_or(ClockMode::Unbounded, |factor| ClockMode::Accelerated { factor });
    let mut run = Run::new(plan, &forces)?;
    let began = Instant::now();
    let mut states = vec![];
    while let Some(sample) = run.next_sample()? {
        let sample = sample.spacecraft[0].orbit;
        if let Some(at) = clock.release_at(sample.epoch - start) {
            std::thread::sleep(at.saturating_sub(began.elapsed()));
        }
        states.push(sample);
    }
    if states.last().is_some_and(|last| last.epoch < start + s.duration) {
        states.push(run.finish()?.state().spacecraft[0].orbit);
    }
    eprintln!("propagated {} samples in {:?}", states.len(), began.elapsed());
    let file = File::create(&out.path)?;
    if out.binary {
        trajectory::write_binary(file, frame, &states)?;
    } else {
        trajectory::write_csv(file, frame, &states)?;
    }
    if let Some(last) = states.last() {
        let (y, mo, d, h, mi, sec, ns) = last.epoch.to_gregorian_utc();
        let (p, v) = (last.position.as_slice(), last.velocity.as_slice());
        let label = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{sec:02}.{ns:09}Z");
        writeln!(stdout, "{} samples\nfinal {label} position {p:?} velocity {v:?}", states.len())?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const TARGET: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../target");
    const OFF_STEP: &str = "schema = 1\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 2.5\n\
        output_step_s = 1.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
        central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
        integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\nmaneuvers = []\n\
        initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }\n";

    #[test]
    fn a_duration_off_the_step_appends_the_final_state() -> anyhow::Result<()> {
        let (path, out) = (format!("{TARGET}/off_step.toml"), format!("{TARGET}/off_step.csv"));
        std::fs::write(&path, OFF_STEP)?;
        let mut stdout = vec![];
        execute(["apsis", "run", &path, "--out", &out].map(Into::into), &mut stdout)?;
        assert!(stdout.starts_with(b"4 samples\nfinal 2025-06-01T12:00:02."));
        Ok(())
    }
}
