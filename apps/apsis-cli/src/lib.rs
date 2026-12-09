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
use apsis_sim::run::Run;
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
        /// Output file: `.csv` or `.bin`; each spacecraft is written to it with `.<name>` before the extension.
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
    let names: Vec<_> = s.plan.world.config().iter().map(|c| c.name.clone()).collect();
    let start = s.plan.world.state().spacecraft[0].orbit;
    let end = s.plan.end;
    let clock = speed.map_or(ClockMode::Unbounded, |factor| ClockMode::Accelerated { factor });
    let mut run = Run::new(s.plan, &s.forces, &[])?;
    let began = Instant::now();
    let mut tracks = vec![vec![]; names.len()];
    while let Some(sample) = run.next_sample()? {
        if let Some(at) = clock.release_at(sample.spacecraft[0].orbit.epoch - start.epoch) {
            std::thread::sleep(at.saturating_sub(began.elapsed()));
        }
        tracks.iter_mut().zip(&sample.spacecraft).for_each(|(t, s)| t.push(s.orbit));
    }
    if tracks[0].last().is_some_and(|last| last.epoch < end) {
        let last = run.finish()?;
        tracks.iter_mut().zip(&last.state().spacecraft).for_each(|(t, s)| t.push(s.orbit));
    }
    let count = tracks[0].len();
    eprintln!("propagated {count} samples in {:?}", began.elapsed());
    write!(stdout, "{count} samples")?;
    let extension = if out.binary { "bin" } else { "csv" };
    for (name, states) in names.iter().zip(&tracks) {
        let file = File::create(out.path.with_extension(format!("{name}.{extension}")))?;
        if out.binary {
            trajectory::write_binary(file, start.frame, states)?;
        } else {
            trajectory::write_csv(file, start.frame, states)?;
        }
        if let Some(last) = states.last() {
            let (y, mo, d, h, mi, sec, ns) = last.epoch.to_gregorian_utc();
            let (p, v) = (last.position.as_slice(), last.velocity.as_slice());
            let label = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{sec:02}.{ns:09}Z");
            write!(stdout, "\nfinal {name} {label} position {p:?} velocity {v:?}")?;
        }
    }
    writeln!(stdout)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const TARGET: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../target");
    const OFF_STEP: &str = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 2.5\n\
        output_step_s = 1.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
        central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
        integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n\
        [[spacecraft]]\nname = \"s\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.0\n\
        initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }\n";

    #[test]
    fn a_duration_off_the_step_appends_the_final_state() -> anyhow::Result<()> {
        let (path, out) = (format!("{TARGET}/off_step.toml"), format!("{TARGET}/off_step.csv"));
        std::fs::write(&path, OFF_STEP)?;
        let mut stdout = vec![];
        execute(["apsis", "run", &path, "--out", &out].map(Into::into), &mut stdout)?;
        assert!(stdout.starts_with(b"4 samples\nfinal s 2025-06-01T12:00:02."));
        Ok(())
    }
}
