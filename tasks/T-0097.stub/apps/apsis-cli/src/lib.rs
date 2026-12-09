//! The `apsis` command line (ADR 0012, 0022, 0024): `validate`, `run` with snapshots and resume, and `replay`.
//!
//! ```
//! let mut out = vec![];
//! let scenario = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
//! apsis_cli::execute(["apsis", "validate", scenario].map(Into::into), &mut out)?;
//! assert!(out.starts_with(b"ok "));
//! # Ok::<(), anyhow::Error>(())
//! ```
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use apsis_core as _;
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
    unimplemented!()
}
