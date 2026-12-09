//! The `apsis` command line (ADR 0012, 0022): `validate`, `run` with snapshots and resume, and `replay`.
//!
//! ```
//! let mut out = vec![];
//! let scenario = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
//! apsis_cli::execute(["apsis", "validate", scenario].map(Into::into), &mut out)?;
//! assert!(out.starts_with(b"ok "));
//! # Ok::<(), anyhow::Error>(())
//! ```
use anyhow::{Context, bail};
use apsis_core::frame::FrameId;
use apsis_io::scenario::{self, Scenario};
use apsis_io::trajectory;
use apsis_sim::clock::ClockMode;
use apsis_sim::run::Run;
use apsis_sim::snapshot;
use apsis_sim::world::SpacecraftState as State;
use clap::{Parser, Subcommand};
use std::{ffi::OsString, fs, fs::File, io::Write, path::Path, path::PathBuf, time::Instant};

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
        /// Rewrite the trajectories and write `<stem>.<k>.snp` after the first sample at or after each multiple of this many seconds.
        #[arg(long, value_parser = interval)]
        snapshot_every: Option<f64>,
        /// Resume from this snapshot and rewrite the trajectories whole.
        #[arg(long)]
        from: Option<PathBuf>,
    },
    /// Propagate again and compare with a recorded run, from the start or a snapshot.
    Replay {
        scenario: PathBuf,
        /// The `--out` the run was recorded with.
        #[arg(long, value_parser = output_format)]
        record: Output,
        /// Snapshot to resume from; the samples before it are taken from the record.
        #[arg(long)]
        from: Option<PathBuf>,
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

fn interval(text: &str) -> Result<f64, String> {
    match text.parse::<f64>() {
        Ok(s) if s.is_finite() && s > 0.0 => Ok(s),
        _ => Err("the interval must be finite and positive".into()),
    }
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
        Command::Run { scenario, out, speed, snapshot_every, from } => {
            run(&scenario, &out, from.as_deref(), speed, snapshot_every, stdout)?;
        }
        Command::Replay { scenario, record, from } => {
            replay(&scenario, &record, from.as_deref(), stdout)?;
        }
    }
    Ok(())
}

fn names(s: &Scenario) -> Vec<String> {
    s.plan.world.config().iter().map(|c| c.name.clone()).collect()
}

fn track_path(out: &Output, name: &str) -> PathBuf {
    out.path.with_extension(format!("{name}.{}", if out.binary { "bin" } else { "csv" }))
}

fn encode(out: &Output, frame: FrameId, states: &[State]) -> anyhow::Result<Vec<u8>> {
    let mut bytes = vec![];
    if out.binary {
        trajectory::write_binary(&mut bytes, frame, states)?;
    } else {
        trajectory::write_csv(&mut bytes, frame, states)?;
    }
    Ok(bytes)
}

fn read_track(out: &Output, path: &Path) -> anyhow::Result<Vec<State>> {
    let file = File::open(path).with_context(|| path.display().to_string())?;
    let read = if out.binary { trajectory::read_binary(file) } else { trajectory::read_csv(file) };
    read.with_context(|| path.display().to_string())
}

fn write_tracks(out: &Output, s: &Scenario, tracks: &[Vec<State>]) -> anyhow::Result<()> {
    let frame = s.plan.world.state().spacecraft[0].orbit.frame;
    for (name, states) in names(s).iter().zip(tracks) {
        let path = track_path(out, name);
        fs::write(&path, encode(out, frame, states)?)
            .with_context(|| path.display().to_string())?;
    }
    Ok(())
}

/// The first threshold, a multiple of `every`, strictly after `elapsed` seconds.
fn next_due(every: f64, elapsed: f64) -> f64 {
    ((elapsed / every).floor() + 1.0) * every
}

fn propagate(
    s: &Scenario,
    out: &Output,
    from: Option<&Path>,
    speed: Option<f64>,
    every: Option<f64>,
) -> anyhow::Result<Vec<Vec<State>>> {
    let start = s.plan.world.state().spacecraft[0].orbit;
    let clock = speed.map_or(ClockMode::Unbounded, |factor| ClockMode::Accelerated { factor });
    let mut tracks = vec![vec![]; s.plan.world.config().len()];
    let mut run = match from {
        None => Run::new(s.plan.clone(), &s.forces, &[])?,
        Some(path) => {
            let file = File::open(path).with_context(|| path.display().to_string())?;
            let at = snapshot::read(file, &s.plan, &s.physics)
                .with_context(|| path.display().to_string())?;
            let k = usize::try_from(at.next_sample)?;
            for (name, track) in names(s).iter().zip(&mut tracks) {
                let path = track_path(out, name);
                *track = read_track(out, &path)?;
                if track.len() < k {
                    bail!("{} holds fewer than {k} samples", path.display());
                }
                track.truncate(k);
            }
            Run::resume(s.plan.clone(), &s.forces, &[], at)?
        }
    };
    let elapsed = |t: &State| (t.orbit.epoch - start.epoch).to_seconds();
    let mut due = every.map(|e| (e, next_due(e, tracks[0].last().map_or(0.0, elapsed))));
    let (began, mut origin) = (Instant::now(), None);
    while let Some(sample) = run.next_sample()? {
        let epoch = sample.spacecraft[0].orbit.epoch;
        if let Some(at) = clock.release_at(epoch - *origin.get_or_insert(epoch)) {
            std::thread::sleep(at.saturating_sub(began.elapsed()));
        }
        tracks.iter_mut().zip(&sample.spacecraft).for_each(|(t, s)| t.push(*s));
        let now = (epoch - start.epoch).to_seconds();
        if let Some((e, _)) = due.filter(|&(_, d)| now >= d) {
            write_tracks(out, s, &tracks)?;
            let at = run.checkpoint();
            let path = out.path.with_extension(format!("{}.snp", at.next_sample));
            let file = File::create(&path).with_context(|| path.display().to_string())?;
            snapshot::write(file, &s.plan, &s.physics, &at)
                .with_context(|| path.display().to_string())?;
            due = Some((e, next_due(e, now)));
        }
    }
    if tracks[0].last().is_some_and(|last| last.orbit.epoch < s.plan.end) {
        let last = run.finish()?;
        tracks.iter_mut().zip(&last.state().spacecraft).for_each(|(t, s)| t.push(*s));
    }
    eprintln!("propagated {} samples in {:?}", tracks[0].len(), began.elapsed());
    Ok(tracks)
}

fn run(
    path: &Path,
    out: &Output,
    from: Option<&Path>,
    speed: Option<f64>,
    every: Option<f64>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    let tracks = propagate(&s, out, from, speed, every)?;
    write_tracks(out, &s, &tracks)?;
    write!(stdout, "{} samples", tracks[0].len())?;
    for (name, last) in names(&s).iter().zip(tracks.iter().filter_map(|t| t.last())) {
        let (y, mo, d, h, mi, sec, ns) = last.orbit.epoch.to_gregorian_utc();
        let (p, v) = (last.orbit.position.as_slice(), last.orbit.velocity.as_slice());
        let label = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{sec:02}.{ns:09}Z");
        write!(stdout, "\nfinal {name} {label} position {p:?} velocity {v:?}")?;
    }
    writeln!(stdout)?;
    Ok(())
}

/// Whether two states differ in any bit.
fn differs(a: &State, b: &State) -> bool {
    let bits = |s: &State| {
        let o = &s.orbit;
        o.position
            .iter()
            .chain(&o.velocity)
            .chain([&s.propellant_mass])
            .map(|x| x.to_bits())
            .collect::<Vec<_>>()
    };
    a.orbit.epoch != b.orbit.epoch || bits(a) != bits(b)
}

fn replay(
    path: &Path,
    record: &Output,
    from: Option<&Path>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    let tracks = propagate(&s, record, from, None, None)?;
    let frame = s.plan.world.state().spacecraft[0].orbit.frame;
    for (name, states) in names(&s).iter().zip(&tracks) {
        let file = track_path(record, name);
        let bytes = fs::read(&file).with_context(|| file.display().to_string())?;
        if bytes == encode(record, frame, states)? {
            writeln!(stdout, "identical {} {} samples", file.display(), states.len())?;
        } else {
            let old = read_track(record, &file)?;
            let shared = old.len().min(states.len());
            let at = old.iter().zip(states).position(|(a, b)| differs(a, b)).unwrap_or(shared);
            bail!("{} differs from sample {at}", file.display());
        }
    }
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
