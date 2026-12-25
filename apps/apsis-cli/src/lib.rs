//! The `apsis` command line (ADR 0012, 0022, 0024, 0039, 0052): `validate`, `run` with snapshots and resume, `predict`, `monte-carlo`, `optimise` and `replay`.
//!
//! ```
//! let mut out = vec![];
//! let scenario = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
//! apsis_cli::execute(["apsis", "validate", scenario].map(Into::into), &mut out)?;
//! assert!(out.starts_with(b"ok "));
//! # Ok::<(), anyhow::Error>(())
//! ```
mod serve;

use anyhow::{Context, bail, ensure};
use apsis_core::{catalogue::Sgp4, state::CartesianState, time};
use apsis_io::campaign::{event_columns, spread_path, write_csv, write_spread_csv};
use apsis_io::catalogue;
use apsis_io::record::{
    Output, Product, changes_path, constraint_paths, covariance_path, encode, encode_changes,
    encode_constraints, encode_events, encode_subsystems, events_path, frame, has_subsystems,
    names, outcomes_path, read_changes, read_events, read_outcomes, read_subsystems, read_track,
    read_violations, subsystems_path, track_path, write_tracks,
};
use apsis_io::scenario::{self, Format, Scenario};
use apsis_io::trajectory;
use apsis_net::catalogue::{CELESTRAK, Group, Query};
use apsis_sim::branch::{Branch, predict};
use apsis_sim::campaign::{Campaign, CampaignError, Outcome, Spread, record_each, summarize};
use apsis_sim::clock::ClockMode;
use apsis_sim::optimise::{Status, optimise};
use apsis_sim::run::{Plan, Run, RunError, StateEvent};
use apsis_sim::schedule::Schedule;
use apsis_sim::snapshot;
use apsis_sim::world::{SpacecraftState as State, World, WorldState};
use clap::{Args, Parser, Subcommand};
use hifitime::{Duration, Epoch};
use std::sync::{OnceLock, atomic::AtomicBool};
use std::{ffi::OsString, fs, fs::File, io::Write, num::NonZeroUsize, path::Path, path::PathBuf};
use std::{thread::available_parallelism, time::Instant};

/// A run ended with this many violations of its constraints (ADR 0054); every file was written, and `apsis` exits 3.
#[derive(Debug)]
pub struct Violated(pub usize);

impl std::fmt::Display for Violated {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} constraint violations", self.0)
    }
}

impl std::error::Error for Violated {}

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
        #[arg(long, value_parser = positive)]
        snapshot_every: Option<f64>,
        /// Resume from this snapshot and rewrite the trajectories whole.
        #[arg(long)]
        from: Option<PathBuf>,
    },
    /// Run for `--hours` from the start.
    Predict {
        scenario: PathBuf,
        /// Hours from the scenario's start to the end of the run.
        #[arg(long, value_parser = positive)]
        hours: f64,
        /// Output file, as for `run`.
        #[arg(long, value_parser = output_format)]
        out: Output,
    },
    /// Run the scenario's `[monte_carlo]` campaign; write `--out` (a row a branch), `<stem>.summary.csv` and
    /// `<stem>.spread.csv`.
    MonteCarlo {
        scenario: PathBuf,
        /// Number of branches.
        #[arg(long)]
        runs: NonZeroUsize,
        /// Output file, `.csv`.
        #[arg(long, value_parser = csv_path)]
        out: PathBuf,
        /// Worker threads; default the available parallelism.
        #[arg(long)]
        threads: Option<NonZeroUsize>,
    },
    /// Solve the scenario's `[optimise]` table and write the plan it gives to `--out`.
    ///
    /// The result is a local optimum from the plan as written, not a global one.
    /// A limit the run refuses (an event moved past the epoch, say) stops the search at it: put such limits in the variable's `min`/`max`.
    /// `Stalled` and `Budget` are not solutions.
    /// A least margin at a tie (two passes, a band's two sides, a segment edge) may end `Stalled` or `Budget`.
    /// A margin no variable moves ends `Stalled`. Give a margin an `at_least` of 2 tolerances or more, or `run` may exit 3.
    /// Do not sample finely when optimising over a margin: a 1 s output step costs 25 times that of 1 h.
    #[command(verbatim_doc_comment)]
    Optimise {
        scenario: PathBuf,
        /// Output scenario, in the input's format: `.toml` or `.json`.
        #[arg(long)]
        out: PathBuf,
        /// Worker threads; default the available parallelism.
        #[arg(long)]
        threads: Option<NonZeroUsize>,
    },
    /// Propagate again and compare with a recorded run, from the start or a snapshot.
    Replay {
        scenario: PathBuf,
        /// The `--out` the run was recorded with.
        #[arg(long, value_parser = output_format, required_unless_present = "session")]
        record: Option<Output>,
        /// A twin session record (ADR 0040) to fold through a new twin, comparing each plan's digest.
        #[arg(long, conflicts_with = "record")]
        session: Option<PathBuf>,
        /// Snapshot to resume from; the samples before it are taken from the record.
        #[arg(long, conflicts_with = "session")]
        from: Option<PathBuf>,
    },
    /// Serve the scenario's twin over gRPC (ADR 0046), recording its session; print `listening <addr>`, stop on SIGINT or SIGTERM.
    Serve {
        scenario: PathBuf,
        /// The session record (ADR 0040), created: an existing file is an error.
        #[arg(long)]
        record: PathBuf,
        /// Address to listen on.
        #[arg(long, default_value = "127.0.0.1:50051")]
        listen: std::net::SocketAddr,
        /// A telemetry source (ADR 0044), `tcp:<host:port>` or `file:<path>`; repeatable.
        #[arg(long, value_parser = serve::telemetry)]
        telemetry: Vec<serve::Source>,
        /// Seconds a source may be silent before its connection is dropped.
        #[arg(long = "stale-s", default_value = "10", value_parser = serve::stale)]
        stale: std::time::Duration,
    },
    /// Download and read `CelesTrak` GP catalogue replies (ADR 0047).
    #[command(subcommand)]
    Catalogue(CatalogueCommand),
}

#[derive(Subcommand)]
enum CatalogueCommand {
    /// Download one reply into the cache; print `<sha256> <size_bytes> <objects> <url>`.
    Fetch {
        #[command(flatten)]
        select: Select,
        #[arg(long, hide = true, default_value = CELESTRAK)]
        base: String,
    },
    /// Offline: print an object's TEME state from a cached reply.
    State {
        /// Full SHA-256 of the cached reply.
        sha256: String,
        /// NORAD catalogue number of the object.
        #[arg(long)]
        catnr: u64,
        /// Epoch of the state, UTC.
        #[arg(long, value_parser = utc)]
        at: Epoch,
        /// The state is refused further than this many days from the element epoch.
        #[arg(long, value_parser = positive)]
        max_age_days: f64,
    },
}

#[derive(Args)]
#[group(required = true, multiple = false)]
struct Select {
    /// NORAD catalogue number.
    #[arg(long)]
    catnr: Option<u32>,
    /// `CelesTrak` group name, `[a-z0-9-]+`.
    #[arg(long, value_parser = |g: &str| Group::new(g).ok_or("a group name matches [a-z0-9-]+"))]
    group: Option<Group>,
}

fn utc(text: &str) -> Result<Epoch, String> {
    time::parse_utc(text).map_err(|e| e.to_string())
}

fn output_format(path: &str) -> Result<Output, String> {
    let binary = match path.rsplit_once('.') {
        Some((_, "csv")) => false,
        Some((_, "bin")) => true,
        _ => return Err("the output extension must be .csv or .bin".into()),
    };
    Ok(Output { path: path.into(), binary })
}

fn csv_path(path: &str) -> Result<PathBuf, String> {
    match path.rsplit_once('.') {
        Some((_, "csv")) => Ok(path.into()),
        _ => Err("the output extension must be .csv".into()),
    }
}

fn positive(text: &str) -> Result<f64, String> {
    match text.parse::<f64>() {
        Ok(s) if s.is_finite() && s > 0.0 => Ok(s),
        _ => Err("the value must be finite and positive".into()),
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
            run(&scenario, &out, (from.as_deref(), speed, snapshot_every), None, stdout)?;
        }
        Command::Predict { scenario, hours, out } => {
            run(&scenario, &out, (None, None, None), Some(hours), stdout)?;
        }
        Command::MonteCarlo { scenario, runs, out, threads } => {
            monte_carlo(&scenario, runs, threads, &out, stdout)?;
        }
        Command::Optimise { scenario, out, threads } => {
            solve(&scenario, &out, threads, stdout)?;
        }
        Command::Replay { scenario, record: Some(record), from, .. } => {
            replay(&scenario, &record, from.as_deref(), stdout)?;
        }
        Command::Replay { scenario, session: Some(file), .. } => {
            replay_session(&scenario, &file, stdout)?;
        }
        Command::Replay { .. } => unreachable!("clap requires --record or --session"),
        Command::Serve { scenario, record, listen, telemetry, stale } => {
            serve::serve(&scenario, &record, listen, &telemetry, stale, stdout)?;
        }
        Command::Catalogue(CatalogueCommand::Fetch { select, base }) => {
            let query = match select {
                Select { catnr: Some(n), .. } => Query::Catnr(n),
                Select { group: Some(g), .. } => Query::Group(g),
                Select { .. } => unreachable!("clap requires --catnr or --group"),
            };
            let s = apsis_net::catalogue::fetch(&base, &query, &catalogue::dir())?;
            writeln!(stdout, "{} {} {} {}", s.sha256, s.size_bytes, s.objects, query.url(&base))?;
        }
        Command::Catalogue(CatalogueCommand::State { sha256, catnr, at, max_age_days }) => {
            let elements = catalogue::load(&catalogue::dir(), &sha256)?;
            let e = elements.iter().find(|e| e.norad_id == catnr);
            let e = e.with_context(|| format!("no object {catnr} in {sha256}"))?;
            let c = Sgp4::new(e, Duration::from_days(max_age_days))?.teme(at)?;
            let (r, v) = (c.state.position, c.state.velocity);
            writeln!(
                stdout,
                "{catnr} TEME {} r_m {} {} {} v_m_s {} {} {} elements {}",
                time::format_utc(at),
                r.x,
                r.y,
                r.z,
                v.x,
                v.y,
                v.z,
                time::format_utc(c.elements)
            )?;
        }
    }
    Ok(())
}

/// The first threshold, a multiple of `every`, strictly after `elapsed` seconds.
fn next_due(every: f64, elapsed: f64) -> f64 {
    ((elapsed / every).floor() + 1.0) * every
}

fn load_record(s: &Scenario, out: &Output, k: usize, p: &mut Product) -> anyhow::Result<()> {
    let enough = |path: &Path, n: usize| {
        ensure!(n >= k, "{} holds fewer than {k} samples", path.display());
        Ok(())
    };
    let start = &s.plan.world.state().spacecraft;
    let covariance = covariance_path(out);
    let mut covariances = vec![];
    if start.iter().any(|k| k.covariance.is_some()) {
        let name = || covariance.display().to_string();
        let file = File::open(&covariance).with_context(name)?;
        covariances = trajectory::read_covariance_csv(file, &names(s)).with_context(name)?;
    }
    for (((c, track), initial), id) in
        s.plan.world.config().iter().zip(&mut p.tracks).zip(start).zip(0..)
    {
        let path = track_path(out, &c.name);
        *track = read_track(out, &path)?;
        enough(&path, track.len())?;
        track.truncate(k);
        if c.subsystems.is_some() {
            let path = subsystems_path(out, &c.name);
            let levels = read_subsystems(&path)?;
            enough(&path, levels.len())?;
            track.iter_mut().zip(levels).for_each(|(t, z)| t.subsystems = Some(z));
        }
        if initial.covariance.is_some() {
            let own: Vec<_> = covariances.iter().filter(|r| r.0.0 == id).collect();
            enough(&covariance, own.len())?;
            // A lost row, or the file of another run, would move covariances onto other samples.
            let aligned = own.iter().zip(track.iter()).all(|(r, t)| r.1 == t.orbit.epoch);
            let (file, name) = (covariance.display(), &c.name);
            ensure!(aligned, "{file} has rows at other epochs than the samples of {name}");
            track.iter_mut().zip(own).for_each(|(t, r)| t.covariance = Some(r.2));
        }
    }
    let cut = p.tracks[0].last().map(|t| t.orbit.epoch);
    p.events = read_events(s, &events_path(out))?;
    p.events.retain(|e| cut.is_some_and(|c| e.state.epoch <= c));
    let path = outcomes_path(out);
    let recorded = read_outcomes(s, &path)?;
    p.outcomes = recorded.with_context(|| format!("{} is missing", path.display()))?.rows;
    p.outcomes.retain(|o| cut.is_some_and(|c| o.end <= c));
    if has_subsystems(s) {
        p.changes = read_changes(s, &changes_path(out))?;
        p.changes.retain(|x| cut.is_some_and(|c| x.epoch <= c));
    }
    if !s.constraints.is_empty() {
        p.violations = read_violations(s, &constraint_paths(out)[0])?;
        p.violations.retain(|v| v.end.zip(cut).is_some_and(|(e, c)| e <= c));
    }
    Ok(())
}

fn propagate(
    s: &Scenario,
    out: &Output,
    from: Option<&Path>,
    speed: Option<f64>,
    every: Option<f64>,
) -> anyhow::Result<Product> {
    let start = s.plan.world.state().spacecraft[0].orbit;
    let clock = speed.map_or(ClockMode::Unbounded, |factor| ClockMode::Accelerated { factor });
    let mut p = Product {
        tracks: vec![vec![]; s.plan.world.config().len()],
        events: vec![],
        violations: vec![],
        least: vec![],
        changes: vec![],
        outcomes: vec![],
    };
    let at = match from {
        None => None,
        Some(path) => {
            let file = File::open(path).with_context(|| path.display().to_string())?;
            let at = snapshot::read(file, &s.plan, &s.physics)
                .with_context(|| path.display().to_string())?;
            load_record(s, out, usize::try_from(at.next_sample)?, &mut p)?;
            Some(at)
        }
    };
    let (plan, env) = (s.plan.clone(), &s.environment);
    let mut run = Run::with_subsystems(plan, &s.forces, &s.detectors, &s.pairs, env, at)?;
    run.constrain(&s.constraints)?;
    let elapsed = |t: &State| (t.orbit.epoch - start.epoch).to_seconds();
    let mut due = every.map(|e| (e, next_due(e, p.tracks[0].last().map_or(0.0, elapsed))));
    let (began, mut origin) = (Instant::now(), None);
    while let Some(sample) = run.next_sample()? {
        let epoch = sample.spacecraft[0].orbit.epoch;
        if let Some(at) = clock.release_at(epoch - *origin.get_or_insert(epoch)) {
            std::thread::sleep(at.saturating_sub(began.elapsed()));
        }
        p.tracks.iter_mut().zip(&sample.spacecraft).for_each(|(t, s)| t.push(*s));
        p.events.extend_from_slice(run.events());
        p.violations.extend_from_slice(run.violations());
        p.changes.extend_from_slice(run.changes());
        p.outcomes.extend_from_slice(run.outcomes());
        let now = (epoch - start.epoch).to_seconds();
        if let Some((e, _)) = due.filter(|&(_, d)| now >= d) {
            p.least = run.least();
            write_tracks(out, s, &p)?;
            let at = run.checkpoint();
            let path = out.path.with_extension(format!("{}.snp", at.next_sample));
            let file = File::create(&path).with_context(|| path.display().to_string())?;
            snapshot::write(file, &s.plan, &s.physics, &at)
                .with_context(|| path.display().to_string())?;
            due = Some((e, next_due(e, now)));
        }
    }
    p.events.extend_from_slice(run.events());
    p.violations.extend_from_slice(run.violations());
    p.changes.extend_from_slice(run.changes());
    p.outcomes.extend_from_slice(run.outcomes());
    p.least = run.least();
    if p.tracks[0].last().is_some_and(|last| last.orbit.epoch < s.plan.end) {
        let last = run.finish()?;
        p.tracks.iter_mut().zip(&last.state().spacecraft).for_each(|(t, s)| t.push(*s));
    }
    eprintln!("propagated {} samples in {:?}", p.tracks[0].len(), began.elapsed());
    Ok(p)
}

fn run(
    path: &Path,
    out: &Output,
    (from, speed, every): (Option<&Path>, Option<f64>, Option<f64>),
    hours: Option<f64>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let mut s = scenario::load(path)?;
    if let Some(h) = hours {
        // The step is the unit, so that whole multiples of it are exact.
        let end = s.plan.world.state().spacecraft[0].orbit.epoch
            + s.plan.output * (h * 3600.0 / s.plan.output.to_seconds());
        if end > s.plan.end {
            bail!("--hours {h} ends after the scenario's end");
        }
        s.plan.end = end;
        // A shortened plan is not the one the constraints judge; campaigns take them (ADR 0054).
        s.constraints.clear();
    }
    let p = propagate(&s, out, from, speed, every)?;
    write_tracks(out, &s, &p)?;
    let tracks = &p.tracks;
    write!(stdout, "{} samples", tracks[0].len())?;
    for (name, last) in names(&s).iter().zip(tracks.iter().filter_map(|t| t.last())) {
        let (y, mo, d, h, mi, sec, ns) = last.orbit.epoch.to_gregorian_utc();
        let (p, v) = (last.orbit.position.as_slice(), last.orbit.velocity.as_slice());
        let label = format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{sec:02}.{ns:09}Z");
        write!(stdout, "\nfinal {name} {label} position {p:?} velocity {v:?}")?;
    }
    writeln!(stdout)?;
    if hours.is_some() {
        writeln!(stdout, "no process noise (ADR 0036)")?;
    }
    let n = p.violations.len();
    if !s.constraints.is_empty() {
        writeln!(stdout, "{n} violations")?;
        ensure!(n == 0, Violated(n));
    }
    Ok(())
}

fn workers(threads: Option<NonZeroUsize>) -> NonZeroUsize {
    threads.or_else(|| available_parallelism().ok()).unwrap_or(NonZeroUsize::MIN)
}

/// The plan without covariances, as a branch must not integrate the transition matrix (ADR 0039), and the
/// fork of its run at sample 0, under the scenario's constraints.
fn fork_at_start(s: &Scenario) -> anyhow::Result<(Plan, Branch<'_>)> {
    let mut plan = s.plan.clone();
    let bare = plan.world.state().spacecraft.iter().map(|k| State { covariance: None, ..*k });
    plan.world =
        World::new(plan.world.config().clone(), WorldState { spacecraft: bare.collect() })?;
    let (first, env) = (plan.clone(), &s.environment);
    let mut nominal = Run::with_subsystems(first, &s.forces, &s.detectors, &s.pairs, env, None)?;
    nominal.next_sample()?;
    let mut fork = nominal.fork().context("no sample to fork at")?;
    fork.constrain(&s.constraints);
    Ok((plan, fork))
}

/// Writes `text` to the new file `partial` and loads it, so that its relative paths resolve as beside it; an
/// existing file is refused untouched, and the new one is removed on failure.
fn staged(partial: &Path, text: &str) -> anyhow::Result<Scenario> {
    let name = || partial.display().to_string();
    let mut file = File::create_new(partial).with_context(name)?;
    let written = file.write_all(text.as_bytes()).with_context(name);
    let loaded = written.and_then(|()| {
        scenario::load(partial).context(
            "the file does not load beside --out; with a relative kernel path, keep --out in the scenario's directory",
        )
    });
    if loaded.is_err() {
        fs::remove_file(partial)?;
    }
    loaded
}

/// Writes the scenario with its `[optimise]` table solved (ADR 0052) to `out`, only if it loads as solved;
/// fails after writing when the search did not converge.
fn solve(
    path: &Path,
    out: &Path,
    threads: Option<NonZeroUsize>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    let p = s.optimise.as_ref().context("the scenario has no [optimise] table")?;
    // `load` took the scenario, so its extension is one of the two.
    let (extension, format) = match path.extension() {
        Some(e) if e == "json" => ("json", Format::Json),
        _ => ("toml", Format::Toml),
    };
    let same = out.extension() == path.extension();
    ensure!(same, "--out must have the scenario's extension .{extension}");
    let text = fs::read_to_string(path).with_context(|| path.display().to_string())?;
    // As `rewrite` will read it, before the search is paid for.
    scenario::parse(&text, format).context(
        "a relative kernel path is read from the current directory to rewrite the file: run from the scenario's directory",
    )?;
    // Beside `out`, so that relative paths resolve as they will there.
    let partial = out.with_extension(format!("partial.{extension}"));
    staged(&partial, &text)?;
    fs::remove_file(&partial)?;
    let (plan, fork) = fork_at_start(&s)?;
    let cancel = AtomicBool::new(false);
    let solution = optimise(p, s.mu, &plan.schedule, &fork, workers(threads), &cancel)?;
    writeln!(stdout, "status {:?}", solution.status)?;
    writeln!(stdout, "delta_v_m_s {}", solution.delta_v)?;
    writeln!(stdout, "evaluations {}", solution.evaluations)?;
    for &i in &solution.violated {
        let (value, c) = (solution.values[i], &p.conditions[i]);
        let (bound, tolerance) = (c.bound, c.tolerance);
        writeln!(stdout, "violated {i} value {value} bound {bound:?} tolerance {tolerance}")?;
    }
    let new = scenario::rewrite(&text, format, &solution)?;
    let reloaded = staged(&partial, &new)?;
    // As text, which tells -0 from 0: equal to the bit.
    let want = Schedule::new(solution.events.clone());
    let same = format!("{:?}", reloaded.plan.schedule) == format!("{want:?}");
    let renamed = if same {
        fs::rename(&partial, out).with_context(|| out.display().to_string())
    } else {
        Err(anyhow::anyhow!("the written file's schedule is not the solved one"))
    };
    if renamed.is_err() {
        fs::remove_file(&partial)?;
    }
    renamed?;
    writeln!(stdout, "wrote {}", out.display())?;
    ensure!(
        solution.status == Status::Converged,
        "{:?}: {} holds the last plan, not a solution",
        solution.status,
        out.display()
    );
    Ok(())
}

/// Branches run at a time: their tracks are held until added to the spread, in branch order.
const CHUNK: usize = 64;

fn samples(branch: Branch<'_>) -> Result<Vec<WorldState>, RunError> {
    let (mut run, mut worlds) = (branch.start()?, vec![]);
    while let Some(world) = run.next_sample()? {
        worlds.push(world.clone());
    }
    Ok(worlds)
}

/// Refuses branch `k` unless the end state and propellant of each spacecraft are finite.
fn finite(k: u64, o: &Outcome, spacecraft: usize) -> Result<(), CampaignError> {
    if o.outputs[..7 * spacecraft].iter().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err(CampaignError::NotFinite(k))
    }
}

/// The `n` branches of the campaign `c` in order, the sample epochs of the run without variations and the
/// branches' spread about it (ADR 0057).
fn run_campaign(
    s: &Scenario,
    c: &Campaign,
    n: NonZeroUsize,
    threads: NonZeroUsize,
) -> anyhow::Result<(Vec<Outcome>, Vec<Epoch>, Spread)> {
    let (plan, fork) = fork_at_start(s)?;
    let spacecraft = plan.world.config().len();
    let (events, inputs) = (event_columns(s), vec![OnceLock::new(); n.get()]);
    let branch = |k: usize| {
        let mut b = fork.clone();
        let drawn = c.apply(k as u64, &plan.schedule, &plan.world, &mut b)?;
        inputs[k].set(drawn).expect("each k is built once");
        Ok(b)
    };
    let drain = |k: usize, r| {
        let mut track = vec![];
        let outputs = record_each(r, &events, |w| {
            track.extend(w.spacecraft.iter().map(|s| s.orbit.to_vector()));
        })?;
        let inputs = inputs[k].get().expect("applied first").clone();
        Ok((Outcome { inputs, outputs }, track))
    };
    let worlds = samples(fork.clone()).context("the nominal run, without variations")?;
    let epochs: Vec<_> = worlds.iter().map(|w| w.spacecraft[0].orbit.epoch).collect();
    let (mut spread, mut outcomes) = (Spread::new(worlds), vec![]);
    let cancel = AtomicBool::new(false);
    for first in (0..n.get()).step_by(CHUNK) {
        let results = predict(
            threads,
            CHUNK.min(n.get() - first),
            &cancel,
            |k| branch(first + k),
            |k, r| drain(first + k, r),
        );
        for (r, k) in results.into_iter().zip(first as u64..) {
            let (o, track) = r.map_err(|e| match e {
                RunError::Branch(e) => CampaignError::Branch(k, e),
                e => CampaignError::Run(k, e),
            })?;
            finite(k, &o, spacecraft)?;
            spread.add(&track);
            outcomes.push(o);
        }
    }
    Ok((outcomes, epochs, spread))
}

/// Writes every file or, on failure, none.
fn write_together(files: &[(PathBuf, Vec<u8>)]) -> anyhow::Result<()> {
    for (i, (path, bytes)) in files.iter().enumerate() {
        if let Err(e) = fs::write(path, bytes) {
            files[..i].iter().try_for_each(|(written, _)| fs::remove_file(written))?;
            return Err(e).with_context(|| path.display().to_string());
        }
    }
    Ok(())
}

/// Runs the scenario's campaign of `n` branches (ADR 0039); no file is written unless every branch succeeds.
fn monte_carlo(
    path: &Path,
    n: NonZeroUsize,
    threads: Option<NonZeroUsize>,
    out: &Path,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    let c = s.campaign.as_ref().context("the scenario has no [monte_carlo] table")?;
    let (outcomes, epochs, spread) = run_campaign(&s, c, n, workers(threads))?;
    let spacecraft = s.plan.world.config().len();
    let summary = summarize(&outcomes, spacecraft);
    let (mut branches, mut table) = (vec![], vec![]);
    write_csv(&mut branches, &mut table, &s, c, &outcomes, &summary)?;
    for line in std::str::from_utf8(&branches)?.lines().take_while(|l| l.starts_with('#')) {
        writeln!(stdout, "{line}")?;
    }
    for (i, name) in names(&s).iter().enumerate() {
        let mean: Vec<f64> = summary.columns[7 * i..7 * i + 6].iter().map(|x| x.mean).collect();
        writeln!(stdout, "{name} mean {mean:?}")?;
        for row in summary.covariance[i].row_iter() {
            writeln!(stdout, "{name} covariance {:?}", row.iter().collect::<Vec<_>>())?;
        }
    }
    let mut along = vec![];
    write_spread_csv(&mut along, &s, outcomes.len(), &epochs, &spread)?;
    let files = [
        (out.to_path_buf(), branches),
        (out.with_extension("summary.csv"), table),
        (spread_path(out), along),
    ];
    write_together(&files)?;
    for (path, _) in &files {
        writeln!(stdout, "wrote {}", path.display())?;
    }
    Ok(())
}

/// The epoch and every float of a state as bits, so that replay compares exactly.
fn key(o: &CartesianState, tail: &[f64]) -> impl PartialEq + use<> {
    let floats = o.position.iter().chain(&o.velocity).chain(tail);
    (o.epoch, floats.map(|x| x.to_bits()).collect::<Vec<_>>())
}

/// Prints `identical` when `file` holds `want`; else fails at the first of `old` and `new` that `key` tells apart.
fn verify<T, K: PartialEq, E>(
    file: &Path,
    want: &[u8],
    new: &[T],
    old: impl FnOnce(&Path) -> Result<Vec<T>, E>,
    key: impl Fn(&T) -> K,
    noun: &str,
    stdout: &mut impl Write,
) -> anyhow::Result<()>
where
    anyhow::Error: From<E>,
{
    let bytes = fs::read(file).with_context(|| file.display().to_string())?;
    if bytes == want {
        return Ok(writeln!(stdout, "identical {} {} {noun}s", file.display(), new.len())?);
    }
    let old = old(file)?;
    let shared = old.len().min(new.len());
    let at = old.iter().zip(new).position(|(a, b)| key(a) != key(b)).unwrap_or(shared);
    bail!("{} differs from {noun} {at}", file.display());
}

fn replay(
    path: &Path,
    record: &Output,
    from: Option<&Path>,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    // Before propagating: an outcomes file of another plan is refused here.
    let outcomes = outcomes_path(record);
    let recorded = read_outcomes(&s, &outcomes)?;
    let p = propagate(&s, record, from, None, None)?;
    for (c, states) in s.plan.world.config().iter().zip(&p.tracks) {
        let name = &c.name;
        let want = encode(record, frame(&s), states)?;
        let old = |p: &Path| read_track(record, p);
        let key = |t: &State| key(&t.orbit, &[t.propellant_mass]);
        verify(&track_path(record, name), &want, states, old, key, "sample", stdout)?;
        if let Some(subsystems) = &c.subsystems {
            let want = encode_subsystems(&subsystems.modes, states)?;
            let text = std::str::from_utf8(&want)?;
            // Rows as text, so that the epoch counts too; two header lines precede them.
            let rows = |csv: &str| csv.lines().skip(2).map(str::to_owned).collect::<Vec<_>>();
            let old = |f: &Path| {
                read_subsystems(f)?;
                let csv = fs::read_to_string(f).with_context(|| f.display().to_string())?;
                let same_header = csv.lines().take(2).eq(text.lines().take(2));
                ensure!(same_header, "{} differs", f.display());
                Ok(rows(&csv))
            };
            let path = subsystems_path(record, name);
            verify(&path, &want, &rows(text), old, String::clone, "sample", stdout)?;
        }
    }
    let key = |e: &StateEvent| ((e.spacecraft.0, e.detector, e.rising), key(&e.state, &[]));
    let old = |p: &Path| read_events(&s, p);
    let want = encode_events(&s, &p.events)?;
    verify(&events_path(record), &want, &p.events, old, key, "event", stdout)?;
    if let Some(old) = recorded {
        // Rows, not bytes: the first line's snapshot version may differ.
        let shared = old.rows.len().min(p.outcomes.len());
        let at = old.rows.iter().zip(&p.outcomes).position(|(a, b)| a != b).unwrap_or(shared);
        ensure!(old.rows == p.outcomes, "{} differs from outcome {at}", outcomes.display());
        writeln!(stdout, "identical {} {} outcomes", outcomes.display(), p.outcomes.len())?;
    } else {
        writeln!(stdout, "not recorded {}", outcomes.display())?;
    }
    if has_subsystems(&s) {
        let old = |f: &Path| read_changes(&s, f);
        let want = encode_changes(&s, &p.changes)?;
        verify(&changes_path(record), &want, &p.changes, old, |c| *c, "change", stdout)?;
    }
    let [violations, margins] = constraint_paths(record);
    if s.constraints.is_empty() || !(violations.exists() || margins.exists()) {
        return Ok(());
    }
    let old = |path: &Path| read_violations(&s, path);
    let [want_violations, want_margins] = encode_constraints(&s, &p)?;
    verify(&violations, &want_violations, &p.violations, old, |v| *v, "violation", stdout)?;
    if fs::read(&margins).with_context(|| margins.display().to_string())? != want_margins {
        bail!("{} differs", margins.display());
    }
    Ok(writeln!(stdout, "identical {} {} constraints", margins.display(), p.least.len())?)
}

/// Folds the session record `file` through a new twin of the scenario and fails at the first input whose
/// plan digest differs from the recorded one.
fn replay_session(path: &Path, file: &Path, stdout: &mut impl Write) -> anyhow::Result<()> {
    let s = scenario::load(path)?;
    let name = || file.display().to_string();
    let frames = apsis_io::session::read(File::open(file).with_context(name)?, &s.plan, &s.physics)
        .with_context(name)?;
    let q = &s.process_noise;
    let twin = apsis_sim::twin::Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, q);
    let mut twin = twin.with_environment(&s.environment);
    for (k, (input, want)) in frames.iter().enumerate() {
        let got = twin.apply(input).ok().map(|()| snapshot::digest(twin.plan(), &s.physics));
        if got.transpose()? != *want {
            bail!("{} differs at input {k}", file.display());
        }
    }
    let refused = frames.iter().filter(|f| f.1.is_none()).count();
    Ok(writeln!(stdout, "identical {} {} inputs, {refused} refused", file.display(), frames.len())?)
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
    fn a_non_finite_end_state_or_propellant_of_any_spacecraft_refuses_the_branch() {
        // Two spacecraft, 7 outputs each, then an event time, NaN if there was none.
        let cases = [(7, f64::NAN, false), (13, f64::INFINITY, false), (14, f64::NAN, true)];
        for (i, x, accepted) in cases {
            let mut outputs = vec![0.0; 15];
            outputs[i] = x;
            let got = finite(3, &Outcome { inputs: vec![], outputs }, 2);
            let want = if accepted { Ok(()) } else { Err(CampaignError::NotFinite(3)) };
            assert_eq!(got, want, "output {i}");
        }
    }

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
