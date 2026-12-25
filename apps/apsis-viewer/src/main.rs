//! The `apsis-viewer` binary: the native viewer's window, or one picture of it.
use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use anyhow::{Context as _, Result, anyhow, ensure};
use apsis_io::scenario::{self, Scenario};
use apsis_io::{record::Output, telemetry};
use apsis_sim::twin::Input;
use apsis_viewer::camera::Focus;
use apsis_viewer::gui::{self, Aim, App, picture};
use apsis_viewer::palette::Names;
use apsis_viewer::recording::Recording;
use apsis_viewer::source::Live;
use clap::Parser;
use hifitime::Unit;

/// Shows a finished run, or a session live in this process: its trajectories around the central body, at any moment.
#[derive(Parser)]
#[command(name = "apsis-viewer")]
struct Args {
    /// The scenario, .toml or .json: without --out a session is opened on it. Without a scenario the window is empty.
    scenario: Option<PathBuf>,
    /// What `apsis run <SCENARIO> --out` was given, .csv or .bin.
    #[arg(long, requires = "scenario", value_parser = output)]
    out: Option<Output>,
    /// Give the session these estimates, telemetry in JSON Lines, each once the prediction before it has ended.
    #[arg(long, value_name = "FILE", requires = "scenario", conflicts_with = "out")]
    estimates: Option<PathBuf>,
    /// Keep the session's record in this file, a new one.
    #[arg(long, value_name = "FILE", requires = "scenario", conflicts_with = "out")]
    record: Option<PathBuf>,
    /// Have the picture when this many parts of the last prediction are out, not when it has ended.
    #[arg(long, value_name = "COUNT", requires = "picture", conflicts_with = "out")]
    parts: Option<usize>,
    /// Start at this many seconds after the run's start; a session starts at its now without this.
    #[arg(long, requires = "scenario", allow_negative_numbers = true)]
    at: Option<f64>,
    /// Start at the first event from then on whose name holds these words, such as "eclipse begins".
    #[arg(long, requires = "scenario")]
    event: Option<String>,
    /// Show this many seconds of the timeline, about the start.
    #[arg(long, requires = "scenario", value_parser = positive)]
    timeline: Option<f64>,
    /// Open the palette on this text.
    #[arg(long, requires = "scenario")]
    palette: Option<String>,
    /// Do what the palette offers first for this text, such as "workspace plots" or "hide inspector"; repeatable, in order.
    #[arg(long = "do", value_name = "TEXT", requires = "scenario")]
    asked: Vec<String>,
    /// Keep the named workspaces in this file; without it a window has one of the user's, and a picture none.
    #[arg(long, value_name = "FILE", requires = "scenario")]
    workspaces: Option<PathBuf>,
    /// Select and look at this spacecraft instead of the central body.
    #[arg(long, requires = "scenario")]
    focus: Option<String>,
    /// From the eye to what it looks at, m.
    #[arg(long, requires = "scenario", value_parser = positive)]
    distance: Option<f64>,
    /// Of the eye about the frame's z axis from x, degrees.
    #[arg(long, requires = "scenario", allow_negative_numbers = true, value_parser = finite)]
    yaw: Option<f64>,
    /// Of the eye above the frame's xy plane, degrees.
    #[arg(long, requires = "scenario", allow_negative_numbers = true, value_parser = finite)]
    pitch: Option<f64>,
    /// Write a picture of the window to this PNG file, and open none.
    #[arg(long)]
    picture: Option<PathBuf>,
    /// The picture's width and height, pixels.
    #[arg(long, requires = "picture", num_args = 2, default_values_t = [1920, 1080])]
    size: Vec<u32>,
}

/// Only to end when a session never publishes what a picture waits for.
const SILENCE: Duration = Duration::from_secs(60);

fn output(path: &str) -> Result<Output, String> {
    let binary = match Path::new(path).extension().and_then(|e| e.to_str()) {
        Some("csv") => false,
        Some("bin") => true,
        _ => return Err("the extension must be .csv or .bin, as `apsis run` writes".into()),
    };
    Ok(Output { path: path.into(), binary })
}

fn finite(text: &str) -> Result<f64, String> {
    text.parse().ok().filter(|x: &f64| x.is_finite()).ok_or("not a finite number".into())
}

fn positive(text: &str) -> Result<f64, String> {
    finite(text).ok().filter(|x| *x > 0.0).ok_or("not a positive number".into())
}

fn main() -> ExitCode {
    match show(Args::parse()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("apsis-viewer: {error:#}");
            ExitCode::FAILURE
        }
    }
}

fn show(args: Args) -> Result<()> {
    let mut app = match (&args.scenario, &args.out) {
        (Some(scenario), Some(out)) => open(&args, scenario, out)?,
        (Some(scenario), None) => follow(&args, scenario)?,
        _ => App::new(),
    };
    let Some(file) = args.picture else {
        return gui::run(app).map_err(|error| anyhow!("the window: {error}"));
    };
    let png = picture::render(&mut app, [args.size[0], args.size[1]])?;
    std::fs::write(&file, png).with_context(|| format!("cannot write {}", file.display()))
}

/// The scenario in `file` and its name.
fn load(file: &Path) -> Result<(String, Scenario)> {
    let scenario = scenario::load(file)
        .with_context(|| format!("cannot read the scenario {}", file.display()))?;
    Ok((file.file_stem().unwrap_or_default().to_string_lossy().into_owned(), scenario))
}

fn open(args: &Args, file: &Path, out: &Output) -> Result<App> {
    let (name, scenario) = load(file)?;
    let run = Recording::read(name, scenario, out)
        .with_context(|| format!("cannot show the run {}", out.path.display()))?;
    show_run(args, run)
}

/// Opens a session on the scenario in `file`. For a picture it is what the arguments alone give, else as it goes.
fn follow(args: &Args, file: &Path) -> Result<App> {
    let (name, scenario) = load(file)?;
    let inputs = args.estimates.as_deref().map_or(Ok(vec![]), estimates)?;
    let record = args.record.as_deref();
    let record = record.map_or_else(|| File::create("/dev/null"), File::create_new);
    let record = record.with_context(|| {
        let file = args.record.as_deref().unwrap_or(Path::new("/dev/null"));
        format!("cannot make the record {}", file.display())
    })?;
    let (_, mut live) = Live::open(scenario, record);
    live.feed(inputs, args.parts.unwrap_or(usize::MAX));
    if args.picture.is_none() {
        let mut app = show_run(args, Recording::live(name, &live))?;
        app.follow(live);
        return Ok(app);
    }
    let mut last = Instant::now();
    while !live.settled() {
        if live.poll() {
            last = Instant::now();
        }
        ensure!(last.elapsed() < SILENCE, "the session published nothing for {SILENCE:?}");
        std::thread::sleep(Duration::from_millis(1));
    }
    show_run(args, Recording::live(name, &live))
}

/// The estimates in `file`, one on each line.
fn estimates(file: &Path) -> Result<Vec<Input>> {
    let bytes = std::fs::read(file)
        .with_context(|| format!("cannot read the estimates {}", file.display()))?;
    let lines = (1..).zip(bytes.split(|b| *b == b'\n')).filter(|(_, line)| !line.is_empty());
    let input = |(n, line): (usize, &[u8])| {
        let record = telemetry::parse(line, 0)
            .with_context(|| format!("line {n} of the estimates {}", file.display()))?;
        Ok(record.input)
    };
    lines.map(input).collect()
}

fn show_run(args: &Args, run: Recording) -> Result<App> {
    let (start, end) = run.span();
    let length = (end - start).to_seconds();
    let at = args.at.unwrap_or_default();
    ensure!(
        (0.0..=length).contains(&at),
        "--at {at} is outside the run, which is from 0 to {length} s"
    );
    let focus = args.focus.as_ref().map(|name| {
        let id = run.names.iter().position(|n| n == name);
        id.map(Focus::Craft)
            .with_context(|| format!("--focus {name}: the run has only {}", run.names.join(", ")))
    });
    let aim = Aim {
        focus: focus.transpose()?,
        distance: args.distance,
        yaw: args.yaw.map(f64::to_radians),
        pitch: args.pitch.map(f64::to_radians),
        timeline: args.timeline,
        palette: args.palette.clone(),
        #[expect(clippy::cast_precision_loss, reason = "a width")]
        width: args.picture.is_some().then_some(args.size[0] as f32),
    };
    let mut at = args.at.map_or(run.now, |at| start + at * Unit::Second);
    if let Some(text) = &args.event {
        let marks = &run.events.marks;
        let from = marks.partition_point(|m| m.at < at);
        let found = Names::new(run.events.mark_names()).find(text, from);
        let first = found.into_iter().min();
        at =
            marks[first.with_context(|| format!("--event {text}: no such event from then on"))?].at;
    }
    let mut app = App::open(run, at, aim);
    if let Some(file) = &args.workspaces {
        app.keep(file.clone()).map_err(|why| anyhow!(why))?;
    } else if let Some(home) = home().filter(|_| args.picture.is_none()) {
        app.keep_default(home.join("apsis/viewer-workspaces.json"));
    }
    for text in &args.asked {
        app.perform(text).map_err(|why| anyhow!("--do {text}: {why}"))?;
    }
    Ok(app)
}

/// Where the user's settings are, by the XDG base directory specification.
fn home() -> Option<PathBuf> {
    let set = std::env::var_os("XDG_CONFIG_HOME").map(PathBuf::from).filter(|p| p.is_absolute());
    set.or_else(|| Some(std::env::home_dir()?.join(".config")))
}
