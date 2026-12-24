//! The `apsis-viewer` binary: the native viewer's window, or one picture of it.
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use anyhow::{Context as _, Result, anyhow, ensure};
use apsis_io::{record::Output, scenario};
use apsis_viewer::camera::Focus;
use apsis_viewer::gui::{self, Aim, App, picture};
use apsis_viewer::palette::Names;
use apsis_viewer::recording::Recording;
use clap::Parser;
use hifitime::Unit;

/// Shows a finished run: its trajectories around the central body, at any moment of it.
#[derive(Parser)]
#[command(name = "apsis-viewer")]
struct Args {
    /// The scenario of the run, .toml or .json; without one the window is empty.
    #[arg(requires = "out")]
    scenario: Option<PathBuf>,
    /// What `apsis run <SCENARIO> --out` was given, .csv or .bin.
    #[arg(long, requires = "scenario", value_parser = output)]
    out: Option<Output>,
    /// Start at this many seconds after the run's start.
    #[arg(long, requires = "scenario", default_value_t = 0.0, allow_negative_numbers = true)]
    at: f64,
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
        _ => App::new(),
    };
    let Some(file) = args.picture else {
        return gui::run(app).map_err(|error| anyhow!("the window: {error}"));
    };
    let png = picture::render(&mut app, [args.size[0], args.size[1]])?;
    std::fs::write(&file, png).with_context(|| format!("cannot write {}", file.display()))
}

fn open(args: &Args, file: &Path, out: &Output) -> Result<App> {
    let scenario = scenario::load(file)
        .with_context(|| format!("cannot read the scenario {}", file.display()))?;
    let name = file.file_stem().unwrap_or_default().to_string_lossy().into_owned();
    let run = Recording::read(name, scenario, out)
        .with_context(|| format!("cannot show the run {}", out.path.display()))?;
    let (start, end) = run.span();
    let length = (end - start).to_seconds();
    ensure!(
        (0.0..=length).contains(&args.at),
        "--at {} is outside the run, which is from 0 to {length} s",
        args.at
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
    let mut at = start + args.at * Unit::Second;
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
