//! Versioned scenario loading from TOML or JSON (ADR 0009, 0020, 0022, 0024, 0025): a private serde mirror of the file, checked
//! and built into the `Plan` and forces of a run.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::dataset::DatasetError;
use apsis_core::ephemeris::EphemerisError;
use apsis_core::event::Shadow;
use apsis_core::force::ForceModel;
use apsis_core::time::TimeError;
use apsis_sim::run::{Detector, Plan, RunError};
use serde::Serialize;
use std::io;
use std::path::{Path, PathBuf};

/// The only schema version this build reads.
pub const SCHEMA: u32 = 2;

/// The text format of a scenario.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// A `.toml` file.
    Toml,
    /// A `.json` file with the same keys.
    Json,
}

/// A validated scenario, ready for `Run::new(plan, &forces, &detectors)`.
pub struct Scenario {
    /// The world at the start (`spacecraft[i]` is `SpacecraftId(i)`), the end, the output interval, the
    /// integrator and every maneuver and burn as an event.
    pub plan: Plan,
    /// Force models per spacecraft, each the file's `forces` in order.
    pub forces: Vec<Vec<Box<dyn ForceModel>>>,
    /// Gravitational parameter of the central body, m^3/s^2: from the ephemeris when the file names one,
    /// else `central_body.mu_m3_s2`; `None` for a centre without one.
    pub mu: Option<f64>,
    /// What the forces are made of: the description a snapshot digests beside the plan (ADR 0019, 0022).
    pub physics: Physics,
    /// State-event detectors per spacecraft, each the file's `detectors` in order: `detectors[i][j]` has id
    /// `j` and observes `SpacecraftId(i)`. Empty lists without the key.
    pub detectors: Vec<Vec<Detector>>,
}

/// A serialisable description of everything in a scenario that changes the physics and is not in its
/// `Plan`. Changing this type or [`ForceTerm`] changes the snapshot digest: bump `snapshot::VERSION`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Physics {
    /// The file's `forces`, in order, as built for every spacecraft.
    pub forces: Vec<ForceTerm>,
    /// Manifest SHA-256 of each `ephemeris` kernel in file order, then of `gm`, then of `pck`, then of the
    /// gravity field's dataset when a `gravity_field` force is present; empty without an `ephemeris` table.
    pub datasets: Vec<String>,
    /// The file's `detectors`, in order; empty without the key.
    pub detectors: Vec<DetectorTerm>,
}

/// One eclipse detector of a scenario: its place in the list is its id, its name labels its events.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DetectorTerm {
    /// The name in the events file: unique, `[A-Za-z0-9_-]+`.
    pub name: String,
    /// NAIF id of the occulting body.
    pub body: i32,
    /// The shadow boundary watched.
    pub shadow: Shadow,
}

/// One force of a scenario with the gravitational parameter its model uses, m^3/s^2.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub enum ForceTerm {
    /// Point-mass gravity of the central body.
    PointMass {
        /// The central body's gravitational parameter.
        mu: f64,
    },
    /// Third-body gravity of NAIF `body`.
    ThirdBody {
        /// NAIF id of the body.
        body: i32,
        /// The body's gravitational parameter.
        gm: f64,
    },
    /// Non-spherical gravity of the central body from a spherical-harmonic field (ADR 0025).
    GravityField {
        /// Largest degree summed.
        degree: usize,
        /// Largest order summed.
        order: usize,
        /// The field's own gravitational parameter, m^3/s^2, scaling its coefficients.
        gm: f64,
        /// The field's reference radius, m.
        radius: f64,
    },
}

/// Why a scenario cannot be loaded.
#[derive(Debug, thiserror::Error)]
pub enum ScenarioError {
    /// The file could not be read.
    #[error("cannot read {}", path.display())]
    Io {
        /// The scenario file.
        path: PathBuf,
        /// The read error.
        source: io::Error,
    },
    /// The file extension is neither `.toml` nor `.json`.
    #[error("{}: the scenario extension must be .toml or .json", .0.display())]
    Extension(PathBuf),
    /// TOML syntax error, or an unknown, missing or mistyped key, with line and column.
    #[error(transparent)]
    Toml(#[from] toml::de::Error),
    /// JSON syntax error, or an unknown, missing or mistyped key, with line and column.
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    /// The file declares a schema this build does not read.
    #[error("schema {found} is not supported: this build reads schema {SCHEMA}")]
    Version {
        /// The declared schema.
        found: u32,
    },
    /// An epoch `time::parse_utc` refuses.
    #[error("{key}: {source}")]
    Time {
        /// The offending key, for example `spacecraft[0].maneuvers[0].epoch_utc`.
        key: String,
        /// The parser's error.
        source: TimeError,
    },
    /// A value that parses but is physically or numerically unusable.
    #[error("{key}: {reason}")]
    Invalid {
        /// The offending key, for example `spacecraft[1].dry_mass_kg` or `forces[2]`.
        key: String,
        /// What is wrong with it.
        reason: &'static str,
    },
    /// A dataset `dataset::locate` refuses: unknown, missing from the cache or mismatched.
    #[error(transparent)]
    Dataset(#[from] DatasetError),
    /// The kernels the file names do not load.
    #[error(transparent)]
    Ephemeris(#[from] EphemerisError),
    /// The plan is one `Run::new` refuses.
    #[error(transparent)]
    Run(#[from] RunError),
}

/// Parses and validates scenario text, and builds its plan and forces.
pub fn parse(text: &str, format: Format) -> Result<Scenario, ScenarioError> {
    unimplemented!()
}

/// Reads, parses and validates a scenario file: `.toml` or `.json`.
pub fn load(path: &Path) -> Result<Scenario, ScenarioError> {
    unimplemented!()
}
