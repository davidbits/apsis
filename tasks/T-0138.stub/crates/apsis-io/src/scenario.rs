//! Versioned scenario loading from TOML or JSON (ADR 0009, 0020, 0022, 0024, 0025, 0026): a private serde mirror of the file, checked
//! and built into the `Plan` and forces of a run.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::dataset::{self, DatasetError};
use apsis_core::access::{Access, Station};
use apsis_core::atmosphere::{Atmosphere, Drag, DragArea, Exponential};
use apsis_core::elements::{KeplerianElements, to_cartesian};
use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, ThirdBody};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::gravity::{GravityError, GravityField, Harmonics};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{EventFunction, Integrator, Method, Propagator};
use apsis_core::state::CartesianState;
use apsis_core::time::{TimeError, parse_utc};
use apsis_sim::run::{Detector, Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::{fs, io, io::BufReader, path::Path, path::PathBuf, sync::Arc};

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

/// One detector of a scenario: its place in the list is its id, its name labels its events.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DetectorTerm {
    /// The name in the events file: unique among the detectors, `[A-Za-z0-9_-]+`. An access detector's
    /// name is its station's.
    pub name: String,
    /// What the detector watches.
    pub kind: DetectorKind,
}

/// What a scenario's detector watches (ADR 0024, 0026).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub enum DetectorKind {
    /// The shadow of a body: rising is the exit into light.
    Eclipse {
        /// NAIF id of the occulting body.
        body: i32,
        /// The shadow boundary watched.
        shadow: Shadow,
    },
    /// Visibility from a ground station of the file's `stations`: rising is acquisition.
    Access(Station),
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
    /// Atmospheric drag on every spacecraft, each with its own `SpacecraftConfig::drag` (ADR 0027).
    Drag {
        /// The density model.
        model: AtmosphereModel,
    },
    /// Solar radiation pressure on every spacecraft, each with its own `SpacecraftConfig::radiation`
    /// (ADR 0028).
    SolarRadiation,
}

/// The atmospheric density model of a scenario's drag force: the `model` key, in snake case.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AtmosphereModel {
    /// `apsis_core::atmosphere::Exponential`.
    Exponential,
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

#[derive(Deserialize)]
struct Header {
    schema: u32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    #[serde(rename = "schema")]
    _schema: u32,
    epoch_utc: String,
    duration_s: f64,
    output_step_s: f64,
    frame_orientation: i32,
    central_body: CentralBody,
    forces: Vec<Force>,
    #[serde(default)]
    detectors: Vec<DetectorSpec>,
    #[serde(default)]
    stations: Vec<StationSpec>,
    ephemeris: Option<EphemerisSpec>,
    integrator: IntegratorSpec,
    spacecraft: Vec<Spacecraft>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CentralBody {
    naif_id: i32,
    mu_m3_s2: Option<f64>,
}

#[derive(Clone, Copy, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum Force {
    PointMass,
    ThirdBody(i32),
    GravityField { degree: usize, order: Option<usize> },
    Drag { model: AtmosphereModel },
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum DetectorSpec {
    Eclipse(EclipseSpec),
    Access(AccessSpec),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct AccessSpec {
    station: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StationSpec {
    name: String,
    latitude_deg: f64,
    longitude_deg: f64,
    height_m: f64,
    min_elevation_deg: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EclipseSpec {
    name: String,
    body: i32,
    #[serde(with = "ShadowDef")]
    shadow: Shadow,
}

#[derive(Deserialize)]
#[serde(remote = "Shadow", rename_all = "snake_case")]
enum ShadowDef {
    Umbra,
    Penumbra,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EphemerisSpec {
    kernels: Vec<String>,
    gm: String,
    pck: String,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum IntegratorSpec {
    Rk4 { step_s: f64 },
    Dopri5 { rtol: f64, atol: f64, max_steps: usize },
    Dop853 { rtol: f64, atol: f64, max_steps: usize },
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Spacecraft {
    name: String,
    dry_mass_kg: f64,
    propellant_mass_kg: f64,
