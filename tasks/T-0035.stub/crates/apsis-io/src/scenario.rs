//! Stub of the scenario API (ADR 0009): the signatures T-0035 implements and T-0034 tests.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::dataset::DatasetError;
use apsis_core::force::ForceModel;
use apsis_core::maneuver::ImpulsiveManeuver;
use apsis_core::propagator::Integrator;
use apsis_core::state::CartesianState;
use apsis_core::time::TimeError;
use hifitime::Duration;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::io;
use std::path::{Path, PathBuf};

/// The only schema version this build reads.
pub const SCHEMA: u32 = 1;

/// A validated scenario, in `apsis-core` types.
#[derive(Clone, Debug, PartialEq)]
pub struct Scenario {
    /// State at the start: epoch in ET, frame `FrameId { central_body.naif_id, frame_orientation }`.
    pub initial: CartesianState,
    /// Gravitational parameter of the central body, m^3/s^2.
    pub mu: f64,
    /// Force models, in file order.
    pub forces: Vec<Force>,
    /// Integration method and limits.
    pub integrator: Integrator,
    /// Length of the run, ET seconds.
    pub duration: Duration,
    /// Interval between output samples.
    pub output_step: Duration,
    /// Impulsive maneuvers, in file order.
    pub maneuvers: Vec<ImpulsiveManeuver>,
    /// Datasets by manifest name, sorted by name, each a path verified by `dataset::locate`.
    pub datasets: BTreeMap<String, PathBuf>,
}

/// A force model a scenario can name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Force {
    /// Point-mass gravity of the central body.
    PointMass,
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
    /// Syntax error, or an unknown, missing or mistyped key, with line and column.
    #[error(transparent)]
    Toml(#[from] toml::de::Error),
    /// The file declares a schema this build does not read.
    #[error("schema {found} is not supported: this build reads schema {SCHEMA}")]
    Version {
        /// The declared schema.
        found: u32,
    },
    /// An epoch `time::parse_utc` refuses.
    #[error("{key}: {source}")]
    Time {
        /// The offending key, for example `maneuvers[0].epoch_utc`.
        key: String,
        /// The parser's error.
        source: TimeError,
    },
    /// A value that parses but is physically or numerically unusable.
    #[error("{key}: {reason}")]
    Invalid {
        /// The offending key.
        key: String,
        /// What is wrong with it.
        reason: &'static str,
    },
    /// A dataset `dataset::locate` refuses.
    #[error(transparent)]
    Dataset(#[from] DatasetError),
}

impl Scenario {
    /// The force models of `forces`, in order; `PointMass` uses `mu`.
    pub fn force_models(&self) -> Vec<Box<dyn ForceModel>> {
        unimplemented!()
    }
}

/// Parses and validates scenario text.
pub fn parse(text: &str) -> Result<Scenario, ScenarioError> {
    unimplemented!()
}

/// Reads, parses and validates a scenario file.
pub fn load(path: &Path) -> Result<Scenario, ScenarioError> {
    unimplemented!()
}
