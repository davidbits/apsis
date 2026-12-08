//! Versioned TOML scenario loading (ADR 0009): a private serde mirror of the file, checked into `apsis-core` types.

use crate::dataset::{self, DatasetError};
use apsis_core::elements::{KeplerianElements, to_cartesian};
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::propagator::{Integrator, Method, Propagator};
use apsis_core::state::CartesianState;
use apsis_core::time::{TimeError, parse_utc};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::{fs, io};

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
    #[must_use]
    pub fn force_models(&self) -> Vec<Box<dyn ForceModel>> {
        self.forces
            .iter()
            .map(|Force::PointMass| Box::new(PointMass { mu: self.mu }) as _)
            .collect()
    }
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
    forces: Vec<Force>,
    #[serde(default)]
    datasets: Vec<String>,
    central_body: CentralBody,
    integrator: IntegratorSpec,
    initial_state: InitialState,
    #[serde(default)]
    maneuvers: Vec<Maneuver>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CentralBody {
    naif_id: i32,
    mu_m3_s2: f64,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum IntegratorSpec {
    Rk4 { step_s: f64 },
    Dopri5 { rtol: f64, atol: f64, max_steps: usize },
    Dop853 { rtol: f64, atol: f64, max_steps: usize },
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum InitialState {
    Cartesian { position_m: Vector3<f64>, velocity_m_s: Vector3<f64> },
    Keplerian(Kepler),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Kepler {
    semi_major_axis_m: f64,
    eccentricity: f64,
    inclination_deg: f64,
    raan_deg: f64,
    arg_periapsis_deg: f64,
    true_anomaly_deg: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Maneuver {
    epoch_utc: String,
    #[serde(with = "AxesDef")]
    axes: Axes,
    delta_v_m_s: Vector3<f64>,
}

#[derive(Deserialize)]
#[serde(remote = "Axes", rename_all = "snake_case")]
enum AxesDef {
    Inertial,
    Rtn,
}

impl IntegratorSpec {
    /// The integrator, and the control that fails first if it is unusable.
    fn parts(self) -> (Integrator, &'static str) {
        let (method, max_steps, controls) = match self {
            // A fixed step is bounded by the duration, so it needs no step budget.
            Self::Rk4 { step_s } => {
                (Method::Rk4 { step: step_s }, usize::MAX, [("step_s", step_s); 2])
            }
            Self::Dopri5 { rtol, atol, max_steps } => {
                (Method::Dopri5 { rtol, atol }, max_steps, [("rtol", rtol), ("atol", atol)])
            }
            Self::Dop853 { rtol, atol, max_steps } => {
                (Method::Dop853 { rtol, atol }, max_steps, [("rtol", rtol), ("atol", atol)])
            }
        };
        let last = if matches!(method, Method::Rk4 { .. }) { "step_s" } else { "max_steps" };
        let bad = controls.iter().find(|c| !positive(c.1)).map_or(last, |c| c.0);
        (Integrator { method, max_steps }, bad)
    }
}

type Res<T> = Result<T, ScenarioError>;

fn check(ok: bool, key: &str, reason: &'static str) -> Res<()> {
    if ok { Ok(()) } else { Err(ScenarioError::Invalid { key: key.to_owned(), reason }) }
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

fn initial(s: InitialState, mu: f64, epoch: Epoch, frame: FrameId) -> Res<CartesianState> {
    let bad = |key: &str, ok, why| check(ok, &format!("initial_state.{key}"), why);
    let (position, velocity) = match s {
        InitialState::Cartesian { position_m, velocity_m_s } => (position_m, velocity_m_s),
        InitialState::Keplerian(k) => {
            let (a, e, i) = (k.semi_major_axis_m, k.eccentricity, k.inclination_deg);
            let ecc = e.is_finite() && e >= 0.0 && e.total_cmp(&1.0).is_ne();
            bad("keplerian.eccentricity", ecc, "must be finite, >= 0, not 1")?;
            let sign = a.is_finite() && a * (1.0 - e) > 0.0;
            bad("keplerian.semi_major_axis_m", sign, "must be > 0 if e < 1, < 0 if e > 1")?;
            bad("keplerian.inclination_deg", (0.0..=180.0).contains(&i), "must be in [0, 180]")?;
            bad("keplerian.raan_deg", k.raan_deg.is_finite(), "must be finite")?;
            bad("keplerian.arg_periapsis_deg", k.arg_periapsis_deg.is_finite(), "must be finite")?;
            let nu = k.true_anomaly_deg.to_radians();
            bad("keplerian.true_anomaly_deg", 1.0 + e * nu.cos() > 0.0, "is beyond the asymptote")?;
            let elements = KeplerianElements {
                semi_major_axis: a,
                eccentricity: e,
                inclination: i.to_radians(),
                raan: k.raan_deg.to_radians(),
                arg_periapsis: k.arg_periapsis_deg.to_radians(),
                true_anomaly: nu,
            };
            return Ok(to_cartesian(&elements, mu, epoch, frame));
        }
    };
    // A norm is finite exactly when every component is, short of squares overflowing near 1e154.
    bad("cartesian.position_m", positive(position.norm()), "must be finite, nonzero")?;
    bad("cartesian.velocity_m_s", velocity.norm().is_finite(), "must be finite")?;
    Ok(CartesianState { epoch, frame, position, velocity })
}

/// Parses and validates scenario text.
pub fn parse(text: &str) -> Result<Scenario, ScenarioError> {
    let found = toml::from_str::<Header>(text)?.schema;
    if found != SCHEMA {
        return Err(ScenarioError::Version { found });
    }
    let f: File = toml::from_str(text)?;
    let utc = |key: String, text: &str| {
        parse_utc(text).map_err(|source| ScenarioError::Time { key, source })
    };
    let epoch = utc("epoch_utc".into(), &f.epoch_utc)?;
    let burns = (f.maneuvers.iter().enumerate())
        .map(|(i, m)| utc(format!("maneuvers[{i}].epoch_utc"), &m.epoch_utc))
        .collect::<Result<Vec<_>, _>>()?;
    let (mu, duration_s, step_s) = (f.central_body.mu_m3_s2, f.duration_s, f.output_step_s);
    check(positive(duration_s), "duration_s", "must be finite and positive")?;
    check(positive(mu), "central_body.mu_m3_s2", "must be finite and positive")?;
    check(step_s > 0.0 && step_s <= duration_s, "output_step_s", "must be in (0, duration_s]")?;
    // A point mass needs an inertial frame; NAIF id 1 is J2000.
    check(f.frame_orientation == 1, "frame_orientation", "must be 1 (J2000)")?;
    let frame = FrameId { centre: f.central_body.naif_id, orientation: f.frame_orientation };
    let initial = initial(f.initial_state, mu, epoch, frame)?;
    let (integrator, bad) = f.integrator.parts();
    let models: [Box<dyn ForceModel>; 1] = [Box::new(PointMass { mu })];
    let valid = Propagator::new(&initial, 1.0, None, &models, &integrator, duration_s).is_ok();
    check(valid, &format!("integrator.{bad}"), "invalid integrator configuration")?;
    let repeated = f.forces.iter().enumerate().any(|(i, x)| f.forces[..i].contains(x));
    check(!repeated, "forces", "must not repeat a force")?;
    let duration = Duration::from_seconds(duration_s);
    for (i, m) in f.maneuvers.iter().enumerate() {
        let finite = m.delta_v_m_s.norm().is_finite();
        check(finite, &format!("maneuvers[{i}].delta_v_m_s"), "must be finite")?;
    }
    let window = initial.epoch..=initial.epoch + duration;
    let maneuvers = (f.maneuvers.into_iter().zip(burns).enumerate())
        .map(|(i, (m, epoch))| {
            let inside = window.contains(&epoch);
            check(inside, &format!("maneuvers[{i}].epoch_utc"), "is outside the run")?;
            Ok(ImpulsiveManeuver { epoch, delta_v: m.delta_v_m_s, axes: m.axes })
        })
        .collect::<Result<_, ScenarioError>>()?;
    let datasets = (f.datasets.into_iter())
        .map(|name| dataset::locate(&name).map(|path| (name, path)))
        .collect::<Result<_, _>>()?;
    Ok(Scenario {
        initial,
        mu,
        forces: f.forces,
        integrator,
        duration,
        output_step: Duration::from_seconds(step_s),
        maneuvers,
        datasets,
    })
}

/// Reads, parses and validates a scenario file.
pub fn load(path: &Path) -> Result<Scenario, ScenarioError> {
    let io = |source| ScenarioError::Io { path: path.to_owned(), source };
    parse(&fs::read_to_string(path).map_err(io)?)
}
