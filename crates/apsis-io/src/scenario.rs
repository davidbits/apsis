//! Versioned scenario loading from TOML or JSON (ADR 0009, 0020, 0022, 0024, 0025, 0026, 0053): a private serde mirror of the file, checked
//! and built into the `Plan` and forces of a run.

use crate::dataset::{self, DatasetError};
use apsis_core::access::{Access, Station};
use apsis_core::atmosphere::{
    Activity, Atmosphere, Drag, DragArea, Exponential, Nrlmsise00, Weather,
};
use apsis_core::attitude::{Attitude, InertiaError, MassProperties};
use apsis_core::control::{
    self, Axis, ControlState, Controller, Couple, Direction, Dump, Law, Sensors, Target, Wheel,
};
use apsis_core::elements::{KeplerianElements, to_cartesian};
use apsis_core::ephemeris::{Body, Ephemeris, EphemerisError};
use apsis_core::estimate::{Covariance, CovarianceError};
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, ThirdBody};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::gravity::{GravityError, GravityField, Harmonics};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method, Propagator};
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use apsis_core::sight::LineOfSight;
use apsis_core::space_weather::{SpaceWeather, SpaceWeatherError};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{
    Array, Battery, Environment, Failure, Mode, Quantity, Rule, Storage, SubsystemState,
    Subsystems, Sunlight, Thermal,
};
use apsis_core::time::{TimeError, format_utc, parse_utc};
use apsis_sim::campaign::{Campaign, Scale, Variation};
use apsis_sim::constraint::{Constraint, Level, Limit};
use apsis_sim::optimise::{self, Condition, Control, Element, Problem, Solution, Variable};
use apsis_sim::run::{Detector, PairDetector, Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Matrix6, Quaternion, UnitQuaternion, Vector3, Vector4};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::f64::consts::{PI, TAU};
use std::mem::discriminant;
use std::ops::{IndexMut, Range};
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

/// A validated scenario, ready for `Run::with_subsystems` (with no checkpoint: `None`).
pub struct Scenario {
    /// The world at the start (`spacecraft[i]` is `SpacecraftId(i)`, with its profile's integrator), the end,
    /// the output interval and every maneuver, burn, command and failure as an event.
    pub plan: Plan,
    /// Force models per spacecraft, each its profile's `forces` in order.
    pub forces: Vec<Vec<Box<dyn ForceModel>>>,
    /// Gravitational parameter of the central body, m^3/s^2: from the ephemeris when the file names one,
    /// else `central_body.mu_m3_s2`; `None` for a centre without one.
    pub mu: Option<f64>,
    /// What the forces are made of: the description a snapshot digests beside the plan (ADR 0019, 0022).
    pub physics: Physics,
    /// State-event detectors per spacecraft, each the file's `detectors` in order: `detectors[i][j]` has id
    /// `j` and observes `SpacecraftId(i)`. Empty lists without the key.
    pub detectors: Vec<Vec<Detector>>,
    /// The file's `line_of_sight` detectors, in order, each with its place in `detectors` as id (ADR 0033).
    pub pairs: Vec<PairDetector>,
    /// The file's `[monte_carlo]` table as a campaign (ADR 0039); `None` without it.
    pub campaign: Option<Campaign>,
    /// The file's `[optimise]` table as a search over the plan (ADR 0052); `None` without it.
    pub optimise: Option<Problem>,
    /// Process noise q of each spacecraft, m^2/s^3, in order (`process_noise[i]` is `SpacecraftId(i)`'s): the
    /// spacecraft's `process_noise_m2_s3`, 0 without the key (ADR 0045).
    pub process_noise: Vec<f64>,
    /// The file's `constraints` for `Run::constrain`, in order: a violation's `constraint` is the place, its name
    /// `physics.constraints[i].name` (ADR 0054).
    pub constraints: Vec<Constraint>,
    /// What each spacecraft's subsystems see (`environment[i]` is `SpacecraftId(i)`'s), for
    /// `Run::with_subsystems`; empty when no spacecraft has subsystems (ADR 0050) or a control (ADR 0053).
    pub environment: Vec<Environment>,
    /// The kernels, constants and `ephemeris.bodies` the run uses; `None` without an `ephemeris` table.
    pub ephemeris: Option<Arc<Ephemeris>>,
}

/// A serialisable description of everything in a scenario that changes the physics and is not in its
/// `Plan`. Changing this type or [`ForceTerm`] changes the snapshot digest: bump `snapshot::VERSION`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Physics {
    /// Each spacecraft's resolved force list, in order: `forces[i]` is `SpacecraftId(i)`'s (ADR 0031).
    pub forces: Vec<Vec<ForceTerm>>,
    /// SHA-256 of each `ephemeris` kernel in file order (the manifest's for a dataset, the file's own bytes
    /// for a user file), then the manifest's of `gm`, then of `pck`, then of the
    /// gravity field's dataset when any spacecraft's list has a `gravity_field`, then of `space_weather` when
    /// any list has the record (ADR 0029); empty without an `ephemeris` table.
    pub datasets: Vec<String>,
    /// The file's `detectors`, in order; empty without the key.
    pub detectors: Vec<DetectorTerm>,
    /// The file's `ephemeris.bodies`, in order; empty without the key (ADR 0032).
    pub bodies: Vec<Body>,
    /// Each spacecraft's process noise q, m^2/s^3. Serialised only when some q is positive, so a file
    /// without the key digests as it did before the field existed (ADR 0019).
    #[serde(skip_serializing_if = "no_noise")]
    pub process_noise: Vec<f64>,
    /// The file's `constraints`, in order; serialised only when not empty, so older digests hold (ADR 0054).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub constraints: Vec<ConstraintTerm>,
    /// Each spacecraft's downlink stations, in the order of its `Storage::stations`: with the plan and the
    /// datasets, what rebuilds `Scenario::environment`. Empty, and not serialised, when that is (ADR 0050).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub subsystem_stations: Vec<Vec<Station>>,
}

fn no_noise(q: &[f64]) -> bool {
    q.iter().all(|&q| q == 0.0)
}

/// One constraint of a scenario: its place in the list is its [`Violation`](apsis_sim::constraint::Violation)'s.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ConstraintTerm {
    /// The name in the output files: unique among the constraints, `[A-Za-z0-9_-]+`.
    pub name: String,
    /// The spacecraft whose margin is taken.
    pub spacecraft: SpacecraftId,
    /// What it requires.
    pub kind: ConstraintKind,
}

/// What a scenario's constraint requires, in SI and radians (ADR 0054).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub enum ConstraintKind {
    /// A level stays in [min, max], in its unit.
    Band(Level, f64, f64),
    /// No stretch without access to any of the stations is longer than this, s.
    LongestGap(Vec<Station>, f64),
    /// No eclipse of the NAIF body's shadow is longer than this, s.
    LongestEclipse(i32, Shadow, f64),
    /// Each whole 86 400 s window from the plan start has at least this much access, s.
    LeastContactPerDay(Vec<Station>, f64),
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
    /// Line of sight between two spacecraft past a body grown by a margin: rising is acquisition (ADR 0033).
    LineOfSight {
        /// The pair: an event's spacecraft is the first, its `other` the second.
        between: [SpacecraftId; 2],
        /// NAIF id of the occulting body.
        body: i32,
        /// Growth of the body's semi-axes, m.
        margin: f64,
    },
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
        /// The constant activity of `nrlmsise00`; `None` for `exponential` and for the record.
        activity: Option<Activity>,
    },
    /// Solar radiation pressure on every spacecraft, each with its own `SpacecraftConfig::radiation`
    /// (ADR 0028).
    SolarRadiation,
    /// A launch vehicle's thrust, drag and lift on its stack (ADR 0051).
    Ascent,
}

/// The atmospheric density model of a scenario's drag force: the `model` key, in snake case.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AtmosphereModel {
    /// `apsis_core::atmosphere::Exponential`.
    Exponential,
    /// `apsis_core::atmosphere::Nrlmsise00` (ADR 0029).
    Nrlmsise00,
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
    /// A run the space-weather record does not cover (ADR 0029).
    #[error(
        "{key}: the space-weather record covers {from} to {to} (end excluded); give f107, f107_average and ap to run outside it"
    )]
    WeatherSpan {
        /// The drag force, for example `forces[1].drag`.
        key: String,
        /// UTC text of the first epoch covered.
        from: String,
        /// UTC text of the first epoch past the record.
        to: String,
    },
    /// The `space_weather` dataset does not read.
    #[error(transparent)]
    SpaceWeather(#[from] SpaceWeatherError),
    /// The kernels the file names do not load.
    #[error(transparent)]
    Ephemeris(#[from] EphemerisError),
    /// A user kernel whose bytes do not hash to the `sha256` the file gives (ADR 0032).
    #[error("{key}: the file's SHA-256 is {actual}, not {given}")]
    Sha256 {
        /// `ephemeris.kernels[i].sha256`.
        key: String,
        /// The text the scenario gives.
        given: String,
        /// The SHA-256 of the file, 64 lowercase hex digits.
        actual: String,
    },
    /// A kernel segment `Ephemeris::load` cannot use (ADR 0032).
    #[error("{key}: {source}")]
    Segment {
        /// `ephemeris.kernels`: the error does not say which kernel.
        key: &'static str,
        /// The loader's `EphemerisError::Segment`.
        source: EphemerisError,
    },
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
    #[serde(default)]
    profiles: Vec<ProfileSpec>,
    spacecraft: Vec<Spacecraft>,
    monte_carlo: Option<MonteCarlo>,
    #[serde(default)]
    constraints: Vec<ConstraintSpec>,
    optimise: Option<OptimiseSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct OptimiseSpec {
    epoch_utc: String,
    objective: String,
    max_evaluations: Option<u64>,
    variables: Vec<VariableSpec>,
    conditions: Vec<ConditionSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct VariableSpec {
    spacecraft: String,
    maneuver: Option<usize>,
    burn: Option<usize>,
    control: String,
    axis: Option<usize>,
    min: f64,
    max: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ConditionSpec {
    spacecraft: String,
    quantity: String,
    relative_to: Option<String>,
    to: Option<String>,
    constraint: Option<String>,
    equal: Option<f64>,
    at_least: Option<f64>,
    at_most: Option<f64>,
    tolerance: f64,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum ConstraintSpec {
    Altitude(AltitudeSpec),
    Element(ElementSpec),
    Range(RangeSpec),
    Energy(EnergySpec),
    Data(DataSpec),
    Temperature(TemperatureSpec),
    Gap(GapSpec),
    Eclipse(EclipseLimitSpec),
    Contact(ContactSpec),
}

/// A band's spec: the two bound keys differ by unit, so each kind has its own struct.
macro_rules! bands {
    ($($spec:ident($lo:literal, $hi:literal) { $($extra:ident: $t:ty),* })*) => {$(
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct $spec {
            name: String,
            spacecraft: String,
            $($extra: $t,)*
            #[serde(rename = $lo)]
            least: Option<f64>,
            #[serde(rename = $hi)]
            most: Option<f64>,
        }
    )*};
}

bands! {
    AltitudeSpec("at_least_m", "at_most_m") {}
    ElementSpec("at_least", "at_most") { quantity: String }
    RangeSpec("at_least_m", "at_most_m") { to: String }
    EnergySpec("at_least_wh", "at_most_wh") {}
    DataSpec("at_least_bit", "at_most_bit") {}
    TemperatureSpec("at_least_k", "at_most_k") {}
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct GapSpec {
    name: String,
    spacecraft: String,
    stations: Vec<String>,
    at_most_s: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct EclipseLimitSpec {
    name: String,
    spacecraft: String,
    body: i32,
    #[serde(with = "ShadowDef")]
    shadow: Shadow,
    at_most_s: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ContactSpec {
    name: String,
    spacecraft: String,
    stations: Vec<String>,
    at_least_s: f64,
}

impl ConstraintSpec {
    /// The kind's key word, the constraint's name and its spacecraft's.
    fn head(&self) -> (&'static str, &str, &str) {
        match self {
            Self::Altitude(s) => ("altitude", &s.name, &s.spacecraft),
            Self::Element(s) => ("element", &s.name, &s.spacecraft),
            Self::Range(s) => ("range", &s.name, &s.spacecraft),
            Self::Energy(s) => ("energy", &s.name, &s.spacecraft),
            Self::Data(s) => ("data", &s.name, &s.spacecraft),
            Self::Temperature(s) => ("temperature", &s.name, &s.spacecraft),
            Self::Gap(s) => ("gap", &s.name, &s.spacecraft),
            Self::Eclipse(s) => ("eclipse", &s.name, &s.spacecraft),
            Self::Contact(s) => ("contact", &s.name, &s.spacecraft),
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MonteCarlo {
    seed: u64,
    variations: Vec<VariationSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct VariationSpec {
    spacecraft: String,
    maneuver: Option<usize>,
    burn: Option<usize>,
    vary: String,
    sigma: Option<f64>,
    sigma_deg: Option<f64>,
    sigma_s: Option<f64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ProfileSpec {
    name: String,
    forces: Vec<Force>,
    integrator: IntegratorSpec,
}

/// A fidelity profile (ADR 0031): `default` or an entry of `profiles`. `at` prefixes its keys.
struct Profile {
    at: String,
    forces: Vec<Force>,
    integrator: IntegratorSpec,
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
    Drag { model: AtmosphereModel, f107: Option<f64>, f107_average: Option<f64>, ap: Option<f64> },
    SolarRadiation,
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum DetectorSpec {
    Eclipse(EclipseSpec),
    Access(AccessSpec),
    LineOfSight(SightSpec),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct AccessSpec {
    station: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SightSpec {
    name: String,
    between: Vec<String>,
    body: i32,
    margin_m: f64,
}

/// Exactly two items: the array types of serde ignore a third.
#[derive(Deserialize)]
#[serde(try_from = "Vec<T>")]
struct Pair<T>(T, T);

impl<T> TryFrom<Vec<T>> for Pair<T> {
    type Error = &'static str;
    fn try_from(v: Vec<T>) -> Result<Self, Self::Error> {
        let [a, b]: [T; 2] = v.try_into().map_err(|_| "expected two items")?;
        Ok(Self(a, b))
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StationSpec {
    name: String,
    latitude_deg: f64,
    longitude_deg: f64,
    height_m: f64,
    min_elevation_deg: Option<f64>,
    mask_deg: Option<Vec<Pair<f64>>>,
    availability_utc: Option<Vec<Pair<String>>>,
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
    kernels: Vec<KernelSpec>,
    gm: String,
    pck: String,
    #[serde(default)]
    bodies: Vec<BodySpec>,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum KernelSpec {
    Dataset(String),
    User(UserKernel),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct UserKernel {
    path: PathBuf,
    sha256: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BodySpec {
    naif_id: i32,
    mu_m3_s2: Option<f64>,
    radius_m: Option<f64>,
}

#[derive(Clone, Copy, Deserialize)]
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
    profile: Option<String>,
    dry_mass_kg: f64,
    propellant_mass_kg: f64,
    initial_state: InitialState,
    #[serde(default)]
    maneuvers: Vec<Maneuver>,
    #[serde(default)]
    burns: Vec<Burn>,
    drag_coefficient: Option<f64>,
    drag_area_m2: Option<f64>,
    radiation_coefficient: Option<f64>,
    radiation_area_m2: Option<f64>,
    covariance: Option<Vec<Vec<f64>>>,
    process_noise_m2_s3: Option<f64>,
    inertia_kg_m2: Option<[[f64; 3]; 3]>,
    propellant_inertia_m2: Option<[[f64; 3]; 3]>,
    attitude: Option<AttitudeSpec>,
    subsystems: Option<SubsystemsSpec>,
    commands: Option<Vec<CommandSpec>>,
    failures: Option<Vec<FailureSpec>>,
    // `default`: an entry written as an array may end before a key added later.
    #[serde(default)]
    control: Option<ControlSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ControlSpec {
    law: LawSpec,
    target: TargetSpec,
    sensors: SensorsSpec,
    #[serde(default)]
    wheels: Vec<WheelSpec>,
    #[serde(default)]
    couples: Vec<CoupleSpec>,
    /// The couples' tank: part of the dry mass, so below `dry_mass_kg`.
    rcs_propellant_kg: f64,
    dump: Option<DumpSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LawSpec {
    period_s: f64,
    regulator: Option<RegulatorSpec>,
    damper: Option<DamperSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RegulatorSpec {
    bandwidth_rad_s: f64,
    damping: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DamperSpec {
    gain_s: f64,
}

/// Quaternions are [qx, qy, qz, qw].
#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum TargetSpec {
    Inertial(Vector4<f64>),
    Rtn(Vector4<f64>),
    Align(Pair<ToSpec>, Pair<ToSpec>),
    Mode(Pair<ToSpec>),
    Slew(Vector4<f64>, Vector4<f64>, String, f64),
}

/// An item of `[axis, to]`: the axis reads as a `Vector`, which as `to` is a direction in the frame.
#[derive(Deserialize)]
#[serde(untagged)]
enum ToSpec {
    Vector(Vector3<f64>),
    Named(NamedSpec),
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum NamedSpec {
    Sun,
    Rtn(Vector3<f64>),
    Station(String),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SensorsSpec {
    attitude_deg: f64,
    rate_deg_s: f64,
    bias_deg_s: Vector3<f64>,
    seed: u64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WheelSpec {
    axis: Vector3<f64>,
    inertia_kg_m2: f64,
    torque_n_m: f64,
    speed_rpm: f64,
    speed0_rpm: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CoupleSpec {
    position_m: Vector3<f64>,
    force_n: Vector3<f64>,
    isp_s: f64,
    min_on_ms: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DumpSpec {
    above: f64,
    below: f64,
    gain_s: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CommandSpec {
    epoch_utc: String,
    mode: String,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct FailureSpec {
    epoch_utc: String,
    array_fraction: Option<f64>,
    battery_fraction: Option<f64>,
    off: Option<String>,
    // `default` as for `Spacecraft::control`.
    #[serde(default)]
    wheel: Option<usize>,
    #[serde(default)]
    couple: Option<usize>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SubsystemsSpec {
    array: Option<ArraySpec>,
    battery: Option<BatterySpec>,
    storage: Option<StorageSpec>,
    thermal: Option<ThermalSpec>,
    modes: Vec<ModeSpec>,
    #[serde(default)]
    rules: Vec<RuleSpec>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ArraySpec {
    area_m2: f64,
    efficiency: f64,
    normal_body: Option<Vector3<f64>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BatterySpec {
    capacity_wh: f64,
    energy_wh: f64,
    charge_efficiency: f64,
    discharge_efficiency: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StorageSpec {
    capacity_bit: f64,
    data_bit: f64,
    rate_bit_s: f64,
    power_w: f64,
    stations: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ThermalSpec {
    capacity_j_k: f64,
    absorptance: f64,
    emissivity: f64,
    sun_area_m2: f64,
    area_m2: f64,
    temperature_k: f64,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ModeSpec {
    name: String,
    #[serde(default)]
    load_w: f64,
    #[serde(default)]
    data_bit_s: f64,
    pointing_rtn: Option<Vector3<f64>>,
    thrust: Option<bool>,
    transmit: Option<bool>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RuleSpec {
    name: String,
    below: Option<LevelSpec>,
    above: Option<LevelSpec>,
    mode: Option<String>,
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum LevelSpec {
    EnergyWh(f64),
    DataBit(f64),
    TemperatureK(f64),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct AttitudeSpec {
    quaternion: Vector4<f64>,
    rate_deg_s: Vector3<f64>,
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
#[serde(deny_unknown_fields)]
struct Burn {
    start_utc: String,
    duration_s: f64,
    #[serde(with = "AxesDef")]
    axes: Axes,
    thrust_n: Vector3<f64>,
    isp_s: f64,
}

#[derive(Deserialize)]
#[serde(remote = "Axes", rename_all = "snake_case")]
enum AxesDef {
    Inertial,
    Rtn,
    Body,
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
type Keys = [(&'static str, Option<f64>); 2];

fn invalid(key: impl Into<String>, reason: &'static str) -> ScenarioError {
    ScenarioError::Invalid { key: key.into(), reason }
}

fn check(ok: bool, key: impl Into<String>, reason: &'static str) -> Res<()> {
    if ok { Ok(()) } else { Err(invalid(key, reason)) }
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

fn valid_name(name: &str) -> bool {
    !name.is_empty() && name.chars().all(|c| c.is_ascii_alphanumeric() || "_-".contains(c))
}

/// Refuses at `key` a run over which the ephemeris does not give the Sun, NAIF 10, from the centre.
fn sun_covered(
    e: &Ephemeris,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
    key: String,
) -> Res<()> {
    let lit = [start, end].iter().all(|&at| e.state(10, frame, at).is_ok());
    check(lit, key, "needs the Sun from the centre over the run")
}

/// Refuses at `key` a run over which a station cannot be placed: the Earth's ITRF93 (3000) axes and position.
fn earth_covered(e: &Ephemeris, frame: FrameId, span: (Epoch, Epoch), key: String) -> Res<()> {
    let covered = |at| e.rotation(3000, at).is_ok() && e.state(399, frame, at).is_ok();
    let why = "must cover the Earth's orientation and position";
    check(covered(span.0) && covered(span.1), key, why)
}

fn utc(key: String, text: &str) -> Res<Epoch> {
    parse_utc(text).map_err(|source| ScenarioError::Time { key, source })
}

fn initial(
    s: InitialState,
    mu: Option<f64>,
    epoch: Epoch,
    frame: FrameId,
    at: &str,
) -> Res<CartesianState> {
    let bad = |key: &str, ok, why| check(ok, format!("{at}.initial_state.{key}"), why);
    let (position, velocity) = match s {
        InitialState::Cartesian { position_m, velocity_m_s } => (position_m, velocity_m_s),
        InitialState::Keplerian(k) => {
            let mu =
                mu.ok_or_else(|| invalid(format!("{at}.initial_state.keplerian"), "needs a GM"))?;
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

fn de<T: DeserializeOwned>(text: &str, format: Format) -> Res<T> {
    Ok(match format {
        Format::Toml => toml::from_str(text)?,
        Format::Json => serde_json::from_str(text)?,
    })
}

/// Whether `from` to `to` is within the run. In ET, as the run compares: `Epoch`'s order ties some ET epochs 1 ns
/// apart, and an end is a sum, which can be one.
fn inside(run: (Epoch, Epoch), from: Epoch, to: Epoch) -> bool {
    run.0.to_et_duration() <= from.to_et_duration() && to.to_et_duration() <= run.1.to_et_duration()
}

const BODY_NEEDS: &str = "body axes need an attitude";

/// The maneuvers and burns of spacecraft `n` as events, each inside the run `[start, end]`.
fn events(s: &Spacecraft, n: usize, run: (Epoch, Epoch)) -> Res<Vec<Event>> {
    let id = SpacecraftId(u32::try_from(n).map_err(|_| RunError::InvalidPlan)?);
    let mut events = vec![];
    for (i, m) in s.maneuvers.iter().enumerate() {
        let key = format!("spacecraft[{n}].maneuvers[{i}]");
        let epoch = utc(format!("{key}.epoch_utc"), &m.epoch_utc)?;
        check(m.delta_v_m_s.norm().is_finite(), format!("{key}.delta_v_m_s"), "must be finite")?;
        check(inside(run, epoch, epoch), format!("{key}.epoch_utc"), "is outside the run")?;
        check(m.axes != Axes::Body || s.attitude.is_some(), format!("{key}.axes"), BODY_NEEDS)?;
        let maneuver = ImpulsiveManeuver { epoch, delta_v: m.delta_v_m_s, axes: m.axes };
        events.push(Event::Maneuver(id, maneuver));
    }
    let mut burns: Vec<(Duration, Duration)> = vec![];
    for (i, b) in s.burns.iter().enumerate() {
        let key = format!("spacecraft[{n}].burns[{i}]");
        let start = utc(format!("{key}.start_utc"), &b.start_utc)?;
        check(b.axes != Axes::Body || s.attitude.is_some(), format!("{key}.axes"), BODY_NEEDS)?;
        let covariant = b.axes == Axes::Body && s.covariance.is_some();
        check(!covariant, format!("{key}.axes"), "body axes cannot burn with a covariance")?;
        check(positive(b.duration_s), format!("{key}.duration_s"), "must be finite and positive")?;
        check(positive(b.isp_s), format!("{key}.isp_s"), "must be finite and positive")?;
        check(positive(b.thrust_n.norm()), format!("{key}.thrust_n"), "must be finite, nonzero")?;
        let duration = Duration::from_seconds(b.duration_s);
        let stop = start + duration;
        check(inside(run, start, stop), &key, "is outside the run")?;
        let (from, to) = (start.to_et_duration(), stop.to_et_duration());
        check(burns.iter().all(|&(a, z)| z <= from || to <= a), &key, "overlaps an earlier burn")?;
        burns.push((from, to));
        let thrust = Thrust { force: b.thrust_n, isp: b.isp_s, axes: b.axes };
        events.push(Event::Burn(id, FiniteBurn { start, duration, thrust }));
    }
    Ok(events)
}

/// The [qx, qy, qz, qw] at `key`.
fn quaternion(q: Vector4<f64>, key: String) -> Res<UnitQuaternion<f64>> {
    // A norm that is not finite fails too.
    check((q.norm() - 1.0).abs() <= 1e-6, key, "must be finite with norm 1 within 1e-6")?;
    Ok(UnitQuaternion::from_quaternion(Quaternion::from_vector(q)))
}

/// A spacecraft's mass properties and attitude: both or neither, each number finite.
fn attitude(s: &Spacecraft, key: &str) -> Res<Option<(MassProperties, Attitude)>> {
    let present = [
        ("inertia_kg_m2", s.inertia_kg_m2.is_some()),
        ("propellant_inertia_m2", s.propellant_inertia_m2.is_some()),
        ("attitude", s.attitude.is_some()),
    ];
    let (Some(dry), Some(a)) = (s.inertia_kg_m2, &s.attitude) else {
        return match present.iter().find(|p| p.1) {
            Some((name, _)) => {
                Err(invalid(format!("{key}.{name}"), "needs inertia_kg_m2 and attitude"))
            }
            None => Ok(None),
        };
    };
    let tensor = |rows: [[f64; 3]; 3], name: &str| {
        let finite = rows.iter().flatten().all(|x| x.is_finite());
        check(finite, format!("{key}.{name}"), "must be finite")
            .map(|()| Matrix3::from(rows).transpose())
    };
    let per_kg = s
        .propellant_inertia_m2
        .map_or(Ok(Matrix3::zeros()), |r| tensor(r, "propellant_inertia_m2"))?;
    let reason = |e| match e {
        InertiaError::NotSymmetric => "must be symmetric",
        InertiaError::NotPositiveDefinite => "must be positive definite",
        InertiaError::Triangle => "must satisfy the triangle inequality",
    };
    let mass = MassProperties::new(tensor(dry, "inertia_kg_m2")?, per_kg)
        .map_err(|e| invalid(format!("{key}.inertia_kg_m2"), reason(e)))?;
    let w = a.rate_deg_s;
    let orientation = quaternion(a.quaternion, format!("{key}.attitude.quaternion"))?;
    check(w.iter().all(|x| x.is_finite()), format!("{key}.attitude.rate_deg_s"), "must be finite")?;
    Ok(Some((mass, Attitude { orientation, rate: w.map(f64::to_radians) })))
}

/// A spacecraft's `covariance` rows: 6 x 6, finite, then as `Covariance::new` checks.
fn covariance(rows: &[Vec<f64>], key: &str) -> Res<Covariance> {
    check(rows.len() == 6 && rows.iter().all(|r| r.len() == 6), key, "must be 6 rows of 6")?;
    check(rows.iter().flatten().all(|x| x.is_finite()), key, "must be finite")?;
    let p = Matrix6::from_row_iterator(rows.iter().flatten().copied());
    Covariance::new(&p).map_err(|e| match e {
        CovarianceError::NotSymmetric => invalid(key, "must be symmetric bit for bit"),
        CovarianceError::NotPositiveDefinite => invalid(key, "must be positive definite"),
    })
}

/// The bodies of `ephemeris.bodies`, each checked against the loaded kernels (one source per value).
fn bodies(e: &Ephemeris, specs: &[BodySpec]) -> Res<Vec<Body>> {
    let mut bodies: Vec<Body> = vec![];
    for (i, b) in specs.iter().enumerate() {
        let key = |k: &str| format!("ephemeris.bodies[{i}]{k}");
        check(bodies.iter().all(|o| o.naif_id != b.naif_id), key(".naif_id"), "is repeated")?;
        check(b.mu_m3_s2.or(b.radius_m).is_some(), key(""), "needs mu_m3_s2 or radius_m")?;
        let values = [
            (b.mu_m3_s2, "mu_m3_s2", e.gm(b.naif_id).is_ok()),
            (b.radius_m, "radius_m", e.radius(b.naif_id).is_ok()),
        ];
        for (x, name, known) in values {
            let Some(x) = x else { continue };
            check(positive(x), key(&format!(".{name}")), "must be finite and positive")?;
            check(!known, key(&format!(".{name}")), "is given by gm or pck already")?;
        }
        bodies.push(Body { naif_id: b.naif_id, gm: b.mu_m3_s2, radius: b.radius_m });
    }
    Ok(bodies)
}

/// The ephemeris, the SHA-256 of each kernel in list order and the bodies; relative user paths are `dir`'s.
fn load_ephemeris(e: &EphemerisSpec, dir: &Path) -> Res<(Arc<Ephemeris>, Vec<String>, Vec<Body>)> {
    let manifest = dataset::manifest();
    let kernels = (e.kernels.iter().enumerate())
        .map(|(i, k)| match k {
            KernelSpec::Dataset(name) => {
                Ok((dataset::locate(name)?, manifest[name.as_str()].sha256.clone()))
            }
            KernelSpec::User(u) => {
                let path = dir.join(&u.path);
                let actual = dataset::sha256(&path).map_err(|_| {
                    invalid(format!("ephemeris.kernels[{i}].path"), "cannot be read")
                })?;
                let given = u.sha256.clone();
                if !actual.eq_ignore_ascii_case(&given) {
                    let key = format!("ephemeris.kernels[{i}].sha256");
                    return Err(ScenarioError::Sha256 { key, given, actual });
                }
                Ok((path, actual))
            }
        })
        .collect::<Res<Vec<_>>>()?;
    let (paths, hashes): (Vec<_>, Vec<_>) = kernels.into_iter().unzip();
    let paths: Vec<_> = paths.iter().map(PathBuf::as_path).collect();
    let load = Ephemeris::load(&paths, &dataset::locate(&e.gm)?, &dataset::locate(&e.pck)?);
    let loaded = load.map_err(|source| match source {
        EphemerisError::Segment { .. } => {
            ScenarioError::Segment { key: "ephemeris.kernels", source }
        }
        _ => source.into(),
    })?;
    let bodies = bodies(&loaded, &e.bodies)?;
    Ok((Arc::new(loaded.with_bodies(&bodies)), hashes, bodies))
}

/// A range of a number and the words that refuse one outside it.
type Bound = (fn(f64) -> bool, &'static str);
const POSITIVE: Bound = (positive, "must be finite and positive");
const SHARE: Bound = (|x| x > 0.0 && x <= 1.0, "must be in (0, 1]");
const LEAST: Bound = (|x| x.is_finite() && x >= 0.0, "must be finite, >= 0");

/// A spacecraft's subsystems and their start state.
type Fit = (Subsystems, SubsystemState);

/// The `subsystems` table at `key` in SI, refused as far as the file alone tells (ADR 0050).
fn fit(s: &SubsystemsSpec, key: &str, controlled: bool, known: &[(&String, Station)]) -> Res<Fit> {
    let need = |k: &str, x, (ok, why): Bound| check(ok(x), format!("{key}.{k}"), why);
    let array = |a: &ArraySpec| {
        let own = format!("{key}.array.normal_body");
        check(controlled || a.normal_body.is_none(), &own, "needs a control (ADR 0053)")?;
        let normal_body = a.normal_body.map(|n| unit(n, own)).transpose()?;
        need("array.area_m2", a.area_m2, POSITIVE)?;
        need("array.efficiency", a.efficiency, SHARE)?;
        let (area, efficiency) = (a.area_m2, a.efficiency);
        Ok::<_, ScenarioError>(Array { normal_body, area, efficiency })
    };
    let battery = |b: &BatterySpec| {
        let (capacity, energy) = (b.capacity_wh * 3600.0, b.energy_wh * 3600.0);
        need("battery.capacity_wh", capacity, POSITIVE)?;
        need("battery.charge_efficiency", b.charge_efficiency, SHARE)?;
        need("battery.discharge_efficiency", b.discharge_efficiency, SHARE)?;
        let held = (0.0..=capacity).contains(&energy);
        check(held, format!("{key}.battery.energy_wh"), "must be in [0, capacity_wh]")?;
        let (charge, discharge) = (b.charge_efficiency, b.discharge_efficiency);
        Ok::<_, ScenarioError>((Battery { capacity, charge, discharge }, energy))
    };
    let storage = |s: &StorageSpec| {
        need("storage.capacity_bit", s.capacity_bit, POSITIVE)?;
        need("storage.rate_bit_s", s.rate_bit_s, LEAST)?;
        need("storage.power_w", s.power_w, LEAST)?;
        let held = (0.0..=s.capacity_bit).contains(&s.data_bit);
        check(held, format!("{key}.storage.data_bit"), "must be in [0, capacity_bit]")?;
        let distinct = s.stations.iter().enumerate().all(|(j, n)| !s.stations[..j].contains(n));
        check(distinct, format!("{key}.storage.stations"), "must not repeat a station")?;
        let find = |n| known.iter().find(|k| k.0 == n).map(|k| k.1.clone());
        let stations: Option<Vec<_>> = s.stations.iter().map(find).collect();
        let stations = stations
            .ok_or_else(|| invalid(format!("{key}.storage.stations"), "names no station"))?;
        let (capacity, rate, power) = (s.capacity_bit, s.rate_bit_s, s.power_w);
        Ok::<_, ScenarioError>((Storage { capacity, rate, power, stations }, s.data_bit))
    };
    let thermal = |t: &ThermalSpec| {
        need("thermal.capacity_j_k", t.capacity_j_k, POSITIVE)?;
        need("thermal.absorptance", t.absorptance, SHARE)?;
        need("thermal.emissivity", t.emissivity, SHARE)?;
        need("thermal.sun_area_m2", t.sun_area_m2, POSITIVE)?;
        need("thermal.area_m2", t.area_m2, POSITIVE)?;
        need("thermal.temperature_k", t.temperature_k, POSITIVE)?;
        let node = Thermal {
            capacity: t.capacity_j_k,
            absorptance: t.absorptance,
            emissivity: t.emissivity,
            sun_area: t.sun_area_m2,
            area: t.area_m2,
        };
        Ok::<_, ScenarioError>((node, t.temperature_k))
    };
    let array = s.array.as_ref().map(array).transpose()?;
    let (battery, energy) = s.battery.as_ref().map(battery).transpose()?.unzip();
    let (storage, data) = s.storage.as_ref().map(storage).transpose()?.unzip();
    let (thermal, temperature) = s.thermal.as_ref().map(thermal).transpose()?.unzip();
    let modes = modes(&s.modes, key)?;
    let has = [battery.is_some(), storage.is_some(), thermal.is_some()];
    let rules = rules(&s.rules, key, &modes, has)?;
    let parts = Subsystems { array, battery, storage, thermal, modes, rules };
    Ok((parts, SubsystemState { mode: 0, energy, data, temperature }))
}

fn modes(specs: &[ModeSpec], key: &str) -> Res<Vec<Mode>> {
    check(!specs.is_empty(), format!("{key}.modes"), "must not be empty")?;
    let mode = |(i, m): (usize, &ModeSpec)| {
        let at = |k: &str| format!("{key}.modes[{i}].{k}");
        let fresh = specs[..i].iter().all(|o| o.name != m.name);
        check(fresh && valid_name(&m.name), at("name"), "must be unique, of [A-Za-z0-9_-]")?;
        check((LEAST.0)(m.load_w), at("load_w"), LEAST.1)?;
        check((LEAST.0)(m.data_bit_s), at("data_bit_s"), LEAST.1)?;
        let usable = m.pointing_rtn.is_none_or(|p| positive(p.norm()));
        check(usable, at("pointing_rtn"), "must be finite, nonzero")?;
        Ok(Mode {
            name: m.name.clone(),
            load: m.load_w,
            data: m.data_bit_s,
            pointing: m.pointing_rtn.map(|p| p.normalize()),
            thrust: m.thrust.unwrap_or(true),
            transmit: m.transmit.unwrap_or(true),
        })
    };
    specs.iter().enumerate().map(mode).collect()
}

fn mode_index(modes: &[Mode], name: &str, key: String) -> Res<u16> {
    let found = modes.iter().position(|m| m.name == name).and_then(|i| u16::try_from(i).ok());
    found.ok_or_else(|| invalid(key, "names no mode"))
}

/// What fails in `f` at `key`: one of `parts`, or an actuator of the control `c`.
fn failure(
    f: &FailureSpec,
    key: &str,
    parts: Option<&Subsystems>,
    c: Option<&ControlSpec>,
) -> Res<Failure> {
    let need = |k, has: fn(&Subsystems) -> bool| {
        check(parts.is_some_and(has), format!("{key}.{k}"), "needs its part")
    };
    let left = |k, x, has| {
        need(k, has)?;
        // The range of `Failure`, as the run checks it.
        check((0.0..1.0).contains(&x), format!("{key}.{k}"), "must be in [0, 1)").map(|()| x)
    };
    let actuator = |k, i, count: Option<usize>| {
        let i = u8::try_from(i).ok().filter(|_| count.is_some_and(|n| i < n));
        i.ok_or_else(|| invalid(format!("{key}.{k}"), "is not one of the control's"))
    };
    let given = (f.array_fraction, f.battery_fraction, f.off.as_deref(), f.wheel, f.couple);
    Ok(match given {
        (Some(x), None, None, None, None) => {
            Failure::Array(left("array_fraction", x, |p| p.array.is_some())?)
        }
        (None, Some(x), None, None, None) => {
            Failure::Battery(left("battery_fraction", x, |p| p.battery.is_some())?)
        }
        (None, None, Some("transmitter"), None, None) => {
            need("off", |p| p.storage.is_some())?;
            Failure::Transmitter
        }
        (None, None, Some("thruster"), None, None) => {
            need("off", |_| true)?;
            Failure::Thruster
        }
        (None, None, Some(_), None, None) => {
            return Err(invalid(format!("{key}.off"), "must be `transmitter` or `thruster`"));
        }
        (None, None, None, Some(i), None) => {
            Failure::Wheel(actuator("wheel", i, c.map(|c| c.wheels.len()))?)
        }
        (None, None, None, None, Some(j)) => {
            Failure::Couple(actuator("couple", j, c.map(|c| c.couples.len()))?)
        }
        _ => {
            let why = "give one of array_fraction, battery_fraction, off, wheel and couple";
            return Err(invalid(key, why));
        }
    })
}

/// The commands and failures of spacecraft `n`, which has `fit`, as events in the run (ADR 0050); a command needs one.
fn acts(
    s: &Spacecraft,
    n: usize,
    fit: Option<&Fit>,
    (start, end): (Epoch, Epoch),
) -> Res<Vec<Event>> {
    let id = SpacecraftId(u32::try_from(n).map_err(|_| RunError::InvalidPlan)?);
    let when = |key: &str, text: &str| {
        let key = format!("{key}.epoch_utc");
        let at = utc(key.clone(), text)?;
        let within = start <= at && at.to_et_duration() <= end.to_et_duration();
        check(within, key, "must be within the run")?;
        Ok::<_, ScenarioError>(at)
    };
    let modes = fit.map_or(&[][..], |x| &x.0.modes);
    let mut events: Vec<Event> = vec![];
    for (i, c) in s.commands.iter().flatten().enumerate() {
        let key = format!("spacecraft[{n}].commands[{i}]");
        let at = when(&key, &c.epoch_utc)?;
        // The mode at the start is in the state: the run refuses a command there, not a failure (ADR 0050).
        check(at > start, format!("{key}.epoch_utc"), "must be after the start")?;
        let fresh = events.iter().all(|e| e.epoch() != at);
        check(fresh, format!("{key}.epoch_utc"), "repeats a command's epoch")?;
        let mode = mode_index(modes, &c.mode, format!("{key}.mode"))?;
        events.push(Event::Command(id, at, mode));
    }
    // The battery fraction that the failures at the start leave.
    let mut kept = 1.0;
    for (i, f) in s.failures.iter().flatten().enumerate() {
        let key = format!("spacecraft[{n}].failures[{i}]");
        let at = when(&key, &f.epoch_utc)?;
        let failure = failure(f, &key, fit.map(|x| &x.0), s.control.as_ref())?;
        if let (Failure::Battery(x), true) = (failure, at == start) {
            kept *= x;
            // The run's bound on its start state, which it refuses without a key.
            let held = fit.and_then(|x| x.0.battery.zip(x.1.energy));
            let fits = held.is_none_or(|(b, e)| e <= kept * b.capacity);
            let why = "leaves a capacity below battery.energy_wh";
            check(fits, format!("{key}.battery_fraction"), why)?;
        }
        events.push(Event::Failure(id, at, failure));
    }
    Ok(events)
}

/// The rules, `has` telling whether the battery, storage and thermal node are declared.
fn rules(specs: &[RuleSpec], key: &str, modes: &[Mode], has: [bool; 3]) -> Res<Vec<Rule>> {
    let rule = |(i, r): (usize, &RuleSpec)| {
        let at = |k: &str| format!("{key}.rules[{i}].{k}");
        let fresh = specs[..i].iter().all(|o| o.name != r.name);
        check(fresh && valid_name(&r.name), at("name"), "must be unique, of [A-Za-z0-9_-]")?;
        let (spec, rising, side) = match (r.below, r.above) {
            (Some(l), None) => (l, false, "below"),
            (None, Some(l)) => (l, true, "above"),
            _ => return Err(invalid(at("below"), "give one of below and above")),
        };
        let (quantity, level, unit, declared) = match spec {
            LevelSpec::EnergyWh(x) => (Quantity::Energy, x * 3600.0, "energy_wh", has[0]),
            LevelSpec::DataBit(x) => (Quantity::Data, x, "data_bit", has[1]),
            LevelSpec::TemperatureK(x) => (Quantity::Temperature, x, "temperature_k", has[2]),
        };
        let own = at(&format!("{side}.{unit}"));
        check(declared, &own, "needs its part")?;
        check((LEAST.0)(level), own, LEAST.1)?;
        let mode = r.mode.as_ref().map(|name| mode_index(modes, name, at("mode"))).transpose()?;
        Ok(Rule { name: r.name.clone(), quantity, level, rising, mode })
    };
    let rules: Vec<Rule> = specs.iter().enumerate().map(rule).collect::<Res<_>>()?;
    // Changes travel the gap between the falling and the rising levels that set a mode.
    for (i, up) in rules.iter().enumerate().filter(|(_, r)| r.rising && r.mode.is_some()) {
        let below = |r: &&Rule| !r.rising && r.mode.is_some() && r.quantity == up.quantity;
        let gap = rules.iter().filter(below).all(|down| up.level > down.level);
        let why = "must exceed every `below` level of its quantity that sets a mode";
        check(gap, format!("{key}.rules[{i}].above"), why)?;
    }
    Ok(rules)
}

/// A spacecraft's controller and what it holds at the start.
type Steer = (control::Control, ControlState);
/// The ephemeris, the run's frame and its span.
type Sky<'a> = (&'a Arc<Ephemeris>, FrameId, (Epoch, Epoch));

/// `v`, a unit vector within the 1e-9 of `ControlError::Axis`.
fn unit(v: Vector3<f64>, key: String) -> Res<Vector3<f64>> {
    check((v.norm() - 1.0).abs() <= 1e-9, key, "must be a unit vector within 1e-9").map(|()| v)
}

/// A time that is not lost to a whole number of nanoseconds.
fn seconds(s: f64, key: String) -> Res<Duration> {
    let usable = positive(s) && Duration::from_seconds(s) > Duration::ZERO;
    check(usable, key, "must be finite, at least 1 ns").map(|()| Duration::from_seconds(s))
}

/// The `law` at `key`: its period and the law.
fn law(l: &LawSpec, key: &str) -> Res<(Duration, Law)> {
    let need = |k: &str, x| check(positive(x), format!("{key}.{k}"), POSITIVE.1);
    let period = seconds(l.period_s, format!("{key}.period_s"))?;
    let law = match (&l.regulator, &l.damper) {
        (Some(r), None) => {
            let (bandwidth, damping) = (r.bandwidth_rad_s, r.damping);
            need("regulator.bandwidth_rad_s", bandwidth)?;
            need("regulator.damping", damping)?;
            let sampled = bandwidth * period.to_seconds() <= 0.5;
            check(sampled, key, "must have bandwidth_rad_s * period_s <= 0.5")?;
            Law::Regulator { bandwidth, damping }
        }
        (None, Some(d)) => {
            need("damper.gain_s", d.gain_s)?;
            Law::Damper { gain: d.gain_s }
        }
        _ => return Err(invalid(key, "give one of regulator and damper")),
    };
    Ok((period, law))
}

/// The `target` at `key`; `normal` is the array's.
fn target(
    t: &TargetSpec,
    key: &str,
    normal: Option<Vector3<f64>>,
    known: &[(&String, Station)],
    (e, frame, span): Sky,
) -> Res<Target> {
    let attitude = |q: &Vector4<f64>| quaternion(*q, key.into());
    let direction = |to: &ToSpec| -> Res<Direction> {
        Ok(match to {
            ToSpec::Vector(u) => Direction::Frame(unit(*u, key.into())?),
            ToSpec::Named(NamedSpec::Sun) => Direction::Sun,
            ToSpec::Named(NamedSpec::Rtn(u)) => Direction::Rtn(unit(*u, key.into())?),
            ToSpec::Named(NamedSpec::Station(name)) => {
                let found = known.iter().find(|k| k.0 == name);
                let found = found.ok_or_else(|| invalid(key, "names no station"))?;
                earth_covered(e, frame, span, key.into())?;
                Direction::Station(found.1.clone())
            }
        })
    };
    let axis = |Pair(body, to): &Pair<ToSpec>| match body {
        ToSpec::Vector(b) => Ok(Axis { body: unit(*b, key.into())?, to: direction(to)? }),
        ToSpec::Named(_) => Err(invalid(key, "an axis must start with a body vector")),
    };
    // The bound of `ControlError::Axis`.
    let apart = |a: &Vector3<f64>, b: &Vector3<f64>| {
        check(a.cross(b).norm() >= 1e-6, key, "its body axes must not be parallel")
    };
    Ok(match t {
        TargetSpec::Inertial(q) => Target::Inertial(attitude(q)?),
        TargetSpec::Rtn(q) => Target::Rtn(attitude(q)?),
        TargetSpec::Align(a, b) => {
            let (a, b) = (axis(a)?, axis(b)?);
            apart(&a.body, &b.body)?;
            Target::Align(a, b)
        }
        TargetSpec::Mode(b) => {
            let n = normal.ok_or_else(|| invalid(key, "mode needs the array's normal_body"))?;
            let b = axis(b)?;
            apart(&n, &b.body)?;
            Target::Mode(n, b)
        }
        TargetSpec::Slew(from, to, start, duration) => {
            let (start, duration) = (utc(key.into(), start)?, seconds(*duration, key.into())?);
            check(inside(span, start, start + duration), key, "its slew is outside the run")?;
            Target::Slew([attitude(from)?, attitude(to)?], start, duration)
        }
    })
}

/// Wheel `w` at `key` and its momentum, N m s, on a body turning at `rate`, rad/s.
fn wheel(w: &WheelSpec, key: &str, rate: &Vector3<f64>) -> Res<(Wheel, f64)> {
    let at = |k: &str| format!("{key}.{k}");
    let need = |k, x| check(positive(x), at(k), POSITIVE.1);
    let (axis, inertia, torque) = (unit(w.axis, at("axis"))?, w.inertia_kg_m2, w.torque_n_m);
    need("inertia_kg_m2", inertia)?;
    need("torque_n_m", torque)?;
    need("speed_rpm", w.speed_rpm)?;
    let slower = w.speed0_rpm.abs() <= w.speed_rpm;
    check(slower, at("speed0_rpm"), "must be finite, within +-speed_rpm")?;
    let [speed, speed0] = [w.speed_rpm, w.speed0_rpm].map(|rpm| rpm * (TAU / 60.0));
    // The speed is relative to the body, the momentum absolute (ADR 0053).
    Ok((Wheel { axis, inertia, torque, speed }, inertia * (speed0 + axis.dot(rate))))
}

fn couple(c: &CoupleSpec, key: &str) -> Res<Couple> {
    let need = |k: &str, x, (ok, why): Bound| check(ok(x), format!("{key}.{k}"), why);
    let finite: Bound = (f64::is_finite, "must be finite");
    need("position_m", c.position_m.norm(), finite)?;
    need("force_n", c.force_n.norm(), finite)?;
    need("isp_s", c.isp_s, POSITIVE)?;
    need("min_on_ms", c.min_on_ms, LEAST)?;
    let (position, force, isp) = (c.position_m, c.force_n, c.isp_s);
    Ok(Couple { position, force, isp, min_on: c.min_on_ms / 1000.0 })
}

/// The control `c` of the spacecraft `s` at `key`, in SI, refused where the run would refuse it without a key
/// (ADR 0053); `normal` is its array's.
fn steer(
    c: &ControlSpec,
    (s, key): (&Spacecraft, &str),
    normal: Option<Vector3<f64>>,
    known: &[(&String, Station)],
    sky: Sky,
) -> Res<Steer> {
    let (mass, body) = attitude(s, key)?
        .ok_or_else(|| invalid(format!("{key}.control"), "needs inertia_kg_m2 and attitude"))?;
    let key = format!("{key}.control");
    let at = |k: &str| format!("{key}.{k}");
    let need = |k: &str, x, (ok, why): Bound| check(ok(x), at(k), why);
    let (period, law) = law(&c.law, &at("law"))?;
    let target = target(&c.target, &at("target"), normal, known, sky)?;
    let z = &c.sensors;
    need("sensors.attitude_deg", z.attitude_deg, LEAST)?;
    need("sensors.rate_deg_s", z.rate_deg_s, LEAST)?;
    check(z.bias_deg_s.norm().is_finite(), at("sensors.bias_deg_s"), "must be finite")?;
    let sensors = Sensors {
        attitude: z.attitude_deg.to_radians(),
        rate: z.rate_deg_s.to_radians(),
        bias: z.bias_deg_s.map(f64::to_radians),
        seed: z.seed,
        stream: 0,
    };
    check(c.wheels.len() <= 6, at("wheels"), "must be at most 6")?;
    check(c.couples.len() <= 12, at("couples"), "must be at most 12")?;
    let wheels = c.wheels.iter().enumerate();
    let wheels = wheels.map(|(i, w)| wheel(w, &at(&format!("wheels[{i}]")), &body.rate));
    let (wheels, held): (Vec<_>, Vec<_>) = wheels.collect::<Res<Vec<_>>>()?.into_iter().unzip();
    let couples = c.couples.iter().enumerate();
    let couples = couples.map(|(j, k)| couple(k, &at(&format!("couples[{j}]"))));
    let couples = couples.collect::<Res<Vec<_>>>()?;
    need("rcs_propellant_kg", c.rcs_propellant_kg, LEAST)?;
    if let Some(d) = &c.dump {
        let both = !wheels.is_empty() && !couples.is_empty();
        check(both, at("dump"), "needs wheels and couples")?;
        let ordered = 0.0 < d.below && d.below < d.above && d.above <= 1.0;
        check(ordered, at("dump"), "must have 0 < below < above <= 1")?;
        need("dump.gain_s", d.gain_s, POSITIVE)?;
    }
    let dump = c.dump.as_ref().map(|d| Dump { above: d.above, below: d.below, gain: d.gain_s });
    let control = control::Control { period, law, target, sensors, wheels, couples, dump };
    let why = "its actuators must span three axes and leave a positive definite dry inertia";
    Controller::new(Arc::clone(sky.0), control.clone(), &mass).map_err(|_| invalid(&key, why))?;
    let momentum = std::array::from_fn(|i| held.get(i).copied().unwrap_or(0.0));
    Ok((control, ControlState { momentum, propellant: c.rcs_propellant_kg, dumping: false }))
}

type Craft = (Option<Fit>, Option<Steer>);
type Equipment = (Vec<Craft>, Vec<Vec<Station>>, Vec<Environment>, Vec<Event>);

/// Each spacecraft's subsystems and control and, when any has one, every spacecraft's stations and environment; and
/// every command and failure.
fn equipment(
    f: &File,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
) -> Res<Equipment> {
    let known = stations(f)?;
    let mut events = vec![];
    // The key of the first subsystems or control, which need the environment.
    let mut first = None;
    let own = |(n, s): (usize, &Spacecraft)| {
        let key = format!("spacecraft[{n}]");
        let failures = s.failures.is_some() && s.control.is_none();
        let given = [("commands", s.commands.is_some()), ("failures", failures)];
        if let (None, Some((k, _))) = (&s.subsystems, given.iter().find(|g| g.1)) {
            return Err(invalid(format!("{key}.{k}"), "needs subsystems"));
        }
        let fit = (s.subsystems.as_ref())
            .map(|x| fit(x, &format!("{key}.subsystems"), s.control.is_some(), &known))
            .transpose()?;
        events.extend(acts(s, n, fit.as_ref(), (start, end))?);
        if fit.is_some() {
            first.get_or_insert(format!("{key}.subsystems"));
        }
        let normal = fit.as_ref().and_then(|x| x.0.array?.normal_body);
        let steer = |c| {
            let own = format!("{key}.control");
            let e = ephemeris.ok_or_else(|| invalid(&own, "needs an ephemeris"))?;
            first.get_or_insert(own);
            steer(c, (s, &key), normal, &known, (e, frame, (start, end)))
        };
        Ok((fit, s.control.as_ref().map(steer).transpose()?))
    };
    let crafts = f.spacecraft.iter().enumerate().map(own).collect::<Res<Vec<Craft>>>()?;
    let Some(first) = first else {
        return Ok((crafts, vec![], vec![], events));
    };
    let e = ephemeris.ok_or_else(|| invalid(&first, "needs an ephemeris"))?;
    sun_covered(e, frame, (start, end), first.clone())?;
    let list = |(x, _): &Craft| {
        let storage = x.as_ref().and_then(|x| x.0.storage.as_ref());
        storage.map_or(vec![], |s| s.stations.clone())
    };
    let lists: Vec<_> = crafts.iter().map(list).collect();
    let see = |(n, list): (usize, &Vec<Station>)| {
        if !list.is_empty() {
            earth_covered(
                e,
                frame,
                (start, end),
                format!("spacecraft[{n}].subsystems.storage.stations"),
            )?;
        }
        let sunlight = Sunlight::new(Arc::clone(e), frame.centre)
            .map_err(|_| invalid(&first, "needs the radii of the Sun and the centre"))?;
        let stations = list.iter().map(|s| Access::new(Arc::clone(e), s.clone())).collect();
        Ok(Environment { sunlight, stations })
    };
    let environment = lists.iter().enumerate().map(see).collect::<Res<_>>()?;
    Ok((crafts, lists, environment, events))
}

/// Spacecraft `n`, checked against the `taken` names before it, as its config, start state and events.
fn spacecraft(
    s: Spacecraft,
    n: usize,
    taken: &[SpacecraftConfig],
    (drag, radiation): (Option<DragArea>, Option<RadiationArea>),
    (mu, frame, (start, end), integrator): (Option<f64>, FrameId, (Epoch, Epoch), Integrator),
    (fit, steer): Craft,
) -> Res<(SpacecraftConfig, SpacecraftState, Vec<Event>)> {
    let key = format!("spacecraft[{n}]");
    let files = ["events", "changes", "outcomes", "violations", "margins", "covariance"];
    let new = taken.iter().all(|c| c.name != s.name) && !files.contains(&&*s.name);
    let name =
        "must be unique, of [A-Za-z0-9_-], not the name of a run's file (`events` and the like)";
    check(new && valid_name(&s.name), format!("{key}.name"), name)?;
    let mass = "must be finite and positive";
    check(positive(s.dry_mass_kg), format!("{key}.dry_mass_kg"), mass)?;
    let within = steer.as_ref().is_none_or(|x| x.1.propellant < s.dry_mass_kg);
    check(within, format!("{key}.control.rcs_propellant_kg"), "must be below dry_mass_kg")?;
    let propellant_mass = s.propellant_mass_kg;
    let usable = propellant_mass.is_finite() && propellant_mass >= 0.0;
    check(usable, format!("{key}.propellant_mass_kg"), "must be finite, >= 0")?;
    let mass_attitude = attitude(&s, &key)?;
    let events = events(&s, n, (start, end))?;
    let covariance = (s.covariance.as_deref())
        .map(|rows| covariance(rows, &format!("{key}.covariance")))
        .transpose()?;
    let orbit = initial(s.initial_state, mu, start, frame, &key)?;
    let ((subsystems, z), (control, held)) = (fit.unzip(), steer.unzip());
    let config = SpacecraftConfig {
        name: s.name,
        dry_mass: s.dry_mass_kg,
        drag,
        radiation,
        integrator,
        mass_properties: mass_attitude.map(|m| m.0),
        subsystems,
        control,
        vehicle: None,
    };
    Ok((
        config,
        SpacecraftState {
            orbit,
            propellant_mass,
            covariance,
            attitude: mass_attitude.map(|m| m.1),
            subsystems: z,
            control: held,
            phase: Phase::Free,
        },
        events,
    ))
}

type Built1 = (Vec<SpacecraftConfig>, Vec<SpacecraftState>, Vec<Event>);

/// Every spacecraft of the file, in order, as `spacecraft` builds one with its profile's integrator.
fn all(
    list: Vec<Spacecraft>,
    area: &[(Option<DragArea>, Option<RadiationArea>)],
    (integrators, of): (&[(Integrator, &str)], &[usize]),
    (mu, frame, span): (Option<f64>, FrameId, (Epoch, Epoch)),
    crafts: Vec<Craft>,
) -> Res<Built1> {
    let (mut config, mut states, mut schedule) = (vec![], vec![], vec![]);
    for ((n, s), craft) in list.into_iter().enumerate().zip(crafts) {
        let with = (mu, frame, span, integrators[of[n]].0);
        let (c, state, events) = spacecraft(s, n, &config, area[n], with, craft)?;
        config.push(c);
        states.push(state);
        schedule.extend(events);
    }
    Ok((config, states, schedule))
}

/// Each spacecraft's `process_noise_m2_s3`, 0 when absent.
fn process_noise(spacecraft: &[Spacecraft]) -> Res<Vec<f64>> {
    let q = |(n, s): (usize, &Spacecraft)| {
        let q = s.process_noise_m2_s3.unwrap_or(0.0);
        let key = format!("spacecraft[{n}].process_noise_m2_s3");
        check(q.is_finite() && q >= 0.0, key, "must be finite, >= 0").map(|()| q)
    };
    spacecraft.iter().enumerate().map(q).collect()
}

type Field = (ForceTerm, Arc<Harmonics>, Arc<Ephemeris>);
type Users<'a> = [(usize, &'a Spacecraft)];

/// Index and value of the profile's one force `is` picks, refusing a second.
fn only<'a>(
    p: &'a Profile,
    is: fn(&Force) -> bool,
    repeats: &'static str,
) -> Res<Option<(usize, &'a Force)>> {
    let mut hits = p.forces.iter().enumerate().filter(|(_, x)| is(x));
    let first = hits.next();
    match hits.next() {
        Some((j, _)) => Err(invalid(format!("{}forces[{j}]", p.at), repeats)),
        None => Ok(first),
    }
}

fn is_field(x: &Force) -> bool {
    matches!(x, Force::GravityField { .. })
}

/// The profile's one `gravity_field` force, checked against ADR 0025: its term, and the field read once.
fn harmonics(
    p: &Profile,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
) -> Res<Option<Field>> {
    let found = only(p, is_field, "repeats the gravity field")?;
    let Some((i, &Force::GravityField { degree, order })) = found else { return Ok(None) };
    let order = order.unwrap_or(degree);
    let key = format!("{}forces[{i}]", p.at);
    let e = ephemeris.ok_or_else(|| invalid(&key, "needs an ephemeris"))?;
    check(p.forces.contains(&Force::PointMass), &key, "needs point_mass in the list")?;
    // ITRF93 (3000) is the orientation of the dataset `egm2008`.
    let covered = [start, end].iter().all(|&at| e.rotation(3000, at).is_ok());
    check(frame.centre == 399 && covered, &key, "needs Earth, with ITRF93 over the run")?;
    let path = dataset::locate("egm2008")?;
    let io = |source| ScenarioError::Io { path: path.clone(), source };
    let file = BufReader::new(fs::File::open(&path).map_err(io)?);
    let at = |name| format!("{key}.gravity_field.{name}");
    check(order <= degree, at("order"), "must be <= degree")?;
    let harmonics = Harmonics::read_gfc(file, degree, order).map_err(|e| match e {
        GravityError::Io(source) => io(source),
        _ => invalid(at("degree"), "must be in 2..=2190 in a readable field"),
    });
    let h = Arc::new(harmonics?);
    let term = ForceTerm::GravityField { degree, order, gm: h.gm, radius: h.radius };
    Ok(Some((term, h, Arc::clone(e))))
}

/// The area keys of the profile's `users` against its one force (ADR 0027, 0028), one `T` each when the
/// profile has the force; `on_force` checks its needs.
fn areas<T>(
    p: &Profile,
    users: &Users,
    (repeats, needs): (&'static str, &'static str),
    is: fn(&Force) -> bool,
    keys: fn(&Spacecraft) -> Keys,
    make: fn(f64, f64) -> T,
    on_force: impl FnOnce(usize) -> Res<()>,
) -> Res<Vec<T>> {
    let first = only(p, is, repeats)?.map(|(i, _)| i);
    let given = |n, s: &Spacecraft| keys(s).map(|(k, v)| (format!("spacecraft[{n}].{k}"), v));
    let Some(i) = first else {
        for &(n, s) in users {
            if let Some((key, _)) = given(n, s).into_iter().find(|k| k.1.is_some()) {
                return Err(invalid(key, needs));
            }
        }
        return Ok(vec![]);
    };
    on_force(i)?;
    users
        .iter()
        .map(|&(n, s)| {
            let [(ck, c), (ak, a)] = given(n, s);
            let need = |key, v: Option<f64>| {
                let ok = v.filter(|&x| positive(x));
                ok.ok_or_else(|| invalid(key, "must be finite and positive"))
            };
            Ok(make(need(ck, c)?, need(ak, a)?))
        })
        .collect()
}

fn drag_areas(
    p: &Profile,
    users: &Users,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
) -> Res<Vec<DragArea>> {
    let keys = |s: &Spacecraft| {
        [("drag_coefficient", s.drag_coefficient), ("drag_area_m2", s.drag_area_m2)]
    };
    let on_force = |i| {
        // ITRF93 (3000) turns the atmosphere with the Earth; `build` refuses a missing ephemeris.
        let covered =
            ephemeris.is_none_or(|e| [start, end].iter().all(|&at| e.rotation(3000, at).is_ok()));
        check(
            frame.centre == 399 && covered,
            format!("{}forces[{i}]", p.at),
            "needs Earth, with ITRF93 over the run",
        )
    };
    let make = |coefficient, area| DragArea { coefficient, area };
    let words = ("repeats the drag", "needs a drag force");
    areas(p, users, words, is_drag, keys, make, on_force)
}

fn is_drag(x: &Force) -> bool {
    matches!(x, Force::Drag { .. })
}

type Air = (Arc<dyn Atmosphere>, Option<Activity>);

const NEEDS: [&str; 3] = [
    "needs f107: give f107, f107_average and ap, or none",
    "needs f107_average: give f107, f107_average and ap, or none",
    "needs ap: give f107, f107_average and ap, or none",
];

fn read_record() -> Res<Arc<SpaceWeather>> {
    let file = fs::File::open(dataset::locate("space_weather")?).map_err(SpaceWeatherError::Io)?;
    Ok(Arc::new(SpaceWeather::read_cssi(BufReader::new(file))?))
}

/// The profile's drag atmosphere and, for constants, their activity (ADR 0029). The record is read once into
/// `record` and checked against `used`, the run of a profile with users; with `None`, or without a drag
/// force, only the keys are checked and the exponential atmosphere stands in, unused.
fn air(
    p: &Profile,
    record: &mut Option<Arc<SpaceWeather>>,
    used: Option<(Epoch, Epoch)>,
) -> Res<Air> {
    let unused = || -> Air { (Arc::new(Exponential), None) };
    let found = only(p, is_drag, "repeats the drag")?;
    let Some((i, &Force::Drag { model, f107, f107_average, ap })) = found else {
        return Ok(unused());
    };
    let key = format!("{}forces[{i}].drag", p.at);
    if model == AtmosphereModel::Exponential {
        let given = [("f107", f107), ("f107_average", f107_average), ("ap", ap)];
        if let Some((name, _)) = given.iter().find(|g| g.1.is_some()) {
            return Err(invalid(format!("{key}.{name}"), "needs model nrlmsise00"));
        }
        return Ok(unused());
    }
    let (weather, activity) = match (f107, f107_average, ap) {
        (None, None, None) => {
            let Some((start, end)) = used else { return Ok(unused()) };
            let r = match record.clone() {
                Some(r) => r,
                None => Arc::clone(record.insert(read_record()?)),
            };
            let (from, to) = r.span();
            let span = from.to_et_duration()..to.to_et_duration();
            if ![start, end].iter().all(|e| span.contains(&e.to_et_duration())) {
                let (from, to) = (format_utc(from), format_utc(to));
                return Err(ScenarioError::WeatherSpan { key, from, to });
            }
            (Weather::Record(r), None)
        }
        (Some(f107), Some(f107_average), Some(ap)) => {
            let flux = "must be finite and positive";
            check(positive(f107), format!("{key}.f107"), flux)?;
            check(positive(f107_average), format!("{key}.f107_average"), flux)?;
            check((0.0..=400.0).contains(&ap), format!("{key}.ap"), "must be in 0..=400")?;
            let a = Activity { f107, f107_average, ap };
            (Weather::Constant(a), Some(a))
        }
        (None, ..) => return Err(invalid(key, NEEDS[0])),
        (_, None, _) => return Err(invalid(key, NEEDS[1])),
        _ => return Err(invalid(key, NEEDS[2])),
    };
    Ok((Arc::new(Nrlmsise00::new(weather)), activity))
}

fn radiation_areas(
    p: &Profile,
    users: &Users,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
) -> Res<Vec<RadiationArea>> {
    let keys = |s: &Spacecraft| {
        [
            ("radiation_coefficient", s.radiation_coefficient),
            ("radiation_area_m2", s.radiation_area_m2),
        ]
    };
    let on_force = |i| {
        let key = format!("{}forces[{i}]", p.at);
        let e = ephemeris.ok_or_else(|| invalid(&key, "needs an ephemeris"))?;
        // The Sun is NAIF 10.
        let radii = e.radius(10).is_ok() && (frame.centre == 10 || e.radius(frame.centre).is_ok());
        check(radii, &key, "needs the radii of the Sun and the centre")?;
        sun_covered(e, frame, (start, end), key)
    };
    let make = |coefficient, area| RadiationArea { coefficient, area };
    let words = ("repeats solar_radiation", "needs a solar_radiation force");
    areas(p, users, words, |x| *x == Force::SolarRadiation, keys, make, on_force)
}

type Models = (Vec<Vec<Box<dyn ForceModel>>>, Vec<ForceTerm>);

/// The profile's forces for each of its `count` spacecraft (one probe when it has none), and
/// each force's description from the same values.
fn build(
    p: &Profile,
    count: usize,
    ephemeris: Option<&Arc<Ephemeris>>,
    mu: Option<f64>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
    air: &Air,
) -> Res<Models> {
    let field = harmonics(p, ephemeris, frame, (start, end))?;
    let model = |i, force| -> Res<(Box<dyn ForceModel>, ForceTerm)> {
        let key = format!("{}forces[{i}]", p.at);
        Ok(match (force, &ephemeris, &field) {
            (Force::Drag { model, .. }, Some(e), _) => {
                let drag = Drag::new(Arc::clone(&air.0), Arc::clone(e));
                (Box::new(drag), ForceTerm::Drag { model, activity: air.1 })
            }
            (Force::SolarRadiation, Some(e), _) => {
                (Box::new(SolarRadiation::new(Arc::clone(e))?), ForceTerm::SolarRadiation)
            }
            (Force::PointMass, ..) => {
                let mu = mu.ok_or_else(|| invalid(key, "the central body has no GM"))?;
                (Box::new(PointMass { mu }), ForceTerm::PointMass { mu })
            }
            (Force::ThirdBody(body), Some(e), _) => {
                check(e.covers(body, start, end), &key, "is not covered by the ephemeris")?;
                let gm = e.gm(body).map_err(|_| invalid(&key, "has no GM"))?;
                (Box::new(ThirdBody::new(Arc::clone(e), body)?), ForceTerm::ThirdBody { body, gm })
            }
            (Force::ThirdBody(_) | Force::Drag { .. } | Force::SolarRadiation, None, _) => {
                return Err(invalid(key, "needs an ephemeris"));
            }
            (Force::GravityField { .. }, _, Some((term, h, e))) => {
                (Box::new(GravityField::new(Arc::clone(h), Arc::clone(e), 3000)), *term)
            }
            (Force::GravityField { .. }, _, None) => return Err(invalid(key, "has no field")),
        })
    };
    let built = (0..count.max(1))
        .map(|_| p.forces.iter().enumerate().map(|(i, &force)| model(i, force)).collect())
        .collect::<Res<Vec<Vec<_>>>>()?;
    let terms = built[0].iter().map(|m| m.1).collect();
    let forces: Vec<Vec<_>> =
        built.into_iter().map(|v| v.into_iter().map(|m| m.0).collect()).collect();
    Ok((forces, terms))
}

/// A band over `level` from the file's optional bounds, `scale`d into SI; one bound at least.
fn band(
    level: Level,
    [lo, hi]: [Option<f64>; 2],
    scale: fn(f64) -> f64,
    key: String,
) -> Res<ConstraintKind> {
    check(lo.or(hi).is_some(), key, "needs at_least or at_most")?;
    let bound = |x: Option<f64>, open| x.map_or(open, scale);
    Ok(ConstraintKind::Band(level, bound(lo, f64::NEG_INFINITY), bound(hi, f64::INFINITY)))
}

/// What the run evaluates for `kind`: a station or eclipse constraint needs the ephemeris to cover the run, as
/// the detectors of the same kinds do.
fn limit(
    kind: &ConstraintKind,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
    key: &dyn Fn(&str) -> String,
) -> Res<Limit> {
    let need = || ephemeris.ok_or_else(|| invalid(key("ephemeris"), "needs an ephemeris"));
    let access = |s: &[Station]| {
        let e = need()?;
        earth_covered(e, frame, (start, end), key("ephemeris"))?;
        Ok::<_, ScenarioError>(s.iter().map(|s| Access::new(Arc::clone(e), s.clone())).collect())
    };
    Ok(match kind {
        ConstraintKind::Band(level, lo, hi) => Limit::Band(*level, *lo, *hi),
        ConstraintKind::LongestGap(s, l) => Limit::LongestGap(access(s)?, *l),
        ConstraintKind::LeastContactPerDay(s, l) => Limit::LeastContactPerDay(access(s)?, *l),
        ConstraintKind::LongestEclipse(body, shadow, l) => {
            let e = need()?;
            let covered = e.covers(*body, start, end) && e.covers(10, start, end);
            let eclipse = Eclipse::new(Arc::clone(e), *body, *shadow);
            let usable = *body != 10 && eclipse.is_ok();
            let why = "must have radii, not be the Sun, and be covered by the ephemeris";
            check(usable && covered, key("body"), why)?;
            Limit::LongestEclipse(eclipse?, *l)
        }
    })
}

/// The kind of the file's constraint `c`, refused at `constraints[i].<kind>.<key>`.
fn kind(
    c: &ConstraintSpec,
    key: &dyn Fn(&str) -> String,
    f: &File,
    (ephemeris, mu, frame): (Option<&Arc<Ephemeris>>, Option<f64>, FrameId),
) -> Res<ConstraintKind> {
    let known = stations(f)?;
    let stations = |names: &[String]| {
        let distinct = names.iter().enumerate().all(|(j, n)| !names[..j].contains(n));
        let why = "must be non-empty, without repeats";
        check(!names.is_empty() && distinct, key("stations"), why)?;
        let find = |n| known.iter().find(|k| k.0 == n).map(|k| k.1.clone());
        let found = names.iter().map(find).collect::<Option<_>>();
        found.ok_or_else(|| invalid(key("stations"), "names no station"))
    };
    let same = |x| x;
    Ok(match c {
        ConstraintSpec::Altitude(s) => {
            let radius = ephemeris.and_then(|e| e.radius(frame.centre).ok());
            let radius =
                radius.ok_or_else(|| invalid(key("spacecraft"), "needs ephemeris and pck"))?;
            band(Level::Altitude(radius), [s.least, s.most], same, key("at_least_m"))?
        }
        ConstraintSpec::Element(s) => {
            let (element, scale): (_, fn(f64) -> f64) = match s.quantity.as_str() {
                "semi_major_axis_m" => (Element::SemiMajorAxis, same),
                "eccentricity" => (Element::Eccentricity, same),
                "inclination_deg" => (Element::Inclination, f64::to_radians),
                _ => return Err(invalid(key("quantity"), "is unknown")),
            };
            let mu = mu.ok_or_else(|| invalid(key("quantity"), "needs a GM"))?;
            band(Level::Element(element, mu), [s.least, s.most], scale, key("at_least"))?
        }
        ConstraintSpec::Range(s) => {
            let other =
                spacecraft_id(f, &s.to).ok_or_else(|| invalid(key("to"), "names no spacecraft"))?;
            band(Level::Range(other), [s.least, s.most], same, key("at_least_m"))?
        }
        ConstraintSpec::Energy(s) => {
            let level = Level::Subsystem(Quantity::Energy);
            band(level, [s.least, s.most], |wh| wh * 3600.0, key("at_least_wh"))?
        }
        ConstraintSpec::Data(s) => {
            let level = Level::Subsystem(Quantity::Data);
            band(level, [s.least, s.most], same, key("at_least_bit"))?
        }
        ConstraintSpec::Temperature(s) => {
            let level = Level::Subsystem(Quantity::Temperature);
            band(level, [s.least, s.most], same, key("at_least_k"))?
        }
        ConstraintSpec::Gap(s) => ConstraintKind::LongestGap(stations(&s.stations)?, s.at_most_s),
        ConstraintSpec::Eclipse(s) => ConstraintKind::LongestEclipse(s.body, s.shadow, s.at_most_s),
        ConstraintSpec::Contact(s) => {
            ConstraintKind::LeastContactPerDay(stations(&s.stations)?, s.at_least_s)
        }
    })
}

fn spacecraft_id(f: &File, name: &str) -> Option<SpacecraftId> {
    f.spacecraft.iter().zip(0..).find_map(|(s, i)| (s.name == name).then_some(SpacecraftId(i)))
}

/// The file's constraints as terms and as the run's, in order; the run's own refusals come after `Run::new`.
fn constraints(
    f: &File,
    ephemeris: Option<&Arc<Ephemeris>>,
    mu: Option<f64>,
    frame: FrameId,
    span: (Epoch, Epoch),
) -> Res<(Vec<ConstraintTerm>, Vec<Constraint>)> {
    let (mut terms, mut limits): (Vec<ConstraintTerm>, Vec<Constraint>) = (vec![], vec![]);
    for (i, c) in f.constraints.iter().enumerate() {
        let (what, name, own) = c.head();
        let key = |k: &str| format!("constraints[{i}].{what}.{k}");
        let unique = terms.iter().all(|t| t.name != name);
        check(unique && valid_name(name), key("name"), "must be unique, of [A-Za-z0-9_-]")?;
        let spacecraft = spacecraft_id(f, own)
            .ok_or_else(|| invalid(key("spacecraft"), "names no spacecraft"))?;
        let kind = kind(c, &key, f, (ephemeris, mu, frame))?;
        let limit = limit(&kind, ephemeris, frame, span, &key)?;
        limits.push(Constraint { spacecraft, limit });
        terms.push(ConstraintTerm { name: name.to_owned(), spacecraft, kind });
    }
    Ok((terms, limits))
}

type Detectors = (Vec<Vec<Detector>>, Vec<PairDetector>, Vec<DetectorTerm>);

/// The file's detectors for every spacecraft, and each one's description from the same values.
fn detectors(
    f: &File,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
) -> Res<Detectors> {
    let stations = stations(f)?;
    let mut terms: Vec<DetectorTerm> = vec![];
    let mut lists: Vec<Vec<Detector>> = f.spacecraft.iter().map(|_| vec![]).collect();
    let mut pairs = vec![];
    for ((i, d), id) in f.detectors.iter().enumerate().zip(0..) {
        let (what, name) = match d {
            DetectorSpec::Eclipse(d) => ("eclipse", &d.name),
            DetectorSpec::Access(a) => ("access", &a.station),
            DetectorSpec::LineOfSight(l) => ("line_of_sight", &l.name),
        };
        let key = |k: &str| format!("detectors[{i}].{what}.{k}");
        let e = ephemeris.ok_or_else(|| invalid(key("ephemeris"), "needs an ephemeris"))?;
        let unique = terms.iter().all(|t| t.name != *name);
        let kind = match d {
            DetectorSpec::Eclipse(d) => {
                check(unique && valid_name(name), key("name"), "must be unique, of [A-Za-z0-9_-]")?;
                let covered = e.covers(d.body, start, end) && e.covers(10, start, end);
                let usable = d.body != 10 && Eclipse::new(Arc::clone(e), d.body, d.shadow).is_ok();
                let why = "must have radii, not be the Sun, and be covered by the ephemeris";
                check(usable && covered, key("body"), why)?;
                for list in &mut lists {
                    let function = Box::new(Eclipse::new(Arc::clone(e), d.body, d.shadow)?);
                    list.push(Detector { id, function });
                }
                DetectorKind::Eclipse { body: d.body, shadow: d.shadow }
            }
            DetectorSpec::Access(_) => {
                let found = stations.iter().find(|(n, _)| *n == name).filter(|_| unique);
                let station = found.ok_or_else(|| invalid(key("station"), "unknown or taken"))?;
                earth_covered(e, frame, (start, end), key("ephemeris"))?;
                for list in &mut lists {
                    let function = Box::new(Access::new(Arc::clone(e), station.1.clone()));
                    list.push(Detector { id, function });
                }
                DetectorKind::Access(station.1.clone())
            }
            DetectorSpec::LineOfSight(l) => {
                let (between, function) = sight(f, l, e, (start, end), &key)?;
                check(unique && valid_name(name), key("name"), "must be unique, of [A-Za-z0-9_-]")?;
                pairs.push(PairDetector { id, pair: between, function });
                DetectorKind::LineOfSight { between, body: l.body, margin: l.margin_m }
            }
        };
        terms.push(DetectorTerm { name: name.clone(), kind });
    }
    Ok((lists, pairs, terms))
}

/// A `line_of_sight` detector's pair and function, refused at `key(<its key>)` as ADR 0033 lists.
fn sight(
    f: &File,
    l: &SightSpec,
    e: &Arc<Ephemeris>,
    (start, end): (Epoch, Epoch),
    key: &dyn Fn(&str) -> String,
) -> Res<([SpacecraftId; 2], LineOfSight)> {
    let covered = |at| e.rotation(3000, at).is_ok();
    let axes = e.radii(l.body).is_ok_and(|r| r != Vector3::repeat(r.x));
    check(!axes || covered(start) && covered(end), key("ephemeris"), "must cover ITRF93")?;
    let id = |n: &String| spacecraft_id(f, n);
    let ids = match &l.between[..] {
        [a, b] if a != b => id(a).zip(id(b)),
        _ => None,
    };
    let (a, b) = ids.ok_or_else(|| invalid(key("between"), "must be two spacecraft"))?;
    let why = "must have radii, axes and coverage by the ephemeris";
    let function = LineOfSight::new(Arc::clone(e), l.body, l.margin_m);
    check(function.is_ok() && e.covers(l.body, start, end), key("body"), why)?;
    check(l.margin_m.is_finite() && l.margin_m >= 0.0, key("margin_m"), "must be finite, >= 0")?;
    Ok(([a, b], function?))
}

/// The file's stations, checked, with their names.
fn stations(f: &File) -> Res<Vec<(&String, Station)>> {
    let mut out: Vec<(&String, Station)> = vec![];
    for (i, s) in f.stations.iter().enumerate() {
        let key = |k| format!("stations[{i}].{k}");
        let unique = out.iter().all(|(n, _)| **n != s.name);
        check(unique && valid_name(&s.name), key("name"), "must be unique, of [A-Za-z0-9_-]")?;
        let (lat, lon) = (s.latitude_deg, s.longitude_deg);
        check((-90.0..=90.0).contains(&lat), key("latitude_deg"), "must be in [-90, 90]")?;
        check((-180.0..=180.0).contains(&lon), key("longitude_deg"), "must be in [-180, 180]")?;
        check(s.height_m.is_finite(), key("height_m"), "must be finite")?;
        let mask = match (s.min_elevation_deg, &s.mask_deg) {
            (Some(e), None) => {
                check(e.abs() < 90.0, key("min_elevation_deg"), "must be in (-90, 90)")?;
                vec![(0.0, e.to_radians())]
            }
            (None, Some(points)) => mask(points, &key("mask_deg"))?,
            _ => {
                let reason = "give one of min_elevation_deg and mask_deg";
                return Err(invalid(key("min_elevation_deg"), reason));
            }
        };
        let availability = (s.availability_utc.as_ref())
            .map(|w| windows(w, &key("availability_utc")))
            .transpose()?;
        let (latitude, longitude) = (lat.to_radians(), lon.to_radians());
        let location = Geodetic { latitude, longitude, height: s.height_m };
        out.push((&s.name, Station { location, mask, availability }));
    }
    Ok(out)
}

/// A station's mask in radians: azimuth strictly increasing in [0, 360) deg, elevation in (-90, 90) deg.
fn mask(points: &[Pair<f64>], key: &str) -> Res<Vec<(f64, f64)>> {
    check(!points.is_empty(), key, "must not be empty")?;
    let mut previous = -1.0;
    let mut out = vec![];
    for (j, &Pair(az, el)) in points.iter().enumerate() {
        let key = format!("{key}[{j}]");
        check(
            (0.0..360.0).contains(&az) && az > previous,
            &key,
            "azimuth must be in [0, 360) and increase",
        )?;
        check(el.abs() < 90.0, key, "elevation must be in (-90, 90)")?;
        previous = az;
        out.push((az.to_radians(), el.to_radians()));
    }
    Ok(out)
}

/// A station's availability windows, ordered and apart.
fn windows(list: &[Pair<String>], key: &str) -> Res<Vec<Range<Epoch>>> {
    let mut out: Vec<Range<Epoch>> = vec![];
    for (j, Pair(a, b)) in list.iter().enumerate() {
        let key = format!("{key}[{j}]");
        let (start, end) = (utc(key.clone(), a)?, utc(key.clone(), b)?);
        check(start < end, &key, "end must be after start")?;
        check(
            out.last().is_none_or(|w| w.end < start),
            key,
            "must start after the previous window ends",
        )?;
        out.push(start..end);
    }
    Ok(out)
}

fn datasets(
    f: &File,
    kernels: Vec<String>,
    (profiles, of, terms): (&[Profile], &[usize], &[Vec<ForceTerm>]),
) -> Vec<String> {
    let field = of.iter().any(|&k| profiles[k].forces.iter().any(is_field));
    let record = ForceTerm::Drag { model: AtmosphereModel::Nrlmsise00, activity: None };
    let record = of.iter().any(|&k| terms[k].contains(&record));
    let manifest = dataset::manifest();
    let named = (f.ephemeris.iter()).flat_map(|e| [e.gm.as_str(), e.pck.as_str()]);
    let named = named.chain(field.then_some("egm2008")).chain(record.then_some("space_weather"));
    kernels.into_iter().chain(named.map(|name| manifest[name].sha256.clone())).collect()
}

type Built = (
    Vec<Vec<Box<dyn ForceModel>>>,
    Vec<(Option<DragArea>, Option<RadiationArea>)>,
    Vec<Vec<ForceTerm>>,
);

/// Each spacecraft's force models and area pair, and each profile's force terms; every profile is checked
/// and built, for the spacecraft that use it or, with none, for a probe.
fn models(
    f: &File,
    (profiles, of): (&[Profile], &[usize]),
    ephemeris: Option<&Arc<Ephemeris>>,
    mu: Option<f64>,
    frame: FrameId,
    span: (Epoch, Epoch),
) -> Res<Built> {
    let mut forces: Vec<Vec<Box<dyn ForceModel>>> = f.spacecraft.iter().map(|_| vec![]).collect();
    let mut area = vec![(None, None); forces.len()];
    let mut terms = vec![];
    let mut record = None;
    for (k, p) in profiles.iter().enumerate() {
        let users: Vec<_> = f.spacecraft.iter().enumerate().filter(|(n, _)| of[*n] == k).collect();
        let air = air(p, &mut record, (!users.is_empty()).then_some(span))?;
        let drags = drag_areas(p, &users, ephemeris, frame, span)?;
        let radiations = radiation_areas(p, &users, ephemeris, frame, span)?;
        let (lists, profile_terms) = build(p, users.len(), ephemeris, mu, frame, span, &air)?;
        for ((j, &(n, _)), list) in users.iter().enumerate().zip(lists) {
            area[n] = (drags.get(j).copied(), radiations.get(j).copied());
            forces[n] = list;
        }
        terms.push(profile_terms);
    }
    Ok((forces, area, terms))
}

/// The profiles, `default` first, and each spacecraft's index into them, checked as ADR 0031 says.
fn resolve(f: &File, frame: FrameId) -> Res<(Vec<Profile>, Vec<usize>)> {
    for (k, p) in f.profiles.iter().enumerate() {
        let fresh = p.name != "default" && f.profiles[..k].iter().all(|q| q.name != p.name);
        let why = "must be unique, of [A-Za-z0-9_-], not `default`";
        check(fresh && valid_name(&p.name), format!("profiles[{k}].name"), why)?;
    }
    let default = Profile { at: String::new(), forces: f.forces.clone(), integrator: f.integrator };
    let named = (f.profiles.iter().enumerate()).map(|(k, p)| Profile {
        at: format!("profiles[{k}]."),
        forces: p.forces.clone(),
        integrator: p.integrator,
    });
    let profiles: Vec<Profile> = [default].into_iter().chain(named).collect();
    let names: Vec<&str> =
        ["default"].into_iter().chain(f.profiles.iter().map(|p| p.name.as_str())).collect();
    let of = (f.spacecraft.iter().enumerate())
        .map(|(n, s)| {
            let name = s.profile.as_deref().unwrap_or("default");
            let at = format!("spacecraft[{n}].profile");
            names.iter().position(|&x| x == name).ok_or_else(|| invalid(at, "names no profile"))
        })
        .collect::<Res<Vec<_>>>()?;
    let own_check = |x| is_field(x) || is_drag(x) || *x == Force::SolarRadiation;
    for p in &profiles {
        let repeated =
            p.forces.iter().enumerate().any(|(i, x)| !own_check(x) && p.forces[..i].contains(x));
        check(!repeated, format!("{}forces", p.at), "must not repeat a force")?;
        for (i, force) in p.forces.iter().enumerate() {
            let key = format!("{}forces[{i}]", p.at);
            check(*force != Force::ThirdBody(frame.centre), key, "is the centre")?;
        }
    }
    Ok((profiles, of))
}

/// The sigma `v` gives in the key `unit`, refusing any other unit key; `None` takes no sigma (then 0).
fn sigma(v: &VariationSpec, unit: Option<&str>, key: &dyn Fn(&str) -> String) -> Res<f64> {
    let given = [("sigma", v.sigma), ("sigma_deg", v.sigma_deg), ("sigma_s", v.sigma_s)];
    for (k, x) in given {
        check(x.is_none() || Some(k) == unit, key(k), "is not the sigma unit of this vary")?;
    }
    let x = given.iter().find(|g| Some(g.0) == unit).and_then(|g| g.1);
    if let Some(u) = unit {
        check(x.is_some_and(positive), key(u), "must be finite and positive")?;
    }
    Ok(x.unwrap_or_default())
}

/// What a variation changes.
enum Kind {
    State,
    Scale(Scale),
    Magnitude,
    Pointing,
    Start,
}

/// The kind of `v.vary`, its sigma key (`None` takes none) and whether the spacecraft lacks what it varies;
/// `None` for an unknown name.
fn kind_of(
    v: &VariationSpec,
    config: &SpacecraftConfig,
    state: &SpacecraftState,
) -> Option<(Kind, Option<&'static str>, bool)> {
    Some(match v.vary.as_str() {
        "state" => (Kind::State, None, false),
        "drag_coefficient" => (Kind::Scale(Scale::Cd), Some("sigma"), config.drag.is_none()),
        "radiation_coefficient" => {
            (Kind::Scale(Scale::Cr), Some("sigma"), config.radiation.is_none())
        }
        "dry_mass" => (Kind::Scale(Scale::DryMass), Some("sigma"), false),
        "propellant" => {
            let none = !positive(state.propellant_mass);
            (Kind::Scale(Scale::Propellant), Some("sigma"), none)
        }
        "magnitude" => (Kind::Magnitude, Some("sigma"), false),
        "pointing" => (Kind::Pointing, Some("sigma_deg"), false),
        "start" => (Kind::Start, Some("sigma_s"), v.maneuver.is_some()),
        _ => return None,
    })
}

/// An event with a vector to scale or turn.
fn directed(e: &Event, key: &str) -> Res<()> {
    let vector = match e {
        Event::Maneuver(_, m) => m.delta_v,
        Event::Burn(_, b) => b.thrust.force,
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => Vector3::zeros(),
    };
    check(positive(vector.norm()), key, "has a zero vector")
}

/// An event a variation may change: after the start epoch, and [`directed`].
fn changeable(e: &Event, start: Epoch, key: &str) -> Res<()> {
    check(e.epoch() != start, key, "is at the start epoch")?;
    directed(e, key)
}

/// Where in `events` the j-th maneuver, or burn, of spacecraft `id` is.
fn nth_event(events: &[Event], id: SpacecraftId, burn: bool, j: usize) -> Option<usize> {
    let of = |e: &Event| {
        let slot = match e {
            Event::Maneuver(..) => !burn,
            Event::Burn(..) => burn,
            Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => false,
        };
        e.spacecraft() == id && slot
    };
    events.iter().enumerate().filter(|(_, e)| of(e)).nth(j).map(|(p, _)| p)
}

/// Where the event at `p` of `events` lands in the stable epoch sort.
fn rank(events: &[Event], p: usize) -> usize {
    let before = |&(q, e): &(usize, &Event)| (e.epoch(), q) < (events[p].epoch(), p);
    events.iter().enumerate().filter(before).count()
}

fn named(config: &[SpacecraftConfig], name: &str) -> Option<SpacecraftId> {
    config.iter().zip(0..).find_map(|(c, i)| (c.name == name).then_some(SpacecraftId(i)))
}

/// A variable on one of `events`, the schedule before its epoch sort, read no later than `epoch`.
fn variable(
    v: &VariableSpec,
    key: &dyn Fn(&str) -> String,
    (config, events): (&[SpacecraftConfig], &[Event]),
    epoch: Epoch,
) -> Res<Variable> {
    let id = named(config, &v.spacecraft);
    let id = id.ok_or_else(|| invalid(key("spacecraft"), "names no spacecraft"))?;
    let (name, burn, j) = match (v.maneuver, v.burn) {
        (Some(j), None) => ("maneuver", false, j),
        (None, Some(j)) => ("burn", true, j),
        _ => return Err(invalid(key("maneuver"), "give one of maneuver and burn")),
    };
    let p = nth_event(events, id, burn, j);
    let p = p.ok_or_else(|| invalid(key(name), "is out of range"))?;
    check(events[p].epoch() <= epoch, key(name), "is after optimise.epoch_utc")?;
    let i = rank(events, p);
    // With the value of the plan as written.
    let (control, x0) = match (v.control.as_str(), &events[p]) {
        ("delta_v", Event::Maneuver(_, m)) => {
            let a = v.axis.filter(|&a| a < 3);
            let a = a.ok_or_else(|| invalid(key("axis"), "must be 0, 1 or 2"))?;
            (Control::DeltaV(i, a), m.delta_v[a])
        }
        ("epoch", Event::Maneuver(..)) => (Control::Epoch(i), 0.0),
        ("start", Event::Burn(..)) => (Control::Start(i), 0.0),
        ("duration", Event::Burn(_, b)) => (Control::Duration(i), b.duration.to_seconds()),
        ("pointing_a", _) => (Control::Pointing(i, 0), 0.0),
        ("pointing_b", _) => (Control::Pointing(i, 1), 0.0),
        ("delta_v" | "epoch" | "start" | "duration", _) => {
            return Err(invalid(key("control"), "does not apply to its event"));
        }
        _ => return Err(invalid(key("control"), "is unknown")),
    };
    if matches!(control, Control::Pointing(..)) {
        directed(&events[p], &key("control"))?;
    }
    let stray = v.axis.is_some() && !matches!(control, Control::DeltaV(..));
    check(!stray, key("axis"), "needs control delta_v")?;
    check(v.min < v.max, key("min"), "must be below max")?;
    check(v.min <= x0, key("min"), "is above the plan's value")?;
    check(x0 <= v.max, key("max"), "is below the plan's value")?;
    Ok(Variable { control, min: v.min, max: v.max })
}

/// The quantity `c` asks of spacecraft `id`, and whether the file gives it in degrees.
fn quantity(
    c: &ConditionSpec,
    key: &dyn Fn(&str) -> String,
    id: SpacecraftId,
    config: &[SpacecraftConfig],
    terms: &[ConstraintTerm],
    mu: Option<f64>,
) -> Res<(optimise::Quantity, bool)> {
    use optimise::Quantity;
    let other = |k, name: &Option<String>| {
        let find = |n| named(config, n).filter(|&o| o != id);
        let why = "must name another spacecraft";
        name.as_ref().map(|n| find(n).ok_or_else(|| invalid(key(k), why))).transpose()
    };
    let states = ["x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s"];
    let state = states.iter().position(|&q| q == c.quantity);
    let stray = state.is_none() && c.relative_to.is_some();
    check(!stray, key("relative_to"), "needs a state quantity")?;
    check(c.quantity == "range_m" || c.to.is_none(), key("to"), "needs range_m")?;
    let margin = c.quantity == "margin";
    check(margin || c.constraint.is_none(), key("constraint"), "needs quantity margin")?;
    Ok(match (state, c.quantity.as_str()) {
        (Some(k), _) => other("relative_to", &c.relative_to)?
            .map_or((Quantity::State(k), false), |o| (Quantity::Relative(o, k), false)),
        (None, "range_m") => {
            let to = other("to", &c.to)?;
            (Quantity::Range(to.ok_or_else(|| invalid(key("to"), "is needed by range_m"))?), false)
        }
        (None, "margin") => {
            let at = || key("constraint");
            let name = c.constraint.as_ref().ok_or_else(|| invalid(at(), "is needed by margin"))?;
            let found = terms.iter().enumerate().find(|(_, t)| t.name == *name);
            let (k, term) = found.ok_or_else(|| invalid(at(), "names no constraint"))?;
            check(matches!(term.kind, ConstraintKind::Band(..)), at(), "names no band")?;
            check(term.spacecraft == id, key("spacecraft"), "is not the constraint's")?;
            (Quantity::Margin(k), false)
        }
        (None, name) => {
            let (element, angle) = match name {
                "semi_major_axis_m" => (Element::SemiMajorAxis, false),
                "eccentricity" => (Element::Eccentricity, false),
                "inclination_deg" => (Element::Inclination, true),
                "raan_deg" => (Element::Raan, true),
                "arg_periapsis_deg" => (Element::ArgPeriapsis, true),
                "true_anomaly_deg" => (Element::TrueAnomaly, true),
                _ => return Err(invalid(key("quantity"), "is unknown")),
            };
            check(mu.is_some(), key("quantity"), "needs a GM")?;
            (Quantity::Element(element), angle)
        }
    })
}

/// A condition in SI and radians, an angle's value in (-pi, pi].
fn condition(
    c: &ConditionSpec,
    key: &dyn Fn(&str) -> String,
    config: &[SpacecraftConfig],
    terms: &[ConstraintTerm],
    mu: Option<f64>,
) -> Res<Condition> {
    use optimise::{Bound, Quantity};
    let id = named(config, &c.spacecraft);
    let id = id.ok_or_else(|| invalid(key("spacecraft"), "names no spacecraft"))?;
    let (quantity, degrees) = quantity(c, key, id, config, terms, mu)?;
    let (name, x, bound): (_, _, fn(f64) -> Bound) = match (c.equal, c.at_least, c.at_most) {
        (Some(x), None, None) => ("equal", x, Bound::Equal),
        (None, Some(x), None) => ("at_least", x, Bound::AtLeast),
        (None, None, Some(x)) => ("at_most", x, Bound::AtMost),
        _ => return Err(invalid(key("equal"), "give one of equal, at_least and at_most")),
    };
    check(x.is_finite(), key(name), "must be finite")?;
    check(positive(c.tolerance), key("tolerance"), "must be finite and positive")?;
    let si = |x: f64| if degrees { x.to_radians() } else { x };
    let mut value = si(x);
    match quantity {
        Quantity::Element(Element::Eccentricity) => {
            check(x >= 1e-4, key(name), "must be at least 1e-4")?;
        }
        Quantity::Element(Element::Inclination) => {
            check((0.0..=180.0).contains(&x), key(name), "must be in [0, 180]")?;
        }
        Quantity::Element(Element::Raan | Element::ArgPeriapsis | Element::TrueAnomaly) => {
            check(name == "equal", key(name), "a wrapped angle has no order")?;
            // Exact for a value already in the range.
            value -= TAU * ((value - PI) / TAU).ceil();
        }
        _ => {}
    }
    Ok(Condition { spacecraft: id, quantity, bound: bound(value), tolerance: si(c.tolerance) })
}

/// The `[optimise]` table (ADR 0052); `events` is the schedule before its epoch sort.
fn problem(
    o: &OptimiseSpec,
    (config, events): (&[SpacecraftConfig], &[Event]),
    terms: &[ConstraintTerm],
    mu: Option<f64>,
    (start, end): (Epoch, Epoch),
) -> Res<Problem> {
    use optimise::{Bound, Quantity};
    let at = "optimise.epoch_utc";
    let epoch = utc(at.into(), &o.epoch_utc)?;
    let within = start < epoch && epoch.to_et_duration() <= end.to_et_duration();
    check(within, at, "must be after the start, within the run")?;
    let delta_v = match o.objective.as_str() {
        "delta_v" => true,
        "none" => false,
        _ => return Err(invalid("optimise.objective", "must be delta_v or none")),
    };
    let max_evaluations = o.max_evaluations.unwrap_or(500);
    check(max_evaluations > 0, "optimise.max_evaluations", "must be positive")?;
    check(!o.variables.is_empty(), "optimise.variables", "must not be empty")?;
    let mut variables: Vec<Variable> = vec![];
    for (i, v) in o.variables.iter().enumerate() {
        let key = |k: &str| format!("optimise.variables[{i}].{k}");
        let new = variable(v, &key, (config, events), epoch)?;
        let fresh = variables.iter().all(|o| o.control != new.control);
        check(fresh, key("control"), "repeats a variable")?;
        variables.push(new);
    }
    let mut conditions = vec![];
    let mut equals = 0;
    for (i, c) in o.conditions.iter().enumerate() {
        let key = |k: &str| format!("optimise.conditions[{i}].{k}");
        let new = condition(c, &key, config, terms, mu)?;
        let why = "is an inequality, which objective none does not take";
        match new.bound {
            Bound::Equal(_) => equals += 1,
            Bound::AtLeast(_) => check(delta_v, key("at_least"), why)?,
            Bound::AtMost(_) => check(delta_v, key("at_most"), why)?,
        }
        check(equals <= variables.len(), key("equal"), "outnumbers the variables")?;
        conditions.push(new);
    }
    // The node, and with it the periapsis' argument, is undefined in the equator's plane.
    let flat = |s| {
        conditions.iter().any(|c: &Condition| {
            c.spacecraft == s
                && c.quantity == Quantity::Element(Element::Inclination)
                && matches!(
                    c.bound,
                    Bound::Equal(0.0 | PI) | Bound::AtMost(0.0) | Bound::AtLeast(PI)
                )
        })
    };
    for (i, c) in conditions.iter().enumerate() {
        let node = matches!(c.quantity, Quantity::Element(Element::Raan | Element::ArgPeriapsis));
        let key = format!("optimise.conditions[{i}].quantity");
        check(!node || !flat(c.spacecraft), key, "is undefined at the inclination asked")?;
    }
    Ok(Problem { epoch, variables, conditions, delta_v, max_evaluations })
}

/// The `[monte_carlo]` table as a campaign (ADR 0039); `events` is the schedule before its epoch sort.
fn campaign(
    m: &MonteCarlo,
    (config, states): (&[SpacecraftConfig], &[SpacecraftState]),
    events: &[Event],
    start: Epoch,
) -> Res<Campaign> {
    let mut seen: Vec<(usize, Option<usize>, &str)> = vec![];
    let mut variations = vec![];
    for (i, v) in m.variations.iter().enumerate() {
        let key = |k: &str| format!("monte_carlo.variations[{i}].{k}");
        let id = named(config, &v.spacecraft);
        let id = id.ok_or_else(|| invalid(key("spacecraft"), "names no spacecraft"))?;
        let n = id.0 as usize;
        let slot = match (v.maneuver, v.burn) {
            (None, None) => None,
            (Some(j), None) => Some(("maneuver", false, j)),
            (None, Some(j)) => Some(("burn", true, j)),
            _ => return Err(invalid(key("burn"), "excludes maneuver")),
        };
        let target = slot.map(|(name, burn, j)| {
            let found = nth_event(events, id, burn, j);
            found.map(|p| (p, name)).ok_or_else(|| invalid(key(name), "is out of range"))
        });
        let target = target.transpose()?;
        let (kind, unit, lacks) =
            kind_of(v, &config[n], &states[n]).ok_or_else(|| invalid(key("vary"), "is unknown"))?;
        let on_event = !matches!(kind, Kind::State | Kind::Scale(_));
        check(on_event == target.is_some() && !lacks, key("vary"), "does not apply to its target")?;
        if let Some((p, name)) = target {
            changeable(&events[p], start, &key(name))?;
        }
        let at = target.map(|t| t.0);
        check(!seen.contains(&(n, at, &v.vary)), key("vary"), "is repeated on its target")?;
        seen.push((n, at, &v.vary));
        let x = sigma(v, unit, &key)?;
        let g = at.map_or(0, |p| rank(events, p));
        variations.push(match kind {
            Kind::Scale(scale) => Variation::Scale(id, scale, x),
            Kind::Magnitude => Variation::Magnitude(g, x),
            Kind::Pointing => Variation::Pointing(g, x.to_radians()),
            Kind::Start => Variation::Start(g, x),
            Kind::State => {
                let covariance = states[n].covariance;
                Variation::State(
                    id,
                    covariance.ok_or_else(|| invalid(key("vary"), "needs a covariance"))?,
                )
            }
        });
    }
    Ok(Campaign { seed: m.seed, variations })
}

type Studies = (Option<Campaign>, Option<Problem>);

/// The `[monte_carlo]` and `[optimise]` tables, over the built spacecraft and the unsorted schedule.
fn studies(
    (m, o): (Option<&MonteCarlo>, Option<&OptimiseSpec>),
    (config, events): (&[SpacecraftConfig], &[Event]),
    states: &[SpacecraftState],
    terms: &[ConstraintTerm],
    mu: Option<f64>,
    span: (Epoch, Epoch),
) -> Res<Studies> {
    let campaign = m.map(|m| campaign(m, (config, states), events, span.0)).transpose()?;
    let optimise = o.map(|o| problem(o, (config, events), terms, mu, span)).transpose()?;
    Ok((campaign, optimise))
}

/// Parses and validates scenario text, and builds its plan and forces. A relative
/// `ephemeris.kernels[i].path` is the current directory's; [`load`] makes it the file's directory's.
pub fn parse(text: &str, format: Format) -> Result<Scenario, ScenarioError> {
    parse_in(text, format, Path::new(""))
}

/// The file, parsed, at schema `SCHEMA`, with its start epoch; the run's length and output step are checked.
fn read(text: &str, format: Format) -> Res<(File, Epoch)> {
    let found = de::<Header>(text, format)?.schema;
    if found != SCHEMA {
        return Err(ScenarioError::Version { found });
    }
    let f: File = de(text, format)?;
    let start = utc("epoch_utc".into(), &f.epoch_utc)?;
    let (duration_s, step_s) = (f.duration_s, f.output_step_s);
    check(positive(duration_s), "duration_s", "must be finite and positive")?;
    check(step_s > 0.0 && step_s <= duration_s, "output_step_s", "must be in (0, duration_s]")?;
    // A point mass needs an inertial frame; NAIF id 1 is J2000.
    check(f.frame_orientation == 1, "frame_orientation", "must be 1 (J2000)")?;
    check(!f.spacecraft.is_empty(), "spacecraft", "must name at least one spacecraft")?;
    Ok((f, start))
}

/// Each profile's integrator, refused at the control `parts` names when the propagator refuses it.
fn integrable(
    profiles: &[Profile],
    integrators: &[(Integrator, &str)],
    orbit: &CartesianState,
    duration_s: f64,
) -> Res<()> {
    for (p, (integrator, bad)) in profiles.iter().zip(integrators) {
        let valid = Propagator::new(orbit, 1.0, None, &[], integrator, duration_s);
        let key = format!("{}integrator.{bad}", p.at);
        check(valid.is_ok(), key, "invalid integrator configuration")?;
    }
    Ok(())
}

/// The forces, detectors, pairs and environments of a run.
type Around<'a> =
    (&'a [Vec<Box<dyn ForceModel>>], &'a [Vec<Detector>], &'a [PairDetector], &'a [Environment]);

/// The run's own refusals: of the plan and what surrounds it, then of the constraints.
fn accepted(
    plan: &Plan,
    (forces, detectors, pairs, environment): Around,
    constraints: &[Constraint],
) -> Res<()> {
    let mut run = Run::with_subsystems(plan.clone(), forces, detectors, pairs, environment, None)?;
    let refused = |_| invalid("constraints", "refused by the run");
    run.constrain(constraints).map_err(refused)
}

fn parse_in(text: &str, format: Format, dir: &Path) -> Result<Scenario, ScenarioError> {
    let (f, start) = read(text, format)?;
    let frame = FrameId { centre: f.central_body.naif_id, orientation: f.frame_orientation };
    let (profiles, of) = resolve(&f, frame)?;
    let (given, key) = (f.central_body.mu_m3_s2, "central_body.mu_m3_s2");
    check(given.is_none_or(positive), key, "must be finite and positive")?;
    check(f.ephemeris.is_none() || given.is_none(), key, "is set by the ephemeris GM")?;
    let loaded = f.ephemeris.as_ref().map(|e| load_ephemeris(e, dir)).transpose()?;
    let (ephemeris, kernels, bodies) =
        loaded.map_or((None, vec![], vec![]), |(e, k, b)| (Some(e), k, b));
    let end = start + Duration::from_seconds(f.duration_s);
    let span = (start, end);
    let mu = ephemeris.as_ref().map_or(given, |e| e.gm(frame.centre).ok());
    let (forces, area, terms) = models(&f, (&profiles, &of), ephemeris.as_ref(), mu, frame, span)?;
    let (detectors, pairs, watched) = detectors(&f, ephemeris.as_ref(), frame, span)?;
    let (crafts, subsystem_stations, environment, acts) =
        equipment(&f, ephemeris.as_ref(), frame, span)?;
    let central = ephemeris.as_ref().is_none_or(|e| e.covers(frame.centre, start, end));
    check(central, "central_body.naif_id", "is not covered by the ephemeris")?;
    let datasets = datasets(&f, kernels, (&profiles, &of, &terms));
    let integrators: Vec<_> = profiles.iter().map(|p| p.integrator.parts()).collect();
    let process_noise = process_noise(&f.spacecraft)?;
    let (constraint_terms, constraints) = constraints(&f, ephemeris.as_ref(), mu, frame, span)?;
    let at = (mu, frame, span);
    let (config, states, mut schedule) = all(f.spacecraft, &area, (&integrators, &of), at, crafts)?;
    schedule.extend(acts);
    integrable(&profiles, &integrators, &states[0].orbit, f.duration_s)?;
    let built = (&config[..], &schedule[..]);
    let tables = (f.monte_carlo.as_ref(), f.optimise.as_ref());
    let (campaign, optimise) = studies(tables, built, &states, &constraint_terms, mu, span)?;
    let world = World::new(config.into(), WorldState { spacecraft: states });
    let plan = Plan {
        world: world.map_err(|_| RunError::InvalidPlan)?,
        end,
        output: Duration::from_seconds(f.output_step_s),
        schedule: Schedule::new(schedule),
    };
    accepted(&plan, (&forces, &detectors, &pairs, &environment), &constraints)?;
    let physics = Physics {
        forces: of.iter().map(|&k| terms[k].clone()).collect(),
        datasets,
        detectors: watched,
        bodies,
        process_noise,
        constraints: constraint_terms,
        subsystem_stations,
    };
    Ok(Scenario {
        plan,
        forces,
        mu,
        process_noise: physics.process_noise.clone(),
        physics,
        detectors,
        pairs,
        campaign,
        optimise,
        constraints,
        environment,
        ephemeris,
    })
}

/// Reads, parses and validates a scenario file: `.toml` or `.json`; a relative user kernel path is
/// its directory's.
pub fn load(path: &Path) -> Result<Scenario, ScenarioError> {
    let format = match path.extension().and_then(|e| e.to_str()) {
        Some("toml") => Format::Toml,
        Some("json") => Format::Json,
        _ => return Err(ScenarioError::Extension(path.to_owned())),
    };
    let io = |source| ScenarioError::Io { path: path.to_owned(), source };
    parse_in(&fs::read_to_string(path).map_err(io)?, format, path.parent().unwrap_or(Path::new("")))
}

/// The UTC text `parse` reads back as `at`, to the nanosecond.
fn utc_text(at: Epoch, key: String) -> Res<String> {
    let text = format_utc(at);
    // Refused: an inserted leap second, and a nanosecond of ET that no UTC label converts to.
    check(parse_utc(&text) == Ok(at), key, "has no UTC text to the nanosecond")?;
    Ok(text)
}

/// The `duration_s` that `Duration::from_seconds`, which truncates, reads back as `d`.
fn seconds_of(d: Duration, key: String) -> Res<f64> {
    let mut s = d.to_seconds();
    while Duration::from_seconds(s) < d {
        s = s.next_up();
    }
    // Refused: from 2^23 s adjacent values of `s` are over 1 ns apart.
    check(Duration::from_seconds(s) == d, key, "has no duration_s to the nanosecond")?;
    Ok(s)
}

/// Sets the values of each event on entry `j` of its list in spacecraft `n` of the file's `spacecraft`.
/// `is_table` tells an entry with named keys from the positional form, which serde also reads.
fn put<V>(
    spacecraft: &mut V,
    entries: &[(usize, usize, Event)],
    is_table: fn(&V) -> bool,
) -> Res<()>
where
    V: From<f64> + From<String> + From<Vec<V>>,
    V: IndexMut<usize, Output = V> + for<'a> IndexMut<&'a str, Output = V>,
{
    let vector = |v: Vector3<f64>| V::from(v.iter().map(|&x| V::from(x)).collect::<Vec<_>>());
    let named = |v: &V, key: &str| check(is_table(v), key, "must have named keys to be rewritten");
    for &(n, j, event) in entries {
        let list = match event {
            Event::Maneuver(..) => "maneuvers",
            Event::Burn(..) => "burns",
            Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => continue,
        };
        named(&spacecraft[n], &format!("spacecraft[{n}]"))?;
        let at = format!("spacecraft[{n}].{list}[{j}]");
        let entry = &mut spacecraft[n][list][j];
        named(entry, &at)?;
        let key = |k: &str| format!("{at}.{k}");
        match event {
            Event::Maneuver(_, m) => {
                entry["epoch_utc"] = utc_text(m.epoch, key("epoch_utc"))?.into();
                entry["delta_v_m_s"] = vector(m.delta_v);
            }
            Event::Burn(_, b) => {
                entry["start_utc"] = utc_text(b.start, key("start_utc"))?.into();
                entry["duration_s"] = seconds_of(b.duration, key("duration_s"))?.into();
                entry["thrust_n"] = vector(b.thrust.force);
            }
            Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => {}
        }
    }
    Ok(())
}

/// The scenario `text` with its `[optimise]` table removed and `solution.events` written to the maneuvers
/// and burns they came from, in the same format: [`parse`] of it gives that schedule to the bit. Comments
/// are lost. Only `solution.events` is read, in the order of the plan's [`Schedule::events`]; commands and
/// failures stay as in the file.
pub fn rewrite(text: &str, format: Format, solution: &Solution) -> Result<String, ScenarioError> {
    let parsed = parse(text, format)?;
    check(parsed.optimise.is_some(), "optimise", "is needed to rewrite")?;
    let nominal = parsed.plan.schedule.events();
    let same = |(a, b): (&Event, &Event)| {
        discriminant(a) == discriminant(b) && a.spacecraft() == b.spacecraft()
    };
    let ours =
        solution.events.len() == nominal.len() && solution.events.iter().zip(nominal).all(same);
    check(ours, "optimise", "the solution's events are not the file's")?;
    let (f, start) = read(text, format)?;
    let run = (start, start + Duration::from_seconds(f.duration_s));
    // The schedule before its epoch sort, as `parse` builds it, with commands and failures last.
    let mut unsorted = vec![];
    for (n, s) in f.spacecraft.iter().enumerate() {
        unsorted.extend(events(s, n, run)?);
    }
    let acts = |e: &&Event| matches!(e, Event::Command(..) | Event::Failure(..));
    unsorted.extend(nominal.iter().filter(acts));
    let mut entries = vec![];
    for (n, id) in (0..f.spacecraft.len()).zip((0..).map(SpacecraftId)) {
        for burn in [false, true] {
            let places = (0..).map_while(|j| nth_event(&unsorted, id, burn, j));
            entries.extend(
                places.enumerate().map(|(j, p)| (n, j, solution.events[rank(&unsorted, p)])),
            );
        }
    }
    let new = match format {
        Format::Toml => {
            let mut file: toml::Table = de(text, format)?;
            file.remove("optimise");
            put(&mut file["spacecraft"], &entries, toml::Value::is_table)?;
            file.to_string()
        }
        Format::Json => {
            let mut file: serde_json::Map<String, serde_json::Value> = de(text, format)?;
            file.remove("optimise");
            put(&mut file["spacecraft"], &entries, serde_json::Value::is_object)?;
            format!("{:#}", serde_json::Value::Object(file))
        }
    };
    // Refused by `parse`, or reloading in another order: a solved burn over a later one, a tie in epoch.
    let reloaded = parse(&new, format)?.plan.schedule;
    let same = reloaded == Schedule::new(solution.events.clone());
    check(same, "optimise", "the solved schedule does not reload as it is")?;
    Ok(new)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Here rather than with the datasets' tests: a wrong level chatters and hangs every run of the shipped
    // example, so it has to fail before one starts.
    #[test]
    fn a_rule_energy_is_given_in_wh_and_held_in_j() {
        let spec = toml::from_str("name = \"low\"\nbelow = { energy_wh = 45.0 }").expect("toml");
        let got = rules(&[spec], "key", &[], [true, false, false]).expect("valid");
        assert_eq!(got[0].level.to_bits(), 162_000.0_f64.to_bits());
    }

    #[test]
    fn disjoint_burns_of_one_spacecraft_are_accepted_in_either_order() {
        let leo = include_str!("../../../scenarios/leo-24h.toml");
        let leo = leo.replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 100.0");
        let burn = |at| {
            format!(
                "{{ start_utc = \"2025-06-01T{at}Z\", duration_s = 600.0, axes = \"rtn\", thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }}"
            )
        };
        for [a, b] in [["13:00:00", "14:00:00"], ["14:00:00", "13:00:00"]] {
            let text = format!("{leo}\nburns = [{}, {}]\n", burn(a), burn(b));
            assert!(parse(&text, Format::Toml).is_ok(), "{text}");
        }
    }

    #[test]
    fn body_axes_are_refused_at_their_key_for_a_maneuver_and_a_burn() {
        let leo = include_str!("../../../scenarios/leo-24h.toml");
        let leo = leo.replace("propellant_mass_kg = 0.0", "propellant_mass_kg = 100.0");
        let burn = "burns = [{ start_utc = \"2025-06-01T13:00:00Z\", duration_s = 600.0, axes = \"body\", thrust_n = [0.0, 0.0, 10.0], isp_s = 300.0 }]";
        let cases = [
            (leo.replace("axes = \"rtn\"", "axes = \"body\""), "spacecraft[0].maneuvers[0].axes"),
            (format!("{leo}\n{burn}\n"), "spacecraft[0].burns[0].axes"),
        ];
        for (toml, want) in cases {
            let json = serde_json::to_string(&toml::from_str::<toml::Value>(&toml).unwrap());
            for (text, format) in [(toml, Format::Toml), (json.unwrap(), Format::Json)] {
                let Err(err) = parse(&text, format) else { panic!("{text}") };
                assert!(matches!(&err, ScenarioError::Invalid { key, .. } if key == want), "{err}");
            }
        }
    }

    const CONTROLLED: &str = r#"schema = 2
epoch_utc = "2025-03-20T00:00:00Z"
duration_s = 600.0
output_step_s = 60.0
frame_orientation = 1
central_body = { naif_id = 399 }
forces = ["point_mass"]
ephemeris = { kernels = ["de440s", "earth_bpc"], gm = "gm_de440", pck = "pck00011" }
stations = [{ name = "turin", latitude_deg = 45.0, longitude_deg = 7.5, height_m = 300.0, min_elevation_deg = 5.0 }]
integrator.rk4 = { step_s = 10.0 }
[[spacecraft]]
name = "leo"
dry_mass_kg = 500.0
propellant_mass_kg = 0.0
initial_state.cartesian = { position_m = [7e6, 0, 0], velocity_m_s = [0, 7500, 0] }
inertia_kg_m2 = [[100, 0, 0], [0, 150, 0], [0, 0, 200]]
attitude = { quaternion = [0, 0, 0, 1], rate_deg_s = [0, 0, 0] }
failures = [{ epoch_utc = "2025-03-20T00:01:00Z", wheel = 0 }]
[spacecraft.control]
law = { period_s = 0.5, damper = { gain_s = 0.1 } }
target = { mode = [[1, 0, 0], { station = "turin" }] }
sensors = { attitude_deg = 0, rate_deg_s = 0, bias_deg_s = [0, 0, 0], seed = 7 }
wheels = [
  { axis = [1, 0, 0], inertia_kg_m2 = 0.05, torque_n_m = 0.2, speed_rpm = 6000, speed0_rpm = 0 },
  { axis = [0, 1, 0], inertia_kg_m2 = 0.05, torque_n_m = 0.2, speed_rpm = 6000, speed0_rpm = 0 },
  { axis = [0, 0, 1], inertia_kg_m2 = 0.05, torque_n_m = 0.2, speed_rpm = 6000, speed0_rpm = 0 },
]
rcs_propellant_kg = 0
[spacecraft.subsystems]
array = { area_m2 = 1.0, efficiency = 0.3, normal_body = [0, 0, 1] }
modes = [{ name = "nominal" }]
"#;

    fn edited(from: &str, to: &str) -> String {
        assert!(CONTROLLED.contains(from), "fixture lacks `{from}`");
        CONTROLLED.replacen(from, to, 1)
    }

    // The refusals `tests/control.rs` has no row for.
    #[test]
    #[ignore = "dataset: de440s, earth_bpc"]
    fn a_control_is_refused_at_its_key_where_the_adr_names_no_row() {
        let damper = "damper = { gain_s = 0.1 }";
        let both = format!("{damper}, regulator = {{ bandwidth_rad_s = 0.05, damping = 0.7 }}");
        let target = "mode = [[1, 0, 0], { station = \"turin\" }]";
        for (from, to, key) in [
            ("period_s = 0.5", "period_s = 1e-10", "control.law.period_s"),
            (&format!(", {damper}"), "", "control.law"),
            (damper, &both, "control.law"),
            (target, "mode = [\"sun\", \"sun\"]", "control.target"),
            (target, "mode = [[0, 0, 1], \"sun\"]", "control.target"),
            (
                target,
                "slew = [[0, 0, 0, 1], [0, 0, 0, 1], \"2025-03-20T00:01:00Z\", 1e-10]",
                "control.target",
            ),
            (", \"earth_bpc\"", "", "control.target"),
            (
                "normal_body = [0, 0, 1]",
                "normal_body = [0, 0, 1.1]",
                "subsystems.array.normal_body",
            ),
            ("wheel = 0", "wheel = 256", "failures[0].wheel"),
        ] {
            let Err(err) = parse(&edited(from, to), Format::Toml) else { panic!("{to}: accepted") };
            let want = format!("spacecraft[0].{key}");
            assert!(
                matches!(&err, ScenarioError::Invalid { key, .. } if *key == want),
                "{to}: {err}"
            );
        }
    }

    #[test]
    #[ignore = "dataset: de440s, earth_bpc"]
    fn the_couples_tank_is_below_the_dry_mass_it_is_part_of() {
        let tank = |kg: f64| {
            let text = edited("rcs_propellant_kg = 0", &format!("rcs_propellant_kg = {kg:?}"));
            parse(&text, Format::Toml)
        };
        assert!(tank(500.0_f64.next_down()).is_ok());
        let Err(err) = tank(500.0) else { panic!("accepted") };
        let at = "spacecraft[0].control.rcs_propellant_kg";
        assert!(matches!(&err, ScenarioError::Invalid { key, .. } if key == at), "{err}");
    }

    // DE440s ends in 2150: the controller would find no Sun, and command nothing.
    #[test]
    #[ignore = "dataset: de440s, earth_bpc"]
    fn a_control_without_subsystems_needs_the_sun_over_the_run() {
        let bare = CONTROLLED.split_once("[spacecraft.subsystems]").expect("subsystems").0;
        let bare =
            bare.replace("mode = [[1, 0, 0], { station = \"turin\" }]", "rtn = [0, 0, 0, 1]");
        assert!(parse(&bare, Format::Toml).is_ok());
        let late = bare.replace("2025-03-20", "2160-03-20");
        let Err(err) = parse(&late, Format::Toml) else { panic!("accepted") };
        let at = "spacecraft[0].control";
        assert!(matches!(&err, ScenarioError::Invalid { key, .. } if key == at), "{err}");
    }

    #[test]
    #[ignore = "dataset: de440s, earth_bpc"]
    fn a_control_on_the_second_craft_gives_every_craft_an_environment() {
        let bare = "[[spacecraft]]\nname = \"bare\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.0\n\
                    initial_state.cartesian = { position_m = [7e6, 0, 0], velocity_m_s = [0, 7500, 0] }\n";
        let s = parse(&edited("[[spacecraft]]", &format!("{bare}[[spacecraft]]")), Format::Toml);
        let s = s.unwrap_or_else(|e| panic!("{e}"));
        let controlled: Vec<_> =
            s.plan.world.config().iter().map(|c| c.control.is_some()).collect();
        assert_eq!((controlled, s.environment.len()), (vec![false, true], 2));
    }

    // The order of the keys, as before a control's were added.
    #[test]
    fn a_failure_written_as_an_array_of_the_first_four_keys_still_reads() {
        let f: FailureSpec = serde_json::from_str(r#"["utc", null, 0.5, null]"#).expect("reads");
        assert_eq!((f.battery_fraction, f.wheel, f.couple), (Some(0.5), None, None));
    }

    #[test]
    fn a_list_of_a_target_with_an_item_too_many_is_refused() {
        let slew = "[0, 0, 0, 1], [0, 0, 0, 1], \"2025-03-20T00:01:00Z\", 90.0";
        let axis = "[1, 0, 0], \"sun\"";
        for (fits, long) in [
            (format!("slew = [{slew}]"), format!("slew = [{slew}, 0]")),
            (format!("mode = [{axis}]"), format!("mode = [{axis}, 0]")),
            (format!("align = [[{axis}], [{axis}]]"), format!("align = [[{axis}], [{axis}, 0]]")),
        ] {
            let json = |t: &str| {
                serde_json::to_string(&toml::from_str::<toml::Value>(t).unwrap()).unwrap()
            };
            let reads = |t: &str| {
                let toml = toml::from_str::<TargetSpec>(t).is_ok();
                (toml, serde_json::from_str::<TargetSpec>(&json(t)).is_ok())
            };
            assert_eq!((reads(&fits), reads(&long)), ((true, true), (false, false)), "{long}");
        }
    }
}
