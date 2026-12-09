//! Versioned scenario loading from TOML or JSON (ADR 0009, 0020, 0022, 0024, 0025, 0026): a private serde mirror of the file, checked
//! and built into the `Plan` and forces of a run.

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
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use apsis_core::state::CartesianState;
use apsis_core::time::{TimeError, parse_utc};
use apsis_sim::run::{Detector, Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::ops::Range;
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
    SolarRadiation,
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
    initial_state: InitialState,
    #[serde(default)]
    maneuvers: Vec<Maneuver>,
    #[serde(default)]
    burns: Vec<Burn>,
    drag_coefficient: Option<f64>,
    drag_area_m2: Option<f64>,
    radiation_coefficient: Option<f64>,
    radiation_area_m2: Option<f64>,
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

/// The maneuvers and burns of spacecraft `n` as events, each inside the run `[start, end]`.
fn events(s: &Spacecraft, n: usize, run: (Epoch, Epoch)) -> Res<Vec<Event>> {
    let id = SpacecraftId(u32::try_from(n).map_err(|_| RunError::InvalidPlan)?);
    let inside = |from: Epoch, to: Epoch| run.0 <= from && to <= run.1;
    let mut events = vec![];
    for (i, m) in s.maneuvers.iter().enumerate() {
        let key = format!("spacecraft[{n}].maneuvers[{i}]");
        let epoch = utc(format!("{key}.epoch_utc"), &m.epoch_utc)?;
        check(m.delta_v_m_s.norm().is_finite(), format!("{key}.delta_v_m_s"), "must be finite")?;
        check(inside(epoch, epoch), format!("{key}.epoch_utc"), "is outside the run")?;
        let maneuver = ImpulsiveManeuver { epoch, delta_v: m.delta_v_m_s, axes: m.axes };
        events.push(Event::Maneuver(id, maneuver));
    }
    let mut burns: Vec<(Epoch, Epoch)> = vec![];
    for (i, b) in s.burns.iter().enumerate() {
        let key = format!("spacecraft[{n}].burns[{i}]");
        let start = utc(format!("{key}.start_utc"), &b.start_utc)?;
        check(positive(b.duration_s), format!("{key}.duration_s"), "must be finite and positive")?;
        check(positive(b.isp_s), format!("{key}.isp_s"), "must be finite and positive")?;
        check(positive(b.thrust_n.norm()), format!("{key}.thrust_n"), "must be finite, nonzero")?;
        let duration = Duration::from_seconds(b.duration_s);
        let stop = start + duration;
        check(inside(start, stop), &key, "is outside the run")?;
        check(
            burns.iter().all(|&(a, z)| z <= start || stop <= a),
            &key,
            "overlaps an earlier burn",
        )?;
        burns.push((start, stop));
        let thrust = Thrust { force: b.thrust_n, isp: b.isp_s, axes: b.axes };
        events.push(Event::Burn(id, FiniteBurn { start, duration, thrust }));
    }
    Ok(events)
}

fn load_ephemeris(e: &EphemerisSpec) -> Res<Arc<Ephemeris>> {
    let kernels = e.kernels.iter().map(|k| dataset::locate(k)).collect::<Result<Vec<_>, _>>()?;
    let kernels: Vec<_> = kernels.iter().map(PathBuf::as_path).collect();
    let load = Ephemeris::load(&kernels, &dataset::locate(&e.gm)?, &dataset::locate(&e.pck)?);
    Ok(Arc::new(load?))
}

/// Spacecraft `n`, checked against the `taken` names before it, as its config, start state and events.
fn spacecraft(
    s: Spacecraft,
    n: usize,
    taken: &[SpacecraftConfig],
    (drags, radiations): (&[DragArea], &[RadiationArea]),
    (mu, frame, (start, end)): (Option<f64>, FrameId, (Epoch, Epoch)),
    integrator: Integrator,
) -> Res<(SpacecraftConfig, SpacecraftState, Vec<Event>)> {
    let key = format!("spacecraft[{n}]");
    let new = taken.iter().all(|c| c.name != s.name) && s.name != "events";
    let name = "must be unique, of [A-Za-z0-9_-], not `events`";
    check(new && valid_name(&s.name), format!("{key}.name"), name)?;
    let mass = "must be finite and positive";
    check(positive(s.dry_mass_kg), format!("{key}.dry_mass_kg"), mass)?;
    let propellant_mass = s.propellant_mass_kg;
    let usable = propellant_mass.is_finite() && propellant_mass >= 0.0;
    check(usable, format!("{key}.propellant_mass_kg"), "must be finite, >= 0")?;
    let events = events(&s, n, (start, end))?;
    let orbit = initial(s.initial_state, mu, start, frame, &key)?;
    let (drag, radiation) = (drags.get(n).copied(), radiations.get(n).copied());
    let config =
        SpacecraftConfig { name: s.name, dry_mass: s.dry_mass_kg, drag, radiation, integrator };
    Ok((config, SpacecraftState { orbit, propellant_mass }, events))
}

type Field = (ForceTerm, Arc<Harmonics>, Arc<Ephemeris>);

/// The file's one `gravity_field` force, checked against ADR 0025: its term, and the field read once for all spacecraft.
fn harmonics(
    f: &File,
    ephemeris: Option<&Arc<Ephemeris>>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
) -> Res<Option<Field>> {
    let mut fields = (f.forces.iter().enumerate()).filter_map(|(i, x)| match *x {
        Force::GravityField { degree, order } => Some((i, degree, order.unwrap_or(degree))),
        _ => None,
    });
    let Some((i, degree, order)) = fields.next() else { return Ok(None) };
    if let Some((j, ..)) = fields.next() {
        return Err(invalid(format!("forces[{j}]"), "repeats the gravity field"));
    }
    let key = format!("forces[{i}]");
    let e = ephemeris.ok_or_else(|| invalid(&key, "needs an ephemeris"))?;
    check(f.forces.contains(&Force::PointMass), &key, "needs point_mass in the list")?;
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

/// Each spacecraft's area keys against the file's one force (ADR 0027, 0028); `on_force` checks its needs.
fn areas<T>(
    f: &File,
    (repeats, needs): (&'static str, &'static str),
    is: fn(&Force) -> bool,
    keys: fn(&Spacecraft) -> Keys,
    make: fn(f64, f64) -> T,
    on_force: impl FnOnce(usize) -> Res<()>,
) -> Res<Vec<T>> {
    let mut forces = f.forces.iter().enumerate().filter(|(_, x)| is(x));
    let first = forces.next().map(|(i, _)| i);
    if let Some((j, _)) = forces.next() {
        return Err(invalid(format!("forces[{j}]"), repeats));
    }
    let given = |n, s: &Spacecraft| keys(s).map(|(k, v)| (format!("spacecraft[{n}].{k}"), v));
    let Some(i) = first else {
        for (n, s) in f.spacecraft.iter().enumerate() {
            if let Some((key, _)) = given(n, s).into_iter().find(|k| k.1.is_some()) {
                return Err(invalid(key, needs));
            }
        }
        return Ok(vec![]);
    };
    on_force(i)?;
    (f.spacecraft.iter().enumerate())
        .map(|(n, s)| {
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
    f: &File,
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
            format!("forces[{i}]"),
            "needs Earth, with ITRF93 over the run",
        )
    };
    let make = |coefficient, area| DragArea { coefficient, area };
    let words = ("repeats the drag", "needs a drag force");
    areas(f, words, |x| matches!(x, Force::Drag { .. }), keys, make, on_force)
}

fn radiation_areas(
    f: &File,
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
        let key = format!("forces[{i}]");
        let e = ephemeris.ok_or_else(|| invalid(&key, "needs an ephemeris"))?;
        // The Sun is NAIF 10.
        let radii = e.radius(10).is_ok() && (frame.centre == 10 || e.radius(frame.centre).is_ok());
        check(radii, &key, "needs the radii of the Sun and the centre")?;
        let lit = [start, end].iter().all(|&at| e.state(10, frame, at).is_ok());
        check(lit, key, "needs the Sun from the centre over the run")
    };
    let make = |coefficient, area| RadiationArea { coefficient, area };
    let words = ("repeats solar_radiation", "needs a solar_radiation force");
    areas(f, words, |x| *x == Force::SolarRadiation, keys, make, on_force)
}

type Models = (Vec<Vec<Box<dyn ForceModel>>>, Vec<ForceTerm>);

/// The file's forces for every spacecraft, and each force's description from the same values.
fn build(
    f: &File,
    ephemeris: Option<&Arc<Ephemeris>>,
    mu: Option<f64>,
    frame: FrameId,
    (start, end): (Epoch, Epoch),
    (drags, radiations): (&[DragArea], &[RadiationArea]),
) -> Res<Models> {
    let field = harmonics(f, ephemeris, frame, (start, end))?;
    let model = |n: usize, i, force| -> Res<(Box<dyn ForceModel>, ForceTerm)> {
        let key = format!("forces[{i}]");
        Ok(match (force, &ephemeris, &field) {
            (Force::Drag { model }, Some(e), _) => {
                let AtmosphereModel::Exponential = model;
                let atmosphere: Arc<dyn Atmosphere> = Arc::new(Exponential);
                (
                    Box::new(Drag::new(atmosphere, Arc::clone(e), drags[n])),
                    ForceTerm::Drag { model },
                )
            }
            (Force::SolarRadiation, Some(e), _) => {
                let srp = SolarRadiation::new(Arc::clone(e), radiations[n])?;
                (Box::new(srp), ForceTerm::SolarRadiation)
            }
            (Force::PointMass, ..) => {
                let mu = mu.ok_or_else(|| invalid(key, "the central body has no GM"))?;
                (Box::new(PointMass { mu }), ForceTerm::PointMass { mu })
            }
            (Force::ThirdBody(body), Some(e), _) => {
                let covered = [start, end].iter().all(|&at| e.state(body, frame, at).is_ok());
                check(covered, key, "is not covered by the ephemeris")?;
                (
                    Box::new(ThirdBody::new(Arc::clone(e), body)?),
                    ForceTerm::ThirdBody { body, gm: e.gm(body)? },
                )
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
    let built = (0..f.spacecraft.len())
        .map(|n| f.forces.iter().enumerate().map(|(i, &force)| model(n, i, force)).collect())
        .collect::<Res<Vec<Vec<_>>>>()?;
    let terms = built[0].iter().map(|m| m.1).collect();
    let forces: Vec<Vec<_>> =
        built.into_iter().map(|v| v.into_iter().map(|m| m.0).collect()).collect();
    Ok((forces, terms))
}

type Detectors = (Vec<Vec<Detector>>, Vec<DetectorTerm>);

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
    for ((i, d), id) in f.detectors.iter().enumerate().zip(0..) {
        let (what, name) = match d {
            DetectorSpec::Eclipse(d) => ("eclipse", &d.name),
            DetectorSpec::Access(a) => ("access", &a.station),
        };
        let key = |k| format!("detectors[{i}].{what}.{k}");
        let e = ephemeris.ok_or_else(|| invalid(key("ephemeris"), "needs an ephemeris"))?;
        let unique = terms.iter().all(|t| t.name != *name);
        let kind = match d {
            DetectorSpec::Eclipse(d) => {
                check(unique && valid_name(name), key("name"), "must be unique, of [A-Za-z0-9_-]")?;
                let from_body = FrameId { centre: d.body, orientation: frame.orientation };
                let covered =
                    |at| e.state(d.body, frame, at).is_ok() && e.state(10, from_body, at).is_ok();
                let usable = d.body != 10 && Eclipse::new(Arc::clone(e), d.body, d.shadow).is_ok();
                let why = "must have radii, not be the Sun, and be covered by the ephemeris";
                check(usable && covered(start) && covered(end), key("body"), why)?;
                DetectorKind::Eclipse { body: d.body, shadow: d.shadow }
            }
            DetectorSpec::Access(_) => {
                let found = stations.iter().find(|(n, _)| *n == name).filter(|_| unique);
                let station = found.ok_or_else(|| invalid(key("station"), "unknown or taken"))?;
                let covered = |at| e.rotation(3000, at).is_ok() && e.state(399, frame, at).is_ok();
                let why = "must cover the Earth's orientation and position";
                check(covered(start) && covered(end), key("ephemeris"), why)?;
                DetectorKind::Access(station.1.clone())
            }
        };
        for list in &mut lists {
            let function: Box<dyn EventFunction> = match kind.clone() {
                DetectorKind::Eclipse { body, shadow } => {
                    Box::new(Eclipse::new(Arc::clone(e), body, shadow)?)
                }
                DetectorKind::Access(station) => Box::new(Access::new(Arc::clone(e), station)),
            };
            list.push(Detector { id, function });
        }
        terms.push(DetectorTerm { name: name.clone(), kind });
    }
    Ok((lists, terms))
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

fn datasets(f: &File) -> Vec<String> {
    let manifest = dataset::manifest();
    let field =
        (f.forces.iter().any(|x| matches!(x, Force::GravityField { .. }))).then_some("egm2008");
    (f.ephemeris.iter())
        .flat_map(|e| e.kernels.iter().chain([&e.gm, &e.pck]))
        .map(String::as_str)
        .chain(field)
        .map(|name| manifest[name].sha256.clone())
        .collect()
}

/// Parses and validates scenario text, and builds its plan and forces.
pub fn parse(text: &str, format: Format) -> Result<Scenario, ScenarioError> {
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
    let is_field = |x| matches!(x, Force::GravityField { .. });
    let own_check = |x| is_field(x) || matches!(x, Force::Drag { .. } | Force::SolarRadiation);
    let repeated =
        f.forces.iter().enumerate().any(|(i, x)| !own_check(*x) && f.forces[..i].contains(x));
    check(!repeated, "forces", "must not repeat a force")?;
    let frame = FrameId { centre: f.central_body.naif_id, orientation: f.frame_orientation };
    for (i, force) in f.forces.iter().enumerate() {
        check(*force != Force::ThirdBody(frame.centre), format!("forces[{i}]"), "is the centre")?;
    }
    let (given, key) = (f.central_body.mu_m3_s2, "central_body.mu_m3_s2");
    check(given.is_none_or(positive), key, "must be finite and positive")?;
    check(f.ephemeris.is_none() || given.is_none(), key, "is set by the ephemeris GM")?;
    let ephemeris = f.ephemeris.as_ref().map(load_ephemeris).transpose()?;
    let mu = ephemeris.as_ref().map_or(given, |e| e.gm(frame.centre).ok());
    let end = start + Duration::from_seconds(duration_s);
    let drags = drag_areas(&f, ephemeris.as_ref(), frame, (start, end))?;
    let radiations = radiation_areas(&f, ephemeris.as_ref(), frame, (start, end))?;
    let (forces, terms) =
        build(&f, ephemeris.as_ref(), mu, frame, (start, end), (&drags, &radiations))?;
    let (detectors, detector_terms) = detectors(&f, ephemeris.as_ref(), frame, (start, end))?;
    let datasets = datasets(&f);
    let (integrator, bad) = f.integrator.parts();
    let (mut config, mut states, mut schedule) = (vec![], vec![], vec![]);
    for (n, s) in f.spacecraft.into_iter().enumerate() {
        let (c, state, events) = spacecraft(
            s,
            n,
            &config,
            (&drags, &radiations),
            (mu, frame, (start, end)),
            integrator,
        )?;
        config.push(c);
        states.push(state);
        schedule.extend(events);
    }
    let valid = Propagator::new(&states[0].orbit, 1.0, None, &forces[0], &integrator, duration_s);
    check(valid.is_ok(), format!("integrator.{bad}"), "invalid integrator configuration")?;
    let world = World::new(config.into(), WorldState { spacecraft: states });
    let plan = Plan {
        world: world.map_err(|_| RunError::InvalidPlan)?,
        end,
        output: Duration::from_seconds(step_s),
        schedule: Schedule::new(schedule),
    };
    Run::new(plan.clone(), &forces, &detectors)?;
    let physics = Physics { forces: terms, datasets, detectors: detector_terms };
    Ok(Scenario { plan, forces, mu, physics, detectors })
}

/// Reads, parses and validates a scenario file: `.toml` or `.json`.
pub fn load(path: &Path) -> Result<Scenario, ScenarioError> {
    let format = match path.extension().and_then(|e| e.to_str()) {
        Some("toml") => Format::Toml,
        Some("json") => Format::Json,
        _ => return Err(ScenarioError::Extension(path.to_owned())),
    };
    let io = |source| ScenarioError::Io { path: path.to_owned(), source };
    parse(&fs::read_to_string(path).map_err(io)?, format)
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
