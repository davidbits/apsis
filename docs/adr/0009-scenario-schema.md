# 0009. Scenario schema

Status: accepted; schema version and contents amended by 0020
Date: 2026-12-08

## Decision
`apsis_io::scenario` reads a TOML 1.1 file into a private serde mirror (`deny_unknown_fields` everywhere; enums
externally tagged, so an unknown key or variant is reported at its line), then checks and converts it into
`Scenario`, of `apsis-core` types; `apsis run` and `apsis validate` both call `load`. Units: SI, unit in the key,
`_deg` to rad on entry, `atol` in m and m/s. Epochs: UTC text for `time::parse_utc`; durations: ET (TDB) seconds.
Versions: a lenient first parse reads `schema` alone, so its error wins; only `SCHEMA` is read, any other or none
is an error. A change bumps it and migrates `scenarios/` and fixtures in one commit; old readers need a new ADR.

```toml
schema = 1                           # scenarios/leo-24h.toml, the vertical slice
epoch_utc = "2025-06-01T12:00:00Z"
duration_s = 86400.0                 # ET (TDB) seconds, as are all durations
output_step_s = 60.0
frame_orientation = 1                # NAIF id, J2000; the frame centre is the central body
forces = ["point_mass"]              # summed in this order; optional datasets = [<manifest names>]
central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }
integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }  # or dopri5, rk4 { step_s }
initial_state.keplerian = { semi_major_axis_m = 6878000.0, eccentricity = 0.01, inclination_deg = 51.6,
  raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }  # or cartesian: position_m, velocity_m_s
maneuvers = [{ epoch_utc = "2025-06-01T18:00:00Z", axes = "rtn", delta_v_m_s = [0.0, 10.0, 0.0] }]
```

```rust
pub const SCHEMA: u32 = 1;
#[derive(Clone, Debug, PartialEq)] // initial: ET, FrameId { central_body.naif_id, frame_orientation }
pub struct Scenario { pub initial: CartesianState, pub mu: f64 /* m^3/s^2 */, pub forces: Vec<Force>,
    pub integrator: Integrator, pub duration: hifitime::Duration, pub output_step: hifitime::Duration,
    pub maneuvers: Vec<ImpulsiveManeuver>, // file order; ADR 0011 schedules them
    pub datasets: BTreeMap<String, PathBuf> } // sorted by name; paths verified by dataset::locate
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)] pub enum Force { PointMass } // snake_case, deny unknown
impl Scenario { pub fn force_models(&self) -> Vec<Box<dyn ForceModel>>; } // PointMass { mu }, in order
pub fn load(path: &Path) -> Result<Scenario, ScenarioError>; pub fn parse(text: &str) -> Result<Scenario, ScenarioError>;
#[derive(Debug, thiserror::Error)] // Toml: syntax, unknown, missing or mistyped key, with line and column
pub enum ScenarioError { Io { path: PathBuf, source: io::Error }, Toml(#[from] toml::de::Error),
    Version { found: u32 }, Time { key: String, source: TimeError }, // key: "maneuvers[0].epoch_utc"
    Invalid { key: String, reason: &'static str }, Dataset(#[from] DatasetError) }
```

`load`, so `apsis validate`, rejects without propagating: bad TOML, then `schema` other than 1; unknown, missing or
mistyped keys or variants, two initial states or integrators; epochs `parse_utc` refuses; `duration_s`, `mu_m3_s2`
not finite and positive; `output_step_s` outside (0, `duration_s`]; `frame_orientation` other than 1 (point mass
needs an inertial frame); a non-finite state, r = 0; Keplerian e < 0, e = 1, a of the wrong sign for e, inclination
outside 0 to 180 deg, 1 + e cos(nu) <= 0; an integrator `Propagator::new` refuses; a repeated force; a non-finite
delta-v; a burn outside [start, start + duration]; a dataset `dataset::locate` refuses.

## Why
Rule 2: one hand-readable file describes a run. Prototype, `/home/davidyoung/claude-scratch/apsis-T-0021/`: the
example gives r = 6 809 220 m, |v| = 7689.195 m/s; DOP853 ends at 2025-06-02T12:00:00.000024Z, the burn at t =
21 599.999994 s (TDB against UTC). Unknown key: `TOML parse error at line 5, column 1`, ``unknown field
`step_out_s`, expected one of `schema`, ...``; `schema = 2`: `schema 2 is not supported: this build reads schema 1`.

## Rejected
- Core types in the file: rad and hifitime's epoch encoding, unknown keys pass, checkpoint serde becomes the format.
- Internally tagged enums (`method = "dop853"`): serde buffers the table; errors point at its header. Burn offsets
  and named frames: the scheduler works in epochs, and `FrameId` already names the frame.
