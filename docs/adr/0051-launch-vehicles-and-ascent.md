# 0051. Launch vehicles and ascent

Status: accepted
Date: 2026-12-17

## Decision
**Parts are spacecraft, declared up front**: each stage, fairing and payload is a `[[spacecraft]]` with its id, masses,
profile, areas and detectors from the start, so forks and snapshots agree on ids (ADR 0013). The stack flies as its
upper stage, the vehicle's lowest id; a part is `Attached(stack)`, dormant, written by the stack's track, and starts
its own track at its `Separate` from the stack's state (a same-epoch maneuver pushes it off). The stack's mass adds its
parts'; `burning` names whose `propellant` drains. **Thrust**: tau F_vac less p A_e along guidance, mass flow tau F_vac
/ (Isp_vac G0) free of p, so ADR 0016 holds: tau is linear between throttle knots, each a `Fire`, and `mass_at` exact.
A limit on tau F_vac / m makes mass exponential, still closed form; on the true acceleration mass joins y; neither is
built. **Air**: `atmosphere.rs` has density only; `Ascent` reads US76 density, pressure and temperature from
`standard-atmosphere` at the WGS 84 height, none above 86 km; Cd, Cl row-major over Mach and alpha (thrust axis from
v_rel = v - w x r), bilinear, clamped; drag along -v_rel, lift towards the axis. **Pad**: at rest, v = w x r (ADR
0023); liftoff is the run start, refused unless thrust exceeds weight. Each part's falling `IMPACT` root lands as an
event (ADR 0011): `Impacted`, the track stops. **Guidance**, open loop as the reference: `Pitch` against time, at an
azimuth from local north (90 deg: vertical), then `GravityTurn` (along v_rel), by `Steer`; no closed-loop case has
published data. **Events**: `Event::Ascent` at epochs `Engine::firings` resolves at load from liftoff or a cutoff; no
altitude or q triggers; ties keep sequence order; commands end segments, pitch knots do not. The rhs is pure in
(`Segment`, t, y): restore is bit-identical; no vehicle, no change. Branches refuse vehicle parts. **Output** formats
unchanged: parts ride with the stack, rows end at impact, `impact` is an event. Snapshot `VERSION` + 1, `SCHEMA` 2.
```rust
pub struct Firing { pub thrust: f64, pub slope: f64, pub isp: f64, pub exit_area: f64 } // Copy; vacuum N, N/s; s; m^2
impl Firing { pub fn consumed(&self, t: f64) -> f64; } // kg over [0, t] s: (thrust t + slope t^2 / 2) / (isp G0)
pub struct Engine { pub thrust: f64, pub isp: f64, pub exit_area: f64, pub throttle: Vec<(f64, f64)> } // (s, 0..1]
impl Engine { // pieces, s after ignition, to `cutoff` s or depletion of `propellant` kg; last (end, None)
    pub fn firings(&self, propellant: f64, cutoff: f64) -> Vec<(f64, Option<Firing>)>; }
pub struct Aero { pub area: f64, pub mach: Vec<f64>, pub alpha: Vec<f64>, pub drag: Vec<f64>, pub lift: Vec<f64> }
pub enum Steering { Pitch(Vec<(f64, f64)>), GravityTurn } // Pitch: (s after liftoff, rad above the horizontal)
pub struct Vehicle { pub liftoff: Epoch, pub azimuth: f64, pub steering: Vec<Steering>, pub aero: Vec<Aero> }
pub struct Flight { pub firing: Option<Firing>, pub steering: u32, pub aero: u32 } // Copy; aero: separations so far
pub struct Ascent { ephemeris: Arc<Ephemeris>, vehicle: Vehicle } // ForceModel on s.flight, nothing when None
impl Ascent { pub fn new(ephemeris: Arc<Ephemeris>, vehicle: Vehicle) -> Self; } // above: ascent.rs, serde, rad
pub struct Impact { ephemeris: Arc<Ephemeris> } impl Impact { pub fn new(ephemeris: Arc<Ephemeris>) -> Self; }
pub struct Segment { /* ADR 0035 */ pub flight: Option<Flight> } // mass_at subtracts firing.consumed(t)
pub enum Command { Fire(SpacecraftId, Firing), Shutdown, Separate(SpacecraftId), Steer(u32) } // apsis_sim, Copy
pub enum Event { Maneuver(..), Burn(..), Ascent(SpacecraftId, Epoch, Command) } // the stack's id
pub enum Status { Free, Attached(SpacecraftId), Impacted } // Copy; SpacecraftState gains `pub status: Status`
pub struct SpacecraftConfig { /* ADR 0031 */ pub vehicle: Option<Vehicle> } // the stack's; Ascent::new copies it
pub struct SpacecraftCheckpoint { /* as today */ pub burning: Option<SpacecraftId> } // None: its own propellant
pub const IMPACT: u32 = u32::MAX; // run.rs, a detector id; Impact: EventFunction, WGS 84 height, m
```
```toml
[[spacecraft]]                 # SpacecraftId(0), the stack: stage 2, 15 t dry, 80 t propellant as today
name = "upper"                 # its profile's forces end with "ascent"
initial_state.pad = { latitude_deg = 0.0, longitude_deg = 0.0, height_m = 0.0 }  # WGS 84; needs earth_bpc
engine = { thrust_n = 5.0e6, isp_s = 390.0, exit_area_m2 = 0.0 }  # vacuum; throttle = [[t_s, fraction], ...]
vehicle.azimuth_deg = 90.0     # aero: the stack, then one per separation (4 here, 2 shown); lift optional, zero
vehicle.steering = [{ pitch_deg = [[0.0, 90.0], [8.0, 90.0], [40.0, 45.0]] }, "gravity_turn"]  # [t_s, deg]
vehicle.aero = [{ reference_area_m2 = 7.0, mach = [0.0, 1.2, 3.0], alpha_deg = [0.0], drag = [0.21, 0.45, 0.25] },
  { reference_area_m2 = 7.0, mach = [0.0], alpha_deg = [0.0, 10.0], drag = [0.21, 0.48], lift = [0.0, 1.6] }]
vehicle.sequence = [{ t_s = 0.0, fire = "first" }, { t_s = 40.0, steer = 1 }, { t_s = 150.0, separate = "fairing" },
  { after_cutoff = "first", t_s = 96.79, separate = "first" }, { after_cutoff = "first", t_s = 96.79, fire = "upper" },
  { after_cutoff = "upper", t_s = 30.0, separate = "payload" }]  # liftoff first; ties in this order
[[spacecraft]]                 # SpacecraftId(1), 35 t dry, 180 t propellant; fairing and payload alike, no engine
name = "first"
attached_to = "upper"          # instead of initial_state
engine = { thrust_n = 1.7e7, isp_s = 360.0, exit_area_m2 = 0.5, throttle = [[0.0, 1.0], [30.0, 0.7]] }
```
Refused: `pad` without Earth's `earth_bpc`; `attached_to` naming no earlier free spacecraft or beside `initial_state`;
a part's maneuver or burn before its `separate`; `ascent` and `vehicle` apart; `drag` with `ascent`; engine values not
finite and positive (exit area may be 0); knots, breakpoints and times not rising from 0; fractions outside (0, 1],
alpha [0, 180]; tables not mach x alpha; aero not separations + 1; first a gravity turn or no `fire` at 0;
`after_cutoff` before its `fire`; two engines at once; `fire` off the stack or engineless; `separate` of the stack,
twice or firing; `steer` out of range.

**Tasks** (Rust lines): (1) tests `apsis-core/tests/ascent.rs`, `tests/data/us76.csv` (NOAA), 150; (2) `ascent.rs` data
types, US76, `lib.rs`, `Cargo.toml`s, 200; (3) `Segment::flight`, its literals, 150; (4) `Ascent`, `Impact`,
`tests/ascent_force.rs`, 220; (5) `Command`, `Status`, `vehicle`, `burning`, call sites, `snapshot.rs`, 180; (6) tests
`apsis-sim/tests/ascent.rs`, 200; (7) `run.rs`, 200; (8) tests `apsis-io/tests/ascent.rs`, 200; (9) `scenario.rs`, 250;
(10) `tests/nesc_case17.rs`, data, 120; (11) CLI `lib.rs`, shipped scenario, 100.

## Why
Reference: NESC check case 17, NASA/TM-2015-218675 and data (nescacademy.nasa.gov/flightsim/2015), US Government work,
"Unclassified - Unlimited", "no attribution of any other data appears necessary". Models: 17 MN, 360 s; 5 MN, 390 s;
35 + 180 t, 15 + 80 t, 4 t payload; S 7 m^2, CD and CL of alpha; WGS 84, J2, US76 to 86 km; east at 55.22 deg from
(0, 0, 0); coast 96.79 s. Runs to 200 s: SIM 4 (exact events), 5 (21.6 ft off at 200 s), 6. Unguided 6-DOF: the test
replays SIM 4's pitch at 10 Hz (alpha 8 deg in vacuum). Prototype (`<scratch>/proto/ascent.py`, RK4 0.01 s) against
SIM 4: 0.73 m at 134 s, 4.0 m and 0.23 m/s at 195 s, 2.0 m at 200 s; Cd 0.21 without lift: 375 m; a gravity turn from
the pad hits ground in 10 s. **Bound**: 25 m, 0.5 m/s at 37.38, 134.17, 195.36, 200 s; ITRF93, EGM2008, DE440 GM: under
1 cm (estimated). `standard-atmosphere` 0.1.0 matches `fusionspace-hpr-atmos` to 1e-7, SIM 4's air to 3.7e-4.

## Rejected
- Parts appended at separation: forks and restores must make equal ids. A `LaunchVehicleId`: a free stage needs a
  spacecraft's track, forces, detectors, rows. Cd(Mach) at zero alpha: 375 m off. Sea-level and vacuum pairs: A_e =
  (F_vac - F_sl) / p0. Altitude or q triggers: state events. Hold-down: the run would need the pad's rotation.
- `fusionspace-hpr-atmos` 0.1.0: 4809 lines, `glam`, `geographiclib-rs`. `icao-isa` 2.0.0: to 20 km. Own code: the
  crate (MIT OR Apache-2.0) has no dependencies. `international_standard_atmosphere`: Unlicense. Saturn V: no models.
