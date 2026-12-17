# 0050. Spacecraft subsystems, modes, commands and failures

Status: accepted
Date: 2026-12-17

## Decision
A spacecraft may declare `subsystems` (per spacecraft and part, not by profile): array, battery, storage with downlink,
thermal node, each optional, and modes; none runs today's bits for a `None` test per step. At t: s the apparent Sun from
the craft (ADR 0018), S = L / (4 pi |s|^2), nu = 1 - `shadow_fraction`, x = 1 while downlinking (`Access` >= 0, mode and
transmitter on). **Models**, W: array P_a = f eta A S nu max(0, n . s / |s|), n by mode at the Sun (cos 1) or a unit RTN
normal (ADR 0049 attitude: `array.normal_body` turned by q); battery E' = eta_c P_n, or P_n / eta_d if P_n < 0, P_n =
P_a - P_mode - x P_tx; storage D' = r_mode - x r_tx bit/s; thermal m c T' = alpha A_s S nu + P_mode + x P_tx - eps sigma
A_r T^4. 0 <= E <= k C, 0 <= D <= C_D, rates clamped at bounds (surplus shunted, deficit unserved, data lost); f, k:
failure fractions' products. **Advance**: z = (mode, E, D, T) is not in the orbit's state; after each accepted step the
track integrates z on its dense output by RK4 in equal substeps of at most 60 s between cuts at commands, failures and
the step's shadow and `Access` roots (`locate`). A level (bounds, rules) leaving non-zero for zero or the other sign is
bisected to adjacent f64 on z_k + RK4(t - t_k), as samples read z; the first restarts the substeps, a bound setting z,
then integrating min(r, 0) or max(r, 0). E, D: Simpson, 1e-4 J a LEO substep, roots 1e-6 s. **Restore**: checkpoints
hold z at `step_start`; resume retakes the step bit for bit; `Change`s are delivered as state events (ADR 0021), before
an epoch's scheduled events and sample. **Feedback**, thrust only: a no-thrust mode or `Failure::Thruster` skips
maneuvers and burn starts, the failure ends an active burn; only these end segments; an automatic change ends no burn.
**Modes**: a `Command` sets one; a rule fires on its crossing unless its mode is current (none: reported); above levels
with a mode exceed every below one of their quantity (else refused): changes travel the gap; two automatic changes in
one ns are `RunError::ModeLoop`. **Failures** are permanent, re-derived on restore. `Branch` keeps the environment;
`schedule`, `cancel` take both kinds; `configure` refuses subsystems added or dropped; campaign draws wait for ADR 0039.
```rust
// apsis_core::subsystem: serde, Clone, Debug, PartialEq, Copy where it can; Station, Geodetic gain Deserialize
pub struct Array { pub area: f64, pub efficiency: f64 } pub enum Quantity { Energy, Data, Temperature } // SI as above
pub struct Battery { pub capacity: f64, pub charge: f64, pub discharge: f64 } // J; efficiencies in (0, 1]
pub struct Storage { pub capacity: f64, pub rate: f64, pub power: f64, pub stations: Vec<Station> } // bit, bit/s, W
pub struct Thermal { pub capacity: f64, pub absorptance: f64, pub emissivity: f64, pub sun_area: f64, pub area: f64 }
pub struct Mode { pub name: String, pub load: f64, pub data: f64, pub pointing: Option<Vector3<f64>>, pub thrust: bool,
    pub transmit: bool } pub enum Failure { Array(f64), Battery(f64), Transmitter, Thruster } // f in [0, 1)
pub struct Rule { pub name: String, pub quantity: Quantity, pub level: f64, pub rising: bool, pub mode: Option<u16> }
pub struct Subsystems { pub array: Option<Array>, pub battery: Option<Battery>, pub storage: Option<Storage>,
    pub thermal: Option<Thermal>, pub modes: Vec<Mode>, pub rules: Vec<Rule> } // modes[0] first; pointing None: Sun
pub struct SubsystemState { pub mode: u16, pub energy: Option<f64>, pub data: Option<f64>, // Some: part declared
    pub temperature: Option<f64> } impl Battery { pub fn rate(&self, net: f64) -> f64; } // E' from P_n
impl Array { pub fn power(&self, normal: &Vector3<f64>, sun: &Vector3<f64>, lit: f64) -> f64; } // P_a; lit nu
impl Thermal { pub fn rate(&self, sun: &Vector3<f64>, lit: f64, heat: f64, temperature: f64) -> f64; } // T'
impl Sunlight { pub fn new(ephemeris: Arc<Ephemeris>, centre: i32) -> Result<Self, EphemerisError>; // fields private
    pub fn at(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> Option<(Vector3<f64>, f64)>; // s, m; nu
    pub fn edges(&self) -> &[Eclipse]; } pub struct Environment { pub sunlight: Sunlight, pub stations: Vec<Access> }
// apsis_sim: subsystems: Option<Subsystems> on SpacecraftConfig, Option<SubsystemState> on SpacecraftState, -Checkpoint
pub enum Event { /* Maneuver, Burn, */ Command(SpacecraftId, Epoch, u16), Failure(SpacecraftId, Epoch, Failure) }
pub enum Crossing { Full(Quantity), Empty(Quantity), Rule(u16) } pub enum RunError { /* .. */ ModeLoop(SpacecraftId) }
pub struct Change { pub spacecraft: SpacecraftId, pub epoch: Epoch, pub crossing: Crossing, pub mode: u16 } // after
impl<'a> Run<'a> { pub fn with_subsystems(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>], detectors: &'a
    [Vec<Detector>], pairs: &'a [PairDetector], environment: &'a [Environment], at: Option<RunCheckpoint>)
    -> Result<Self, RunError>; pub fn changes(&self) -> &[Change]; } // new, resume refuse subsystems: InvalidPlan
```
```toml
[[spacecraft]]  # as today; refused: a spacecraft named `changes`; commands and failures outside the run
commands = [{ epoch_utc = "2025-03-20T03:00:00Z", mode = "safe" }]  # refused: no subsystems, unknown mode or part
failures = [{ epoch_utc = "2025-03-20T05:00:00Z", array_fraction = 0.5 }]  # battery_fraction; off = "transmitter"
[spacecraft.subsystems]  # needs `ephemeris`; energy_wh, data_bit in [0, capacity]; stations refused as `access` does
array = { area_m2 = 1.0, efficiency = 0.3 }  # > 0: areas, capacities, temperature; (0, 1]: eta, alpha, eps; >= 0: rest
battery = { capacity_wh = 150.0, energy_wh = 150.0, charge_efficiency = 0.95, discharge_efficiency = 0.95 }
storage = { capacity_bit = 8e9, data_bit = 0.0, rate_bit_s = 1e7, power_w = 30.0, stations = ["turin"] }
thermal = { capacity_j_k = 1e4, absorptance = 0.3, emissivity = 0.8, sun_area_m2 = 1, area_m2 = 1, temperature_k = 290 }
modes = [{ name = "nominal", load_w = 150.0, data_bit_s = 2e5, pointing_rtn = [-1.0, 0.0, 0.0] },  # absent: at the Sun
  { name = "safe", load_w = 60.0, thrust = false, transmit = false }]  # defaults 0, true, true; non-empty; rtn not 0
rules = [{ name = "low", below = { energy_wh = 45.0 }, mode = "safe" },  # one of below, above; no mode: reported only
  { name = "charged", above = { energy_wh = 120.0 }, mode = "nominal" }]  # refused: no gap; normal_body (ADR 0049)
```
**Output**: `<stem>.<name>.subsystems.csv` (`# modes nominal safe`; `et_ns,mode,energy_j,data_bit,temperature_k`),
`<stem>.changes.csv` (`et_ns,spacecraft,crossing,mode`), rewritten as events (ADR 0024); snapshot `VERSION` plus 1.
**Tests**, closed forms 1 AU from the Sun: `battery_fills_and_empties` (E 1e-6 J, epochs 1e-6 s),
`thermal_cools_and_settles` (unlit (T0^-3 + 3 eps sigma A_r t / m c)^(-1/3) 1e-6 K a day; T_eq 1e-9 K);
`storage_follows_gfposc_passes` (`access_passes.csv`, 20 bit); `eclipse_orbit_matches_basilisk` (`bsk` 2.12.2, ISC;
panel, sink, battery, `eclipse`, `sensorThermal`; Euler 0.1, 0.05 s extrapolated; ADR 0018's LEO, 6000 s; eta 1, flux to
L: E 70 J (light time: 0.080 s an edge at 408 W); T 0.01 K); bit for bit `subsystems_never_move_the_orbit`,
`no_thrust_skips_a_burn`, `thruster_failure_cuts_burn`, `resume_after_every_sample`; `one_level_rules_end_in_mode_loop`;
refusals by path. **Tasks** (Rust lines): T1 `apsis-core/tests/subsystem.rs` 120; T2
`apsis-core/src/{subsystem,lib,access,frame}.rs` 160; T3 `apsis-sim/src/{world,schedule,run,snapshot}.rs`, literals,
`apsis-net/src/wire.rs` 150; T4 `apsis-sim/tests/{subsystems.rs,data/subsystems_bsk.*}` 250; T5
`apsis-sim/src/{subsystem,run,branch,lib}.rs` 220; T6 after T3 `apsis-io/{src/scenario.rs,tests/subsystems.rs}`,
`scenarios/leo-power.toml` 230; T7 `apsis-io/src/trajectory.rs`, `apps/apsis-cli/{src/lib.rs,tests/subsystems.rs}` 200.

## Why
BRIEF 6, 9. No prototype: resume retakes the step, so whatever is a function of the step restores bit for bit.

## Rejected
- Left out: link budgets, albedo, planet infrared, more nodes, A_s incidence, battery voltage and ageing, varying loads.
- z in the orbit's state moves it (ADR 0016); P_a, T^4: no closed form; level rules re-fire; `Run::new`: 113 call sites.
