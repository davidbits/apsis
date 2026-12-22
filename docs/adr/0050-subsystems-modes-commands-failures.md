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

## Amendment: the integration
2026-12-21. t: s since the segment epoch; E(t) = that epoch + `Duration::from_seconds(t)`, ns at or below; *acts*: a
craft's `Command`s, `Failure`s, at u = (epoch - segment epoch).to_seconds(); z at t includes the acts with u <= t.
1. **Core** `apsis_sim::subsystem`, pub fields, `Copy`. `struct Sky { sun: Vector3<f64>, lit: f64, rtn: Matrix3<f64> }`
   (m from the craft, nu, columns R T N), `struct Health { array: f64, battery: f64, transmitter: bool, thruster: bool
   }` (f, k, working; `pub fn of(failures: &[Failure]) -> Self`, from 1, true), `struct Sub { t: f64, z: SubsystemState,
   health: Health, contact: bool }`, `struct Bus<'a> { config: &'a Subsystems, id: SpacecraftId, epoch: Epoch }`, `impl
   Bus<'_> { pub fn advance(&self, subs: &mut Vec<Sub>, to: f64, cuts: &[f64], acts: &[Event], sky: impl FnMut(f64) ->
   Res<Sky>, contact: impl FnMut(f64) -> Res<bool>) -> Result<Vec<Change>, RunError>; pub fn at(&self, sub: &Sub, t:
   f64, sky: impl FnMut(f64) -> Res<Sky>) -> Res<SubsystemState>; }`. `advance`: `subs` goes in as one `Sub` at t_a, out
   as each substep's start (z after its cut's acts) and one at `to`; acts with t_a < u <= `to` apply, `cuts` in (t_a,
   `to`) cut, any order; `sky` is read only with an array or thermal node, `contact` (a station's `Access` >= 0) at each
   substep's mid with storage. `at`: `sub.z` if t = `sub.t`, else RK4 to t. Only here: substeps, f64 roots, health, z
   between samples. Run: `sky` from `Sunlight::at` (NaN on `None`), `rtn_to_inertial`.
2. **Rates**, mode m, health h, sky (s, nu, R), P_tx, r_tx = `Storage::power`, `rate`: x = 1 iff storage, contact,
   `m.transmit`, h.transmitter; n = s / |s| (pointing `None`) or R p; P_a = h.array `Array::power(n, s, nu)`; net P_n =
   P_a - m.load - x P_tx, W; E' = `Battery::rate(P_n)`; D' = m.data - x r_tx, bit/s; T' = `Thermal::rate(s, nu, m.load +
   x P_tx, T)`, K/s. A quantity exactly at 0 at a substep's start takes max(r, 0) through it; at kC or C_D, min(r, 0).
3. **Substeps**, in `Track::step` after `locate`. Cuts: t_a, t_b, `locate`'s roots of `sunlight.edges()` (array,
   thermal) and the stations (storage), acts' u in (t_a, t_b], sorted, once each. Between cuts c0 < c1: ceil((c1 - c0) /
   60) equal substeps as `parts`. *RK4 to t* from (t_k, z_k): h = t - t_k, sky at t_k, mid = `f64::midpoint(t_k, t)`, t;
   E, D: z + h / 6.0 * (r_0 + 4.0 * r_mid + r_1) (Simpson); T: classic RK4, k2, k3 at mid. A substep: RK4 to its end,
   levels (4), the acts at its end. Bitwise: z(t_a), the step, the plan fix z. A cut at each kink since T-0333 (last notes).
4. **Levels**, in order: E, kC - E, D, C_D - D (bounds), each rule's q - level (falling) or level - q (rising). A level
   crosses if > 0 at t_k, <= 0 at the end, at `roots(t_k, end, f64::INFINITY, g of RK4 to t)`. At the least, t*: z = RK4
   to t*; each level crossing at t*, in order: a bound sets its quantity to the bound (`Empty`, `Full`); a rule
   (`Rule(i)`) with a mode not current enters it, with none is only reported, with the current, nothing; a `Change` at
   E(t*) each, mode after it. Substeps restart on [t*, next cut]. A rule also crosses at u if > 0 before the acts and <=
   0 after; a bound not (chosen). Two rule mode changes at one E(t) in an `advance` (chosen): `ModeLoop`.
5. **Acts**: `Command(m)`: mode m; `Array(a)`: f *= a; `Battery(b)`: k *= b, E = min(E, kC); `Transmitter`: x = 0;
   `Thruster`: 6. At one epoch (chosen): changes (t* <= u), acts, maneuvers and burns, the sample (`at` on the last
   `Sub` at or before it). Refused at the plan start (chosen). Restore: `Health::of` failures with u <= t_a.
6. **Orbit.** Acts end no segment: `events`, `next_event`: maneuvers and burns only; a `Thruster` failure ends a
   thrusting segment. At a boundary by z(t_b): a maneuver or burn start applies iff `mode.thrust` and h.thruster, else
   is skipped, still ending the segment (as a zero inertial maneuver's); a burn stops iff not h.thruster (chosen).
7. **Restore.** Checkpoint `subsystems`: z at `step_start`, moved with it; a segment starts from z(t_b). Resume
   recomputes `segment_end` (6), health, `subs`; retaken, the step repeats roots, substeps, `Change`s bitwise, those by
   the last delivery dropped. `VERSION` stays 20: no new field (chosen). `Branch` keeps the environment, `start` calls
   `with_subsystems`; `schedule`, `cancel` take acts; `configure`: `Spacecraft` on `subsystems` added or dropped.
8. **`with_subsystems`**; `new`, `resume` are it with `&[]`. `InvalidPlan`: theirs; an environment not one per craft
   (nor empty without subsystems); stations not as many as `Storage::stations`; `Sunlight::at` `None` at start; a mode
   index out of range; an act at the start, on a craft without subsystems or a part it lacks; a rule on an absent part;
   the Decision's level order; |p| off 1 by 1e-12; numbers its file refuses; z out of [0, kC], [0, C_D], T <= 0.
   `changes()`: the last call's, by epoch then id. `Level::Subsystem`: ADR 0054 T8 (120), `pieces` per step on `at`.
9. **Tasks** (Rust lines, tests first). T4 `apsis-sim/tests/bus.rs` 400, core on T5's stub, `Sky` at 1 AU by hand:
   closed forms (t 1e-6 s, E 1e-6 J, T 1e-6 K a day, 1.6e-9 measured; T_eq 1e-9 K): the battery, thermal, each rule
   kind, each failure, downlink to empty; exact: held bounds, `at` at a `Sub`, substeps at 3's ends; the mode loop. T5
   `src/subsystem.rs`, `lib.rs` 260. T6 run on T7's stub, `tests/subsystems.rs`, `data/subsystems_bsk.*` 500: the
   Decision's Basilisk, gfposc, bitwise tests against `new` without, 6's zero maneuver, the burn ended there, the run
   unbroken (and a fork); change order; 8's refusals. T7 `run.rs`, `branch.rs` 360. io T8 (was T6) 460, T9 (T7) 400.
Notes after T5 (2026-12-21): item 9's 1e-6 K holds for a node whose time constant is long against the 60 s
substep (2720 s: 7.6e-10 K; 314 s: 3.2e-5 K). x does not depend on D: in contact a transmitting mode draws P_tx
with an empty store. Item 5's order has no f64 tie on the core (a root t* < u floors a ns under u): T6 tests it.
`Battery(0)`: kC = 0, both of item 2's holds apply, E' = 0.
Notes after T7 (2026-12-22, each chosen): with `at`, item 8's state bounds and `World::new`'s match of state to
config apply to the checkpoint, not to the plan's start. `Bus::at` returns E cut to [0, kC] (D is monotone in a
substep and needs none), and the state at a crossing t* is `Bus::at`'s: inside a substep E may pass a bound by the
no-cut error of item 3 (48 J measured), which is dropped there with no `Full` or `Empty` reported. A NaN rate or
state is never held or clipped; `Sunlight::at` `None` gives NaN E and T, undefined RTN axes a NaN `rtn` only.

**Notes after the twin (2026-12-22, each chosen).** Item 8's "refused at the plan start" now holds for a
command only. A failure dated exactly at a run's start is accepted and in force from the start: health is not
part of the state, it is rebuilt from every failure at or before the time read (`Health::of`, u <= t_a), so it
cannot apply twice. A twin's restart after an update dates each past failure at the update's epoch; dating it
later let the craft run whole for the gap, cross a bound and fire a rule or repeat `Full` or `Empty`. A command
at the start stays refused: the mode is in the state. A twin refuses an update while a burn is under way on a
craft whose mode has since stopped thrust (the new plan would skip the rest of the burn); the plan is unchanged.
The state bounds still apply to a failure at the start: `Battery(k)` there with E above kC is `InvalidPlan`.
Measured since: two plain runs that differ only in tolerance (1e-12 against 3e-12) spread by up to 168 J and
2.9 s in a change's epoch, 87 of 1500 plans above 10 J; the 48 J of the notes after T7 is not a bound (open).

## Notes on the spread between tolerances
2026-12-22, T-0331: measured on a scratch copy, before the cut (in the code since T-0333, notes below). 1500 random plans (one
craft, a 6700 to 9000 km, 1.7 to 24 h, array 0.2 to 1.2 kW fixed in RTN or at the Sun, eta_c, eta_d 0.8 to 1, two
modes, three rules, half with a station), DOP853 at 1e-12 against 3e-12; median / 99 % / largest difference:

| | E at the end, J | D, bit | T, K | epoch of a `Change`, s |
|---|---|---|---|---|
| as it is | 2.5 / 274 / 1023 | 0 / 6.0e4 / 3.5e6 | 1.9e-5 / 2.1e-3 / 1.5e-2 | 0.13 / 3.3 / 676 |
| orbit alone (fine steps) | 2.7e-6 / 0.012 / 0.058 | 0 / 2.2 / 56 | 1.9e-9 / 5.7e-7 / 3.6e-6 | 1.1e-6 / 1.4e-4 / 211 |
| with the cut | 4.1e-5 / 0.20 / 0.90 | 0 / 29 / 869 | 4.6e-8 / 9.5e-6 / 5.7e-5 | 2.6e-5 / 2.2e-3 / 676 |

- **Cause**: E' has a kink inside a substep and Simpson's error there depends on where the integrator's steps put the
  substep. Of the 564 plans above 10 J, most of the spread is from the array edge-on (n . s = 0, not cut) in 366, P_n
  = 0 in 85, both in 27, a penumbra in 86. Shadow edges are cut; the orbits differ by 3.9 mm at most. D and epochs
  follow E through the modes, an epoch by dE / |E'|; T also errs in the penumbra, 7e-3 K a substep at most. The 676 s
  come from a 43 s station pass, under the 60 s sampling of ADR 0054.
- **Worked**: P_a = 35.750, 1.418, 0 W at 0, 27.374, 54.748 s, load 203.272 W, eta_d 0.84470. P_a falls 1.254 W/s to
  0 at a = 28.506 s: its energy is 35.750 a / 2 = 509.5 J, 509.4 J with its curvature. Simpson gives 378.0 J, so E
  changes by -12727.3 J, not -12571.7 J: -155.5 J. The other run's (42.076 s, a = 12.99 s) errs by +9.9 J.
- **Bound** of one substep of h s, P = f eta A S in W, w the fastest turn of the RTN axes, rad/s: in sunlight P w h^2 /
  (8 eta_d), 450 s^2 P w / eta_d at 60 s; a kink alone gives a third, the rest is E passing kC and back unseen. In a
  penumbra (straight limb) 0.144 h P / eta_d. Largest measured: 271 J of 671 J, 2965 J of 10 860 J (h = 59.4 s); no
  substep passes 0.42 of it. The spread hides what both runs share: the error of E itself is 8.1 / 543 / 1736 J.
- **Recommended: cut.** In `Bus::substep`, where nu n . s or P_n changes sign between the three skies already read,
  `roots` finds it and the substep ends there, as at a crossing but with no `Change`; a piece with 0 < nu < 1 at its
  middle takes at least 8 substeps. E is then off by 1.6 J at most. Cost: 15 % more instructions in a point-mass run
  with subsystems for the cut, 21 % with the penumbra's; none without subsystems. It reads only the step and z, so
  resume and fork keep their bits (587 resumes, the run and twin tests); five tests of `bus.rs` pin the uncut
  substep and must change. The bound as a limit loses: kilojoules in a grazing penumbra, at any tolerance.

**Notes after the cut (2026-12-22, T-0333).** `Bus::substep` ends a substep at the first sign change of nu n . s
or of P_n between the three skies it reads, with no `Change`; a piece with 0 < nu < 1 at its middle takes at
least 8 substeps. This replaces item 3's "no cut at P_n = 0" and the notes after T7: a bound that E passes and
leaves inside a substep is now reported (`Full`, `Empty`), not dropped. Measured against the uncut code at 0.25 s
substeps, 420 random plans, largest error of E over a plan's samples, median / largest: 0.034 / 0.83 J (was 23 /
1400 J), in a grazing penumbra 0.093 / 11.0 J (was 37 / 2237 J); a change's epoch within 0.054 s (was 7.6 s).
The 1.6 J above is therefore not a bound: 8 substeps resolve a long grazing penumbra to 11 J (128 would give
0.30 J; not chosen, for its cost). `advance` reads each sky once and keeps only those a later substep can read:
a run with subsystems costs 0.87 % more instructions than before the cut (array along R: 2.57 %), none without,
linear in the substeps of a step. Resume and fork keep their bits (12 601 of each, no difference).
