# 0051. Launch vehicles and ascent

Status: accepted
Date: 2026-12-17
Amended (2026-12-25) by "Amendment: the run" below: names, the run, impact, what meets what, tasks 5 to 11.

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

## Amendment: the force
2026-12-18; Rust block unchanged. `Ascent::accelerate(s, t, y, a)`, J2000 as `Drag`; `flight: None` adds nothing, looks
nothing up. e = `s.epoch` + t, t ET s (ADR 0043 scales the derivative, not t); (R, w) = `rotation(ITRF93, e)`, else NaN
as `Drag`, as for a missing steering or aero index; (phi, lambda, h) = `geodetic(R r)`; local axes, ITRF93, turning
with the Earth: U = (cos phi cos lambda, cos phi sin lambda, sin phi), E = (-sin lambda, cos lambda, 0), N = U x E.
1. **Axis** x, unit, J2000. `Pitch`: tau = (`s.epoch.to_et_duration()` - `liftoff.to_et_duration()`).to_seconds() + t
   ET s; theta(tau) linear between knots, held at both ends; x = R^T (cos theta (cos A N + sin A E) + sin theta U), A =
   `azimuth` from the current north (its doc's "at the pad" goes), NESC's local Euler pitch and yaw. Knots are kinks,
   not edges. `GravityTurn`: x = v_rel / |v_rel|; R^T U where |v_rel| = 0.
2. **Thrust** F = max(0, `thrust` + `slope` t - p A_e) N along x, t from the piece's (the segment's) start; p =
   `air(h).pressure` Pa, 0 above 86 km; none without a firing. Overexpanded, F < 0: 0, the mass still flows.
3. **Air**, where `air(h)` is `Some` and v_rel != 0, else none: v_rel = v - w x r, u = v_rel / |v_rel|, M = |v_rel| /
   `sound_speed` (US76 kinetic T at h); alpha = atan2(|x x u|, x . u) in [0, pi], exact at 0 and pi unlike acos; (C_D,
   C_L) = `aero[flight.aero].coefficients(M, alpha)`; q = rho |v_rel|^2 / 2 Pa; D = -q S C_D u, L = q S C_L n, n =
   unit(x - (x . u) u), normal to v_rel towards the axis; L = 0 within 1e-12 rad of alpha 0 or pi (`try_normalize(1e-12)` is `None`).
4. **Sum** a += (F x + D + L) / `s.mass_at(t)`; no gravity or fictitious term; edge: `Drag`'s `Edge` at 86 km.
5. **Impact** g = `geodetic(R r).height` m, NaN without R or for a non-finite t; the event is a part's first falling
   root (+ to -): `run.rs` drops rising ones (the pad's); `max_check` 60 s as `Drag`'s heights.
6. **Reference** `<scratch>/apsis-T-0281/proto.py` (RK4 0.01 s, J2, SIM 4's pitch at 10 Hz): 0.08, 0.57, 3.80, 3.79 m,
   0.013 m/s at the four epochs; frozen at the pad: 13 km; geodetic vertical untested (equator). Data refetched to
   `<scratch>/apsis-T-0281/data/`: nescacademy.nasa.gov/workshop/FlightSim/2015/atmos_scn_17/Atmos_17_sim_04.csv.
7. **Tests** (4a: 10, 190 Rust lines; 4b, `Ascent`, `Impact`, `Edge`, doc: 120) `tests/ascent_force.rs` on `earth_bpc`,
   1-5 by hand within 1e-12 relative unless given: `no_flight_adds_nothing` (bits), `overexpanded_thrust_is_zero`,
   `nan_without_the_earth_orientation`, `vacuum_thrust_follows_pitch_and_azimuth` (30 deg N, 200 km, A_e 0.5, t 10 s),
   `pitch_reads_et_seconds_since_liftoff` (liftoff + 5 s; knots (0, 90), (10, 50), (20, 30) deg; t 3: 58, t 20: 30),
   `pad_at_rest_thrusts_less_sea_level_pressure` (1.7e7 N, A_e 0.5: 1.69493375e7 N), `nesc_sim4_aero_body_forces` (rows
   1, 5, 10, 80 s, aero to 79.60 s, no firing, m = 3.14e5 - 4815.33 t kg: `aero_bodyForce` X, Z within 1e-3, SIM 4's
   air being 3.7e-4 off), `gravity_turn_along_v_rel_or_up_at_rest`, `supersonic_drag_and_lift` (10 km, 600 m/s, theta 5
   deg, aero 2 above: q 74432 Pa, D 179753 N, L 416819 N; theta 180: no L), `impact_is_the_wgs84_height` (1e-6 m; NaN).

## Amendment: the run
2026-12-25, T-0420. It replaces `Command`, `Status`, `burning`, "the track stops", "rows end at impact", "Branches
refuse vehicle parts", the 25 m bound and tasks 5 to 11. *Measured* is by a patched copy of the engine at 9884bc7f, not
merged: `/home/davidyoung/claude-scratch/apsis-T-0420/` (`README.txt`), probes in `repo/proto`, output in `runs/`.
*Stack*: the craft with the `vehicle` and what is attached to it. *Part*: a craft that starts attached. *Action*: an
`Event::Ascent`.

1. **Names**, as `main` is.
   ```rust
   // apsis_sim::schedule
   pub enum Event { /* Maneuver, Burn, Command, Failure */ Ascent(SpacecraftId, Epoch, Action) } // last; the stack's id
   pub enum Action { Fire(SpacecraftId, Firing), Shutdown, Separate(SpacecraftId), Steer(u32) }  // Copy, serde
   pub enum Fate { /* as now */ Grounded }  // last; not flown: it, or the stack it was on, had hit the ground
   // apsis_sim::world
   pub enum Phase { Free, Attached(SpacecraftId), Impacted }                 // Copy, Eq, serde
   pub struct SpacecraftState { /* as now */ pub phase: Phase }              // last
   pub struct SpacecraftConfig { /* as now */ pub vehicle: Option<Vehicle> } // last; the stack's
   // apsis_sim::run
   pub const IMPACT: u32 = u32::MAX;                                         // StateEvent::detector
   impl Plan { pub fn separation(&self, id: SpacecraftId) -> Option<Epoch>; } // of a part; None: free, or never
   // apsis_io::record
   pub fn phases(s: &Scenario, events: &[StateEvent], tracks: &mut [Vec<SpacecraftState>]); // rows read back, item 3
   ```
   | In the ADR | On `main` | Now |
   |---|---|---|
   | `Command` | `schedule::Event::Command`, `apsis_core::control::Command` | `Action`. Rejected: `ascent::Command`: a third type of that name |
   | `Status` | `optimise::Status` | `Phase`. Rejected: renaming `optimise::Status`: it is public and its name fits |
   | `Event` of three | five with `Ascent` | appended: postcard writes a variant's index, so the others keep theirs |
   | `VERSION` + 1, `SCHEMA` 2 | 21 and 2 | `VERSION` 22; `SCHEMA` stays 2: new keys only, no old file reads otherwise |
   | `burning` in `SpacecraftCheckpoint` | no such field | none: the last `Fire` before `next_event` names it. Rejected: the field, carried state that the plan gives |
   | 86 km edge with `flight: None` | `Ascent::new` installs it always | never met: `ascent` and `vehicle` apart are refused, and a stack's segments always have a `Flight`. A part's own profile has no `ascent`. Rejected: the edge made conditional, a check at each step for a refused case |
   | `Impact { ephemeris }` | `Impact(Edge)` | as `main`: private either way |

   `ForceTerm` gets the unit `Ascent`, last: the vehicle is in the digest through the config, the engines through the
   resolved `Fire`s.
2. **The run** (`apsis-sim` `run.rs`).
   - **Tracks.** Every part has its track from the start, dormant while `Attached`: `step_before` returns at once,
     `interleave` skips it, and its row is its stack's orbit with its own propellant. The stack's `Track` holds its
     parts (id, dry mass, propellant at the segment's start). Measured: 1 and 10 parts add nothing to a LEO day (140
     million instructions each). Rejected: `Option<Track>`: every reader of the list would ask. Parts as one craft's
     fields: a free stage needs a track anyway.
   - **Segments.** Actions go in the track's `events` with maneuvers and burns, so each ends a segment in `cross`, in
     schedule order. The new `Flight`: `Fire` its firing, `Shutdown` None, `Steer(i)` the index, `Separate` aero + 1; a
     firing that goes on takes `Firing { thrust: thrust + slope dt, ..}`. `Segment.mass` = the stack's dry + propellant
     + each part's, summed again at each `cross`. At a start aero = `aero.len()` - 1 - separations still ahead: 0 at
     liftoff, right again in a plan begun later. Pitch knots end no segment (as decided).
     Rejected: a mass carried down by subtraction: its rounding would depend on the cuts.
   - **`Outcome.index` and `burned()`** count and read maneuvers and burns alone, though `events` now holds actions.
   - **Separation.** `cross` puts (part, state there, propellant) in the stack's `released`; `Run` drains it after
     `state_at`, after each `step_before` of `interleave`, and in `Run::transition`, which steps the stack first. The
     part's track then begins as a run's does: `segment_at` from that state, its own config, propellant and declared
     attitude, subsystems and control state, `next_event` 0. The stack has the lower id, so in a pass over the tracks
     it comes first. Rejected: `cross` writing another track: `&mut` to two, and track independence (ADR 0015) lost.
   - **One epoch**, in order: an impact; crossings and acts; maneuvers, burns, burn stops and actions, in schedule
     order; the parts released begin and apply their own events of that epoch; the control sample; the output. So a
     stack's impulse listed before `Separate` moves both, listed after it the stack alone. Rejected: separation always
     first or last: one of the two could then not be written.
   - **Checkpoint.** No new field in `SpacecraftCheckpoint`. `Segment.flight` is stored already, `phase` is in
     `RunCheckpoint.world`; an attached part's own `propellant` is written as at its stack's segment start, by
     `Run::checkpoint`. Resume and fork rebuild the stack's list from them and do not add the parts' mass again.
     Measured: 250 random launches (throttled or cut short, coasts, a fairing, a payload with controller, battery and
     rules, DOP853 and RK4, constraints), resumed and forked after every sample, 50 818 times: rows, events, changes,
     outcomes and violations the same, 0 differ. An interleaved run's rows are the plain run's. The first stage's rows
     are those of a run of it alone from its separation, 1983 of 1983 bit for bit.
   - **Impact.** The run builds `Impact` from `environment[i].sunlight.ephemeris()` for *every craft of a plan in which
     some craft has a `vehicle`*; without that environment, `InvalidPlan`. Rejected: only for the stack and what starts
     attached: in a plan a twin begins after the separation the part is `Free` like any craft, and fell through the
     ground unseen (measured, 2 of 12). A caller's `Detector`: `observe` and a resume may change those, and a sample
     would depend on them.
   - `locate` runs on it after each step; the first falling root counts, rising ones are dropped (the pad's). It is a
     `StateEvent`, detector `IMPACT`, `rising` false. The step is not retaken: until the track is read there, the impact
     clips what the step gives (samples, margins, pairs, subsystems, later roots). It must not clip the attitude's
     drive: cut at the impact, 6 of 12 030 resumes differed. Rejected: a stored `down`: the retaken step gives it.
   - **After it** the craft is `Impacted` and rests: r = R(t)^T R(t_i) r_i, v = w x r, its other state as at t_i, with a
     row at every sample. A burn under way is `Cut`; later ones are `Grounded` at their epochs. Parts on a fallen stack
     stay `Attached` and never begin. Rejected: rows that end (the Decision): the CLI's last row, the viewer
     (`source.rs` refuses unequal counts), the session and the twin read one row of every craft at every epoch. The
     state frozen in J2000: the ground would move past it at 465 m/s.
   - **Two defects found**, both for A1. (a) `Discs::new` gives NaN below the equatorial radius (asin over 1), up to
     21 km above the ground away from the equator: a falling battery's energy was NaN from there on. The ratio
     becomes at most 1: the Earth fills half the sky. One test needs a shorter span: `twin.rs`
     `a_fork_after_an_update_predicts_the_mode_change_of_the_plain_run` flies below that radius and passes only
     because the energy is NaN there. (b) `Ascent` and height edges turn the Earth at every call, in orbit too: a stack
     costs 2.8 times a plain craft (350 against 124 million instructions a LEO day, degree 20). The height is at least
     |r| - 6378137 m: where that exceeds 86 km by 1 m and no engine fires, `accelerate` returns; a height edge returns
     that bound, as only its sign is read; the run wraps `Impact` the same way, as `Impact`'s value is tested to 1e-6 m.
     Then 1.13 times, the same bits (hash of 6 launches). Rejected: a coarser `max_check`: it could miss a fall.
   - **Tolerance.** Epochs are whole ns, so each firing may take 1 ns of its flow too much (5e-6 kg at 4.8 t/s): that
     much per firing is allowed in the propellant check, and `propellant_at` stops at 0. A check to 1e-9 kg refused one
     sound launch of the first 95.
   - **Refused**, `InvalidPlan`, in `Run::with_subsystems`: `Attached` to a craft that is itself attached, has no
     `vehicle` or has a higher id; an action on a craft without `vehicle`; `Fire` of a craft not on the stack, or while
     another fires; `Separate` of one not on it, or firing; `Shutdown` with none firing; a steering index out of range;
     `aero` shorter than separations + 1; a stack's `Burn` while an engine fires, or the reverse; a tank overdrawn.
     Several stacks in one plan are allowed.
3. **What meets what.**

   | | On the stack | On a part |
   |---|---|---|
   | attitude, control | refused; ADR 0053's refusal holds. The stack's inertia with its parts has no model, and `Steering` turns the thrust axis. Rejected: the upper stage's own inertia: wrong by the payload | lifted: declared as for any craft, frozen while attached, begun at separation. Sample k is at separation + k T. Rejected: k from the plan's start: the first hold would begin off the grid |
   | subsystems, commands, failures | refused: a mode or a dead thruster would skip a `Fire` whose cutoff is already resolved | allowed from separation: a command after it, a failure at or after it. Not before: a dormant part has no track to integrate them |
   | own maneuvers, burns | allowed, burns between firings | from separation; earlier, or never separated, refused, unless its stack has `Impacted` (then `Grounded`) |
   | covariance | refused while an action lies ahead, allowed after: an ascent's spread is thrust, air and steering, not the pad's state | refused while attached; an estimate gives one later |
   | constraints | as any craft | nothing while attached; the tally starts at separation, and a `Daily` window counts from there. An impact ends a tally |
   | detectors, pairs | as any craft | none while attached |

   - **`constraint::margin`, `subsystem::power`** give `None` unless the craft, and a range's other craft, is `Free`:
     one rule for "not there yet" and "on the ground". `constrain`'s `first` becomes the least known one of the tallies,
     not the first tally's, which a dormant part leaves empty. Rejected: a margin of the attached part along the stack's
     path: a range to its own stack is 0 and every such limit would be violated on the pad.
   - **Outcomes.** By ADR 0057's rule: a firing, a cutoff, a separation and a steering always act, so they are the
     plan's, neither outcomes nor events. An impact is not in the plan: a state event. `Grounded` is an outcome of a
     maneuver or burn, `skipped:grounded` in the outcomes file. Rejected: a `StateEvent` for each action: its detector
     would be no function, and the plan has the epoch.
   - **Branches** (`BranchError::Spacecraft`). `schedule` and `cancel` refuse an action (cutoffs were resolved together;
     one moved leaves the others wrong) and an event of a part before its separation. `configure` and `displace` refuse
     a craft with a `vehicle` or `Impacted`, and `displace` an attached part. `configure` of an attached part is
     accepted with the same dry mass and propellant, and acts at its separation: else every campaign with a controlled
     payload fails, as `streamed` configures it. Measured: 101 forks given the same config keep every bit; another noise
     stream moves no row before the separation, 0 of 101. S2's `Branch::edit` has the same refusals.
   - **Campaigns** vary what follows separation. Varying the ascent itself (thrust, coast) is not in: open question 1.
   - **Twin.** An estimate, observation or edit at t is refused (`Spacecraft`) while an action lies after t; the check
     comes before the cut. After the last one it works: the new plan gets the last `Steer` again at t, as a failure is
     repeated today. Measured on the run, not the twin: 250 plans begun after the last action are within 4.1 mm of the
     plain run 60 s on. Rejected: updates during the ascent: a firing would have to be split and its cutoff resolved
     again, and an open-loop ascent makes no use of it.
   - **Files.** Formats unchanged. A part's rows ride with the stack and rest after an impact; `impact` in the events
     file is `IMPACT`, so a detector of that name is refused. `phase` is no column: it follows from the plan
     (`Plan::separation`) and the `impact` rows, and `record::phases` sets it on rows read back. Rejected: a column: a
     new version of every trajectory for what two files give already. The CLI needs no change.
   - **Scenario.** The Decision's TOML and refusals stand, but `after_cutoff` and `fire` resolve to actions. Also
     refused: the stack's keys that the table refuses, a pad with `height_m` < 0, a detector named `impact`, a `vehicle`
     without the ephemeris that the Sun and `earth_bpc` need: every craft of such a plan gets an `Environment`.
   - **Viewer.** A part that does not exist yet is `phase` `Attached`: it is drawn with its stack, interpolated between
     rows as the stack is (the stack's impulses, not its own), and has no margin, power or marks; after `Impacted` it
     rests on the ground and is not interpolated across the impact. Actions are a `Kind` on the event list.
   - **Wire.** `Event.oneof` gets `Ascent` with S4's plan events, a state its phase. Until then a client cannot send an
     action, and the service's samples show a part at its stack.
4. **References and tests.** *D* derived, *M* measured on the prototype, its value in brackets.
   - **NESC case 17**: fetched again 2026-12-25, `nescacademy.nasa.gov/workshop/FlightSim/2015/atmos_scn_17/`
     `Atmos_17_sim_{04,05,06}.csv`, 7 877 095, 12 731 741 and 1 448 103 bytes, SIM 4 as T-0281's, SIM 5
     sha256 `f57b64733553a55d0b4369b210d047e8caa51cf0ea6cfa164a115051c2017633`. The page states no licence ("made
     available here in a digital form to facilitate comparison with other simulation tools"); NASA/TM-2015-218675 is a
     US Government work. A script's extract is committed (2001 pitch knots at 10 Hz and four rows each of SIM 4 and 5),
     its header with url, sha256 and date, as `ascent_nesc_sim4.csv`. Rejected: a pinned dataset: 21 MB fetched for
     about 4000 numbers.
   - **Bound**: 6.7 m and 0.25 m/s, D: SIM 4 and SIM 5 differ from each other by up to 6.65 m and 0.233 m/s at the four
     epochs (rounded up), so the reference is known no better. Measured, each with its own pitch: SIM 4 0.08, 0.57,
     3.82, 3.80 m; SIM 5 0.08, 2.31, 1.09, 1.18 m; at most 0.092 m/s. SIM 6 is no reference: with its own pitch 92 m,
     and 18.6 km from SIM 4 at 200 s, cause unknown. Rejected: the 25 m of "Why", which nothing derives.

   | Test, `apsis-sim` | Input | Bound |
   |---|---|---|
   | `tests/nesc_case17.rs`: `sim_4`, `sim_5` | 3 craft, J2, DE440 GM, `earth_bpc`; the file's first row as start; DOP853 1e-10; events at 37.380642, 134.170642, 195.364138 s | above, at 37.38, 134.17, 195.36, 200 s |
   | `tests/ascent.rs`: `staged_delta_v_is_the_rocket_equations` | at rest 200 km over the pole, pitch 90 deg, `Ascent` the only force, case 17's masses, 5 s coast; 360 g0 ln(314/134) + 390 g0 ln(99/19) = 9319.501588 m/s | 5e-6 m/s D (dTT/dET 3.4e-10 of it, 1 ns of thrust) [2.7e-6] |
   | `masses_are_the_hand_sums` | the same; stack and parts at each row | 1e-5 kg D (1 ns of 4.8 t/s a firing) [4.5e-6] |
   | `a_fall_over_the_pole_hits_at_the_kepler_time` | from rest 50, 300, 2000 km over the pole (6356752.3142 m), point mass, no aero; a = r0/2, cos E = R/a - 1, t = sqrt(a^3/mu) (E + sin E): 101.345, 256.314, 802.434 s; v = sqrt(2 mu (1/R - 1/r0)) | 5e-7 s D (dTT/dET, 1 ns) [2.2e-7]; 2e-8 m/s D (g over 1 ns) [1.5e-9] at 1e-12 |
   | `it_rests_on_the_turning_earth` | rows after a fall off the equator: R(t) r(t) constant, v = w x r | 1e-7 m D (rounding of 6.4e6 m) |
   | `a_part_is_a_run_of_its_own`, `resume_and_fork`, `the_order_at_one_epoch`, `the_pads_rising_root_is_no_event` | item 2; a controlled payload; an impulse before and after `Separate` | bits |
   | `grounded_and_cut`, `a_part_starts_its_loop_and_tally_at_separation`, `refusals` | items 2 and 3, a row a case | exact |

     The part's own path after separation needs no further reference: it is the engine's tested one. The free fall is
     the authority for impact, the rocket equation for staging; case 17 joins staging, air and steering.
5. **Tasks**, replacing 5 to 11. TA test-author, NE numerics-engineer, IM implementer, BU builder; Rust lines in
   brackets; paths under `src/` unless given.

   | Task | Crate, files owned | Agent | After |
   |---|---|---|---|
   | A1 the two defects of item 2, tests in the files | `apsis-core`: `event.rs`, `ascent.rs`, `atmosphere.rs`; `apsis-sim`: `tests/twin.rs`, one span (60) | NE | |
   | A2 the types of item 1, `VERSION` 22, `Plan::separation`; every launch plan is `InvalidPlan` until A4 | the 43 files below (250) | IM | L11, T-0413, A1 |
   | A3 tests of item 4 | `apsis-sim`: `tests/{ascent,nesc_case17}.rs`, `tests/data/nesc_case17.{py,csv}` (400) | TA | A2 |
   | A4 the run; tests = A3. Until A6 a branch's edits and a twin refuse any plan with a `vehicle` | `apsis-sim`: `run.rs`, `control.rs`, `constraint.rs`, `subsystem.rs`, `branch.rs`, `twin.rs` (420) | NE | A3, S2 |
   | A5 tests of branches, a campaign, a twin | `apsis-sim`: `tests/ascent_branch.rs` (150) | TA | A4 |
   | A6 item 3's branches and twin; tests = A5 | `apsis-sim`: `branch.rs`, `twin.rs` (80) | NE | A5 |
   | A7 tests of the keys, the refusals above, `phases`, `impact` | `apsis-io`: `tests/ascent.rs` (250) | TA | A2 |
   | A8 the Decision's TOML, `phases`, `impact`; tests = A7 | `apsis-io`: `scenario.rs`, `record.rs`, `trajectory.rs` (330) | IM | A4, A7, T-0406, R5 |
   | A9 a shipped launch: file, run, resume | `scenarios/two-stage.toml`; `apsis-cli`: `tests/ascent.rs` (80) | IM | A8 |
   | A10 the wire | `apsis-net`: `wire.rs`, `proto/apsis.proto`, `tests/proto.rs` (60) | IM | A2, S4 |
   | A11 the viewer, item 3 (surface) | `apsis-viewer`: `source.rs`, `recording.rs`, `interpolate.rs`, `events.rs`, tests | BU | A8, R7 |

   - **Pairs**, tests then model: A3-A4, A5-A6, A7-A8; a pair lands together. A2 is the stub of A3 and A7: every public
     name of item 1 but `phases` exists, `separation` works, a run refuses. A7's stub is `phases` doing nothing. A4 is
     the stub of A5.
   - **The literals.** `phase` and `vehicle` change 42 `SpacecraftState` and 39 `SpacecraftConfig` literals in 39 files,
     and `Event::Ascent` the `match`es of 4 more, counted by compiling every target: `apsis-sim`
     `benches/prediction.rs`, `campaign.rs`, `optimise.rs`, `run.rs`, `schedule.rs`, `snapshot.rs`, `world.rs`, 28 of
     `tests/`; `apsis-io` `scenario.rs`, `trajectory.rs`, `tests/{attitude,orekit_kalman,scenario,trajectory}.rs`;
     `apsis-viewer` `events.rs`, `tests/interpolate.rs`. No literal of `SpacecraftCheckpoint`: it gets no field. So one
     task, A2, adds everything at once, as L4 did. Rejected: a field in each task that needs it: the 39 files twice.
     `Default`: ADR 0053's reason. Two pins move with it: the snapshot's bytes and `LEO_DIGEST`. The other 1449 tests
     pass on the patched copy, but for A1's row.
   - **`run.rs`**, one at a time: L10 with L11, A2, A3 with A4, then "tallies across an estimate" (`twin.rs`, `run.rs`),
     then A5 with A6 on `twin.rs`; the last two may change places.
   - **`scenario.rs`**, one at a time: L11 (a literal), T-0406, R5 and A2 in any order, A8. If R5 is merged before A2,
     its `match` on `Fate` gets `Grounded` in A2, else in R5.
   - **`branch.rs`, `twin.rs`**: S2, then A4, A6. S2 also owns `tests/{twin,branch}.rs`, so A1 and A2 come before or
     after it, not beside. S3t and S3 own `apsis-net` alone and run beside all but A10.
   - **`trajectory.rs`, `record.rs`**: R5, L15 and A8, not two at once. **Viewer**: T-0413, then A2's two files, R7,
     A11.
   - **Side by side**: A1 now; A3 with A7; A5 with A8; A9 with A10.

   **Open.** (1) A campaign over an ascent: the plan holds resolved cutoffs, so a varied thrust or coast must resolve
   the sequence again; the engines and the sequence would have to be in the plan. ADR 0055 may need it. (2) Two engines
   at once (boosters), and a stack under a controller, need a model of several firings and of the stack's inertia. (3)
   The ground is the ellipsoid: a pad above it is fallen past, one below it (`height_m` < 0, refused) would never see an
   impact. (4) Why SIM 6 differs. (5) Not measured: the twin and a campaign on a launch, a stack's covariance after its
   ascent, pairs and a `Daily` window of a dormant part, the files, the viewer.
