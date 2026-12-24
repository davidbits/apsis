# Plan

The lead keeps this file current: update it after every merge.

## How to use this plan

- The roadmap covers the whole scope of Apsis. Phases and items come from `BRIEF.md` and are a guideline:
  reorder, merge or replace them through an ADR. The binding rules in `CLAUDE.md` are not negotiable.
- Work the earliest unfinished phase. Turn its unchecked items into task contracts, as many at once as have
  disjoint owned paths. Later phases stay as items until their phase starts.
- Each item names its validation reference. A physical model is two tasks: reference tests, then the model.
- A phase is done when its milestone runs as an automated test in the gate. Tick items as they merge, and
  record anything learned that changes a later phase.

## Done

- Tooling: workspace, `xtask` gate and merge train, hooks, agents, skills.
- T-0001: `crates/apsis-core` scaffolded (empty lib, lowest layer in `layers.toml`); workspace members include
  `crates/*`. Dry run of the dispatch loop.
- T-0002: ADR 0001 crate layout. Six crates: `apsis-core` (all physics, split by module), `apsis-sim`,
  `apsis-io`, `apsis-net` (Phase 5), `apps/apsis-cli`, `apps/apsis-viewer` (Phase 7). `layers.toml` holds the
  full layering. The lead declares modules in `apsis-core/src/lib.rs` before parallel tasks own them.
- T-0005: ADR 0004 units and state. Bare SI `f64` and `nalgebra`, no `uom`; non-SI names carry a unit suffix;
  `CartesianState` holds epoch and frame as fields; the integrator sees a raw `Vector6` and seconds. Packing
  into `Vector6` measured about 30% slower than split (r, v): weigh it in the integration tasks.
- T-0003: ADR 0002 ODE integration. `differential-equations` =0.7.1 (feature `nalgebra`) for RK4, DOPRI5 and
  DOP853 with dense output; Apsis hand-rolls only the event loop. Checkpoint is (t, y, h). Integrate in seconds
  since the segment epoch. Absolute event time reaches 1e-9 s only at tolerance 1e-13 or tighter. Set
  `max_steps` explicitly (default 10000).
- T-0004: ADR 0003 ephemeris, frames and time. `hifitime` =4.3.2 owns time; `anise` =0.10.6
  (`default-features = false`) owns SPK, frames, Earth orientation and TEME. Epoch is `hifitime::Epoch` in
  `TimeScale::ET`; `FrameId` is a `Copy` pair of NAIF ids. One `Arc<Almanac>` from pinned kernels.
- T-0006: `FrameId` and `CartesianState` in `apsis-core`, with modules `elements`, `frame`, `state`, `time`
  declared; `hifitime`, `nalgebra` and `serde` pinned in the workspace.
- ADR 0005 (written by the lead): `thiserror` for library errors, `approx` 0.5.1 (the version `nalgebra` uses)
  and `proptest` for tests.
- T-0007: `time::parse_utc` and `time::format_utc`, the only UTC boundary (`YYYY-MM-DDThh:mm:ss[.f]Z`), returning
  epochs in `TimeScale::ET`; second 60 is rejected. Checked against SPICE `str2et`.
- T-0008 and T-0009: `elements::KeplerianElements`, `to_keplerian`, `to_cartesian`, validated against Vallado
  examples 2-5 and 2-6. Equatorial means sin(i) below 1e-11; on equatorial orbits angles are measured from x
  about the angular momentum, so retrograde orbits round-trip. First stacked merge.
- T-0010 and T-0011: `kepler::propagate(state, mu, dt)` by universal variables with a bracketed Newton
  iteration and nearest-period reduction; ellipses and hyperbolas. Validated against Vallado example 2-4 and an
  independent Kepler's-equation reference over 4e5 orbits per class: no wrong state, energy to 5e-13. The
  first implementation failed validation twice; the two-value Newton bounce is covered only by unit tests in
  `kepler.rs`, not by the reference tests.
- Tooling: property tests run with a fixed seed (`PROPTEST_RNG_SEED=0` in `.cargo/config.toml`).
- Tooling: the pre-commit hook rejects a staged file outside the task's `owns` (`cargo xtask staged`), because
  the write hook cannot see shell edits; `cargo xtask verify` lints a test branch against the model's stub.
- T-0012: ADR 0006 propagator and force-model interface. `ForceModel::accelerate` adds into an accumulator
  given a `Segment` (epoch, frame), seconds and the raw state; forces are `&[Box<dyn ForceModel>]` summed in
  order; `Propagator` exposes `step`, `interpolate`, `checkpoint` and `restore`; `kepler::propagate` stays a
  free function.
- T-0013: ADR 0007 dataset manifests. One `crates/apsis-io/datasets.toml` pinned by SHA-256 and size; cache at
  `$APSIS_DATA_DIR`, else the XDG cache; `dataset::locate` verifies on every call and never downloads; only
  `cargo xtask fetch` uses the network; data tests are `#[ignore = "dataset: <name>"]` and read
  `APSIS_DATASET_<NAME>`, which the gate sets.
- T-0014: `force::{Segment, ForceModel, PointMass}` and the `propagator` module stub.
- T-0015: `crates/apsis-io` with `datasets.toml` (`de440s`, `naif0012`) and `dataset::{manifest, cache_dir,
  locate}`; `sha2` and `toml` pinned. No network code; the download is `xtask` work, still open.
- T-0016 and T-0017: `propagator::{propagate, Propagator, Method, Integrator, Checkpoint, PropagationError}` on
  `differential-equations` =0.7.1: RK4, DOPRI5, DOP853, dense output over the last step, checkpoint and
  bit-identical restore, the last step landing on `dt` exactly. Validated against `kepler::propagate`. Known
  limits: every crate error, including its stiffness abort, maps to `StepSizeUnderflow`; `restore` starts a
  fresh `max_steps` budget, because `Checkpoint` (t, y, h) carries no step count.
- Tooling: stacked test and model tasks (`tests = "<id>"` in the model contract); the first task to use a
  dependency adds it to the workspace, because the gate rejects unused ones.

- Lead, `xtask` (ADR 0007): `cargo xtask fetch` downloads and verifies the pinned datasets (`ureq`, `rustls` with
  `ring`, OS trust store); the gate's test step sets `APSIS_DATASET_<NAME>` and runs the ignored data tests when
  every dataset verifies, else prints `skip data`; `verify` (and so `merge`) fetches first. Both kernels are in
  the cache on this machine.

- T-0018, T-0019: impulsive maneuver in `apsis-core::maneuver` (`ImpulsiveManeuver::apply`, `Axes::{Inertial,
  Rtn}`, `rtn_to_inertial`, columns R, T, N). Validated against Vallado 4e Example 6-1; no missed mutant. First
  pair built against a stub: the one test defect (a tolerance that omitted the coast-timing term) surfaced when
  the model ran, not before.

- ADRs 0008 to 0011 (T-0020 to T-0023): ephemeris and frame API (`Ephemeris`, GM from the pinned `gm_de440.tpc`,
  `ThirdBody`, J2000 axes only until the Phase 3 BPC; `anise` is bit-identical to CSPICE on the full pinned
  `de440s.bsp`, which settles the truncated-kernel doubt), scenario schema 1, trajectory formats (`csv` =1.4.0;
  binary with `std`, not `postcard`), clock, schedule and run loop.
- T-0024: `apsis-sim` crate with `clock::ClockMode::release_at` and `schedule::{Event, Schedule}`.
- T-0027, T-0028: `apsis-io::trajectory`, CSV and binary write and read, bit-exact round trip.
- T-0029: `gm_de440` pinned in the manifest and fetched.

- T-0025, T-0026: `time::format_utc` now labels the 36 s before each leap second, and the leap second itself
  (second 60), correctly; cause is a `hifitime` 4.3.2 defect (leap table keyed by UTC, looked up with TAI).
  Three validation rounds: all 27 leap seconds match an independent reference; labels before 1972 follow
  `hifitime`'s table and are documented as not true UTC.
- T-0030, T-0031: `apsis-sim::run` (`Plan`, `Run`, `RunCheckpoint`): samples from dense output, exact landing on
  event epochs, bit-identical resume. Known limit: `max_steps` applies per segment and per resume, not per run.
- T-0032, T-0033: `apsis-core::ephemeris::Ephemeris` through `anise` =0.10.6; 18 CSPICE states reproduced to
  1e-14 and recomputed independently by the validator.
- T-0034, T-0035: `apsis-io::scenario` (schema 1) and `scenarios/leo-24h.toml`.
- T-0036, T-0037: `force::ThirdBody`; force values against 50-digit arithmetic on CSPICE positions; a 7 day
  geostationary and a 200 day heliocentric trajectory against an order-8 Gauss-Legendre reference in extended
  precision (`crates/apsis-core/tests/data/nbody_reference.py`). Orekit and GMAT were not usable here: neither
  is installed and Orekit does not read the pinned SPK; cross-check against one of them is still open.
- ADR 0012 (lead): CLI and benchmarks. `cargo xtask mutants` now runs the data tests.

- T-0038, T-0039: `apps/apsis-cli`, the `apsis` binary with `run` and `validate` (ADR 0012). The first vertical
  slice is its end-to-end test `apps/apsis-cli/tests/slice.rs`: `scenarios/leo-24h.toml`, 24 h, one scheduled
  burn, CSV and binary export, every sample within 1e-3 m of the chained analytical reference, byte-identical
  reruns. The burn (UTC text) falls 5.9 us before sample 360 (ET seconds), not on it.
- T-0040 to T-0042: a failed third-body lookup adds NaN and the propagator returns `StepSizeUnderflow` for every
  method; it used to panic in `hifitime::Duration::from_seconds(NaN)` under DOPRI5 and DOP853.
- Tooling: `verify` format-checks a pending test branch's files by path (a test in a crate its model has yet to
  create is not a workspace member, so `cargo fmt` skipped it).

- T-0043: Criterion benchmarks `crates/apsis-core/benches/propagation.rs`; results in `docs/benchmarks.md`
  (24 h LEO: DOP853 point mass 438 us, with Sun and Moon 23.7 ms, one core).

- T-0044: ADR 0013 entity and component model. Plain structs in `apsis-sim::world`, no ECS: `World { config:
  Arc<[SpacecraftConfig]>, state: WorldState }`, `SpacecraftId(u32)` an append-only index; a fork is a clone
  (500 forks of 1000 spacecraft: 3.2 ms; `hecs` 95.8 ms, `bevy_ecs` 37.5 ms). Both ECS crates give a different
  entity id after restore than the uninterrupted run, which breaks rule 2. A snapshot is `WorldState` alone.
  `Plan.initial` becomes `Plan.world` (changes ADR 0011's `Run`).
- T-0048: `apsis-sim::world` (`SpacecraftId`, `SpacecraftConfig`, `SpacecraftState`, `WorldState`, `World`,
  `WorldError`), exactly ADR 0013 up to `impl World`. `Plan` and `Run` are unchanged so far.
- T-0045: ADR 0014 Lambert targeting. Hand-written Izzo solver in `apsis-core::lambert` (about 190 lines), no new
  dependency: seven crates prototyped, none correct near 0 and 180 degrees (`lambert_izzo` 2.0.0 misses by
  7.6e-8 |r2| and swaps the multi-revolution branches). Finding: `kepler::propagate` misses by 5.4 cm (2.8e-9
  relative) on a fast hyperbola; Lambert round-trip tolerances allow for it.
- T-0046, T-0047: state events. `propagator::EventFunction` and `Propagator::locate`: sign change over the last
  accepted step (start value non-zero; end value zero or of opposite sign), bisection on the dense output to
  adjacent f64, far-side time returned; exact for a function of time alone. Located apsis and radius-crossing
  times match Kepler's equation to 4.3e-10 s over 3 LEO periods at DOP853 1e-14 (4.35e-9 s at 1e-13: the
  integrator's error, growing with time). Limits: an even number of crossings in one step is not seen; the run
  loop does not call `locate` yet.
- T-0049: ADR 0015 the run over a world. One track per spacecraft (own propagator, forces, events, cursor); a
  track's segments end only at its own events, so each trajectory is bit-identical to that spacecraft run
  alone (cutting all tracks at every event broke this in the prototype). `Event::Maneuver(SpacecraftId, ..)`,
  forces `&[Vec<Box<dyn ForceModel>>]` by id, `next_sample` lends `&WorldState`, `finish` returns the `World`.
  `RunCheckpoint` is `WorldState` plus a `SpacecraftCheckpoint` each: the snapshot task serialises the whole
  `RunCheckpoint`, since a `WorldState` alone does not resume bit-identically.
- T-0050: ADR 0016 propulsion and mass. Mass is not integrated: `Segment` carries mass at t = 0 and the thrust
  firing over the segment, `mass_at(t) = m0 - mdot t` in closed form, the rhs adds F / mass_at(t). A burn is a
  scheduled `Event::Burn(FiniteBurn)`; its stop, limited by depletion, is fixed in closed form and kept in the
  run checkpoint. Prototype: rocket equation to 4.2e-12 m/s, LEO burn to 1.3e-6 m against 30-digit `mpmath`,
  point-mass benchmark unchanged and bit-identical (a 7th state component cost 9 % and moved every coast).
  Impulsive maneuvers still use no propellant: undecided.
- T-0053: `Segment { mass, thrust }`, the `maneuver::Thrust` data type, `mass` and `thrust` arguments on
  `propagate` and `Propagator::new`; every call site passes 1.0 kg and `None`; no trajectory changed. Any
  thrust is `InvalidConfig` until T-0055 lands.
- T-0054, T-0055: finite burns (ADR 0016). `maneuver::{G0, Thrust::mass_flow, FiniteBurn, FiniteBurn::stop}`,
  `Segment::mass_at`; the rhs adds force / mass_at(t), RTN axes recomputed at every evaluation. Validated
  against the rocket equation (4.2e-11 m/s, 2.7e-7 m bounds) and an independent 30-digit `mpmath` LEO burn
  (`tests/data/burn_reference.py`; bounds 1.3e-5 m, 1.4e-8 m/s), which the validator reproduced with its own
  integration to 5.1e-8 m. The run does not schedule burns yet. Impulsive maneuvers use no propellant.
- T-0056, T-0057: the run over a world (ADR 0015). `Plan.world`, one private `Track` per spacecraft,
  `Event::Maneuver(SpacecraftId, ..)`, `SpacecraftCheckpoint`, `RunCheckpoint { world, spacecraft, next_sample }`,
  forces per spacecraft, `next_sample -> &WorldState`, `finish -> World`. Three spacecraft with six interleaved
  burns: each bit-identical to itself run alone and across a resume after every sample. The CLI builds a
  one-spacecraft world (`dry_mass` 1.0 kg, name from the file stem); its output is unchanged. Segment mass is
  dry plus propellant; nothing writes propellant yet. Tolerance note: the e = 0.69 prototype orbit reaches
  1.0e-4 m against `kepler::propagate` over 24 h at DOP853 1e-13 (the LEO stays below 1.2e-5 m).
- T-0051, T-0052: `apsis-core::lambert::solve` (ADRs 0014 and 0017): Izzo's method, zero and multiple
  revolutions, both branches, prograde and retrograde. Three validation rounds. The first found `ShortPeriod`
  returning the `LongPeriod` transfer near T_min and a diverging minimum-time iteration; ADR 0017 (lead) added
  bracketed branches, a bracketed T_min and a residual-checked stop. Validated against the lamberthub
  published cases, an independent golden-section T_min (1e-12), and the round trip through `kepler::propagate`
  (1e-8 |r2| at M = 0, 1e-11 |r2| at M >= 1, including `tof` equal to T_min). Worst iteration counts: 7 at
  M = 0, 17 at M >= 1, 43 for T_min. Known limits: at M = 0 with points metres apart (lambda >= 1 - 1e-5) T
  is ill-conditioned (relative residual 1e-9 to 1e-2, sub-millimetre in position) and from lambda >= 1 - 6e-8
  the result is `NoConvergence`; a unit test pins that `NoConvergence` only to catch a mutant and must change
  if the solver improves there; 66 of 503 mutants are missed, each judged equivalent or slower-only by the
  validator.
- T-0058, T-0059: finite burns in the run (ADR 0016). `Event::Burn(SpacecraftId, FiniteBurn)`,
  `SpacecraftCheckpoint::burn_stop`; `Event::apply` removed. Segments end at the earliest of the next own
  event, the burn stop and `end`; the end of a thrusting segment writes the propellant. The run's state at
  each segment end is bit-identical to the arcs chained through `propagator::propagate`; resume is
  bit-identical mid-burn; other spacecraft are undisturbed. Known limits: propellant in a sample during a burn
  is the segment-start value; after depletion a remainder below one nanosecond of mass flow may be left (the
  stop is truncated to the nanosecond below); overlap is judged on `start + duration`; impulsive maneuvers
  use no propellant; the scenario schema and the CLI cannot express a burn or a mass yet. Mutation testing was
  not rerun after the last unit test, and 14 looping mutants timed out.
- T-0060: ADR 0018 eclipse detection. Conical umbra and penumbra (Montenbruck and Gill 3.4.2) as
  `EventFunction`s in a new `apsis_core::event`, with a shadow fraction for Phase 3. The Sun's direction is
  corrected for light time and aberration (a geometric Sun is 0.080 s off in LEO, 1.26 s in GEO). Radii from a
  new pinned dataset, `pck00011.tpc`, through `Ephemeris::radius`; `Ephemeris::load` gains the PCK path. Amends
  ADR 0011: `EventFunction::max_check`, and `locate` samples inside long steps (GEO steps reach 1363 s, longer
  than a short eclipse). Prototype against CSPICE `gfoclt` with a light-time-corrected Sun: 3.9e-7 s in LEO,
  4.4e-6 s in GEO; reference trusted to 1e-5 s.
- T-0061: ADR 0019 snapshot file format. `apsis_sim::snapshot::{write, read}` hold one `RunCheckpoint`: magic,
  `VERSION`, a SHA-256 of `postcard((plan, forces description))` (another plan or other forces give
  `PlanMismatch`), the body, a SHA-256 trailer. Restore reloads the scenario for the plan and forces. Any change
  to an encoded type bumps `VERSION`; nothing migrates; a pinned-bytes test enforces it. `postcard` =1.2.0,
  serde gains `rc`. Prototype: 1442 of 1442 restores bit-identical, 705 to 782 bytes, every bit flip rejected.
  hifitime encodes epochs as text, exact as measured: re-check on upgrade.
- T-0063: `pck00011` pinned in the dataset manifest (body radii, ADR 0018).
- T-0062: ADR 0020 scenario schema 2. One epoch; `spacecraft[i]` with masses, state, maneuvers and burns; one
  `forces` list for all (`point_mass`, `third_body`); `ephemeris` names datasets, never paths; schema 1 is
  rejected; JSON by extension through `serde_json` with `float_roundtrip` (without it 30 % of doubles misread);
  `apsis-io` depends on `apsis-sim` and `load` builds the `Plan` and forces; the CLI writes one file per
  spacecraft (changes ADR 0012's single file). ADR 0009 is marked amended.
- T-0066, T-0067: `apsis_sim::snapshot::{write, read}` per ADR 0019 (`postcard` added, serde `rc`). Tests:
  restore bit-identical after every sample of a three-spacecraft run with a burn; every bit flip, truncation,
  wrong version and changed plan or forces rejected; a pinned-bytes unit test guards `VERSION`. Mutation
  testing was not rerun after the worker removed the one comparison with two missed mutants. Not yet reachable
  from the CLI.
- T-0068, T-0069: `Ephemeris::radius` (first `RADII` value of `pck00011.tpc`, m) and the PCK as third
  argument of `Ephemeris::load`; errors `PckKernel` and `NoRadius`. A file with no radii at all (a binary
  kernel passed as the PCK, which `anise` reads as empty) is a `PckKernel` error.
- T-0064, T-0065: `EventFunction::max_check` and sampling in `Propagator::locate` (ADR 0018 amending 0011):
  the step is cut into equal parts no longer than `max_check`, and the first part with a sign change is
  bisected; the default (infinite) is bit-identical to before. Validated: first validation found the tests
  blind to a part count taken from the end time instead of the step length; a second-step case was added.
  Known limits: a tiny positive `max_check` gives a huge part count, not an error (`Eclipse` returns a fixed
  60 s); only the first sign change in a step is reported; Rk4 dense output is cubic Hermite (2 s off on a
  600 s step of an e = 0.3 orbit).
- T-0070, T-0071: `apsis_core::event` (ADR 0018): `Discs` (penumbra, umbra, shadow fraction), `Shadow`,
  `Eclipse` as an `EventFunction` with the apparent Sun and `max_check` 60 s. Validated. Against CSPICE
  `gfoclt` with a light-time-corrected Sun: all 60 LEO boundary times and the 4 GEO ones within 1e-5 s (the
  reference's trust; holds for those two orbits); shadow fraction against `mpmath` to 1e-13; 93 mutants, none
  missed. Lead decision beyond the ADR: an annular eclipse gives the area ratio b^2/a^2. Known limits: the
  Sun is looked up at t - tau in the segment's axes, wrong by about 2 deg if rotating axes are ever allowed
  (J2000 only today); eclipses are located by tests calling `locate`, the run loop does not yet (carried).
- T-0072, T-0073: scenario schema 2 (ADR 0020) in `apsis-io` and the multi-spacecraft CLI. `parse(text,
  Format)` and `load` (TOML or JSON by extension) build `Scenario { plan, forces, mu }` and check it with
  `Run::new`; spacecraft with masses, maneuvers and burns; `point_mass` and `third_body` forces; `ephemeris =
  { kernels, gm, pck }` by dataset name (`pck` is a lead addition to the ADR). The CLI writes
  `<out stem>.<name>.<ext>` per spacecraft and a `final <name>` line each. Fixtures: `leo-24h.toml` (schema 2),
  `geo-pair.toml` and `.json`. Known limits: the `apsis-io` commit alone does not build (the CLI follows in
  the next commit); samples do not carry propellant mass to the output files; `Scenario` has no serialisable
  force description, which ADR 0019's snapshot digest needs.
- T-0074: `scenarios/lunar-orbit.toml` (Moon-centred, Earth and Sun as third bodies) and `mars-cruise.toml`
  (Sun-centred, Jupiter, Venus and Mars as third bodies, one maneuver); a CLI test validates and runs every
  file in `scenarios/`. The two orbits are illustrative: no reference trajectory is compared.
- T-0076: ADR 0022 snapshot, resume and replay from the command line. A recorded run is the scenario plus
  the trajectory files and snapshots of `apsis run`. `--snapshot-every <s>` writes `<stem>.<k>.snp`; `--from`
  resumes and rewrites each trajectory whole (first k samples, then the resumed ones); `apsis replay` re-runs
  from the start or a snapshot and compares bytes, writing nothing. `Scenario` gains `physics: Physics` (force
  terms with their GM, dataset hashes) for the snapshot digest. Prototype: output after a mid-burn snapshot
  and a resume in a second process is byte-identical to the whole run; an edited force list or mass is refused.
- T-0075: ADR 0021 state events in the run. Detectors per spacecraft (`Detector { id, function }`), passed
  to `Run::new` and `resume` like forces; they observe and never cut a step, so samples and checkpoints are
  bit-identical with and without them; `locate` returns every sign change with its direction; records
  (`StateEvent`) are delivered by `next_sample` and read through `Run::events`; order is state event,
  scheduled events, sample; the checkpoint and snapshot `VERSION` are unchanged (resume retakes the step and
  drops delivered roots). Prototype: 64 of 64 eclipse events against `gfoclt`, 1392 of 1392 resumes identical;
  4 detectors cost a factor 26 in speed (60 s sampling). Restarting at a root waits for Phase 3 radiation
  pressure.
- T-0077, T-0078: `Scenario::physics` (ADR 0022): `Physics { forces: Vec<ForceTerm>, datasets }`, built in
  the same pass as the force models; tests pin its `serde_json` text for `leo-24h` and `geo-pair` (a failure
  means the snapshot digest changed: bump `snapshot::VERSION`). The last refactor (helper restored, lint
  allow removed) merged on the gate and the worker's hand-checks, after the reviewer's APPROVE of the form
  before it.
- T-0079, T-0080: `Propagator::locate` returns every sign change of the last step in time order with its
  direction, `Vec<(f64, bool)>` (ADR 0021 amending 0018). Validated; the first element is bit-identical to the
  old result. Known limit of the mutation run: the 22 whole-body mutants of functions returning the `Res`
  alias do not compile (cargo-mutants writes `Res::new(..)`), so no return-a-constant mutant runs in
  `propagator.rs`; the validator covered them by reasoning.
- T-0081, T-0082: state events in the run (ADR 0021): `Detector`, `StateEvent`, `Run::events`, a `detectors`
  argument on `Run::new` and `resume` (`&[]` at every existing call site). Detectors observe only: samples and
  checkpoints are bit-identical with and without them. Three validation rounds; resume bit-identical in 7
  probe plans (three integrators, depleted burns, maneuvers on and just before samples, chained resumes);
  eclipse events delivered within 1e-5 s of `gfoclt`. Lead decision beyond the ADR: the first `next_sample`
  call that returns `None` advances the whole world to the plan's end, as `finish` does (the first version left
  the orbit at the last sample with propellant from the end). Side effect: when a sample falls in a segment's
  first step, a checkpoint's `step_start.h` is 0.0 instead of the first step size; old snapshots restore
  identically, `VERSION` stays 1. Not yet reachable from the scenario file or the CLI.
- T-0083, T-0084: `apsis run --snapshot-every <s>` and `--from <stem>.<k>.snp`, and `apsis replay <scenario>
  --record <stem>.<ext> [--from <snp>]` (ADR 0022). Output after a resume, also mid-burn in a second process,
  is byte-identical to the uninterrupted run in CSV and binary; replay reports the first differing sample;
  an edited mass or force list, a damaged snapshot and a short or missing record are refused. 53 mutants,
  none missed. Worker's choices where the ADR is silent: `--speed` with `--from` paces from the first
  resumed sample; with `--snapshot-every` as well, the next snapshot is the first interval multiple after the
  last kept sample.
- T-0085: ADR 0023 Earth orientation. ITRF93 (orientation 3000) from NAIF's combined Earth BPC, new dataset
  `earth_bpc` (measured to 2026-08-06, predicted to 2126), in the `kernels` list of `Ephemeris::load`;
  `Lookup` outside coverage; propagation stays in J2000 axes; `Ephemeris::rotation` for forces and ground
  tracks; no UT1 in Phase 3; WGS 84 geodetic through `anise`. Budget: 0.25 m at the surface, 1.7 m at GEO
  against IERS 2010 in the measured span; predicted epochs carry 10 to 55 m at the surface, so tests use
  measured epochs and operations load a newer kernel. NAIF moves the file to `a_old_versions/` at each
  yearly reissue: the manifest url must follow (sha256 unchanged). Ecliptic axes stay refused.
- T-0087: `earth_bpc` pinned in `datasets.toml` (31 MB, fetched and verified against the pin); five datasets.
- T-0086: ADR 0024 state events and propellant in scenarios and output. A top-level optional `detectors`
  list (schema stays 2) observing every spacecraft; `<stem>.events.csv` from every run; trajectory format
  version 2 with `propellant_kg` at the sample epoch (readers read 2 only); `SpacecraftCheckpoint::propellant`
  and detectors in the digest, so snapshot `VERSION` 2; a spacecraft named `events` is refused. Prototype:
  every file byte-identical after a mid-burn resume, 56 events, mass within 1 ulp of m0 - mdot t.
- T-0088, T-0089: Earth-fixed axes (ADR 0023): `FrameId::EARTH_ITRF93`, `Ephemeris::rotation`, ITRF93 in
  `state` and `transform`, `geodetic` on WGS 84 through `anise`. Validated against CSPICE `sxform`, `pxform`,
  `xf2rav` and `recgeo` at 23 epochs 1962 to 2026: matrix within 3.8e-14, angular velocity 7.6e-19 rad/s,
  states 3.4e-14 relative; a 20-point LEO ground track against CSPICE alone. `Lookup` outside coverage and
  without the kernel (no IAU_EARTH fallback). Known limits: `Epoch::from_et_seconds` (hifitime 4.3.2) lands
  up to 60 ns off far from J2000, so tests build epochs with `from_et_duration`; mutation testing covered
  18 of 122 mutants (104 unviable, the `Res` alias item below).
- T-0092: `Shadow` derives `Serialize` (no encoding test: `apsis-core` has no `postcard` dev-dependency; the
  scenario tests pin the text instead).
- T-0094, T-0095: `detectors` in the scenario file (ADR 0024): an optional top-level list of eclipse
  detectors, `Scenario::detectors` per spacecraft and `Physics::detectors` in the digest; schema stays 2.
  A scenario's detectors deliver the same events bit for bit as hand-built ones. Refused at
  `detectors[i].eclipse.{ephemeris,body,name,shadow}`; a spacecraft named `events` is refused. The CLI
  still passes no detectors to the run.
- T-0090, T-0091: propellant at each sample (ADR 0024): every sample's world carries
  `(p0 - mdot dt).max(0.0)` from the segment start; `SpacecraftCheckpoint::propellant` (last field); snapshot
  `VERSION` 2. Validated twice: the closed form, resume bit-identical, segment ends bit-identical to before.
  Known: after a depletion stop the tank holds 0 to mdot x 1 ns (ADR 0016 truncates the stop to the
  nanosecond), exactly 0 only when p/mdot is a whole nanosecond. Lesson: a hand probe that fails the fmt step
  never reaches the tests; probes must be formatted first.
- T-0093: ADR 0025 Earth gravity field. Own normalised Cunningham V/W recursion in `apsis_core::gravity`
  (no crate: satkit caps at degree 70, brahe is 212 crates, geopotential allocates, nyx-space is AGPL); one
  model from J2 to any degree and order; dataset `egm2008` (ICGEM `.gfc`, tide-free, its GM and radius for
  the coefficients only); the field starts at degree 2 and the central term stays in `PointMass` with DE440's
  GM. Prototype against Orekit 13.1.9 and 40-digit mpmath: 8e-16 at degree 2 to 4.2e-15 at 70 x 70; 7.6 us
  per call at 70 x 70; a 24 h LEO run 156.5 ms against 0.44 ms for point mass. Open: the manifest licence
  string is the architect's wording (no licence statement found from NGA or ICGEM); `Ephemeris::rotation`
  costs 1.04 us and 3 allocations per call in `anise`, 94 % of a J2 run. Lesson: an ADR contract with five
  decisions and three measured cases overran the architect's turn limit; ask for fewer measured cases.
- T-0096, T-0097: trajectory format version 2 (ADR 0024): `propellant_kg` as the last CSV column and an f64
  at byte 56 of 64-byte binary records; writers take and readers return `SpacecraftState`; version 1 files
  are refused. The CLI writes, resumes and replays it; replay's comparison includes the propellant.
- T-0098: `egm2008` pinned in `datasets.toml` (252 MB, fetched and verified against the pin); six datasets.
- T-0101, T-0102: the events CSV (ADR 0024): `write_events_csv`, `read_events_csv`, `EVENTS_VERSION` 1,
  `TrajectoryError::UnknownName`. Lead decisions where the ADR is silent: header `# apsis-events <version>
  <centre> <orientation>`; `rising` as `true` or `false`; names in the spacecraft and detector columns.
  Lesson: a limit raised on `main` does not reach a model branch stacked on its test branch; rebase the test
  branch first, or merge through the train (the worker rebuilt its branch on `main` and verify's scope
  check then failed; the train's own rebase and gate passed).
- T-0099, T-0100: `apsis_core::gravity` (ADR 0025): `Harmonics::read_gfc` and `acceleration` (normalised
  Cunningham recursion, no allocation, finite on the pole axis, degrees 2 and up) and the `GravityField`
  force (R^T field(R r), NaN outside the Earth kernel). Validated: recursion re-derived from Montenbruck and
  Gill; fixtures from Orekit 13.1.9 and 40-digit mpmath, confirmed by a third independent script to 1e-15
  at 4 x 0, 4 x 4 and 20 x 20 (not repeated at 70 x 70); tolerances 2e-15 to 1e-14; 24 h J2 node regression
  within 2e-4 of first-order theory. Lead decision: records must be in strictly increasing (degree, order),
  else `Record` (the worker had removed the check to clear a missed mutant). Known limits: every line after
  the header must be a `gfc` record (time-variable fields are refused); the force ignores the segment's
  axes (scenarios accept J2000 only); fixture files carry no generation date; the 6e-5 pole-drift allowance
  in the node test is an estimate.
- T-0103, T-0104: state events from the command line (ADR 0024, last step): the CLI passes the scenario's
  detectors to the run and always writes `<stem>.events.csv`; `--snapshot-every`, `--from` and `replay`
  cover it; after a mid-burn resume in a second process the events file and every trajectory are
  byte-identical to the whole run's. Lead decisions: the stdout of `apsis run` is unchanged; `replay` prints
  `identical <stem>.events.csv <N> events` last and compares the file even without detectors; a missing
  events file is an error for `--from` and `replay`; with `--from`, replay verifies only what comes after
  the snapshot (samples from k, events after the cut): an edit before it is not seen, a full replay sees it.
  **ADR 0024 is complete: the Phase 2 loose ends are closed.**
- T-0105, T-0106: `gravity_field` in the scenario's `forces` (ADR 0025): `{ gravity_field = { degree, order
  } }` beside `point_mass` for central body 399, from `egm2008` fixed to ITRF93; `ForceTerm::GravityField`
  (last variant) and the dataset hash in `Physics`. A scenario's run equals the hand-built library run bit
  for bit at 2 x 0 and 8 x 8. Lead decisions: `order` defaults to `degree`; no snapshot `VERSION` bump (the
  ADR noted one: the new variant is last, so no existing digest changes); refusals at `forces[i]` or
  `forces[i].gravity_field.<key>`. One accepted untested line: the `GravityError::Io` mapping (a read
  failure after a successful open).
- T-0108: `scenarios/leo-gravity.toml`: 3-day LEO, 20 x 20 field, Sun and Moon, umbra and penumbra
  detectors; 4321 samples and 182 events through the binary.
- T-0107: ADR 0026 ground stations and access. A station is a WGS 84 point and a minimum elevation;
  `Access` is an event function (geometric elevation minus the mask, no light time, no refraction,
  `max_check` 60 s); scenario `stations` and `{ access = { station } }` detectors; `DetectorTerm { name,
  kind }` so snapshot `VERSION` 3; line of sight between spacecraft deferred to its first consumer (a
  detector sees one track); ground tracks stay with consumers (`transform` then `geodetic`). Prototype
  against CSPICE `gfposc`: 7 of 7 passes, starts and ends within 1.1e-7 s. Left out by decision: light time
  (6.4 to 7.7 ms per boundary at LEO, sign by link direction) and refraction (2.0 to 3.4 s; equal to a lower
  geometric mask).
- T-0109: a 3-day LEO arc against Orekit 13.1.9 (`crates/apsis-io/tests/orekit_arc.rs`, generator and
  fixtures beside it; validated). Point mass plus EGM2008 20 x 20: largest difference 3.5 cm, 1.0 cm at the
  end; with Sun and Moon 3.6 cm and 1.05 cm; velocity 3.9e-5 m/s. Almost all along-track, once a day, not
  growing: Orekit's IERS 2010 ITRF against the BPC's ITRF93 (7.2 mm with the BPC rotation put into Orekit).
  Test tolerance 0.1 m and 1.2e-4 m/s at 433 epochs. Orekit side in GCRF (EME2000 is 0.15 m further off:
  the kernels' J2000 is ICRF-aligned). **Known limit, found by the validator:** Apsis integrates a
  geocentric orbit in TDB seconds; the comparison is at equal elapsed seconds. At the same physical
  instant (TDB against TT drifts 72 to 85 us over the arc) the two would be about 0.55 m apart
  along-track. A decision for Phase 5 (real timestamps), or sooner if the user asks.
- T-0110, T-0111: `apsis_core::access` (`Station`, `Access`) and `Geodetic::itrf93` (ADR 0026) against
  CSPICE `georec` (44 points, 5e-8 m) and `gfposc` (Turin, masks 0, 5 and 20 deg: 8, 7 and 6 passes, starts
  and ends within 1e-6 s); elevation within 1e-9 rad; validated. **Fault found and fixed in `geodetic`
  (T-0089):** anise's formula returns NaN near the polar axis (within 0.06 m at the surface, 0.77 m at GEO
  height); a closed-form fallback runs only there (error under 1e-8 m). Lead decision: accepted as a
  departure from ADR 0023's "through anise", validated against the series and the pole rows.
- T-0112, T-0113: `stations` and `{ access = { station } }` detectors in the scenario (ADR 0026):
  `DetectorTerm { name, kind }`, `DetectorKind { Eclipse, Access(Station) }`; a scenario's access events
  equal a hand-built `Access` run bit for bit. T-0114: snapshot `VERSION` 3 (versions 1 and 2 refused by
  number). Lead decisions: a station no detector names is validated but not digested; an access detector's
  name is its station's; stations alone need no ephemeris. Not tested: the Earth's position unavailable
  while the orientation is covered (the pinned datasets cannot produce it); with neither an ephemeris nor a
  known station the refusal is at the ephemeris key.
- T-0115: `scenarios/leo-gravity.toml` gains the station `turin` (5 deg mask) and its access detector:
  through the binary, 4321 samples, 220 events, 38 of them the station's (19 passes in 3 days); the final
  state equals the run without the station. The Orekit arc test no longer filters the shipped file by line.
- T-0116: benchmark rows for the field and the access detector (24 h LEO, DOP853 1e-12): point mass 571 us;
  field 8 x 8 15.6 ms, 20 x 20 21.0 ms, 70 x 70 101 ms; 20 x 20 with Sun and Moon 44.7 ms; one access
  detector 3.76 ms. **Performance item:** 8 x 8 costs nearly as much as 20 x 20: a fixed cost per call,
  most likely `Ephemeris::rotation` (1.04 us and three allocations); drag pays it too (ADR 0027: 29 ms a
  day against 1.0 ms). Lesson: a verify that fails at the size step has compiled nothing: raise the limit
  first, merge only after a full green verify.
- T-0117: ADR 0027 atmospheric density and drag: `Atmosphere` trait on the ITRF93 position and epoch;
  `Exponential` (Vallado Table 8-4, 28 bands, WGS 84 height); `Drag` relative to the co-rotating atmosphere
  with w from `rotation`; `SpacecraftConfig.drag: Option<DragArea>`; scenario `{ drag = { model } }` with
  `drag_coefficient` and `drag_area_m2`; snapshot `VERSION` 4. Prototype against Orekit: accelerations
  within 1.4e-8 relative, one-day decay from 300 km 2.2 mm apart of 1981 m. Open: the table's page and
  table number are unconfirmed against the book (T-0118 checks the values against two sources).
- T-0120: ADR 0028 solar radiation pressure: cannonball force with `RadiationArea` per spacecraft
  (separate from drag), P from the IAU 2015 nominal luminosity 3.828e26 W (4.5404e-6 N/m^2 at 1 au; Orekit's
  and GMAT's defaults are 0.43 % higher, 12.3 m over a 3-day GEO arc), the apparent Sun of ADR 0018 (the
  tools' geometric Sun: 0.13 m), the central body's conical shadow only, no restart at shadow edges (1.64 mm
  in 3 days at GEO against 2.3 times the run time; not yet measured at LEO), any centre; snapshot `VERSION`
  5. Prototype against Orekit given our constant and Sun: 8e-15 in light, 1.9e-10 in penumbra, 0 in umbra.
- T-0118, T-0119: `apsis_core::atmosphere` (ADR 0027): `Atmosphere`, `Exponential`, `DragArea`, `Drag`;
  validated. Against Orekit `DragForce` with the same table: 16 accelerations within 1.55e-8 relative
  (bound 5e-8), one day from 300 km 0.47 mm on the decay and 0.029 m on position. The table is the ADR's
  variant, held by two sources that differ in three rows (Vallado's `ATMOSEXP.DAT`: first base 0.010 km,
  900 km band H 181.045, no 1000 km band); lead decision, the printed book not consulted. Band choice
  exactly on a base is untested by design (the table jumps there).
- T-0123: ADR 0028 amended: a step ends on each shadow edge. T-0121 measured a LEO day 0.65 m from Orekit
  without restarts; the study showed both tools converge to one arc within 0.2 mm, the error being the step
  that crosses an edge (not reduced by the tolerance: 1e-11 to 1e-15 gives 7.1 m to 1.2 cm). The force
  declares its edges, the propagator retakes a crossing step to end on the edge; nothing stored, restore
  bit for bit at 1358 checkpoints. LEO 2.0 mm (1.9 of it the Orekit fixture's own error), GEO 0.013 mm;
  cost 37.5 to 66 ms a LEO day. Rejected: step caps, Orekit's restart from dense output (6.6 cm).
- T-0124: `SpacecraftConfig.drag: Option<DragArea>` (last field), snapshot `VERSION` 4.
- T-0125, T-0126: drag in the scenario (ADR 0027): `{ drag = { model = "exponential" } }`,
  `drag_coefficient`, `drag_area_m2`, `ForceTerm::Drag` (last variant, no `VERSION` change),
  `AtmosphereModel`. A two-spacecraft run and a run across a burn equal hand-built runs bit for bit. Lead
  decisions: both keys required of every spacecraft with drag and refused without it (coefficient checked
  first); Earth centre and `earth_bpc` needed, point mass not. Mutants mostly unviable (`Res` alias): 18
  hand probes, all caught after one test was added for drag's place in the force list. Lesson: a sum with
  one large term before or between two small ones is the same in every bit in either order; an order test
  must add the small terms first.
- T-0129: `scenarios/leo-drag.toml`: two spacecraft from one 300 km orbit for a day, areas 2 and 20 m^2,
  point mass, 8 x 8 field and drag; through the binary 1441 samples each, final radii 6676.35 and
  6671.99 km. **Drag is complete: library, scenario, shipped scenario.**
- T-0127, T-0128: a step ends on a force's edges (ADR 0028, amended twice): `ForceModel::edges`, private
  `EDGE_MARGIN` 1 ms in `propagator.rs`; an accepted step crossing an edge is retaken to end on the first,
  for every method and both directions; `Checkpoint` unchanged and restore bit for bit (each restart sets
  the crate's first step from the checkpoint: the ADR prototype did not, and its restored runs failed).
  **An edge less than the margin before the segment's end is left uncut** (validator's finding: a cut a few
  ulp before the end left a last step under the crate's `1e-14 * h_prev` check: `StepSizeUnderflow` in the
  whole run, not in a restored one). No-edge cost +1.2 % instructions on the dop853 point-mass case.
  Accepted equivalent mutants: force.rs:41, propagator.rs 155, 260, 278, 280, 294 (the search window), 299.
  Known limit, older than this: the crate's stiffness counters are not in `Checkpoint` (they decide only
  whether a stiffness error is raised). Lesson: a test of a step-size rule must run the adaptive methods,
  not RK4 alone; the reviewer approved what the validator's own probe broke.
- T-0132, T-0133: station masks and availability in `apsis_core::access` (ADR 0030): `Station { location,
  mask, availability }` (no longer `Copy`), `Station::min_elevation(azimuth)`; 15 of 15 masked events
  within 1e-6 s of CSPICE `gfuds`; a one-point mask is the old uniform mask bit for bit; windows turn events
  into contacts; a NaN mask term stays NaN inside a window. Access benchmark unchanged (4.0 ms). The
  scenario still builds one-point masks; a snapshot with an access detector made before this is refused as
  `PlanMismatch` until the `VERSION` bump of the keys task.
- T-0121, T-0122: `apsis_core::radiation` (ADR 0028): `SOLAR_LUMINOSITY`, `RadiationArea`,
  `SolarRadiation` with the centre's penumbra and umbra as edges (60 s `max_check`); `event.rs` shares
  `pub(crate) apparent_sun`, `shadow` and `Shadow::of` with `Eclipse`, whose values are unchanged. Against
  Orekit 13.1.9 with our pressure and apparent Sun: light 1e-13 relative, penumbra 1e-9, umbra zero; 3-day
  GEO arc within 0.1 mm, one-day LEO arc (60 edges) within 5 mm, where it missed by 0.65 m before steps
  ended on edges. Known: no test has a step spanning a whole shadow pass (the 60 s value is pinned by
  assertion only).
- T-0135: `SpacecraftConfig.radiation`, snapshot `VERSION` 5 (versions 1 to 4 refused).
- T-0137, T-0138: radiation pressure in the scenario (ADR 0028): `"solar_radiation"` in `forces`, any centre
  with radii or the Sun; `radiation_coefficient`, `radiation_area_m2`; `ForceTerm::SolarRadiation` (last
  variant, no `VERSION` change). A two-spacecraft GEO run across 6 shadow edges, a run with drag as well and
  the force's place in the list equal hand-built runs bit for bit. The key checks are one function shared
  with drag. Not testable through a scenario: the Sun's radius missing (every pinned `pck` has it). Untested
  order: which key is named when the ephemeris is missing and the spacecraft keys are bad too. Lesson: the
  separation of two GEO spacecraft under different SRP swings with orbit phase (0 to 3 km over 36 h): bound
  the peak, not the end.
- T-0141: `scenarios/geo-radiation.toml`: two GEO spacecraft, three days in eclipse season, areas 20 and
  400 m^2; through the binary 433 samples each, 6 umbra and 6 penumbra events each, final separation
  23.4 km. **Radiation pressure is complete: library, scenario, shipped scenario.**
- T-0134: the dataset `space_weather` pinned. T-0136: Orekit fixtures for the drivers (two leap-second rows
  hold the ADR's values). T-0139, T-0140: `apsis_core::space_weather::{SpaceWeather, Drivers,
  SpaceWeatherError}` and `time::utc_day` (shares `utc_label` with `format_utc`): all 58 fixture rows exact;
  99 mutants, none missed. Validator's finding, fixed and pinned: `span()` returned UTC-scale epochs
  (ADR 0003: ET inside; `end - start` was 27 s short). Decision: no tolerance at slot boundaries; the slot
  is the UTC time of day exactly. Lesson: an epoch built by adding elapsed time to a UTC midnight is not on
  a UTC boundary (4.8 us off): build test epochs from UTC labels.
- T-0142, T-0143: station `mask_deg` and `availability_utc` in the scenario (exactly one of
  `min_elevation_deg` and `mask_deg`; a strict private pair type, since serde's pair accepts a third TOML
  item); snapshot `VERSION` 6. Events equal a hand-built `Access` run bit for bit.
- T-0146: `scenarios/leo-stations.toml`: one site as a flat mask, a terrain mask and the terrain mask with
  two booked windows; through the binary 7, 8 and 4 passes in a day. **Station masks and availability are
  complete: library, scenario, shipped scenario.**
- T-0151: the integrator moved from `Plan` into `SpacecraftConfig` (ADR 0031, step 1); `restore` gives each
  track its own; two spacecraft with different integrators in one run equal each alone, bit for bit, also
  after restore; snapshot `VERSION` 7 (version byte, digest and checksum changed, the body the same).
- T-0145, T-0147, T-0148: `apsis_core::atmosphere::{Activity, Weather, Nrlmsise00}` on `nrlmsise00` =0.2.0:
  the 17 published cases exact; Orekit at 28 points with constant activity (4.2e-8, the ITRF difference)
  and 16 on the pinned record (5e-8); validator VALID. No fixture sits on a height where the model steps
  (160, 200, 240, 250, 300, 320, 450 km: 2.8e-4 at 300 km). Longitude and solar time enter only through
  sines and cosines, so their range does not matter.
- T-0152: the dataset `mar099s` pinned (ADR 0032's hash and size).
- T-0156: Orekit fixtures for the milestone arc, `orekit_arc_{srp,drag,all}.csv` (the generator still gives
  `field` and `full` byte for byte). Effect at the end against the same orbit without the force: srp 104 m
  (3 d), drag 140 km (300 km, 1 d, constant activity), all 447 km (400 km, 3 d, the record through the
  2024-05 storm; SRP alone 64 m). Orekit differs only by ITRF against ITRF93 (density 3.9e-8, air velocity
  4.7e-10); its own error is 3 mm. The 300 km orbit crosses the model's 300 km step each revolution; Orekit
  needed a minimum step of 1e-6 s at the record's 3 h steps. The Rust tests follow the NRLMSISE-00 keys:
  notes in `/home/davidyoung/claude-scratch/apsis-lead/T-0156-report.txt`.
- T-0154, T-0155: `Ephemeris::load` refuses an SPK segment not in J2000 or of a type anise does not
  evaluate (`EphemerisError::Segment`); `Body` and `Ephemeris::with_bodies`. Phobos and Deimos against
  CSPICE from four centres: bit-identical over 112 rows; a type 13 kernel loads and matches. Validator
  VALID. Known limits: non-zero bytes in unused summary slots refuse a usable kernel; a corrupt summary
  block is skipped; of the supported types only 2 and 13 are loaded in tests.
- T-0153: fidelity profiles in the scenario (`profiles`, a spacecraft's `profile`; `Physics::forces` one
  list per spacecraft; names not digested); snapshot `VERSION` 8; `scenarios/constellation-profiles.toml`
  (one precise spacecraft, three on a survey profile). Reference: the same physics written out, bit for
  bit. 95 mutants, none missed, after a dead lookup the one survivor pointed at was deleted. **Fidelity
  profiles are complete.**
- T-0157: NRLMSISE-00 in the scenario (`model = "nrlmsise00"`, on the record or with the three constants;
  a run outside the record's span refused; an unused profile gets key checks only); `ForceTerm::Drag`
  gains `activity`; snapshot `VERSION` 9; `scenarios/leo-storm.toml` (the May 2024 storm on the record and
  on constants: 323 km apart after three days). Measured: across a 3-hour ap jump at 400 km the record
  takes 114 steps against 106 with constants, so `Nrlmsise00` gives no edges. **NRLMSISE-00 is complete:
  library, scenario, shipped scenario** (the Orekit arc is T-0158).
- T-0159: minor bodies in the scenario: `ephemeris.kernels` by name or `{ path, sha256 }`, `ephemeris.bodies`,
  `Physics::bodies`, datasets digested by bytes; snapshot `VERSION` 10; `scenarios/mars-phobos.toml` (48
  Mars umbra events, no Phobos eclipse in two days). 46 mutants, none missed. Left from ADR 0032: the
  coverage check inside the run (start and end only today). An unusable segment is refused at
  `ephemeris.kernels`, not at the kernel that holds it.
- T-0158: the milestone arcs in the gate: `orekit_arc.rs` compares Apsis with Orekit under radiation
  pressure (3.6 cm of a 104 m effect), drag at 300 km (0.32 m of 140 km) and everything through the 2024-05
  storm (10.4 m of 447 km) at rtol 1e-12; tolerances 0.1, 1 and 30 m, the last two being Apsis's own error
  across density jumps, to be tightened by ADR 0034's edges. Validator VALID.
- T-0161: `Ephemeris::covers(body, start, end)`: a central, third or eclipse body whose kernels leave a gap
  inside the run is refused at validation (ADR 0032's rule), conservatively; centres are followed, a cycle
  of centres is not covered. Fixtures `minor_bodies_{gap,cycle}.bsp`.
- T-0164 (the user's): no host paths in fixture headers, generators (placeholders after path options) or
  ADRs (`<scratch>/`).
- T-0165 (the user's request): `README.md`.
- T-0162, T-0163 (ADR 0034; ADR 0028 amended): NRLMSISE-00's density jumps are integrator edges (`Jump`,
  `Atmosphere::jumps`; snapshot `VERSION` 11), and a step that crosses any edge ends on its near side and
  restarts on the far side. orekit_arc at 1e-12: drag 0.035 m (was 0.32), storm arc 0.043 m (was 10.4).
  Convergence against 1e-15 over 6 h within 2.1 mm at 1e-11 to 1e-13. Evidence:
  `/home/davidyoung/claude-scratch/apsis-T-0163/measured.txt`.
- T-0166: all five Orekit arcs in `orekit_arc.rs` hold one tolerance, 0.1 m and 1.2e-4 m/s (measured 3.5 to
  4.3 cm). Dropping the midnight and three-hourly edges fails the one-day drag arc at 0.128 m.

**Phase 1 is complete.** Its milestone holds in the gate: Earth-orbit trajectories against the analytical
solution and Vallado, and Earth-orbit and interplanetary N-body trajectories against an independent
extended-precision reference on the pinned DE440 kernel.

## In progress

**Two tracks (user, 2026-12-24: "start working on the interface now", beside Phase 6, "like a proper
little engineering team").**
- **Engine track**: the rest of Phase 6, in the order below (margin, attitude control in the run, launch,
  milestone ADR 0055).
- **Interface track**: Phase 7. Decisions first, two architect tasks, each owning only its ADR: T-0354
  (ADR 0057, viewer architecture: the boundary to the engine, time, determinism, modes, requests to the
  engine side) and T-0355 (ADR 0058, the rendering stack: pins, `f64` precision and `big_space`, the cost
  in the gate, headless testing, assets). Read and accept both, then scaffold `apps/apsis-viewer` (the
  first task owns the root `Cargo.toml` lines ADR 0058 gives).
- **The user's bar for the interface (2026-12-24)**: investigate the state of Rust user interfaces,
  frameworks, packages and component libraries thoroughly and offload as much as possible to maintained
  work at a very high standard; do not accept web design's conventions because they are standard: this is a
  simulator (Universe Sandbox is close in kind). To check by name: https://github.com/anomalyco/rune and the
  Zed team's GPU-accelerated UI framework (GPUI). So, before ADR 0058 is accepted, three more architect
  tasks, each owning one file: T-0356 (`docs/research/ui-frameworks.md`: the two named projects and the
  field, from primary sources, dated; the combinations worth a spike), T-0357
  (`docs/research/ui-components.md`: maintained crates per need and per host, and what is left to write),
  T-0358 (ADR 0059, interaction design from a study of simulators, framework-independent, with the element
  list). T-0355 writes ADR 0058 as *proposed* with the Bevy stack measured as one candidate; the lead then
  opens the spikes the survey names and ADR 0058 is decided on all of it. Nothing is scaffolded before.
- **T-0354 (merged 2026-12-24): ADR 0057, viewer architecture**, read and accepted (with a lead's note: its
  "Bevy app" means whatever ADR 0058 decides). In process on `apsis_net::session::spawn`; the viewer gets a
  whole `Prediction` and moves a `Cursor` over it (nobody paces the engine; seek is a binary search);
  Hermite between samples for display only, with the plan's impulses taken out and put back; out go
  `Input`s only, so the record is the same bytes with a viewer attached (prototype: 20 of 20; a day is
  predicted within one frame). Modes: live in process first, a finished run's files, a remote session last.
  No new crate. Requests to the engine, E1 to E6, and tasks V0 to V7, C1 are in its items 6 and 7.
  **Open now**: T-0359 (mechanic: V0 without any UI dependency, the crate and four empty modules). Then V1
  (interpolation: a test task then the model, owning the crate's `Cargo.toml`), V2, V3, V5 beside it where
  their dependencies are already in the manifest; E2 then E3 in `apsis-net` `session.rs` (free of Phase 6
  but for ADR 0053 T9 on `wire.rs`). E1 goes between tasks on `scenario.rs` (after ADR 0054 T14b), E4 and
  C1 between tasks on the CLI's `lib.rs` (after T14c).
- **T-0358 (merged 2026-12-24): ADR 0059, viewer interaction design, status proposed.** An instrument, not a
  document: one scene, one clock (the cursor), panels docked around it; recorded, live, predicted and draft
  always look different; every edit is a draft the engine computes, shown beside the plan with its margins
  before a deliberate commit; "not computed" is never shown as empty. Studied from 37 sources (documents,
  not the programs run; Universe Sandbox and KSP mostly from developers' posts: their sites refused).
  Four choices, A recommended and taken unless the user says otherwise: tiled panels (not floating over
  the scene); true scale by default with a labelled illustrative mode; the engine's own prediction while
  dragging (not a linear preview); single keys for constant actions and a palette for the rest. 17 elements
  with their hardest requirement and 8 build steps (first: a finished run's trajectory around its body
  with play, rate, scrub and camera). **Its requests to the engine, for an amendment of ADR 0057 before
  steps 5 and 6**: predictions readable as they grow; an event replaced in one input (between `Cancel` and
  `Schedule` the plan has no burn); drafts in a session and over the service; margins as series; `Change`s
  in a `Prediction` (E2); a campaign's spread along time. To confirm by a spike before step 6: 21 ms for a
  LEO revolution's draft (scaled from the benchmark, not measured). The components survey (T-0357) is to
  be checked against its element table.
- **T-0356 (merged 2026-12-24): `docs/research/ui-frameworks.md`**, the frameworks survey, read by the lead
  (sources dated; nothing built or run). What moves the decision:
  Rune (`anomalyco/rune`) is a real GPU UI framework with the broadest headless tooling, but git only (no
  release, no tag), one dominant author, public since 2026-10-22, and it removed `wgpu` on 2026-12-16: no
  existing renderer can share its device, the 3D scene would be written from zero. Not now; look again at a
  first tagged release. GPUI (`zed-industries/gpui` 0.3.0, Apache-2.0, on crates.io) with `gpui-component`
  has the richest panels, but on Linux cannot composite an application's GPU texture (issue #14 open): a
  CPU copy per frame or a fork. A candidate only if #14 lands or the copy measures acceptably.
  The two mature applications nearest to Apsis: Elodin (Bevy + `bevy_egui` + `egui_tiles` + `big_space`)
  and Rerun (eframe + `egui_tiles` + `egui_plot` + own `re_renderer`). Plots at 1e5 to 1e6 points are
  solved by no stack: a decimation step is written here whatever is chosen. Licences: only eframe + plain
  `wgpu` with egui's default fonts off passes `deny.toml` unchanged; Bevy needs MIT-0, egui's fonts
  OFL-1.1 and Ubuntu-font, GPUI 0BSD, CC0-1.0, BSL-1.0 (a decision on the allow list, with ADR 0058).
  **Spikes it names**: A (Bevy + `bevy_egui`; T-0355 is measuring this stack), C (eframe + `wgpu` or
  `re_renderer`), E (GPUI, only if the finish of A or C is judged too low). To open after ADR 0058 is
  read: spike C on the same scene and measurements as A.
- **T-0359 (merged 2026-12-24): `apps/apsis-viewer` exists**: the crate, `lib.rs` with four empty modules
  (`command`, `cursor`, `interpolate`, `source`), a `main` that says there is no interface yet; no
  dependency. Lesson: a contract that adds a workspace member or a dependency owns `Cargo.lock`.
- **T-0357 (merged 2026-12-24): `docs/research/ui-components.md`**, the components survey, read by the lead
  (nothing compiled; figures are the authors'). Bevy is the only host with a 3D scene to buy; under egui
  one renderer (`re_renderer`); under GPUI and iced the scene is written here. Written here under every
  host: planets (ellipsoid level of detail, night lights, rings, eclipse shadows), the mission timeline,
  plot decimation, the instrument theme, label declutter. Bevy's third-party crates lag (`big_space` only
  0.14.0-rc.0 for 0.20; `bevy_polyline`, `transform-gizmo-bevy` at 0.19; `bevy_egui` holds egui at 0.36).
  Licence traps: Bevy `screenrecording` links x264 (GPL), OFL-1.1 fonts, Hipparcos and Gaia CC BY-NC.
  Assets with sizes and licences in its section 4; imagery needs an optional group in ADR 0007's manifest
  (`verify` fetches everything pinned), and maps wider than 8192 px must be tiled. **For the user with
  ADR 0058**: whether HYG and NASA's star map clear ESA's non-commercial term; Yale BSC has no licence line.
- **User's decision (2026-12-24) on star data and legal questions**: include the HYG catalogue and the Yale
  Bright Star Catalog. Legal and terms questions do not block building: the user reviews all of them after
  v1 of Apsis is built and tested (it is not being sold). So data-licence doubts are recorded here, not
  waited on. **Legal register, for the user's review after v1**: HYG 4.4 (CC BY-SA 4.0; derived from
  Hipparcos, whose ESA terms are non-commercial); Yale BSC 5 (no licence stated on its page); NASA Deep
  Star Maps 2020 (built from Hipparcos-2, Tycho-2, Gaia DR2); ETOPO 2022 (citation given, no licence
  line); Solar System Scope textures (CC BY 4.0, attribution); every dataset still gets its `licence`
  field in ADR 0007's manifest. This does not change `deny.toml`: crate licences stay gated, and any
  line added to its allow list is decided with ADR 0058.
- **T-0355 (merged 2026-12-24): ADR 0058, rendering stack, status proposed**, read by the lead. Accepted
  whatever the stack: item 2 (camera-relative positions by hand, one `f64` to `f32` function in `view.rs`,
  no `big_space`: 3.7e-4 px against 5.4e-2 px from 10 m; reversed infinite depth; trajectories in anchored
  pieces), item 3 (workspace member, the interface behind a feature `gui`, off by default; `xtask` turns
  it on by what a branch changed; `deny.toml` needs `[graph] all-features = true`), item 4 (tests without
  a screen, no image comparison, a by-eye list in the merge report), item 5 (two NASA textures in
  `datasets.toml`; flat colour and graticule when absent). **Open: item 1, the UI and 3D layer.** Bevy
  (A) measured for pins, licences (needs `MIT-0` and a fonts exception), precision and build (cold build
  2.7 times the CPU, 6 to 13 % per merge that leaves the viewer alone); not measured: frame time, plot
  cost, pointer focus. **Spikes A and C open real windows on the user's desktop: asked the user when to
  run them (2026-12-24); not dispatched.** Its tasks: T1 (lead's tooling: `xtask` and `deny.toml`, before
  T5), T2 `view.rs`, T3 `plot.rs`, T4 datasets, T5 on wait for the stack.
  Noted from it: `serde` 1.0.229 pinned on `main` is yanked (`cargo deny` warns; 1.0.230 is out): a
  mechanic task on the root `Cargo.toml` when no other task owns it.
- **T-0360 (merged 2026-12-24): the viewer's `Cursor`** (`advance`, `seek`, clamped to the span, rate kept
  at an end); 6 unit tests, no missed mutant.
- **T-0363 (merged 2026-12-24): `plot::reduce`**, each pixel column's first, lowest, highest and last point,
  gaps kept; reviewed (2 findings fixed), 26 of 26 mutants caught. **T-0364 (merged)**: the cursor's
  `# Panics` note from the batch review.
- **Open on the viewer**: T-0361 + T-0362 (interpolation, tests then model, stub in `tasks/T-0362.stub/`;
  T-0361 owns the crate's `Cargo.toml`; tests reviewed, 4 findings fixed; model dispatched).
  Next, each waiting for a file: `view.rs` (ADR 0058 T2, after T-0363 for `lib.rs` and T-0362 for
  `Cargo.toml`), datasets (T4), `source.rs` (V3), `command.rs` (V5), T1.
- **User's decision (2026-12-24): the user looks at the interface only after v1 is finished, not before.**
  So the lead chooses the stack on measurements, judges the look from screenshots kept at each build
  step, and takes ADR 0059's four recommended choices (A) as decided until v1. Spikes open: T-0367 (A:
  Bevy + `bevy_egui`) and T-0368 (C: eframe + `wgpu`, and + `re_renderer`), each to
  `docs/research/spike-<k>.md`, offscreen where they can. **Windows: the user (on Hyprland) allows them in a hidden workspace
  only**: `hyprctl dispatch exec "[workspace special:apsis silent] <command>"`, never shown, never
  focused, closed after; this holds for every later task that runs the viewer. **When both spikes have a basic UI, the
  lead sends the user their screenshots (the spikes keep PNG files in their scratch directories) and the user
  gives general guidance** (2026-12-24, refining "only after v1"); the stack is decided after that. Then the lead decides ADR 0058 item 1 and the `deny.toml` lines, does T1
  (`xtask`, `deny.toml`), and opens T5.
- **T-0361 + T-0362 (merged 2026-12-24): `interpolate::world_at`**, ADR 0057 V1: 14 reference tests against
  1 s runs of the engine; VALID at the second validation (the first: a maneuver the run skipped was taken
  out, 75 m; rule and limits now in ADR 0057 item 2: skipped maneuvers, RTN axes at tb, a rule-driven mode
  change inside an interval until E2, a single RTN impulse up to 0.52 m over its bound).
- **T-0367, T-0368 (merged 2026-12-24): `docs/research/spike-a.md` and `spike-c.md`**, read by the lead with
  their screenshots (`/home/davidyoung/claude-scratch/apsis-T-0367/shots/scene-1080.png`,
  `apsis-T-0368/shots/plain-1080.png`), **both sent to the user 2026-12-24 with three questions (the look
  of the 3D views; tiled or floating panels; density): the stack is decided after the user's guidance.**
  The lead's reading: C with plain `wgpu` is the leaner base (current egui 0.38, 541 packages against 650,
  first build 1.5 times today's against 2.7, fonts exception only, own line shader with real dashes; `re_renderer`
  is out: it copies the trajectory per view per frame and has no dashes); A gives lighting, materials
  and later atmosphere but holds egui at 0.36, its pointer guard fails for docked panes, its dashes look
  solid. Under both: body, timeline, 3D handle, uncertainty tube are written here; a pyramid of extremes
  for panning a 1e6-point plot is written here (`reduce` each frame costs 10 to 12 ms). Hyprland here has a
  Lua configuration: the hidden-workspace rule is `hl.dsp.exec_cmd(cmd, { workspace = "special:apsis
  silent" })` (the spikes' `window.sh`), and it covers a process's first window only. Scratch: T-0368's
  directory holds 44 GB of build trees: clear them once the stack is decided, keep sources and pictures.
- **Resumed 2026-12-24 after the pause** (the machine was restarted in between). T-0372 merged (E1:
  `Scenario::ephemeris`, on the gate alone: for the next batch review). T-0370 merged (`view.rs`: `to_render`,
  `Eye::project` and `ray`, `clip` with reversed infinite depth, picking, `scaled`, `rebuild`; 9 tests within
  0.01 px of `f64`, 120 mutants none missed; reviewed, one comment fixed). T-0371 merged (`source.rs`: `Scene`, `Shown` with
  `predicted`, `Live`; 8 tests, the stale one a unit test that holds `poll` on the old prediction; reviewed,
  no defect in how `poll` holds its `watch::Ref`s). T-0373 merged (V5 `command.rs`: `Command`, `Submitted::step`, `State`,
  `pick`; reviewed, three untested paths closed: a full channel at an edit's cancel, a refused cancel,
  `Closed`). **Every stack-independent viewer module is merged**: `cursor`, `interpolate`, `plot`, `view`,
  `source`, `command`. T-0374 merged (E2: `Prediction::changes` and `last`, and the events of the
  last partial step: an engine defect older than the task, `Prediction::events` lacked what `apsis run`
  writes there; reviewed, five items fixed). Open: T-0375 (E3: `Question`s to a session, a third thread;
  reviewed before merge) and T-0376 (E4: `apsis_io::record`, moved from the CLI's `lib.rs`).
  **Follow-up, from T-0373's review**: hifitime 4.3.2's `Epoch::round` and `Duration::round` are wrong for
  negative values with a fraction of 0.5 s or more (-7.5 s gives -7 s; read in its source); the one
  engine use, `apsis-net` `catalogue.rs:102` on `Epoch::now()`, is unaffected. To do when no task owns
  the files: a rounding helper in `apsis-core` `time.rs` (the viewer's `pick` has the right integer
  form), `catalogue.rs` and `command.rs` on it, and `clippy.toml` banning both methods, with a line in
  an ADR as ADR 0056 did for the SVD. Then E2 then E3 in
  `apsis-net` `session.rs`, E4 and C1 on the CLI's `lib.rs`. Waiting on the user: guidance on the two spike
  screenshots, then the lead decides ADR 0058 item 1.
- **PAUSED FOR A RETROSPECTIVE (2026-12-24), at the user's request**: "This work is taking unnecessarily
  long... the current agent types and loop is very inefficient... pause development and testing to do a
  full thorough dev retrospective". `docs/research/retro-2026-12-24.md` has the record, the causes and
  proposals A to H; **nothing in it is applied and no work is dispatched until the user decides.**
  T-0382 (a run loaded, time played) was stopped early with nothing committed: its contract stays in
  `tasks/`, to be rewritten under whatever method is chosen. The settings check below passed in the new
  session; `cargo xtask viewer --picture <file>` exists (40b6f1a) and `main.rs`'s forms were run by hand.
- **RESUME HERE (2026-12-24): the user restarted the session to load new settings. Nothing is running, no
  task is open, `main` is clean.** First, check the new session has them: `echo $XTASK_WRAP` names
  `background-apsis.slice` and `$SCCACHE_CACHE_SIZE` is `40G`; `systemctl --user show
  background-apsis.slice -p CPUQuotaPerSecUSec` is `16s` (the user's cap, 16 of 32 threads); the `sccache`
  server's cgroup (`cat /proc/$(pgrep -x sccache)/cgroup`) is in `background-apsis.slice`: if it is not,
  stop it and start it with `systemd-run --user --scope --quiet --slice=background-apsis.slice -- sccache
  --start-server` (cached compiles are charged to the slice that started the server). The lead's own heavy
  commands use `--slice=background-apsis.slice`.
- **CPU load, the user's request, done so far** (`docs/research/dev-cpu.md`, T-0381, merged: 52 % of the
  CPU logged was not Apsis; of ours, mutants 20 %, the gate's tests 15 %). Applied: a commit `verify`
  passed is not verified again (`target/xtask/verified`, so the stop hook and an unmoved merge skip it);
  `debug = "line-tables-only"`, none for dependencies (the whole gate passed with it in T-0380's merge:
  493 s wall, 1670 CPU s, cold); mutants at 2 jobs and 8 compile tasks; the simplifier verifies once and
  makes nothing under five lines; the stop hook runs in the capped slice; the user set `CPUQuota=1600%`
  on `background-apsis.slice`; `XTASK_WRAP` and `SCCACHE_CACHE_SIZE=40G` in `settings.local.json`.
  **Rule until measured otherwise: one building worker and one gate at a time.** Not yet done, in order:
  (a) the stamp is untested in use: on the first task, check the stop hook prints "passed already" and a
  new commit runs the gate again; (b) change 3, `SCCACHE_BASEDIRS` per call with
  `SCCACHE_BASEDIRS_VERBATIM_ENV_DEPS`, tried in a scratch clone before `check.rs` gets it (the architect
  tested another form); (c) change 4, the four slowest tests at merge and batch check only (a policy
  choice, after a and b are measured); (d) change 6, one test program per crate, in a gap between tasks;
  (e) `dispatch` skill: at most two workers with wide gates. Never share a `target` between worktrees
  (false passes, shown).
- **T-0380 merged**: `gui/picture.rs` `render(app, size) -> PNG`, `apsis-viewer --picture <file> [w h]`,
  no window; blends and clears as the window does. Picture: `/home/davidyoung/claude-scratch/apsis-T-0380/
  first.png` (three regions, "no run loaded"). **Next, the lead's**: a `cargo xtask` command that builds
  the viewer and runs `--picture` (no window, no Hyprland), then by hand the three argument forms of
  `main.rs` (11 mutants no test reaches; the reviewer read them and found them right). **Then the first
  drawing tasks** (ADR 0058 T6 to T9, ADR 0059 step 1): load a run by `source::files` from the command
  line, the central body, the trajectory line, the camera, the strip and timeline with real values; each
  ends with a picture the lead looks at and keeps. The first user of `wgpu` types directly, of
  `egui_plot` or `egui_kittest` adds the dependency (ADR 0058 amendment).
- **T-0379 merged (V6)**: `source::files(scenario, &Output) -> (Scene, Shown)`: a finished run's files
  as a frame draws them; a cut run refused by name; an off-grid end in `last`; `least` read by the new
  `apsis_io::record::read_margins`; `Live::open` now passes the scenario's ephemeris. Open: T-0380
  (`gui/picture.rs`, `--picture`; fix round: `Rgba8Unorm` so the picture blends as the window does, the
  window's clear colour, a third test; the lead saw `first.png`, three regions and their texts). Then the
  lead adds a `cargo xtask` command running `--picture`, and runs `main.rs`'s three argument forms by hand.
- **Gate ready for the interface (2026-12-24).** T-0377 merged (the viewer's empty `gui` feature). T1 done by
  the lead: `xtask/src/check.rs` `gui()` (every compile step takes `--features apsis-viewer/gui` when the
  viewer or the whole workspace is in scope; a branch that changed another crate than `apsis-cli` has clippy
  also take the viewer with it), `task.rs` `mutants` with the feature when `src/gui/` changed, `deny.toml`
  (`[graph] all-features`, `BSL-1.0`, the fonts exception: "not encountered" warning until T5). Checked:
  `cargo xtask check -p xtask` and `-p apsis-viewer` pass, three unit tests. **Not yet exercised**: the
  clippy-with-the-viewer path (first `verify` of a `crates/` branch after its rebase: T-0375 or T-0376) and
  `mutants` with the feature. The clippy-with-the-viewer path is exercised (T-0375's verify and merge).
  **T-0375 merged (E3)**: `Question { plan, edits, reply }` and `Session::questions`, a third thread;
  reviewed (isolation, determinism and the `End` guard sound; a deterministic test that a newer question
  abandons the fork it supersedes). **T-0378 merged (T5)**: `apsis_viewer::gui` behind the feature, `App` with
  step 1's three regions (status strip, timeline bar, space viewport), each saying what is absent; eframe
  0.38.1 only (no `egui_tiles`, `egui_plot`, `egui_kittest`, direct `wgpu` yet: their first users add them);
  tests draw through eframe's own path; 307 to 537 packages. **T-0376 merged (E4)**: `apsis_io::record`,
  the CLI on it, `RecordError`; 41 mutants, 0 missed after tests of every file kind; the margins file has
  a writer and no reader (wanted by the files mode). **`cargo xtask viewer [args]`** (the lead's,
  `xtask/viewer.sh`): builds the viewer and opens it only in `special:apsis`, watches and kills only its own
  pid, fails on another workspace, on focus, on an early exit; run on `main`, exit 0, nothing left. It is how
  any worker opens a window. A hidden window does not paint: **pictures need an offscreen render in the
  viewer, the next viewer task.** Batch review of the lead's tooling: CHANGES twice (11 then 4 findings),
  then two more, all fixed (74651e5; the last two were the reviewer's own fixes, applied as written). Open: T-0379 (V6, `source::files`) and T-0380 (`gui/picture.rs`, `--picture`, PNG offscreen; the lead then adds `cargo xtask` running it and looks at the picture). `mutants` refuses a branch that changes
  `src/gui/` and another crate's code: a task does one or the other.
  Lessons: an interim notice ("waiting on its own background work") is not a report, send nobody into
  that worktree; a contract that moves code moves or adds its tests in the new crate; workers keep logs
  in a scratch folder named for their task.
- **STACK DECIDED (2026-12-24), ADR 0058 accepted by its amendment.** The user saw both pictures, found no
  deciding difference, and set the criteria: (1) performance, (2) ease of agentic use. On both: **C,
  `eframe`/`egui` 0.38.1 with `egui_tiles`, `egui_plot` 0.39.0, and our own renderer on `wgpu` 30**; not
  Bevy, not `re_renderer`, not GPUI. Next, in order: T1 (the lead's: `deny.toml` lines of the amendment,
  `xtask` turning the `gui` feature on by what a branch changed, ADR 0058 item 3), then T5 (root
  `Cargo.toml` pins, the viewer's `gui` feature, `src/gui/mod.rs`, the binary), then T6 bodies, T7 lines,
  T8 camera, T9 panels: ADR 0059's build step 1, a finished run's trajectory around its body with play,
  rate, scrub and camera. Every task that opens a window uses the hidden Hyprland workspace, keeps its
  pictures, and the lead looks at them. Scratch build trees of both spikes can go (sources and pictures
  stay).
- **How the tracks work together**: they share `main`, the ADRs and the gate, and never a file: at most
  one open task owns a path. The interface consumes what the engine publishes (samples, events,
  predictions, violations, changes; the session service of ADR 0040). What it lacks becomes a request in
  ADR 0057's list, which the lead turns into an engine-side contract and schedules between Phase 6 tasks
  on the same file; an engine change to a published type names the viewer among the files it owns or
  breaks. A worker never edits the other track's paths: it reports BLOCKED with the request.
- Priority when both want the same file or the machine: rule 6, the engine first.

**State (2026-12-24, later).** T-0352 + T-0353 merged: ADR 0054 T13 + T14, `Quantity::Margin` in the
optimiser, VALID at the fourth validation (20 margin tests; a derivative check before `Converged`, inside
the box, judging only rows that hold the minimum, on the whole row's norm; 4,804 margin plans identical to
the validator's variant; 27,353 plans without a margin bit-identical to before; limits recorded in ADR 0054
item 8). T-0366 merged (T14b: `quantity = "margin"`, `constraint = "<name>"` in `[optimise]`, five refusals;
reviewed, approved; `rewrite` drops `[optimise]` as ADR 0052 has it and keeps `constraints`). T-0365 merged
(`blue_marble` and `moon_color` pinned in `datasets.toml`, hashes as ADR 0058). Open on the engine: T-0369
(T14c, **merged**: `apsis optimise` over a margin, `scenarios/lunar-margin.toml` at 6.349342 m/s, reviewed,
approved; ADR 0054's amendment is complete: engine, file, CLI). Open (2026-12-24), owned paths disjoint:
T-0370 (`view.rs`, ADR 0058 T2), T-0371 (`source.rs`, ADR 0057 V3; owns the viewer's `Cargo.toml`), T-0372
(E1: `Scenario::ephemeris`). Then V5 `command.rs`, E2 then E3 in `apsis-net` `session.rs`, and after E1 on `scenario.rs`, E4 and C1
on the CLI's `lib.rs` (ADR 0057), ADR 0053 T4, ADR 0051 task 5.
- T-0347 (merged 2026-12-24): **`apsis optimise <scenario> --out <file> [--threads <t>]`** (ADR 0052 T5) and
  `scenarios/leo-rendezvous.toml` (the ADR's LEO case: 990.320441 m/s). Exit 0 only for `Converged`; a
  `Stalled` or `Budget` plan is still written; the help states the local optimum, limits in the box, and
  that `Stalled` and `Budget` are not solutions. 1 and 8 threads: the same bytes. Reviewer CHANGES once:
  the temporary `<stem>.partial.<ext>` overwrote an existing file, the input itself if so named; now
  `create_new`, refused and left unchanged. A relative `ephemeris.kernels[i].path` works only from the
  scenario's directory with `--out` there, else refused before the search (`rewrite` parses from the
  current directory: an `apsis-io` change would lift it). Accepted: two speed-only mutants (`workers`
  returning 1; the fork keeping its covariance); no test of a write failing partway. **ADR 0052 is
  complete: T1 to T5.**
- T-0351 (merged 2026-12-24): ADR 0054 "Amendment: the margin as a quantity", read and accepted as
  written. The search runs only the bands its `Margin` conditions name; a solution may sit a tolerance
  under its bound (-3.9e-8 m measured) and `apsis run` then exits 3, so a reserve of two tolerances is
  advised; ties (two passes under one floor, a band's two sides in one constraint) may end `Stalled`.
  Keep `<scratch>/apsis-T-0351/repo`: the ADR cites it.
- **T-0348 (merged 2026-12-24): ADR 0056, no SVD from nalgebra**, read and accepted as written. Cause:
  nalgebra's last 2 x 2 step cancels (open issues 1612, 1650; no release fixes it; 0.35.0 is the newest).
  **The controller on `main` is the worse site**: nalgebra's 3 x 3 path squares the Gram matrix's
  condition, and on valid random thruster couples the pseudo-inverse is up to 97 % wrong (275 of 219 447
  over 1e-3; moments of 1e-4 beside 1 N m are enough); the 71 Gram matrices of `control_law.rs` are fine,
  which is why no test saw it. Targeting's Jacobians: fine on the tests and plans (worst 2.6e-11), wrong
  on random mixed-unit matrices (250 of 200 000 over 1e-9). Both sites move to `symmetric_eigen`;
  targeting's bits move by rounding, no pinned number moves; nothing free and a missed condition ends
  `Stalled` after 12 runs instead of a panic. Rule: one function per crate calls a library decomposition,
  with a unit test asserting the solution on a rank-deficient and a badly scaled matrix. The prototype
  under `<scratch>/apsis-T-0348/` must stay for the ADR's reproduction steps.
- T-0349 (merged 2026-12-24, VALID): **targeting's step by eigenvalues** (ADR 0056 T1): `step` is the SQP's
  `solve` on K = [0 J; J^T 0]. Validator: about 3500 Jacobians against exact and 50-digit answers, errors
  at conditioning level; all 26 540 plans converge as before, x moved by at most 3.1e-8 a component (1.4e-6
  on the nonlinear set); still no `Converged` over 1e-5 m/s above the exact optimum; nothing free and a
  missed condition ends `Stalled` after 12 runs (600 plans, `main` panicked). 26 of 56 reference solves keep
  their bits; no test changed. Nonlinear `Converged` 173 to 171, runs +1.9 %.
- T-0350 (merged 2026-12-24, VALID): **the controller's pseudo-inverse by eigenvalues** (ADR 0056 T2).
  The defect was real through the public API: thruster couples of moments 1, 1e-4 and 2e-4 N m, pulses
  exactly (0.5, 0.4, 0.3) s, `main` gave (0.500, 0.397, 0.239). Validator: 894 random controllers through
  `command` against 50-digit `mpmath`: none over 1e-6 relative (before: 13, three over 1e-3, worst 0.17 s
  of a 1 s period). Existing rows unedited. Lesson: the controller's validation (T-0293) perturbed every
  check of `new` but drew no random valid configurations through `command`; a validator starts with
  hundreds of random valid inputs against an independent reference for every model, not only for runs.
- Lead (ADR 0056 T3): `clippy.toml` bans `nalgebra::Matrix::svd` and `pseudo_inverse`; ADRs 0052 and 0053
  carry an "Amended by ADR 0056" line.
- A worker from an earlier session cannot be resumed unless its agent still answers a message: its work is
  on its branch. Remove the old worktree, amend the contract on `main` with a "Fix round", rebase the
  branch, dispatch a fresh worker told to `git switch` the branch (done for T-0342 and T-0344).
- Waiting on the user: an `origin` remote exists (the lead did not add it; nothing was pushed, the rule
  is local only); station passes under 60 s (ADR 0054's sampling limit) need a decision; whether
  validators are batched like reviews (kept per model so far).
The entries below are in merge order; "Next, in order" near the end of this section is current.

- T-0271 + T-0272 (merged): `apsis_core::ascent`: `Engine::firings`, `Firing::consumed`, `Aero::coefficients`,
  `air` (US Standard Atmosphere 1976 to 86 km) and the plain types of ADR 0051; `standard-atmosphere` =0.1.0.
  Validator VALID; every table value recomputed independently. The table's tolerance is one printed digit plus
  2e-7 relative (the standard misses its own equations by 0.99 of a digit).
- **Resumed by the user (2026-12-18: "continue with plan").** Merged since:
  - T-0270: `apsis_core::attitude` (`Attitude`, `MassProperties::new`, `Inertia`, `InertiaError`; ADR 0049 T1).
    Validator VALID on the second pass: every check of `new` perturbed by hand breaks a named test. Not tested: a
    serialise-and-read-back round trip (`apsis-core` has no serde format among its dev-dependencies; reading goes
    through `try_from`); the order NotSymmetric before NotPositiveDefinite across the two tensors.
  - T-0273 + T-0274: `apsis_core::subsystem` (`Array::power`, `Battery::rate`, `Thermal::rate`, `Sunlight`; ADR
    0050 T1, T2). Validator VALID: the Sun vector against CSPICE to 1e-9, the lit fraction against 30-digit
    `mpmath` quadrature to 5e-8 in the penumbra. Mutants: none missed but `<` to `<=` in `Battery::rate`
    (equivalent at net 0). Lead decision: a unit `normal` is a precondition of `Array::power`. Open in the stub:
    `Array::power` for a zero-length Sun, `Thermal::rate` at a negative temperature. Doc nit not fixed:
    `Sunlight::at` says `None` for a `t` that is not finite, but a Sun-centred frame returns (-r, 1) unchecked.
  - T-0277: ADR 0053 attitude control, read and accepted as written. Sampled controller (period T, command
    held), wheels in closed form, thruster couples with no net force, sensor noise a pure function of (seed,
    stream, id, k), regulator and damper, tasks T1 to T12. Accepted limits: the RCS tank is part of the dry mass
    and stays there as it empties, so mass, drag and radiation never see it (the orbit keeps its bits; the error
    is the tank's share of the mass); the cost (0.1 s a day at 1 Hz) and the Basilisk bounds are estimates, to be
    measured in its T5 and T8.
  - T-0278: ADR 0054 mission constraints, read and accepted as written. Lead decision: altitude is |r| less the
    equatorial radius, as the ADR has it (any centre, no orientation kernel, a closed-form reference), up to
    21.4 km from the WGS 84 height at a pole; the scenario documentation must say so, and a geodetic level is a
    new `Level` variant when a consumer needs one. Its T5, T8 and T14 wait for ADR 0052 T2, ADR 0050 T5, ADR 0052 T4.
- Open: T-0275 + T-0276 (targeting). Tests fixed after review and APPROVED (five unread reference rows dropped,
  the recovery cases named). Model: validator INVALID, back with a new numerics-engineer for three fixes, all in
  the amended contract: angle rows of the Jacobian differenced without the residual's wrap (stalls near a target
  of 0); the forward difference stepping past a variable's `max` (ADR 0052 amended: backward there); a variable
  on an event after the problem's epoch refused by accident (kept, documented, pinned). Then reviewer,
  validator, merge.
- T-0279 (merged, VALID): `Segment::inertia` and `Segment::flight` (last two fields), `Segment::inertia_at`,
  `mass_at` less a firing's `consumed(t)` (the paths without a firing keep their bits), the default no-op
  `ForceModel::torque`; snapshot `VERSION` 16. 27 mutants, none missed. 269 lines against 200 set (95 of tests,
  60 of literals in 24 files, 16 of the snapshot pin). **Performance item:** `Segment` is now 328 bytes (over
  clippy's 256-byte pass-by-value limit: `tests/drag.rs` `presenting` takes `&Segment`); it is copied into every
  `SpacecraftCheckpoint` and `Rhs`. Measure the point-mass benchmark before the launch track adds more.
- T-0275 + T-0276 (merged, VALID on the second pass): **targeting**, `apsis_sim::optimise` (ADR 0052 T1's first
  half): damped minimum-norm Newton over a box, controls `DeltaV`, `Duration`, `Epoch`, `Start`, `Pointing`.
  The rendezvous case: 32 evaluations. The validator's two faults, both fixed and pinned: angle rows of the
  Jacobian were differenced without the residual's wrap (-6283 for 1.03e-3 near a true anomaly of 0), and the
  forward difference stepped past a variable's `max` (ADR 0052 amended: backward there, forward kept in a box
  narrower than h). A variable on an event after the problem's epoch is refused with `BranchError::Outside`,
  documented. **For ADR 0052 T4 (the scenario):** an `AtLeast` or `AtMost` bound on an angle is compared with the
  [0, 2 pi) value, so a negative bound means something else: define the range or refuse it; a first guess
  outside the box is not checked by `optimise`.
- T-0280 (merged): `Checkpoint::attitude: Option<RawAttitude>` (q raw, rate, h), last field; `restore` refuses a
  checkpoint with an attitude until T-0284; snapshot `VERSION` 17. `Checkpoint` grew from 360 to 432 bytes
  (computed, not measured).
- T-0282 (merged): `apsis_core::control`, the thirteen data types of ADR 0053, no logic. Lead decisions: `Drive`
  lives here, not in `propagator.rs`; `ControlError`: `Value` a number or a count, `Axis` an axis, a quaternion
  or parallel align axes, `Span` actuators not spanning three axes or I_dry - S not positive definite, `Gains`
  bandwidth times period over 0.5 or the dump thresholds. Next: the pair ADR 0053 T1 (`tests/control_law.rs`:
  the ADR names no test of it, so the contract must list them: the law by hand, the allocation and its
  clamps, the targets, the measurement from given z, `drive`, the refusals of `new`) and `Controller`.
- T-0281 (merged): **ADR 0051 amended, "the force"**: the thrust axis from pitch and azimuth in the local geodetic
  axes at the current position, turning with the Earth (0.08, 0.57, 3.80, 3.79 m from NESC SIM 4 at its four
  epochs; frozen at the pad: 13 km); thrust less back-pressure, clamped at 0; drag and lift from Mach and
  alpha; `Impact` the WGS 84 height. Not shown: geodetic against geocentric vertical (NESC is on the equator; a
  hand case at 30 deg north is the only check); pitch knots are kinks, not edges. Its task 4 is now 4a and 4b.
  For its task 7: `run.rs` must drop rising `Impact` roots. The NESC file is under
  `/home/davidyoung/claude-scratch/apsis-T-0281/data/` (not in the repo until T-0285 commits its rows).
- T-0285 + T-0286 (merged, VALID): **the ascent force**, `apsis_core::ascent::{Ascent, Impact}` (ADR 0051 4a,
  4b). Hand cases within 1e-15; NESC SIM 4 body forces within 1.21e-6 (bound 1e-3, SIM 4's air being 3.7e-4
  off US76); the validator fetched the NESC file again (same hash) and recomputed six rows to 1e-8. 115
  mutants, none missed. ADR 0051 amended twice more: no lift within 1e-12 rad of alpha 0 or pi
  (`try_normalize(1e-12)`: sin(pi) in f64 left a spurious direction with the full C_L), and L of the supersonic
  case is 416819 N. `Impact` wraps `Drag`'s `Edge` at height 0 (`Edge` and its fields are `pub(crate)`).
  Unit tests in `ascent.rs` cover what the reference tests missed (Mach with more than one row, a pitch knot
  after 0 s, the 86 km edge). **Limit:** `Ascent` keeps its 86 km edge when `flight` is `None`, so a spacecraft
  with the force and no flight (a separated part) is not bit-identical to one without the force. Where air
  sets the force the tests hold 1e-10, not 1e-12 (`geodetic` is good to 1e-7 m of height). No test has a pitch
  table of one knot.
- T-0283 + T-0284 (merged, VALID): **attitude in the propagator** (ADR 0049 T2 and T4): the split integration,
  `Propagator::attitude`, `PointMass::torque` (gravity gradient). Measured against the bounds: torque-free rate
  1.73e-12 rad/s (5e-12), precession 5.48e-10 rad (2e-9), separatrix 2.79e-10 rad/s (2e-9), momentum 1.58e-12,
  energy 1.19e-12 (1e-11), Basilisk [BN] 7.05e-9 (2e-8), rate 1.79e-11 rad/s (3e-11), position 1.18e-4 m
  (1e-3). Without an attitude: +0.04 % instructions on `dop853_1e-12`, +0.33 % on `rk4_10s`, not traced to a
  line. Mutants: 36 caught, 55 unviable, 12 timeouts (8 hang the attitude loop; 4 accepted as equivalent:
  a product or quotient by a sign, a comparison differing only at equality). Not measured: what the 15
  attitude tests add to the gate (each hourly row is a fresh run). Weak: the sub-step tiling unit test holds
  almost by construction.
- T-0287 (merged): `SpacecraftConfig::mass_properties` and `SpacecraftState::attitude` (last fields),
  `WorldError::Attitude` (one without the other), 48 literals, snapshot `VERSION` 18, a new `LEO_DIGEST`
  (test renamed `leo_digest_is_pinned`). Nothing reads the fields yet. 255 lines against 180 set.
- T-0289 (merged): `Axes::Body`, refused by name at every site (`apply`: `ManeuverError::NoAttitude`; the
  propagator: `InvalidConfig`, its engine match `unreachable!` behind `restore`; the scenario: "body axes need an
  attitude"; the OPM writer: `CcsdsError::ManeuverFrame("BODY")`), and `ImpulsiveManeuver::to_inertial`.
  `jacobian` checks the epoch before the axes (review found a `Body` jacobian skipping it).
- T-0288 (merged): ADR 0053 "Amendment: the controller": `new`, `command` (steps a to e), `drive`, 13 named
  tests. `command(&self, at: &Sample, state: &mut ControlState)`; `Sample` carries the held command.
- T-0290 + T-0291 (merged, VALID): **attitude in the run** (rest of ADR 0049 T7). Lead decisions: a segment's
  inertia is `mass_properties.at(propellant at its start)`; its checkpoint starts from the stored unit attitude
  with h 0, so q is renormalised only where a segment starts; samples and `finish` read `Propagator::attitude`;
  the sample at the plan's start is the stored attitude bit for bit; a sample on one of the spacecraft's own
  event epochs is taken after the event. No encoded type changed (`VERSION` 18). A 24 h point-mass run without
  attitude: +0.0003 % instructions. Not done: scenario keys, trajectory columns, the wire.
- T-0292 + T-0293 (merged 2026-12-19, VALID on the sixth pass): **the attitude controller**,
  `apsis_core::control::{Sample, Controller}` (`new`, `command`, `drive`), ADR 0053 T1 to T3. 14 tests,
  72 refusal rows, worst error 5.7e-15 against 1e-12; 12 missed mutants, all equivalent. Every operand,
  comparison and arm of `new` was removed in turn (106 lines: 101 fail a named row, 5 equivalent;
  `<scratch>/apsis-T-0293/perturb.md` with its harness `perturb.py`). The decisions made on the way are ADR
  0053's item 6. One model defect was found by the added rows (a NaN station position accepted).
  Open from it, for the contracts of ADR 0053 T4 (run) and T11 (scenario): each needs a refusal test that a
  control without `mass_properties` never reaches `command`.
- Lesson: cargo-mutants never mutates `new`. Reading a constructor for untested checks took a validator five
  passes and still missed lines; removing every operand in turn with a script found the rest in one. So the
  model contract of anything with a checking constructor asks for that table (one line per operand,
  comparison and arm, the row that fails), and the test contract sizes about 1.5 rows per check, each side of
  each tolerance. Open tooling: move the harness into `cargo xtask` so it is not rewritten per task.
- T-0294 (merged): `Branch::configure` refuses (`BranchError::Spacecraft`, before any write) a config that adds
  or removes `mass_properties`; it panicked before (found by the T-0291 validator).
- T-0295 + T-0296 (merged, VALID; the first merge failed on the race below, the second passed): **the joint 13-state segment of a body-axes burn** (ADR 0049 T5 + T6), its
  own state type chosen in `restore`; other segments +0.0007 % instructions. The force is (q / |q|) *
  `Thrust::force` (the contract said q as integrated; the validator accepted the normalised form); thrust
  exerts no torque; refused without an attitude or with `phi`; the engine's `Body` arm on the 6-state path is
  `unreachable!` behind `restore`. Six bounds of `tests/body_burn.rs` are regression bounds at 10 to 20 times
  the measured error: if one trips with no code change, loosen it toward the ceiling derived in its comment.
  `apsis-sim` still refuses or fails a body burn: next contract.
- Tooling, cause found: `twin_milestone` and `events` write under `CARGO_TARGET_TMPDIR`, which is per
  worktree. A worker's stop-hook verify and the lead's merge verify in the same worktree then share
  `twin-milestone.rec` (seen three times: unsupported version, 476 and 461 of 516 inputs; the third failed the
  T-0296 merge). Until `xtask` refuses a second run in one worktree: merge only after the worker's last
  notification, and check `pgrep -fa xtask` first. The lead's merge command must end with the merge's own exit
  code, not a `grep`'s: a failed merge once read as exit 0 and was recorded as merged.
- Lessons: a field added to a widely built struct costs 5 lines for each one-line literal (rustfmt reflows it)
  and about 20 for a pinned byte array (T-0279 269 against 200, T-0287 255 against 180). A test file is sized
  by cases, not names: T-0292 was 13 names, about 40 cases, 545 lines against 340 set. An ADR whose model is
  given in under about ten lines needs its "as a procedure" amendment before the test contract (0051, 0053).
- T-0299 + T-0300 (merged 2026-12-19, VALID): **body axes in the run**. A body impulse is applied as
  `to_inertial(&q).apply` with the attitude at the end of the arc that reaches its epoch (jacobian I, so a
  covariance is allowed); a body burn's segment carries its thrust as given (this already worked); `InvalidPlan`
  when a run is built or resumed (so also at `Branch::start`) for a body event without an attitude and for a
  body burn with a covariance. 12 lines in `run.rs`. Scenario files still refuse `axes = "body"`.
- T-0301 (merged 2026-12-19): **subsystem fields** (data part of ADR 0050 T3). `SpacecraftConfig::subsystems`,
  `SpacecraftState::subsystems`, `SpacecraftCheckpoint::subsystems` (values at `step_start`),
  `WorldError::Subsystems` from `World::new` (one without the other, a part without its value or the reverse,
  a mode out of range; after the attitude check), `Run::new` and `resume` refuse a plan with subsystems
  (`InvalidPlan`) until `Run::with_subsystems` exists. Snapshot `VERSION` 19, `LEO_DIGEST` moved. Nothing
  integrates them. Sized 210, landed 336: about 130 lines were rustfmt opening one-line literals. Lesson: have
  a scout count the literals still on one line before sizing a field-adding task.
- T-0297 + T-0298 (merged 2026-12-19, VALID): **`pieces`** (ADR 0054 T1 + T2) in `propagator.rs`:
  `Piece { from, to, at, value }`, `pieces(t0, t1, max_check, least, g)`. Cuts are `roots`' times, the pieces
  tile the span in either direction; `least` refines the least sample by golden section to a bracket under
  1e-3 s and returns its middle if lower (an end is returned exactly); `brackets` and `pieces` share the
  private `parts` helper. Measured: cuts 3.55e-15 s from k pi, least 5.49e-9 above the true one (bound 2.5e-7).
  The reference tests alone still pass with the stop at 4e-3 s: the unit test pinning 21 reads holds it.
  For ADR 0054 T5: with `least` true a piece ending at a root may report a value of 0 or of rounding size and
  the other sign; never read a piece's sign from it.
- T-0302 (merged 2026-12-19): **attitude in scenario files**. `[[spacecraft]]` keys `inertia_kg_m2`,
  `propellant_inertia_m2` (default zero), `attitude = { quaternion, rate_deg_s }`; refusals at their keys
  (one of the keys without inertia and attitude both, non-finite, |q| off 1 by over 1e-6 at
  `attitude.quaternion`, `InertiaError` at `inertia_kg_m2` for either tensor, body axes without attitude, a
  body burn with a covariance); `axes = "body"` accepted with an attitude; `scenarios/leo-tumble.toml`. Files
  without the keys keep their digest. A tensor or quaternion of the wrong shape is a parse error, not `Invalid`.
- T-0303 (merged 2026-12-19): **attitude in trajectory files**, `VERSION` 3 (ADR 0024 amendment): flag byte at
  header offset 18, 120-byte records, seven CSV columns, `AttitudeMismatch`, no reader for version 2. The CLI
  source did not change. Second review found the header read before the version check (fixed).
- T-0305 (merged 2026-12-19): CLI tests of `leo-tumble.toml` (attitude columns, CSV and binary agree, replay).
  **ADR 0049 is complete.**
- T-0304 (merged 2026-12-19): ADR 0054 "Amendment: the tally" (architect): `Fold`, `Tally::{fold, close,
  least}`, margins, sign by `negative` and flips, level, longest, daily, delivery, refusals, tasks. Lead
  decisions on its open points: constraints reach the digest through io's `ConstraintTerm`s in `Physics` (T9),
  no change; no `rising` on `Piece` for now; a level dip under one 60 s part may show only as a negative
  `least` with no violation (known limit: promoting it would make rounding-size values at roots violations).
- T-0306 + T-0307 (merged 2026-12-19, VALID): **the constraint tally** (`apsis_sim::constraint`): `Level`,
  `Limit`, `Constraint`, `Violation`, `Fold`, `Tally::{fold, close, least}`. Lead decisions: `Tally` stores a
  first epoch, the open run, `least` and the window's contact, and derives the window from each piece's start
  (accepted in place of the amendment's item 7 list: calls must tile the plan to the ns, the plan start is ET);
  a from == to piece is skipped entirely, also for `least`; epochs truncate, which floors for t >= 0 only (the
  run gives no negative segment time). Two mutants on the day-window loop time out (infinite loop): the
  refusals of `Run::constrain` (finite, positive L) keep real input out of it.
  Lesson: a "clone gives the same" test of a `Copy` type is a tautology; ask for serialise-restore against
  the uninterrupted run instead.
- T-0308 + T-0309 (merged 2026-12-19, VALID): **constraints in the run** (ADR 0054 amendment T4 + T6).
  `Run::constrain`, `violations`, `least`, `RunCheckpoint::constraints`, `Branch::constrain`; margins in
  `constraint.rs`; snapshot `VERSION` 20. Measured / bound: altitude ends 5.0e-9 / 1e-6 s, worst 1.04e-6 /
  1e-5 m; inclination 1.9e-16 / 1e-12 rad; range ends 2.0e-9 / 1e-6 s; gfoclt edges 6.7e-6 / 1e-5 s (the
  closest); gfposc gap edges 9.3e-8 / 1e-6 s. A run without constraints costs +0.0022 % instructions (about
  18 a sample and one check a step: accepted). Lead decisions: a branch with emptied tallies folds its
  retaken steps whole, a resume with kept tallies drops calls already delivered; Moon-centred segments are
  compared in ET; an interior day-window edge is not tested in the run (the tally's tests cover the split).
  Coverage gaps for T9's tests: the ET conversion of a UTC plan start for `LeastContactPerDay` (a multi-day
  run with a pass over a window edge), and a `Range` constraint whose two segments start at different epochs
  (a maneuver on one spacecraft): today only `sight`'s pair test guards that offset.
  Lessons: tests sized 350 landed at 815 (count cases, worked references and hand-built worlds, not the ADR's
  estimate); a model worker that reaches its turn limit should be told to commit as it goes and to report
  BLOCKED on test defects; hand estimates in an untested reference test fail on the model's first run, which
  is the cheapest review of them.
- T-0310 (merged 2026-12-19): **constraints in scenario files** (ADR 0054 T9). `constraints = [...]` with
  `altitude`, `element`, `range`, `energy`/`data`/`temperature` (parsed, refused by the run today), `gap`,
  `eclipse`, `contact`; `ConstraintTerm`/`ConstraintKind` in `Physics`, serialised only when not empty (old
  digests unmoved); `Scenario::constraints`; the run's refusals found by one `Run::constrain` call at load,
  reported at `constraints`; gap, contact and eclipse get the detectors' ephemeris coverage checks;
  `scenarios/leo-constraints.toml`. Both coverage gaps of T-0309 closed (per-day contact over a window edge
  from a UTC start, 1e-5 s; range across a maneuver against the run's samples, 1e-3 s: an offset error of
  1 microsecond trips it). Accepted: `wh * 3600.0` is unobservable until subsystem levels run (2 missed
  mutants at `scenario.rs:1296`: test it in ADR 0050's run task). Sized 380, landed 696.
  Lesson: ADR line estimates have been low by about two every time this session (T-0301, T-0308, T-0310):
  size from the scout's counts of keys, refusals and tests, and own every file with a literal of a struct
  that gains a field.
- T-0311 (merged 2026-12-21): `Event::Command(SpacecraftId, Epoch, u16)` and `Event::Failure(SpacecraftId,
  Epoch, Failure)`: ordered with the others, refused by `Run::new` and `resume` as `InvalidPlan` (so at
  `Branch::start` and `Twin::fork`), `unreachable!` in the application loop behind that check, named arms at
  every match (no wildcard), on the wire (`Command`, `Failure` messages with their refusals). No snapshot
  change. Lesson: for a new enum variant, the list of match sites comes from a compile, not a search: own the
  whole test tree of every crate that matches on the type.
- T-0312 (merged 2026-12-21): **constraint files and the CLI** (ADR 0054 T10). `run` on a scenario with
  constraints writes `<stem>.violations.csv` and `<stem>.margins.csv` (version 1), prints `<n> violations` and
  exits 3 (`apsis_cli::Violated(n)`) when n > 0; a resume ends with the same bytes; `replay` compares both
  files when the record has them (one of two: refused); `predict` clears constraints; margins compared by
  bytes; `TrajectoryError::MarginsLength`. `leo-constraints.toml` keeps its violation: the shipped-scenario
  test accepts exit 3 for a scenario with constraints. Sized 400, landed 521.
- T-0313 (merged 2026-12-21): ADR 0050 "Amendment: the integration" (architect): the pure core
  `apsis_sim::subsystem` (`Sky`, `Health`, `Sub`, `Bus::advance`, `Bus::at`), rates, substeps (60 s, Simpson
  for E and D, RK4 for T), levels and rules, acts, the orbit feedback, restore (`VERSION` stays 20),
  `with_subsystems`' refusals, tasks T4 to T9 resized. Lead decisions on its open points: a skipped maneuver
  or burn still ends its segment (reference: a zero maneuver there); `Sunlight::at` `None` mid-run gives NaN
  values, not an error, as detectors do (the scenario task tests the loader's coverage refusal for a craft
  with subsystems); the run repeats the file layer's number checks.
- T-0314 + T-0315 (merged 2026-12-21): **the subsystem core** `apsis_sim::subsystem` (amendment T4 + T5):
  `Sky`, `Health`, `Sub`, `Bus::advance`, `Bus::at`, `Change`, `Crossing`, `RunError::ModeLoop`. No run yet:
  `Run::new` still refuses subsystems, commands and failures. 24 reference tests in `tests/bus.rs`, no
  ephemeris. Measured against bound: E 9.9e-10 / 1e-6 J; D 9.3e-10 / 1e-3 bit; cooling 7.57e-10 / 4e-9 K
  (derived 7.5e-10, node time constant 2720 s); T_eq 1.48e-12 / 1e-9 K; crossing epochs 6.23e-8 / 1e-6 s.
  Validator: INVALID twice, then answered. (1) `Failure::Battery(0.0)` made kC = 0 and E grew without limit:
  `hold` now applies both bounds; test fails on the old code. (2) the gate mutant `&&` -> `||` is not
  equivalent (`roots` rejects only a start of exactly 0): test landing on exactly 4e5 J, hand drill fails it.
  Mutants 151 caught of 168; accepted misses: gate `>` -> `>=` (equivalent), act block entered at a cut
  without an act (performance only). Sized 400 + 260, landed 651 + 368.
  Accepted limits: the 1e-6 K thermal bound of the amendment holds only for node time constants long against
  the 60 s substep (314 s gave 3.2e-5 K); the transmitter draws power and heat in contact with an empty data
  store (x does not depend on D); "changes before acts at one epoch" has no f64 tie on the core and is
  tested in the run (T6); `Empty/Full(Temperature)` arms are unreachable but required by the match.
  Lessons: a first run of the model against reference tests found three test defects and the validator two
  gaps the mutation run had labelled equivalent: an equivalence claim needs a proof from the callee's code,
  not from the tests that happen to exist.
- T-0316 + T-0317 (merged 2026-12-22): **subsystems in the run** (amendment T6 + T7): `Run::with_subsystems`,
  `Run::changes`; `new` and `resume` are it with `&[]`. Battery, store and node beside the orbit; a no-thrust
  mode skips and a thruster failure cuts maneuvers and burns; resume and fork bit for bit; `VERSION` stays 20.
  Measured against bound: Basilisk 2.12.2 E 32.5 / 70 J, T 0.00482 / 0.01 K; gfposc data 1.19 / 20 bit;
  sample E 0 / 1e-6 J; change epochs 1.0e-9 / 1e-6 s; +0.0017 % instructions without subsystems.
  Validator INVALID three times, each fixed test first, then VALID (84 rule plans per case, 25284 resumes,
  none refused, E always in [0, kC]): `hold` dropped a NaN rate at a bound (a full battery hid a lost Sun);
  samples inside a substep overshot kC and a displaced branch was refused; a rule firing inside an overshoot
  carried it on (8842 J above kC). Reviewer: a checkpoint's subsystem state was not matched to the config.
  Lead decisions (in ADR 0050's notes): with a checkpoint the run checks the checkpoint's state, not the
  plan's start; `Bus::at` clamps E (D needs none: monotone in a substep), and the state at a crossing is
  `Bus::at`'s; a NaN rate is never held; on a rectilinear path only `rtn` is NaN.
  Accepted limits: a rule plan differs from the same command plan by up to 48 J (no cut at P_n = 0); E set to
  a bound at a rule's crossing reports no `Full`/`Empty`; stations given to a craft without subsystems are
  ignored; a reply of the session does not promise a new prediction. Sized 500 + 360, landed 1050 + 538.
  Lessons: the validator's probes (run past the ephemeris, rule against command plan, resume after every
  sample) found what tests written from the specification did not; give the test author such probes as
  required cases. A decision made mid-task (the start-state check) caused the next defect: ask what a new
  refusal refuses that used to work.
- T-0318 (merged 2026-12-22): `Array::power` keeps a NaN pointing (was 0 W through `max`); the file has no
  other max, min or clamp. Test commit first: it fails the gate alone (not bisectable); next time one commit.
- Next: ADR 0054 T8 (`Level::Subsystem` constraints, test the `wh * 3600.0` scale); io T8 (scenario keys,
  `scenarios/leo-power.toml`, the loader's coverage refusal for a craft with subsystems) and T9
  (`<stem>.<name>.subsystems.csv`, `<stem>.changes.csv`, CLI). Sizes: take the amendment's and double them.
- T-0319 (merged 2026-12-22): the session publishes the estimate before it sends the reply. `main` had a
  test failing 13 of 1200 runs on one core since T-0311; now 0 of 1200, and the order is pinned by a
  deterministic test (a waker on the reply records `has_changed()`; fails 100 of 100 with the order
  reverted). Lesson: a test that reads shared state after a reply needs the order pinned, not a retry.
- T-0320 + T-0321 (merged 2026-12-22): **subsystem levels as constraints** (ADR 0054 T8).
  `Band(Level::Subsystem(q), ..)` on the run's substeps, g from `Bus::at`; accepted iff the run has an
  environment and the craft the part; a jump at an act starts or ends a violation at the act's epoch.
  Validator: INVALID (a worst held flat dated up to 60 s late), then a blocking judgement (a level resting
  exactly on a bound, g == 0, inverted the sign: violations late by up to 270 s or lost), VALID on the third
  pass. Decided: g == 0 is met, a rest starts or ends nothing, a least of exactly 0 is 0.0. The fix adds
  `f64::MIN_POSITIVE` to g and takes it off each piece's value (`pieces` untouched); it drops out for
  |g| above 4e-292. Validator's numbers: 150 random plans, 1169 records, every worst and least bit-identical
  to before the fix, three temperature starts 1 ns later; rest probe 720 runs, 0 lost (was 95), 8 merged
  (rests of 2 to 30 s: the 60 s limit); resume and fork bitwise. Measured: energy starts 0 / 1e-6 s,
  charging ends 1.14e-5 / 3e-5 s, temperature 4e-9 / 1e-6 s, held-worst epochs 1e-9 / 1e-3 s. Cost: no
  constraint -0.0001 %, altitude constraint +0.0031 %, **one energy constraint +82 % instructions** on a
  battery-and-array run (each read of g integrates from its substep's start). Sized 380 + 280, landed
  638 + 115.
  Follow-ups to open: (1) `pieces` in apsis-core at g == 0 for every level (altitude, element and range
  share the flaw, reaching 0 only by coincidence) and the limit stated in ADR 0054; (2) the +82 %: reuse
  the substep states; (3) the comment at `run.rs:497` ("from any other g" holds for |g| above 4e-292).
  Accepted limit: two sign changes inside one 60 s part merge (a 7 s gap between violations vanished).
- T-0322 (merged 2026-12-22): **subsystems in scenario files** (io T8, first half):
  `[spacecraft.subsystems]`, `Scenario::environment`, `Physics::subsystem_stations`, the loader's check
  through `with_subsystems`, the CLI's run, resume and Monte Carlo sites, `scenarios/leo-power.toml`,
  helpers `sun_covered` and `earth_covered`. Mode and rule names limited to `[A-Za-z0-9_-]`; a repeated
  station refused; a craft named `changes` refused (the only file that loaded before and no longer does).
  Reviewer: CHANGES (six items: repeated station loaded, Monte Carlo and `run --from` untested, the
  no-stations skip of the Earth orientation check untested, a test of `Twin`, two duplications), then
  APPROVE. Each refusal drilled by hand. Sized 700, landed 752 with a CLI test file added to `owns`.
  Known and not pinned by a test: `Twin` still uses `Run::new`, so a session on a scenario with subsystems
  edits its plan but gives `InvalidPlan` when it needs a run.
- T-0325 (merged 2026-12-22): **output of a run with subsystems** (io T9): `<stem>.<name>.subsystems.csv`
  and `<stem>.changes.csv`, writers and readers in `trajectory.rs`, written by the CLI's `propagate`; a
  resumed run writes the unbroken run's bytes; `run --from` and `replay --from` now need both files in the
  record. Reviewer: CHANGES (a sample without a state was skipped, shifting later rows on a resume: now
  refused, `TrajectoryError::NoSubsystemState`; four writer refusals untested), fixed, merged without a
  second review (both fixes fully specified). Open: `replay` does not compare the two files.
- T-0324 (merged 2026-12-22): **commands and failures in scenario files** (rest of io T8): `commands`,
  `failures` on a spacecraft, 16 refusal rows; an energy constraint in Wh reaches the run in J, its
  violation at the closed form to 1e-6 s. Found on the way: campaign column names and the Monte Carlo
  `maneuver = j` index counted commands and failures as maneuvers (both fixed, `campaign.rs` added to
  `owns`). Reviewer: CHANGES twice (campaign columns, two untested edges, a doc line; then one simplify
  item), then merged. Limit, from the run not the loader: a command or failure exactly at the run's start
  is refused, a maneuver there is accepted. Sized 380, landed under 440.
- T-0323 (merged 2026-12-22): a subsystem constraint's margin is bounded before it is integrated: one
  energy constraint costs 12.3 % over no constraint (was 82.3 %; 3.4019e9 against 3.0292e9, the validator's
  own counts), none and altitude within 0.02 %. Bit for bit with the run before it. Validator INVALID
  first (`low + width` rounded a width under half an ulp of g away: 1 of 15000 plans, epoch moved 0.24 ms),
  then VALID: both ends of g now come from q's two bounds (monotone rounding); 400000 cases of `certain`
  and 23600 full runs (limits far away, on a store's bound, Phobos, resumes) with 0 lines differing.
  Mutants 79 caught, 0 missed: the seven misses first argued equivalent were all catchable, one sat on the
  defect. Lesson: "only costs instructions" is a claim a counting test can pin. Sized 120, landed 172.
  Not measured: the cost with limits far from the state (more exact reads).
- T-0326 (merged 2026-12-22): **a twin whose spacecraft have subsystems** (`twin.rs`):
  `Twin::with_environment(&'a [Environment])`, `cut()` and `fork()` on `Run::with_subsystems`; an update
  moves the orbit only. Validator INVALID first: `restart` dated past failures 1 ns after the update to get
  round the run's refusal of a failure at its start, so the craft ran whole for 1 ns, crossed a bound and
  fired a rule at kC or repeated `Empty`/`Full` at every update. Decided (ADR 0050, notes after the twin):
  a failure at exactly a run's start is accepted, a command is not; `restart` dates past failures at t.
  VALID then: 200 plans with a failure at the start equal the craft built degraded, bit for bit; 14200
  resumes; 400 other plans unchanged against main; 1197 updates on 300 twins, no change list differs. A
  twin refuses an update during a burn whose mode has stopped thrust (stated limit). Sized 300, landed 380.
  Lesson: the worker worked round a refusal outside `owns` instead of reporting it; the contract said to
  stop. Reviewer approved that version: a reviewer does not replace the validator on state carried over.
- T-0327 (merged 2026-12-22): `a_failure_at_the_start_is_in_force_once_from_the_first_substep` now fails
  with the failure applied twice (E 400000 to 267829 J at the first sample) and when never applied.
- T-0328 (merged 2026-12-22): **sessions on a scenario with subsystems**: `serve` (apsis-net) and
  `replay_session` (CLI) give the twin `&s.environment`; a record on `scenarios/leo-power.toml` replays
  twice to the same bytes; the loader accepts a failure at the run's start and refuses one before it. The
  loader mirrors the run's start battery bound to name the key (two places to keep in step). Reviewer
  CHANGES once (two untested checks, one simplify), then merged. Sized 280, landed 109.
  With this, ADR 0050 is in: core, run, constraints, scenario keys, output files, twin, session.
- T-0329 + T-0330 (merged 2026-12-22): **g == 0 is met for every level of a Band** (altitude, element,
  range, subsystem): the `MIN_POSITIVE` lift is in `Call::new` only, `pieces` untouched. Three rows that
  failed on `main` pass (range leaving 0 under max = 0, 7.77 ms late; altitude descending from its floor,
  13.8 ms in; inclination out of band by a burn, 15.86 ms late). Validator VALID: 24160 constraints never
  exactly 0, 0 differences; 874 of 9602 that read exactly 0 differ as meant (starts later by at most
  7.4 us where the violation is deeper than 1e-6, 108 us where it is 1e-10 deep); a bound equal to the
  level at a sample now agrees with the bound moved by 3e-13 (239 of 800 runs disagreed before). Reviewer
  found what no test could: the moved lift made every read of a resting subsystem level exact, +75 % to
  +104 % instructions on a battery resting on its limit, results unchanged; fixed (`low.abs() < 3.0 *
  (high - low)` in `certain`), +0.012 % now, pinned by a count of exact reads. +0.14 % on a bare two-body
  day accepted (+0.003 % on the campaign benchmark). Sized 260 + 80. Lesson: a cost regression with equal
  results needs a counting test or a measured acceptance item for the path that was moved.
- Tooling done (2026-12-22, at the user's request: the build held the host near full load): `verify` and
  `merge` gate the crates a branch changed and their dependents (nextest `rdeps`), a stacked pair once; a
  path outside `crates/`, `apps/`, `docs/`, `tasks/` falls back to the workspace. Fix rounds merge without
  a second review; small branches without a model merge on the gate and are reviewed in a batch. Batch
  check (`cargo xtask check` on `main` plus the batch review) every five merges or before a milestone:
  **last batch check: after T-0378 (2026-12-24), whole gate ok at 2fef7b8, the first with the interface built; batch review of T-0377 and the lead's tooling commits: CHANGES three times, all fixed at 74651e5; merges since: 4 (T-0376, T-0379, T-0381, T-0380); the whole gate ran in T-0380's merge, a batch review is due after the next.** Reviewers and validators do not
  rerun the gate or mutants; validators start with hundreds of plans. Exercised: T-0331 (docs only, compile steps
  skipped) and T-0330 (filtered tests, the pair gated once).
- T-0331 (merged 2026-12-22, docs only; first merge on the scoped gate, which skipped the compile steps as
  meant): the spread between tolerances is the subsystems' own error, not the orbit's (3.9 mm). E' has a
  kink inside a 60 s substep (array edge-on, n . s = 0, in most plans; P_n = 0; a penumbra) and Simpson's
  error depends on where the steps fall: E off by 8.1 / 543 / 1736 J (median / 99 % / max of 1500 plans),
  up to 3 kJ per grazing penumbra. ADR 0050, "Notes on the spread between tolerances". **Decided: cut**
  (the substep ends at each sign change of nu n . s and of P_n, no `Change`; at least 8 substeps in a
  penumbra piece): E within 1.6 J in the prototype, +21 % instructions on a run with subsystems, none
  without. Not fixed by it: a station pass under 60 s (ADR 0054's limit; 676 s epoch shift).
- T-0332 + T-0333 (merged 2026-12-22, pair, scoped gate): the cut is in `Bus::substep`. On `main` before
  it the new rows failed by 7 to 476 J and missed `Full`/`Empty` events; 23 smooth rows stay bit-identical.
  Validator VALID against the uncut code at 0.25 s substeps, 420 plans: E within 0.83 J (was 1400 J), 11.0 J
  in a grazing penumbra (was 2237 J; the 8-substep rule's resolution, 128 would give 0.30 J), change epochs
  within 0.054 s (was 7.6 s); 200 plans without subsystems unchanged; 12 601 resumes and forks identical;
  `run.rs` bounds still hold. Cost +0.87 % with subsystems (array along R +2.57 %), none without: `advance`
  reads each sky once. Reviewer CHANGES once: the sky cache was quadratic in a step's substeps (10-day step
  6.18e9 instructions, now 0.32e9), fixed with a counting test. ADR 0050, "Notes after the cut". Sized
  420 + 200. Seen and not traced: one plan's D off by 6.5e7 bit on `main` and the branch alike (a station
  pass under 60 s suspected).
- T-0334 (merged 2026-12-23): `replay` compares each `<stem>.<name>.subsystems.csv` and
  `<stem>.changes.csv`, rows as text so the epoch column and the header count; a missing or unparsable
  file is an error that names it. Reviewer CHANGES once (epoch column not compared, no path in a parse
  error, encoding copied), fix round merged on the gate. With `--from`, edits before sample k go unseen,
  as for tracks. Sized 90, landed 119.
- T-0335 (merged 2026-12-23): a subsystem margin read was quadratic in a step's substeps in three places
  (`bounds`' two lookups, `certain`'s pairwise compare) plus the piece search for end reads; all bounded,
  pinned by a counting test (6000 substeps, and 5900 crossings in one step). One energy band over none at
  1500 / 6000 / 24 000 substeps: 2.33e8 / 2.39e8 / 2.48e8 instructions (was 3.45e9 / 1.32e10 / 5.21e10).
  Byte-equal to before over 400 plans, each also resumed. `Sunlight::radii` added, the copy in `run.rs`
  gone. Measured: a band with limits far from the state costs 9.6 % over none on the 24 h LEO run.
  Reviewer CHANGES once (untested tie-break, the piece search, a sort paid by runs without a constraint,
  drivers not described). Sized 140, landed 158. The contract's premise that `suns` is in time order was
  wrong: check such claims with a scout before writing them.
- T-0338 (merged 2026-12-23): a session's `Prediction` and its proto message carry `violations` and
  `least` (ADR 0054 T15). When the run fails (`stop` not empty) `least` is empty and violations still
  open are not listed (chosen, documented). Reviewer CHANGES once. Sized 170, landed under 195.
- T-0336 + T-0337 (merged 2026-12-23): `campaign::record` appends per constraint the least margin and the
  first violation's start (ADR 0054 T11, T12). Tests sized 150, landed 215. T-0337 merged on the gate
  (small); the batch review then found three defects on forked and resumed runs: open below.
- T-0341 (merged 2026-12-23, reviewer APPROVE): the CLI's `monte_carlo` constrains the nominal branch and
  the campaign CSV has `<name>.margin_<unit>` and `<name>.violated_s` per constraint; 20 draws equal
  `apsis run` bit for bit; no constraints, same bytes. `unit` in `trajectory.rs` is `pub(crate)`.
- T-0339 + T-0340 (merged 2026-12-23, VALID): **a fresh tally counts from its fork** (ADR 0054, "Notes
  after T-0340"). The batch review's three defects grew into a rule: a tally emptied at a fork took its
  least margin and violation start from the retaken step before it (10 019 of 27 111 forks on `main`).
  Now the piece is cut at the fork, for every constraint kind; `Campaign::apply` empties tallies;
  `Run::least` gives one entry per constraint given. Carried tallies and runs from the start are
  bit-identical (990 plans, 27 111 resumes and forks). The fork part of `resume_at_every_sample` encoded
  the old rule and was rewritten by the test author. Tests reviewed three times (a row that could not
  fail, an assertion weaker than its comment, the `Range` clip untested). Sized 120 + 30, landed 231 + 74.
  Lesson: a defect list from a review is a symptom list; ask what rule is broken before sizing the fix.
- T-0344 (merged 2026-12-23): **the `[optimise]` table in scenario files** (ADR 0052 T4, first half):
  `Scenario.optimise: Option<Problem>`, TOML and JSON; event indices checked against the loaded schedule
  on two spacecraft with interleaved events. Decided: `at_least`/`at_most` on RAAN, argument of periapsis
  and true anomaly are refused, `equal` on them is stored in (-pi, pi]; a pointing variable on a zero
  delta-v or zero-thrust direction is refused (shared `directed` check with `[monte_carlo]`). Reviewer
  CHANGES once (size, the zero-vector pointing NaN, indices not read from the schedule, an untested
  spacecraft filter, a duplicated lookup), fix round by a fresh worker, merged on the gate. 115 mutants,
  2 missed then caught by hand after a test-only commit. Sized 320, limit raised to 520, landed about 590
  lines with tests and data. Not written: `rewrite` (next task of T4), then T5 the CLI.
- T-0345 (merged 2026-12-23): **`scenario::rewrite`** (rest of ADR 0052 T4): the file with the solved
  schedule and no `[optimise]`, TOML and JSON; its parse gives `solution.events` to the bit (6 million
  sampled epochs exact in a probe); each event lands on its own file entry after a reordering shift.
  `rewrite` re-parses its output and refuses at `optimise` unless the schedule equals the solution's.
  Refused, never written wrong: a solved epoch inside a leap second (no text `parse_utc` takes; lead
  decision), a burn duration with no f64 seconds (from 2^23 s), a maneuver or spacecraft written as an
  array, a solved burn overlapping a later one. Reviewer CHANGES once (4 items), fix round merged on the
  gate. Mutants: none missed. Sized 320, landed 308 Rust lines. **For T5 (the CLI):** `rewrite` calls
  `parse`, so a relative `ephemeris.kernels[i].path` resolves from the current directory, not the file's.
- T-0342 + T-0343 (merged 2026-12-24, VALID on the third pass): **least delta-v** (ADR 0052 T3), the
  feasible reduced-gradient SQP in `apsis_sim::optimise` after targeting. The ADR's one paragraph was not
  enough: its "Amendment 2026-12-23" has eleven items, each pinned by a named test. Validation one found a
  held row never released (a false `Converged` at 1680.44 against 1669.22 m/s) and an edge missed by
  rounding (`Stalled` 88 m/s high); validation two found **nalgebra 0.35.0's SVD returning wrong factors**
  for well-conditioned KKT matrices (2958 of 93 979 solves, up to 19 %; a 5 x 5 pinned as a unit test) and
  inconsistent held rows passing as spent; the validator then found B singular along |dv|. Now: the KKT
  system through `symmetric_eigen` refined once, B floored at 1e-6 of its largest diagonal, a negative gain
  never spent, the solve's residual checked, edges within 1e-9 of the box. Third validation: of 26 300
  convex plans none `Converged` more than 1e-5 m/s above the exact optimum; 17 `Stalled`, 3 `Budget` above
  it; 173 of 240 nonlinear plans `Converged`, each passing an independent first-order check; targeting
  bit-identical to before on 21 540 plans. 34 reference rows; 225 mutants, none missed. Limits (in the
  ADR): a wall the run refuses ends `Stalled` at it (put it in the box); an impulse that should vanish may
  stay at 1e-3 m/s; over-held rows `Stalled` up to 0.63 m/s high in about 6 of 4000 plans; the floor mixes
  units (one plan with pointing and start free went to `Budget`). Sized 280 + 230, landed 374 + 400.
  Lessons: a solver's test rows from closed forms passed a method that was wrong on 1 % of random plans:
  for an optimiser, the validator's exact optimum by enumeration over thousands of plans is the test, so
  give the test author that harness as required cases from the start. A decomposition from a library is
  checked by its residual before it is trusted.
- **Follow-ups from T-0343, to open:**
  1. nalgebra's SVD on `main` (scout): `optimise.rs` `step` (targeting's Newton step and the SQP's
     restoration; never wrong in the validator's runs, a sample) and `apsis-core/src/control.rs` `pinv`
     (a Gram matrix in `command` and `pulses`). A validator measures factor residuals on both matrix
     classes; then either `symmetric_eigen` (the Gram matrix is symmetric) or a residual check. Changing
     `step` moves targeting's bits: decide with the numbers. Check nalgebra issue 1313 and newer releases.
  2. Targeting with no variables and a missed condition panics in nalgebra's SVD (on `main` before T-0343;
     the SQP's nothing-free case is handled).
  3. The floor of B in physical units (item 10's `Budget` plan), if a user meets it.
- Unblocked: ADR 0052 T5 (`apsis optimise`, `apps/apsis-cli`; `rewrite` resolves a relative kernel path
  from the current directory); ADR 0054 T13, T14 (`Quantity::Margin`, in `optimise.rs` and `scenario.rs`).
- Lesson: "small" did not mean safe: the 60-line rule let a branch on carried state merge unreviewed.
  A branch that reads tallies, checkpoints or forks gets its review before the merge, whatever its size.
- Next, in order:
  1. Small, from T-0335: `pieces` in `crates/apsis-core/src/propagator.rs` filters every 60 s part of the
     step once per piece (read, not measured: substeps times crossings); the counting test's
     many-crossings row takes about 5 s, try a smaller case; the benchmark drivers for the subsystem rows
     are described in `docs/benchmarks.md` but not in the repo.
  Then the batch check, ADR 0052 T5, the SVD follow-up, ADR 0054 T13 and T14, ADR 0051 task 5, ADR 0053 T4, ADR 0055 milestone. Sizes: count
  cases; tests for a model landed at 1.7 to 2.7 times my figure three times running: budget rows for the
  defects review will find.
- Tooling done: the mutation run's time limit is 6 times the baseline (was 3: false timeouts with one test
  thread).
- Tooling done (retro, from T-0315): `cargo xtask mutants` caps each process at 6 GB of address space and runs
  the tests of one mutant in turn (a substep-count mutant exhausted the host's memory three times). Not yet
  exercised by a run: watch the first one (T-0317's).
- Tooling to change: the simplifier removed nothing from nine branches this session, test-only or not; drop it
  from the loop unless a branch needed its limit raised for code, not literals.
- **Next contracts to write**:
  1. ADR 0054 T10 (CSV, CLI), then T11 to T15.
  2. ADR 0050 rest of T3 (`Event::Command`, `Event::Failure`, the wire), then T4 tests and T5
     `Run::with_subsystems` (`apsis-sim`), disjoint from 1.
  3. Then one at a time on `run.rs`: ADR 0051 task 5 (launch), ADR 0053 T4 (the controller in the run; refuse
     a control without `mass_properties`).
- Tooling: the reviewer also names, for every branch, early return or `unreachable!` a diff adds, what the new
  path skips (after the T-0289 miss).
- Tooling: the reviewer now adds one line per accept item naming the line that meets it (three approvals after
  two or three tool calls this session; two became CHANGES when asked for evidence). Open: enforce it in
  `stop.py` if a bare verdict comes back again.
- Lessons: (1) a resumed task whose first worker is gone gets a fresh worker in a fresh worktree: remove the old
  worktree first (the branch stays), amend the contract on `main`, rebase the branch so the worker sees it, and
  tell the worker to `git switch` the branch. (2) A reviewer that answers after two tool calls has not read the
  diff: ask for one sentence of evidence per accept line. (3) A solver with a box needs a contract line saying
  that no evaluation leaves it, and a wrapped quantity one saying where every difference of it is wrapped.
- Tooling: cargo-mutants never mutates a function named `new` (confirmed with `--list`), so no earlier mutation
  run tested a constructor's checks. `cargo xtask mutants` now names each file whose `new` changed, to be
  perturbed by hand. Open: do that once for the constructors already on `main` that refuse input:
  `estimate.rs` (`Covariance`), `world.rs`, `sight.rs`, `catalogue.rs`, `run.rs`.
- **Phase 6 started (user, 2026-12-17: "continue the plan (phase 6)").** Decisions first, four ADR tasks
  open, each owning only its ADR file: T-0265 (ADR 0049, rigid-body attitude), T-0266 (ADR 0050, subsystems,
  modes, commands, failures), T-0267 (ADR 0051, launch vehicles and ascent: translational, thrust direction
  from guidance), T-0268 (ADR 0052, optimisation). To write after them: attitude control (0053, needs
  0049), constraint evaluation (0054, needs 0050), the milestone (0055, needs all). Basilisk is `bsk`
  2.12.2 on PyPI. Lead decision for all: a spacecraft without the new parts keeps today's bits and cost.
- **The four Phase 6 decisions are merged (T-0265 to T-0268).**
  - ADR 0049 attitude: q maps body to frame, scalar last in files. Attitude takes its own steps on the orbit's
    dense output after each orbit step, so a coasting orbit keeps its bits; a body-axes burn's segment is one
    joint 13-state system, refused with a covariance. Torque is a default method of `ForceModel`. Against
    Basilisk 7e-9. Tasks T1 to T8.
  - ADR 0050 subsystems: array, battery, storage with downlink, one thermal node, modes, rules, failures;
    integrated beside the orbit, only thrust feeds back; new `Run::with_subsystems`. Tasks T1 to T7. Campaign
    draws of failures wait. T4 reads Basilisk's solar flux from the installed 2.12.2, not from its develop
    branch; the ADR's thermal TOML line writes whole numbers for decimal keys: T6 accepts them or changes it.
  - ADR 0051 launch: every stage, fairing and payload is a spacecraft declared up front, `Attached` until its
    `Separate`; open-loop guidance only; mass stays closed form; one engine group fires at a time (no
    strap-on boosters); branches refuse vehicle parts. Reference: NASA NESC check case 17, 25 m and 0.5 m/s
    (prototype 4.0 m). Dependency `standard-atmosphere` =0.1.0. Tasks 1 to 11.
  - ADR 0052 optimisation: own Newton and reduced-gradient SQP over parallel branches, about 300 lines, no
    crate. A local optimum only: a poor guess gave 5491 against 4231 m/s; the command's help must say so.
    T1 is split into targeting and least delta-v, one test file each.
  - Lead additions to the ADRs' API: `ascent::air(height) -> Option<Air>` and `Aero::coefficients` are public
    so that they can be tested.
- Order of the shared files: `apsis-core` modules first, in parallel (T-0269 declares them). Then one task adds
  `Segment::inertia` (0049 T3) and `Segment::flight` (0051 task 3) together, as both touch every `Segment`
  literal. `propagator.rs`, `world.rs`, `run.rs` and `scenario.rs` take one open task at a time: attitude,
  then subsystems, then launch.
- T-0269 (module declarations) merged. Open: T-0270 (attitude types), T-0271 + T-0272 (engine, tables, US76),
  T-0273 + T-0274 (subsystem models), T-0275 + T-0276 (targeting).
- **Phase 5 started (user, 2026-12-12: "continue with plan").** Decisions first, four ADR tasks open,
  each owning only its ADR file: T-0208 (ADR 0040, service boundary: who owns the live `Run`, how
  updates enter it, what a live session records), T-0209 (ADR 0041, CCSDS OPM, OMM, OEM), T-0210
  (ADR 0042, SGP4 and TEME), T-0211 (ADR 0043, time scale of geocentric orbits against real
  timestamps: T-0109's 0.55 m). To write after them: telemetry ingestion on `tokio` and the filters
  (both need ADR 0040), catalogue download (needs 0041 and 0042), gRPC and `apsis serve` (last).
  `crates/apsis-net` is not created yet: the first task that needs it scaffolds it.
- T-0208 (merged): ADR 0040 service boundary. One process; `tokio` in `apsis-net` only; a session is a
  std twin thread owning the scenario and every `Run`, fed `Input`s over a bounded `tokio` mpsc (1024,
  producers await, nothing dropped), publishing on `watch`. **An update is a new plan** (the world at
  the estimate epoch from `Run::new(..).finish()`, then restart), not `displace`: the new
  `Origin::plan` cancels older predictions. The record (`apsis_io::session`: each input as taken and
  its plan digest) is what replay folds and compares; no wall clock enters. Split into processes only
  when a session publishes under half its forks with every core busy. No prototype. Tasks: (1)
  `apsis_sim::twin` (T-0214, open); (2) `apsis-io` `session.rs` (150 lines); (3) `apsis replay
  --session` (80); (4) `crates/apsis-net` after ADR 0044 (200). ADRs to write: 0044 ingestion, 0045
  filters (`Input::Observe`), 0046 gRPC and `apsis serve`, 0047 catalogue download (after 0041, 0042).
  Lead decision in T-0214, beyond the ADR: a burn firing at the estimate epoch continues in the new
  plan with start t and the remaining duration. Unchecked by the architect: `Run::finish` carrying the
  propagated covariance (an accept item of T-0214).
- T-0209 (merged): ADR 0041 CCSDS orbit messages. **Own code, KVN only** (`apsis_io::ccsds`, about 490
  lines, no dependency): `ccsds-ndm` 0.0.9 read the four annex files right but fails `cargo deny`
  (RUSTSEC-2025-0003 `fast-float` segfault, no fix; -2026-0194, -0195 `quick-xml`; on git main too) and
  accepts nonsense frames and second 60. Numbers enter SI by moving the exponent (one rounding); Apsis
  files re-read to the bit; epochs written as TAI labels. Accepted: UTC, TAI, TT, GPS, TDB (as ET);
  ICRF, GCRF, EME2000 (through the IERS 2010 frame bias, the one conversion). Refused by name: UT1,
  TCB, TCG and others; TEME, TOD, MOD, every ITRF; an RTN covariance. OMM gives `MeanElements` in
  file units for SGP4. Four tasks (T1 tests and Orekit second reader, T2 OPM and OEM, T3 and T4 OMM).
  **Open, the user's: whether the annex examples (no licence stated in the PDF) are committed as
  fixtures**, or fetched as a pinned dataset; T1 waits for it. To settle in the contracts: TEME in
  OPM and OEM now has an id (`FrameId::EARTH_TEME`, ADR 0042) but stays refused unless decided
  otherwise; ADR 0043 may change what "TT" input means for the run, not for the reader.
- CCSDS fixtures (user, 2026-12-12): commit the annex examples, the easiest route; revisit if a licence
  turns up. Open: T-0215 (OPM tests), T-0216 (common KVN layer and OPM, stub committed). ADR 0041's
  T2 is split: OEM is its own pair after T-0216 (it owns `src/ccsds/oem.rs` and `ccsds.rs`), then
  the OMM pair, then the Orekit second reader (it needs Apsis-written files, so it follows the
  writers) with the Orekit-written EME2000 OEM that checks the frame bias.
- T-0211 (merged): ADR 0043 time scales. **An Earth-centred segment advances in TT**: the integrator
  variable stays ET seconds, and the whole derivative (state and Phi) of a segment with centre 399 is
  multiplied by `time::tt_rate` = dTT/dET (hifitime's `NAIF_*` constants; within 3.5e-10 of 1). Epochs,
  samples, events, burn stops, mass flow (3.4e-10 relative) and snapshots stay ET; no version bump.
  Other centres stay TDB; Moon-centred lunar time not decided. Prototype: the field arc against
  Orekit at equal physical instants 0.5552 m before, 0.0350 m after (ET everywhere leaves 0.66 m LEO,
  0.27 m GEO, 0.089 m lunar distance over 3 days). 39 tests in 13 files move. The input boundary is
  ADR 0041's reader, nothing added. Tasks: (1) `tt_rate` (T-0217, open); (2) `tests/edges.rs` to an
  SSB-centred frame (T-0218, open); (3) the switch in one commit: `propagator.rs`, 12 test files, 8
  generators, 15 data files (90 Rust lines, 45 Python), after 1 and 2 and when no other open task
  owns those tests. For task 3's contract: the prototype did not scale Phi (test it against
  differenced runs and `orekit_transition.rs`); measure the cost of the rate in instructions on the
  point-mass benchmark (a sine and two cosines per evaluation); callers of `kepler::propagate`
  comparing with a run pass TT elapsed seconds.
- T-0224 (merged): ADR 0046 remote service API and `apsis serve`. `tonic` =0.14.10 (`codegen`, `router`,
  `server`), `tonic-prost`, `prost` =0.14.6, `tokio-stream` =0.1.19, code generated in `build.rs` by
  `protox` =0.10.0 (no `protoc`, nothing generated in git); **52 new crates** (`router` pulls axum);
  `tokio` gains `macros`, `signal`. Wire to the bit: packed repeated double, single values
  `optional double` (plain proto3 double turns -0.0 into +0.0), epochs `sfixed64` ET ns. The server
  must set `TCP_NODELAY` (without it 1000 submits took 22 to 30 s, with it 90 to 324 ms). `apsis
  serve` listens on 127.0.0.1:50051, no authentication, current-thread runtime. **Changes ADR 0040
  and 0044 (for the scaffold task):** `Session.inputs` is `mpsc::Sender<(Input,
  Option<oneshot::Sender<Result<[u8; 32], RunError>>>)>` (ingestion sends `None`); `estimate` is a
  `watch` of `Arc<(Plan, [u8; 32])>`. Tasks T1 to T4 after ADR 0040's task 4.
- **All eight Phase 5 ADRs are merged (0040 to 0047).** Diagnosis T-0225 (merged, ADR 0043
  amendment): the transition reference's last two rows were Orekit's fault: its harvester's default
  finite-difference density gradient spans an NRLMSISE-00 height step; with `DragForce(..., False)`
  (automatic differentiation) Orekit agrees with Apsis's Phi to 5.2e-9 at all 13 rows; our
  differenced runs agree with Orekit's to 5e-7. Not isolated: both tools' Phi differ from their own
  differenced runs by about 3e-6 (put down to ADR 0036's omitted jump term). Lesson: a bound taken
  from a reference's self-check must first be shown to single out the rows in question; the lead's
  first rule (bound from the harvester's self-check) would have loosened 11 of 12 rows.
- CCSDS OPM pair, validator INVALID (T-0215 fixed, T-0216 with its worker): **the EME2000 frame bias
  was applied in the wrong direction in model and tests** (B takes GCRS to mean J2000; reading needs
  B^T; 5.7 m on G-2); the tests now pin the G-2 position against Orekit's own transform. Also: day
  of year not range-checked; `#[allow(missing_docs)]` and `#[rustfmt::skip]` used to meet the limit
  (removed); the `Res` alias hid mutants. Lesson: a rotation in a contract names its direction and
  comes with one literal from an independent tool; "applied to the state" is not a direction.
- T-0219 + T-0220 (merged): **Earth-centred segments advance in TT (ADR 0043).** `Rhs` holds the
  segment epoch in ET seconds for centre `FrameId::EARTH_J2000.centre`, and scales y' and Phi' by
  `time::tt_rate`, computed once an evaluation; other centres are untouched (pinned by
  `only_an_earth_centred_derivative_moves_off_the_unscaled_one`, and bit-identical to before in a
  scratch driver). 643 tests, tolerances unchanged; Orekit rows are at equal physical instants;
  `orekit_arc.py` builds `DragForce(..., False)` (ADR 0043 amendment), Phi against Orekit 5.2e-9.
  Cost accepted by the lead, **not yet confirmed by the user** (alternative: the rate once a step,
  an approximation): `dop853_1e-12` point mass 4.795M to 8.512M, `rk4_10s` 5.843M to 15.53M (280
  instructions an evaluation, the sine and two cosines); with Phi, RK4 35.22M to 48.11M. The
  Variational path calls the state path on `Rhs { tt_epoch: None, ..*self }`: 44 instructions an
  evaluation dearer than a shared helper, 14 lines shorter. Notes: `tests/burn.rs:103-106` takes
  its expected rate from hifitime's TT rounded to 1 ns (a quarter of the tolerance at its epoch,
  worst case ten times it); Phi differs from differenced runs by 3.2e-6 to 3.7e-6 at 72000 to
  86400 s (ADR 0036's omitted jump term, not isolated). Lessons: a reviewer told only the worktree
  reports the stacked test commits as out of scope every time (overrule); a worker verifies against
  its branch's copy of the contract, so a raised limit reaches it only by rebasing onto main.
  **Unblocked by this merge:** ADR 0045 filter tasks 1 to 6, the SGP4 Orekit cross-check.
- T-0215 + T-0216 (merged): **CCSDS OPM reader and writer**, `apsis_io::ccsds` (`Header`,
  `CcsdsError`, `Opm`, `OpmManeuver`, `read_opm`, `write_opm`; the KVN layer in `ccsds.rs`, private:
  `lines`, `need`, `numbers`, `label`, `meta`, `header`, `frame_bias`, `kv`, `meta_lines`,
  `tai_label`). 410 Rust lines of model, 25 tests, fixtures are the standard's figures G-1 to G-4
  (user: commit them, revisit if a licence turns up). Validator VALID on the second pass (bias
  B^T against SOFA and Orekit to the millimetre). **Follow-ups not done:** (1) for TAI, TT, GPS and
  TDB labels hour 24 and second 60 are read as the next minute or day instead of refused
  (`ccsds.rs` `label`); (2) `MAN_DURATION` is written as f64 seconds, bit-exact to the ns only up
  to about 104 days. Give both to the OEM pair, which touches `ccsds.rs` next.
- T-0226 + T-0227 (merged): **EKF update, two-way range with light time, `Station::inertial`**
  (ADR 0045 tasks 1 and 2): `apsis_core::filter` (`Measurement`, `Observation`, `Update`,
  `UpdateError`, `range`, `process_noise`, `update`), 183 Rust lines, 13 tests, validator VALID.
  Lead decisions beyond the ADR: S not finite or not factorisable is
  `Covariance(NotPositiveDefinite)` before the gate; a non-finite measurement is `Outlier { nis }`
  (the gate is `nis.is_nan() || nis > gate`); zero or negative sigma and an asymmetric `p` are
  preconditions. Accepted gap: a range gate at 9 + 1 ulp is not detected. **Follow-up not done:**
  `posterior_covariance_is_symmetric_in_its_bits_for_strongly_correlated_prior` compares
  `Covariance::matrix()`, symmetric by construction; it can fail only through `Covariance::new`
  refusing an unaveraged P+ (not shown that this prior gives one). Next of ADR 0045: task 3 (Orekit
  range, T-0230), tasks 4 and 5 (`Observe` in the twin), task 6 (Orekit Kalman).
- T-0230 (merged): Orekit two-way `Range` cross-check, `apsis-io/tests/orekit_range.rs`: 62 rows, h
  within 8.2e-5 m (bound 1e-3), H within 2.27e-5 relative (bound 1e-4). Orekit's definition (half
  sum of the legs, dated at reception) rests on its docs and the agreement, not its source.
- T-0231 + T-0232 (merged): **observations in the twin** (ADR 0045 tasks 4 and 5):
  `Input::Observe`, `Twin::new(.., process_noise)`, `Twin::prior`, `RunError::Update`,
  crate-private `Run::transition`; 137 Rust lines, validator VALID on the second pass (30 s pieces
  measured 4.5e-4, 3.2e-4, 3.5e-4 of the noise against the Lyapunov reference; 60 s pieces fail the
  test). **ADR 0045 amended** (validator's finding): at a restart every other spacecraft with a
  covariance and q > 0 takes its own prior, else it would lose the noise gathered since the old
  start. Lead decisions: unknown spacecraft or none with a covariance is `Branch(Spacecraft)`;
  `prior` or `Observe` outside the plan is `Branch(Outside)`; the spacecraft is checked before the
  epoch; q zero, negative or NaN is no noise. Follow-ups not done: no test of a negative q; an
  `Estimate` after the plan end is still accepted while `Observe` there is refused.
- Tooling: `cargo xtask merge` now commits only the contracts it closes (`d636d91`): a contract
  amendment the lead staged while T-0230's merge ran went into its "close" commit (`dd43bda` holds
  the T-0228/T-0229 decisions). Do not stage on `main` while a merge runs.
- T-0228 + T-0229 (merged): **CCSDS OEM reader and writer** (`Oem`, `OemSegment`, `read_oem`,
  `write_oem`; 228 Rust lines of model, 29 tests, fixtures G-11 to G-13; ADR 0041's "G-7 to G-9"
  are OMMs). Validator INVALID twice, VALID on the third pass; both faults were silent acceptances:
  lines outside their section dropped, then a trailing `[unit]` on a data line ignored (a `[m**2]`
  row read 1e6 too large). Rules: every line accounted for; a unit on a keyless line and a repeated
  key (not `COMMENT`) are `Kvn`; hour 24 is `Kvn` in every scale (closes OPM follow-up (1)); the
  header lines are written once by `header_lines`, the covariance rotation is `Meta::covariance`.
  **Follow-ups not done:** (a) `CLASSIFICATION` (header) and `REF_FRAME_EPOCH` (metadata) are
  valid optional keys the OPM and OEM readers refuse as `Kvn`; (b) the OPM reader takes the first
  of a repeated key silently; (c) segments may differ in `TIME_SYSTEM`, which 502.0-B-3 5.2.4.5
  forbids (lenient, epochs still right); (d) `MAN_DURATION` bit-exact only to about 104 days.
  Lessons: an OEM test file needs about 490 lines, not 260 (five limit raises); a raised limit
  reaches a stacked model only when the test branch is rebased first; a permissive decision needs
  a test as much as a refusal; a reader that gains a lenient path (keyless lines) needs a test
  for every place that path must stay closed.
- T-0234 (merged): Orekit `TLEPropagator` cross-check, `apsis-core/tests/orekit_sgp4.rs` (the test
  needs the `sgp4` crate, so it cannot live in `apsis-io`): TEME within 5.1e-6 m and 2.9e-9 m/s
  (bounds 1e-2, 1e-5), J2000 against GCRF 1.12e-7 |r| (bound 5e-7). Not perturbation-checked.
- T-0233 (merged): Orekit `KalmanEstimator` cross-check, `apsis-io/tests/orekit_kalman.rs`, ADR
  0045 task 6, **the last of that ADR**: 62 ranges, position within 0.027 m (bound 0.1), velocity
  2.6e-5 m/s (bound 1e-4), sigmas 1.7e-5 relative (bound 1e-3); no measurement rejected on either
  side. Orekit traps, both in the generator: one-argument `ConstantProcessNoise(p0)` adds p0 as
  noise at every step (pass an explicit zero matrix); its default integrator dP of 1 m leaves
  0.15 m across the gap between passes (dP 1e-6 m used).
- T-0235 (merged): **session record** `apsis_io::session` (ADR 0040 task 2): `Recorder`, `read`,
  `Frame`; `APSISSES`, `snapshot::VERSION` (shared with the snapshot: either format's change bumps
  both), ADR 0019's digest, `u32`-prefixed postcard frames; 67 lines of model, 6 tests.
  **Open decision taken:** process noise q will live in the scenario's physics, so the digest
  covers it; no task yet, replay and the record's tests use none.
- T-0238 (merged): **`apsis replay <scenario> --session <file>`** (ADR 0040 task 3): folds the
  record through a new twin, fails at the first input whose digest differs; exactly one of
  `--record` and `--session`. ADR 0040 tasks 1 to 3 are done; task 4 is `apsis-net`.
- T-0239 (merged): **process noise in the scenario**: spacecraft key `process_noise_m2_s3` (finite,
  >= 0, absent 0), `Scenario::process_noise`, carried in `Physics` and serialised only when some
  q is positive, so old digests hold (pinned for `leo-24h`); `replay --session` passes it to the
  twin. A noisy record against a scenario without the key fails at the header ("another plan").
- T-0241 + T-0242 (merged): **UTC labels beside a leap second fixed.** Cause: hifitime 4.3.2
  `Epoch::leap_seconds_with` compares an f64 of seconds (steps of 4.77e-7 s), so the last 238 ns
  before a table key took the next offset: `parse_utc`, `format_utc`, `utc_day` were 1 s off
  there. `time.rs` now looks the offset up in hifitime's table against the exact `Duration`
  (`leap_offset`, to remove when upstream is fixed; **not reported upstream: the user's call**,
  reproduction in
  `/home/davidyoung/claude-scratch/apsis-hifitime-repro/`). Validator VALID: 3e6 random labels and 3e6
  instants bit-identical, differences only within 1 s of a leap second, none against the IERS
  table. Residue: the 238 ns before 1972-01-01 still read 10 s off (pre-1972 is documented as
  not true UTC). Follow-up not done: OPM, OEM and `parse_utc` refuse every second 60, also
  inside a real leap second; the OMM reader has its own retry for it.
- T-0243 + T-0244 (merged): **catalogue cache** `apsis_io::catalogue` (ADR 0047 T1, T2): `store`,
  `load`, `dir`; fixture `tests/data/catalogue/25544.json` (the reply the ADR only hashed, taken
  from the architect's scratch copy, hash checked), state within 1 mm and 1e-6 m/s of
  python-sgp4 2.27. Only a lowercase 64-hex-digit name is looked up, whatever files exist.
- T-0245 (merged): **gRPC schema** `apsis_net::proto` (ADR 0046 T1): `proto/apsis.proto` as the
  ADR gives it, built by `protox` into `tonic-prost-build`, six round-trip tests (bits of
  `repeated double`, -0.0 against absent). `cargo-shear` ignores `prost` and `tonic-prost` for
  this crate (it cannot see `include_proto!`). Not shown: a build on a machine without `protoc`
  (this one has it; `build.rs` never looks it up). `tokio-stream` waits for the service task.
- T-0246 (merged): **catalogue download** `apsis_net::catalogue` (ADR 0047 T3 + T4 as one task):
  `fetch`, `Query`, `Group::new` (the only way to a group query: no unchecked name reaches a
  request), `FetchError`; one GET, no retry, stores only a 200 that parses; loopback tests.
- T-0249 (merged): **`apsis catalogue fetch` and `apsis catalogue state`** (ADR 0047 T5): **ADR
  0047 is complete.** Fetching by `--group` has no test through the binary (the library tests
  its URL).
- T-0248 + T-0247 (merged, VALID first pass): **telemetry line parser and sequence gate**
  `apsis_io::telemetry` (ADR 0044 T1/T2): `parse`, `Gate::admit`, `Counts`. Follow-ups (in the
  ADR's amendment): `missing` is one counter over all sources, so a late first-window number of
  one source takes one from another's gaps; a refused wire epoch reports line 0; a trailing
  newline is untested.
- T-0250 (merged): **Orekit as second reader of CCSDS** (`apsis-io/tests/orekit_ccsds.rs`):
  Orekit reads Apsis-written OPM and OEM within 1 ulp; Apsis reads an Orekit-written EME2000 OEM
  within 4.8e-6 m, 4.0e-9 m/s (printed IERS xi0 against Orekit's digits; bound 1e-5 m, ADR 0041
  amendment). Orekit refuses the Apsis OMM for want of `ELEMENT_SET_NO`, `REV_AT_EPOCH`: pinned.
- T-0254 + T-0253 (merged): **OMM `ELEMENT_SET_NO`, `REV_AT_EPOCH`** as `Option<u32>` on
  `MeanElements` (502.0-B-3 table 4-3: both optional; a leading `+` reads, 7.5.4). Orekit now
  reads the Apsis-written OMM as written. **ADR 0041 is complete.**
- T-0252 + T-0251 (merged): **telemetry ingestion** `apsis_net::ingest` (ADR 0044 T4/T5):
  `ingest`, `Transport`, `Health`; one gate across redials; backoff doubles after every attempt
  (unit-tested), its reset after a complete line is untested (no elapsed-time assertions);
  `to` is the session's `(Input, Option<Reply>)`. Open in the ADR: an unterminated last line and
  an over-long line count `torn`; `connections` counts successful dials only. **ADR 0044 is
  complete but for the wire form of `observe`.**
- T-0255 (merged): **ADR 0046 amendment "the service in Rust"**: `service::server(&Session,
  sources) -> TwinServer<Service>`, `wire::{state, cartesian, WireError}` public, the
  `INVALID_ARGUMENT` list, a NAIF frame refused by the twin (recorded), a client deadline is
  `CANCELLED` from its own timer and races the server's (the test frees room 100 ms later).
- T-0257 + T-0256 (merged, VALID): **gRPC service** `apsis_net::{service, wire}` (ADR 0046
  T2/T3), 13 tests over loopback. `Prediction.until` is mapped but untested: every published
  prediction has none (only `branch::predict` sets it). An input estimate without a covariance
  is `INVALID_ARGUMENT`.
- Open: T-0258 (`apsis serve`, ADR 0046 T4, running). 
  **ADR 0048 (T-0261, merged)**: the milestone is a twin of Sentinel-1C, 516 RESORB fixes over two
  days, POEORB as unseen truth; prototype posterior max 0.117 m, prediction max 1.5, 2.2, 3.8,
  12.3 m at 1, 3, 6, 12 h. Known weak: q = 1e-10 is about tenfold too high (sigma 158 m at 12 h), so
  the covariance checks pass easily; RESORB is a smoothed product from the same tracking as the
  truth; bounds are 2x the prototype's values. T-0262 (its T1, merged): the
  fixture `apps/apsis-cli/tests/data/s1c/` (275 kB, equal to the prototype's data) and
  `scenarios/s1c-twin.toml`. T-0264 (its T2, the test, merged).
- T-0258 (merged): **`apsis serve`** (ADR 0046 T4): `apps/apsis-cli/src/serve.rs`, 8 tests through
  the binary. **ADR 0046 is complete.** Mutants: 15 tested, 10 caught, 5 unviable.
- `xtask` (lead): a mutation run kills the tests still running at the first failure (nextest
  `--max-fail=1:immediate`). Before, caught mutants waited for slow tests and read as timeouts: 9 of
  16 on T-0258, none after the change. Earlier "timeout" counts may have been plain catches.
- T-0264 (merged, VALID): **Phase 5 milestone test** `apps/apsis-cli/tests/twin_milestone.rs` on
  Sentinel-1C: 516 fixes, none refused; posterior max 0.117 m, predictions max 1.50, 2.18, 3.62,
  12.35 m at 1, 3, 6, 12 h; the served and replayed twin ends at the library fold's digest. Adds
  125 s to the gate. No task is open.
- T-0263 (merged): the refused-dial test of `apsis-net/tests/ingest.rs` had failed once in a gate
  (log lost, never reproduced; suspected: it freed a port and bound it again). It now holds the
  port with a bound, not listening socket. If it fails again, the cause is another.
- T-0260 + T-0259 (merged, VALID): **observations on the telemetry wire** (position, range) and an
  exact `missing` per source (ADR 0044 amendment). **ADR 0044 is complete.**
- T-0240 (merged): **`crates/apsis-net`**, `session::spawn` (ADR 0040 task 4, ADR 0044 T3), `tokio`
  1.54.2 in this crate only; ADR 0040 amended (mailbox is a channel of `(Branch, flag)`, a failed
  fork still cancels, the starting plan is predicted, a record error cancels the running fork);
  the twin thread's body is a private `serve<W: Write>`. 381 Rust lines against 260 estimated:
  four review rounds each added tests (a FIFO predictor makes an integration test of
  cancellation vacuous: unit tests drive `post` and `predict`). **Not tested:** a session with
  q > 0 (for the ingest tests); whether a cancelled first fork was published before the second.
  **Unblocked:** ADR 0044 T4/T5 (`ingest`), ADR 0046 T1, ADR 0047 T3/T4; ADR 0044 T1/T2
  (`apsis-io` `telemetry.rs`) wait for the OMM pair (`ccsds.rs` visibility).
- ADR 0041 amended: the OMM is written in UTC (502.0-B-3 4.2.4.6), theory checked before keys.
- T-0236 + T-0237 (merged): **CCSDS OMM reader and writer** (`MeanElements`, `Omm`, `read_omm`,
  `write_omm`; 199 Rust lines of model against 130 estimated, 400 of tests against 300; fixtures
  G-7 to G-9). Validator: VALID, then INVALID four times, VALID on the sixth pass. Each fault was
  found by reading the standard, not by a test: (1) my contract wrote `TIME_SYSTEM = TAI`
  (4.2.4.6 requires UTC: ADR 0041 amended); (2) a `:60` label's second added in ET, not TAI, and
  keys out of table order (7.4.8); (3) a leap-second epoch returned tagged TAI, not ET (hifitime's
  `PartialEq` hides it: tests assert `time_scale`); (4) a unit ignored on keys that have none
  (7.7.1.1); (5) my decision to read `BSTAR` only as `[1/ER]`: the table's `1/[Earth radii]`
  reads too. Decisions: elements stay in file units; `NORAD_CAT_ID`, `BSTAR` and both
  derivatives mandatory; the derivatives kept as written (4.2.4.7 note 2 says the OMM holds 2
  and 6 times the TLE's fields; CelesTrak's hold the TLE's; SGP4 uses neither); the theory is
  checked before the keys; skipped keys take no unit or exactly table 4-3's.
  **Follow-ups not done, all in the shared `ccsds.rs` layer unless said:** (a) a message created
  inside a leap second writes a `CREATION_DATE` its reader refuses; (b) OPM and OEM refuse every
  second 60 and may ignore a unit on a unit-less key (not checked); (c) `BTERM`/`AGOM` in an SGP4
  file are unknown keys; (d) `[]` on a unit-less key reads as no unit; (e) epochs read in TAI,
  TT, GPS, TDB are compared by `==`, which ignores the scale tag; (f) the covariance block of an
  OMM is skipped unchecked. Lessons: a format reader needs the standard's "shall" clauses in the
  contract (time system, key order, unit rule) before the tests are written; ask the test author
  for the units and orders from the PDF, never the model worker; my size estimates for a format
  pair are low by half.
  **Unblocked:** ADR 0044 T1/T2 (`apsis_io::telemetry`), the Orekit second reader for CCSDS.
- T-0222 (merged): ADR 0045 measurement models and filters. EKF only, on the 6 orbit components, own
  code on `nalgebra` static matrices (`apsis_core::filter`): a position fix and a two-way station
  range **with light time** (geometric range is up to 45.4 m off); Joseph update, stored
  symmetrised; outliers gated at chi-square 0.9973 (9.0 range, 14.156 fix), refused and recorded
  with digest `None`; `Input::Observe` takes `Estimate`'s path; batch determination a later ADR.
  **Lead's corrections before merge:** (1) ADR 0044 does not reorder and every update restarts the
  plan, so an observation that arrives after a later one from any source is refused `Outside`,
  recorded and lost; (2) process noise is mapped by Phi in 30 s pieces (`Twin::prior`, a
  crate-private `Run::transition`): the unmapped Q(dt) was off 6.5e-2 at 300 s and gave 0.51 of the
  reference position sigma after a 1.7 h gap; mapped, within 7.4e-4 to 6 h; default none.
  `Twin::new` gains `process_noise: &'a [f64]`, digested with the physics. Prototype (q = 0): end
  error 87.9 m against 3 sigma 138.7 m; over 50 branches the consistency means inside their 99 %
  bands. **Limit: a 1 km, 1 m/s prior is 26 km wide at the first pass and the EKF diverges: the
  twin needs a good first `Estimate` until batch determination exists.** Six tasks: 1-2
  `apsis-core` filter pair (after T-0219 and T-0220: its fixtures go under `apsis-core/tests/data/`),
  3 Orekit `Range`, 4-5 `apsis-sim` pair (230 and 110 lines), 6 Orekit `KalmanEstimator`.
- T-0223 (merged): ADR 0047 public catalogue download. CelesTrak `gp.php` by `CATNR` or `GROUP`,
  `FORMAT=JSON` (the `sgp4` crate reads it; a group reply holds many objects), `ureq` =3.6.0 with
  `rustls`, `ring` and the OS roots; a stored file is named by SHA-256, never "latest"; no default
  `max_age` (`--max-age-days` required: no sourced validity figure); catalogue states never become
  `Input::Estimate` (no covariance). Prototype: one request for 25544, 423 bytes, state equal to
  python-sgp4 2.27 in every printed digit. Five tasks: T1, T2 `apsis-io` catalogue file (after
  T-0216: `lib.rs`), T3, T4 `apsis-net` download (after the scaffold), T5 the CLI commands.
- Open: T-0224 (ADR 0046, gRPC and `apsis serve`), the last Phase 5 ADR.
- **`apsis-io` `lib.rs` queue after T-0216** (one at a time): the OEM pair, ADR 0040's `session.rs`,
  ADR 0044's `telemetry.rs`, ADR 0047's `catalogue.rs`, the OMM pair.
- T-0221 (merged): ADR 0044 telemetry ingestion. Wire: JSON Lines (64 KiB a line), fields through ADR
  0041's epoch, frame and centre readers; transports: a TCP client and a file read once; **no
  reorder buffer** (arrival order; the twin judges epochs); per source a 128-number window
  (`u128`) that drops duplicates and counts `missing`, `late`, `expired`; staleness and cuts end the
  connection, redial from 100 ms doubling to 30 s; the twin is told nothing (`Health` on a `watch`);
  the wall clock is read only in `apsis_net::ingest`; replay folds the session record, never the
  network. `tokio` =1.54.2, six features, no other crate. Prototype: 10 000 records with swaps,
  repeats, a cut and a redial: 9990 delivered, 10 lost, 43 duplicates, 163 to 170 ms. Known: the
  session record keeps only `Input`, not its source. Tasks: T1, T2 `apsis_io::telemetry` (after
  T-0216: needs `ccsds.rs` readers `pub(crate)`); T3 = ADR 0040's task 4, scaffolds
  `crates/apsis-net` with the `tokio` line (after ADR 0040's `session.rs`); T4, T5
  `apsis_net::ingest`. All wait for T-0216. Open: T-0223 (ADR 0047, catalogue download).
- T-0212, T-0213 (merged): **SGP4** (ADR 0042): `apsis_core::catalogue::{Sgp4, Catalogue, CatalogueError}`,
  `FrameId::EARTH_TEME`, `sgp4` =2.4.0 pinned; datasets `sgp4_ver_tle` and `sgp4_tcppver` (ten
  datasets). 666 rows of `tcppver.out` within 1 cm and 1e-5 m/s; the decays and divergences one step
  past each last row (20413: its second case only); `Stale` edges; the element epoch of 00005 within
  1 us of its UTC label; Appendix C to J2000 within 1 m. Validator INVALID then VALID: minutes since
  the elements are a TAI difference (`to_tai_duration`), in the model and in the tests. One
  equivalent mutant (`<` to `<=` at the decay radius). To write: the Orekit `TLEPropagator`
  cross-check (5e-7 |r|), after T-0219 (it owns `apsis-core/tests/data/*`).
- Tooling (retro, 2d2fc0c): `cargo xtask merge` verified each branch with the main checkout's
  binary, whose compiled-in dataset manifest lacks a dataset the branch pins, so the branch's data
  tests panicked on an unset `APSIS_DATASET_*` (they passed in the worker's own verify). The train
  now runs `cargo xtask verify` inside each worktree.
- Open, ADRs: T-0221 (ADR 0044, telemetry ingestion), T-0222 (ADR 0045, measurement models and
  filters, `Input::Observe`). After them: ADR 0047 catalogue download (needs 0044's client), ADR
  0046 gRPC and `apsis serve`.
- T-0217 (merged): `time::tt_rate` (ADR 0043 task 1), dTT/dET from hifitime's `NAIF_*` constants.
  Validator VALID (formula re-derived; each sign flip breaks a test by over 3 times its tolerance);
  23 mutants caught. The difference test's tolerance is 2e-12, not the contract's first 1e-13:
  hifitime truncates ET - TT to 1 ns. Open: the switch as a stacked pair, T-0219 (generators, data
  files and test edits; test-author) and T-0220 (`propagator.rs`; numerics-engineer), merged together
  so `main` stays green.
- T-0214 (merged): `apsis_sim::twin::{Input, Twin}` (ADR 0040 task 1). An `Estimate` at t builds a new
  plan from the old plan's run finished at t (the others' states, covariances and propellant kept,
  so `Run::finish` does carry the covariance), compared sample for sample with a hand-written plan;
  a burn firing at t continues from t with the remaining duration; `Schedule` and `Cancel` as
  `Branch`; a refused input leaves the plan unchanged; equal inputs give equal digests; a fork from
  before an estimate fails `Provenance::current`. Lead decision: an event for an unknown spacecraft
  is refused with `Spacecraft` (the worker found it poisoned every later fork); an event both
  outside the plan and for an unknown id reports `Outside`. 40 mutants, none missed. 372 lines
  against 260 set. Next from ADR 0040: (2) `apsis-io` `session.rs`, after T-0216 (both own
  `apsis-io`'s `lib.rs`); (3) `apsis replay --session`.
- SGP4 pair, validator INVALID (T-0212 tests back with the test worker, then T-0213): model and
  tests both counted minutes since the elements in ET, not TAI (hifitime subtracts in the left
  operand's scale; ET - TAI has a 1.657 ms periodic term: 0.63 m at 3 days, 14 m at 90 days), and no
  test pinned `Sgp4::epoch()`. Also: a unit test in `apsis-io` `dataset.rs` counts the pinned
  datasets and failed only once the model ran (T-0213 now owns it).
- Lessons: (1) pin datasets in their own mechanic task that owns `datasets.toml` and the count test
  in `dataset.rs`; a test task cannot own `src/` and its tests do not run against a stub. (2) Epoch
  arithmetic in a contract names its scale: "minutes in TAI: `to_tai_duration` differences", never
  "the epoch plus a duration". (3) The lead never runs a command from inside a worker's worktree
  (`git -C <path>` instead): agents spawned afterwards inherited it and their Stop hooks failed on
  that branch's scope. (4) A model branch whose contract changed on `main` fails verify's scope step
  until its test branch is rebased; go to review and let the train rebase. (5) One behaviour per
  test costs lines: T-0215 needed 351 against 230, T-0214 372 against 260; size test files at 25
  lines a behaviour.
- T-0218 (merged): ADR 0043 task 2: `apsis-core/tests/edges.rs` propagates in an SSB-centred frame (one
  constant, assertions unchanged), so the coming TT rate for centre 399 moves none of its 11 tests.
- Lessons, T-0215: a test worker again met its limit exactly by `#[rustfmt::skip]` (230 set, 294
  needed for 13 refusal variants and four fixtures): contracts now say "do not switch a check off",
  and a refusal table is sized at about 5 lines a variant. All four annex OPM figures are in frames
  ADR 0041 refuses (ITRF, TOD): the readable cases edit `REF_FRAME` in the test.
- T-0210 (merged): ADR 0042 SGP4 and TEME. `sgp4` =2.4.0 (MIT; adds `chrono`), Vallado's improved mode,
  WGS 72 fixed (`Constants::new`; never `from_elements`, which is WGS 84, nor AFSPC mode: 964 m off on
  23599); `apsis_core::catalogue::{Sgp4, Catalogue, CatalogueError}`, a free evaluator, not a run
  track; `FrameId::EARTH_TEME` is anise's `EARTH_TEME_LEGACY`; own `Decayed` check; `max_age` gives
  `Stale`; no covariance (GP publishes none). Prototype: 666 of 667 `tcppver.out` rows within 4.2 mm
  and 2e-6 m/s (row 667 is a stale reference line); TEME to J2000 0.82 m against AIAA 2006-6753 App.
  C (**not** Vallado's Example 3-15: the book was not available; the gap is the size of the omitted
  dpsi, deps, unproven). `sgp4`'s `libm` feature has no effect here (host maths, as every model).
  Datasets from the python-sgp4 2.27 tag (CelesTrak's zip lacks `tcppver.out`). Open: T-0212 (tests,
  pins the two datasets), T-0213 (model; owns the root `Cargo.toml`). To write after: the Orekit
  `TLEPropagator` cross-check (5e-7 |r|), split off so the test task stays near 200 lines.
- **Phase 4 started (user, 2026-12-12: "continue with plan").** Decisions first, three ADR tasks open, each
  owning only its ADR file: T-0171 (ADR 0035, prediction branches: fork, modifications, versioning),
  T-0172 (ADR 0036, state-transition matrix and covariance, `EstimatedState`), T-0173 (ADR 0037, random
  numbers for Monte Carlo). To write after them: the `rayon` ADR (pools, cancellation, limits; needs ADR
  0035's branch type), the Monte Carlo campaign and aggregation ADR (needs 0035 and 0037), then
  `apsis predict` and `apsis monte-carlo`. The `rk4_10s` per-step cost (Phase 4's performance item) is not
  dispatched yet: it owns `propagator.rs`, which ADR 0036 may change.
- T-0173 (merged): ADR 0037 random numbers for Monte Carlo. `rand_chacha` =0.10.0 `ChaCha20Rng` over
  `rand_core` =0.10.1; branch k of seed s is the RFC 8439 keystream under key s and stream k
  (`Draws::branch(seed, k)`), independent of threads and order; own uniform and Box-Muller normal through
  `libm` =0.2.16 (`rand_distr` calls the host's `exp` and `ln`); multivariate normal on static `Matrix6`
  only (`DMatrix` products above 5 x 5 use run-time FMA kernels); a campaign records `GENERATOR`, seed and
  branch count. Prototype: RFC vectors byte for byte, the same bits on 1 and 8 threads and three x86_64
  builds, 1e7 normals 246 ms. Not run on another architecture: that rests on `libm` and IEEE 754. To
  build: one task, `apsis_sim::random` (about 130 lines; owns the root `Cargo.toml`, `apsis-sim`'s
  manifest and `lib.rs`; the ADR has the dependency lines, the four tests and the pinned bits).
- T-0174 (merged): `apsis_sim::random` (`GENERATOR`, `Draws::{branch, uniform, normal, multivariate}`) with
  `libm`, `rand_chacha` and `rand_core` pinned. ADR 0037's four tests with its bits, plus a pinned
  `multivariate` draw (lead's addition: `mean - L z` has the same distribution as `mean + L z`, so only a
  pin catches the sign). 21 mutants caught, none missed. Lead overruled the reviewer twice (the pin is a
  fifth test; a fresh branch after another branch's draws is true by construction and guards only against
  shared state). Lesson: the reviewer reads the contract, not the lead's messages: amend the contract on
  `main` before sending a worker a changed tolerance, limit or extra test (also T-0177's 1e-14).
- T-0172 (merged): ADR 0036 state-transition matrix and covariance. `ForceModel::partials` (analytic for
  point mass and third body, the field and radiation pressure differenced in position, drag by the default
  central differences); Phi integrated beside the state through a private 42-component type whose `len()`
  is 6, so the step control and the state's bits are unchanged (rests on `differential-equations` =0.7.1's
  internals: the bit-identity test must stay); `Checkpoint.phi`; `Covariance` as 21 values, P1 = Phi P0
  Phi^T, no process noise; `EstimatedState`. Prototype, 24 h LEO with the 8 x 8 field: 2.95e-8 from 13
  differenced runs, 47.6 ms against 18.1 ms plain. Six build steps (the ADR lists them). Open: T-0175 and
  T-0176 (partials: `force.rs`, `gravity.rs`, `radiation.rs`), T-0177 and T-0178 (`estimate.rs`,
  `maneuver.rs`, `lib.rs`; lead decisions: non-finite is `NotSymmetric`, serde writes the full matrix,
  `predict` keeps the first `Given` epoch). Then: the transition tests and `propagator.rs` (snapshot
  `VERSION` bump), the Orekit `MatricesHarvester` arc, covariance in the run (another bump). ADR 0035 also
  bumps `VERSION` (areas into `Segment`) and edits `force.rs`: its first task goes after T-0176 merges,
  and the version numbers in both ADRs are taken in merge order, not as written.
- T-0175, T-0176 (merged): `ForceModel::partials` and `force::difference` (ADR 0036): point mass and third
  body analytic, the field differenced in Earth-fixed axes with one rotation (through `difference` on a
  private wrapper), radiation pressure in position only, drag by default. Validator VALID; fixtures from
  40-digit `mpmath` (point mass to 4e-16; field Hessians trace-free to 1.6e-16); 48 mutants caught, none
  missed. Known weakness: the third-body test compares with the closed form the code uses (that form is
  checked against `mpmath` through the point-mass test). Nothing calls `partials` yet.
- T-0177, T-0178 (merged): `apsis_core::estimate::{Covariance, CovarianceError, Provenance, EstimatedState}`
  and `ImpulsiveManeuver::jacobian` (ADR 0036). Validator VALID: the Jacobian within 1.9e-9 of a 50-digit
  reference at four states; the test's tolerance is per 3 x 3 block (the validator found the whole-matrix
  bound checked dv/dr to 2 % and 14 % only). No missed mutant. **Not tested: `Covariance` serde** (reading
  through `new`): `apsis-core` has no `serde_json` dev-dependency; test it where a covariance is first
  read from a file. Lessons: a model's `max_lines` is the stub's lines plus the logic (130 set, stub 91,
  150 needed: the fourth time); a limit raised on `main` does not reach the stacked model branch, so go
  to review and let the train's rebase apply it.
- T-0171 (merged): ADR 0035 prediction branches. `apsis_sim::branch::Branch` owns a clone of the plan and a
  `RunCheckpoint` and borrows the run's forces, detectors and pairs; `Run::fork` at the last sample;
  unchanged, a branch is `resume` bit for bit; changes (`schedule`, `cancel`, `configure`, `set_end`,
  `set_output`, `observe`) act after the fork epoch; `Origin` (SHA-256 of the plan, fork epoch) and
  `Provenance::current` are the whole of invalidation; `Branch` is `Send + Sync`, `Run` is not and is built
  on the worker in `start`. Drag and radiation areas move from the force models into `Segment` so forces
  stay borrowed. No prototype: the bit-for-bit claim for changed events rests on `resume` recomputing
  `segment_end`, to be proven by the tests. Three build steps. **Order (shared files):** (1) areas into
  `Segment` after T-0176 merges (it edits `force.rs`, `radiation.rs` and every `Segment` literal, also in
  `tests/partials.rs`); (2) then, one at a time on `run.rs` and `snapshot.rs`: the fork, ADR 0036's
  `propagator.rs` step, the branch changes, covariance in the run. The fork needs `apsis-sim`'s `lib.rs`
  after T-0174.
- T-0183 (merged): drag and radiation areas are fields of `Segment`; `Drag::new` and `SolarRadiation::new`
  take none; a force without its area adds NaN; snapshot `VERSION` 13; no trajectory or `Physics` pin
  changed. Lead decision: `propagate` and `Propagator::new` keep their signatures (no areas); a caller
  with drag or radiation pressure builds the `Segment` and calls `Propagator::restore`. Consequence: the
  scenario tests' hand-built references take areas from the plan's config, so the proof that each
  spacecraft gets its own area is the config assertions plus the physical ones (the larger decays more).
  344 lines against 200 set (rustfmt expands each `Segment` literal to 7 to 9 lines) and one stop at the
  60-turn limit: a field added to a widely built struct is sized by its literals, 8 lines each.
- T-0181, T-0182 (merged): `apsis_sim::campaign::{Outcome, Statistics, Summary, QUANTILES, summarize}`
  (ADR 0039's statistics only; `Campaign`, `Variation`, `apply`, `record` come with the branch). Against a
  1000-row fixture by 40-digit `mpmath` (checked against `numpy` longdouble) to 1e-13. Lead decisions:
  NaN for a mean or quantile of no values, sd of fewer than two, r with a constant column; `columns` is
  one entry per output. No missed mutant after the last change (the whole branch was not re-run).
- T-0186 (merged): `orekit_transition_drag.csv` from `orekit_arc.py` (Orekit 13.1.9 `MatricesHarvester`,
  the drag arc, every 2 h, Cartesian GCRF, row = component at t, column = at t0). The reference's own
  trust, in its header: against differenced Orekit runs 2.8e-5 to 3.3e-5 of each block at 1 m and
  1e-3 m/s, 2.4e-6 to 3.2e-6 at 10 m and 1e-2 m/s (noise falling as 1/h: the bound on the harvester's
  error is 3e-6, not shown tighter); Orekit's state moves by up to 1.9 cm when the matrix is on (its
  steps change; ours must not); |det - 1| 5.8e-4 (drag). **ADR 0036's 1e-6 for this test cannot be
  supported by the reference: set the Rust test's tolerance from the measured difference, no tighter
  than about 1e-5, and say so in the test.** The test (`apsis-io/tests/orekit_transition.rs`) is to
  write after T-0185.
- T-0184, T-0185 (merged): the state-transition matrix in the propagator (ADR 0036). `Checkpoint.phi`,
  `Propagator::transition`; a private `Variational` state whose `len()` is 6 for
  `differential-equations` =0.7.1 (the validator read the crate: error norm, step divisor, first step
  and stiffness test loop to `len()`; everything that changes the state covers all 42); the plain
  6-vector path is kept for `phi: None`; RTN thrust differenced through a private `Engine` force;
  snapshot `VERSION` 14. Validator VALID: y, t, h bit-identical with and without Phi; the two-body
  fixture (Jacobian of the Kepler flow by 60-digit differences) matches an independent RK4 of the
  variational equations to 5.5e-12. **Limit pinned by a test:** with Vallado's table (`Exponential`),
  which jumps at each band base and declares no edges, Phi differs from differenced runs by 1.0e-6 to
  1.6e-6 (bound 3e-6), against 1.05e-7 on a smooth atmosphere (bound 1e-6): ADR 0036 omits the jump
  term at state edges. Mutants: 155 tested, 40 caught, 109 unviable, 6 missed (2 equivalent at the
  `init` step size, judged by the validator; 4 on `carry`'s `min_by`, unchanged from `main`).
  **Performance:** `phi: None` costs 4.7 % more instructions on the point-mass benchmark (5.85M to
  6.14M per 24 h), from copying the larger `Checkpoint`: for Phase 4's performance item, with `rk4_10s`.
- **Defect found in the merged transition matrix (T-0188, T-0189), fix open (T-0190).** Against Orekit on
  the drag arc (NRLMSISE-00, 300 km) Phi was off by 1.5e-6 at 2 h and 1.4e-4 at 24 h, growing as t^2.
  T-0189's diagnosis: Apsis's Phi misses its own differenced runs by the same 1.4e-4, while those runs
  match Orekit's matrix to 3.4e-6, so the flows agree and our Phi was wrong. Cause: drag's partials are
  central differences on a 42 m stencil, and the propagator ends a step on each declared density jump
  (ADR 0034), so the stages on both sides of every crossing difference across the 2.8e-4 jump at
  300 km: jump / (2 h) in da/dr twice a revolution, one sign (the error falls as 1/h with the stencil;
  15 km higher it is 5.6e-8). Differenced from the state's side, Phi matches Orekit to 2.3e-7; the
  omitted jump term is under 5e-6. **Lead decision: fix it; ADR 0036 amended** (`Drag` keeps its
  stencil on the state's side of a declared jump). T-0189's tests now define the fixed behaviour (1e-5
  against our differenced runs, 1e-6 against Orekit: ADR 0036's original figure holds after all);
  T-0190 (numerics-engineer, `atmosphere.rs`) implements it. Rejected for now: a 10 times larger
  stencil (leaves 1.4e-5), automatic differentiation through `nrlmsise00` with `num-dual` (a new
  dependency). `Exponential` declares no jumps and keeps its documented 3e-6. **Lesson: T-0184's
  contract compared Phi with differenced runs only on a smooth atmosphere and Vallado's table; a
  model's tests must cover every force variant that has edges, here NRLMSISE-00, and the external
  reference must be compared before the model merges, not after.**
- T-0187 (merged): the fork (ADR 0035 step 2). `apsis_sim::branch::{Branch, Origin, Provenance,
  BranchError}`, `Run::fork`, `Run::origin`; `resume` recomputes each `segment_end` from the plan. Six
  tests, bit for bit: a fork after every sample equals the uninterrupted run; forks of a resumed run and
  of a snapshot; the live run undisturbed by drained branches; `Send + Sync`, started on another
  thread. `Origin` hashes the plan alone (the snapshot digest hashes plan and forces: not shared).
  One missed mutant, to be caught by T-0191: dropping the `segment_end` recompute is invisible while
  plans are unchanged. Lesson: a worker met a tight limit with `#[expect(clippy::too_many_lines)]` and
  `#[rustfmt::skip]`; a contract's limit never licenses switching a check off (sent back, limit raised).
- T-0191 (merged): branch changes (ADR 0035 step 3, ADR 0039 T1): `schedule`, `cancel`, `configure`,
  `set_end`, `set_output`, `observe`, `displace`. **ADR 0035's unprototyped claim holds:** every case is
  `assert_eq!` to the plan written so (maneuvers on a sample, off grid, in the step holding t0, during
  another's burn; a burn; cancels; end; output) or to `Run::new` at t0 (`configure`, `displace`: the
  restarted spacecraft only, since in `Run::new` the others restart too and differ in the last bits;
  they are compared with the unchanged branch instead). A refused change leaves the branch untouched
  (review finding, now tested). `until`: the changed epoch for `schedule` and `cancel`, t0 + 1 ns for
  `configure` and `displace`, unchanged by `set_end`, `set_output`, `observe`. The `segment_end`
  mutant of T-0187 is caught. 460 lines against 400 set and one stop at the turn limit: seven methods
  with seven tests is two tasks.
- T-0189, T-0190 (merged): **the drag stencil defect is fixed.** `Drag::partials` differences a position
  column one-sided (points at h/3, 2h/3, h; weights -5, 8, -3; never the state itself) when its central
  stencil would cross one of the force's state edges; a state on an edge takes the side ahead along
  the velocity. `orekit_transition.rs`: against Apsis's differenced runs at 24 h 4.9e-6 (was 1.38e-4;
  bound 1e-5), against Orekit's `MatricesHarvester` at 13 epochs 6.9e-8 (was 1.42e-4; bound 1e-6).
  Validator VALID. `Exponential` partials and every trajectory bit for bit as before. Cost: 81 us a
  partials call against 65 us (+24 %); a day with Phi 1.61 s against 1.55 s. Known limits (validator,
  each about 1e-9 of Phi): a backward run restarting exactly on an edge takes the side it leaves;
  the side is chosen along a straight line (a grazing crossing can choose wrongly); a stencil across
  the antimeridian and a height at once keeps the central difference. One equivalent mutant
  (`atmosphere.rs`, `v * side` to `v / side`).
- T-0192 (merged): `apsis_sim::branch::predict` (ADR 0038), `Run::cancel_on`, `RunError::{Cancelled,
  Branch}`. 64 changed branches on 1, 2 and 8 threads equal a serial loop bit for bit; cancel between
  samples, a cancelled run's checkpoint resumes; errors keep their slot; a panic is re-raised. No
  dependency. Weak spots: the two mutants that disable cancelling are caught only by timing out (the
  cancel tests then run all 64 branches); the test world has no drag and no pair detector (the line
  limit), so `predict` is not exercised with datasets.
- T-0193, T-0194 (merged): `apsis_sim::campaign::{Scale, Variation, Campaign, CampaignError}`,
  `Campaign::apply`, `record` (ADR 0039 T2, T3). `apply` draws every value first, in declared order,
  then applies to a copy of the branch and replaces it only on success (a refusal leaves it
  untouched). Decisions written into the contracts: an event index out of range and a Start on a
  maneuver are `NoSuchEvent`; `record`'s event times count from the epoch the run starts at (the fork
  epoch of a branch, not the first drained sample, one output step later). Tests: draw order and
  counts, effect equal to a hand-made branch sample for sample, pointing geometry, global event
  index, refusals on and before the fork epoch and past the end, `record` on a fresh run and on a
  branch. Mutants 65 tested, 0 missed. Lesson: the test worker met its first limit (300) by trimming
  assertions and stopped once at the turn limit; seven tests need 350 lines, and a worker at the
  limit must report the count, not cut.
- T-0195 (merged): **the propagator's per-step cost is below its level before Phase 3**, every bit of
  every trajectory, checkpoint and event unchanged. User-mode instructions per 24 h run (b92c04b /
  T-0185's parent / main before / after): `rk4_10s` 6.127M / 9.549M / 15.40M / 5.843M; `dop853_1e-12`
  point mass 5.567M / 5.848M / 6.119M / 4.795M; `dop853_1e-12_srp` n/a / 1273.55M / 1276.71M /
  1272.86M. The regression was 2.5x, not the 1.4x wall time showed. Cause: 5 to 6 copies of the
  360-byte `Checkpoint` a step and the two `carry` probes run with no edges. Fix: whether any force
  has edges is decided when the propagator is built; no thrust call at each stage when coasting;
  `at`, `start`, `restart` are boxed and swapped (two allocations a `Propagator`, none a step). A
  `started` flag stays beside the boxed `start` behind one helper: `Option<Box<_>>` measured 0.9 %
  slower. Do not `#[inline]` `Engine::accelerate` (it stops `Rhs::diff` inlining: slower). Method,
  repeatable: a driver built release in a `git archive` of each commit, `perf stat -e
  instructions:u` of 11 runs minus 1, over 10, three repeats within 0.05 %. Measure in
  instructions on this machine, never wall time.
- T-0196 (merged): `SpacecraftState.covariance: Option<Covariance>`, the field only; snapshot
  `VERSION` 15 (pinned bytes 294 to 296). The struct is now 264 bytes and `Copy`: T-0199 measures
  what a run without a covariance pays.
- T-0197 (merged): three tests in `apsis-core/tests/edges.rs` for the retake-once rule. Of the five
  mutants missed on `main`, two are caught (`&&` to `||` in `aim`; `||` to `&&` in `aimed ||
  short.is_some()`: both made a rejected retake loop without end, so the test caps force evaluations
  a step with a counting force) and three are equivalent: the step length passed to `method.init`
  in the retake is never read (`step` calls `set_h` first), and `h = near - t` is overwritten or
  unused because a retaken step always has `last` true. Follow-ups, small: drop the dead `near - t`
  argument path; retakes do not count against `max_steps`, so only the retake-once logic bounds
  them. Seen in the rejected-retake scenario (29 edges 1 ms apart, Dopri5): only 7 edges end a step;
  the rest are stepped through after a rejected aimed step (the worker calls it the documented
  uncut case; the final state still meets 1e-6 of the travel). Check that case against ADR 0029
  before relying on edges closer together than a step.
- T-0198, T-0199 (merged): **the run propagates each spacecraft's covariance** (ADR 0036 T6; the ADR
  is fully built). Lead decisions: the origin is always the plan start; P0 is read from the plan,
  Phi lives in the track's checkpoint (snapshot `VERSION` stays 15); a maneuver multiplies Phi by its
  Jacobian at the state before it; a burn's start and end carry Phi; restore and fork carry Phi;
  `Branch::restart` recomputes Phi at the fork (`run::transition_at`) instead of dropping it. Six
  tests against 12 differenced runs at 1e-6 of each block (3e-6 on the burn case: step noise of the
  reference; integrator at 1e-13); measured 3.5e-8 coast, 9.2e-8 maneuvers, 8.4e-7 burn; without
  the Jacobians 4.8e-2. Validator VALID. A run without a covariance pays 0.13 % (10.244M to 10.258M
  instructions a day). **With a covariance: 414.9M, 40x** (ADR 0036's prototype: 2.6x): T-0202.
  Notes: a `VERSION` 15 snapshot written between T-0196 and this merge with a covariance has `phi:
  None` and would resume with the covariance frozen (none exists outside tests); `transition_at`
  retakes a step on `displace` and `configure` even without a covariance.
- T-0201 (merged): the statistical campaign tests (ADR 0039 T7), `apsis-sim/tests/monte_carlo.rs`:
  10 000 branches of one `Variation::State` over a two-body period, seed 2026. End states against
  the nominal run's propagated covariance: worst ratio to the 5 sigma Wishart and mean bounds 0.431,
  Mahalanobis KS sqrt(n) D 1.252 (bound 1.949); the drawn inputs against P: 0.426 and 0.714; 1 and 8
  threads and a repeat give equal bits (the `Summary` compared bitwise: the constant propellant
  column has a NaN correlation). The linear covariance holds at the full P. **Branch plans must
  carry `covariance: None`** (ADR 0039): with it every branch integrated Phi and the three
  statistical tests took about 6 s each against 0.4 s; the campaign forks from a plan without a
  covariance and takes C from a separate nominal run. The CLI task must do the same.
- T-0202 (merged): **carrying Phi costs 4.30x a plain run, was 40.5x**, every bit of y, Phi, t, h
  and the samples' covariances unchanged (byte-identical dumps of 750 steps, 1440 interpolated
  points, 1441 samples). Instructions per 24 h point-mass run: without Phi 10.258M on both; with
  Phi 415.1M to 44.06M. Cause: the stepper crate's default `add_scaled` over the 42 components
  through a chained iterator (83.6 % of the profile). Fix: `Variational` overrides `add_scaled` and
  `scale_by` with the same operation per component on `Vector6` and `Matrix6` (no reordering, no
  fused multiply-add). Above the ADR 0036 prototype's 2.6x: the rest is in the stepper crate (one
  pass over memory per `add_scaled`, stage clones), out of reach of `propagator.rs`; going lower
  means changing the stepper, a decision not taken. `rk4_10s` 5.8426M and `dop853_1e-12` 4.7949M
  without Phi, as after T-0195.
- T-0200 (merged): scenario keys (ADR 0039 T5): `[[spacecraft]] covariance` (6 x 6 through
  `Covariance::new`), `[monte_carlo]` with `seed` and `variations` into `Scenario.campaign:
  Option<Campaign>` (global event indices after the epoch sort, ties in declared order, tested;
  `sigma_deg` stored in rad), every refusal a table row, `snapshot::digest` public. 389 lines
  against 320 set, one stop at the turn limit, two limit raises. A zero burn force cannot reach the
  zero-vector check (the loader refuses `thrust_n = 0` first). Mutants 62 and 44 tested, 0 missed.
- T-0204 (merged): **`apsis predict <scenario> --hours <h> --out <f.csv|.bin>`**: the `run` command
  with a horizon (one shared function; the end is the start plus the output interval scaled, to the
  nanosecond; refused past the scenario's end), plus `<stem>.covariance.csv` (`et_ns, spacecraft,
  c11..c66`, the upper triangle) when a spacecraft has a covariance, written by
  `apsis_io::trajectory::write_covariance_csv`. Tests: the trajectory equals `run`'s byte for byte
  for `.csv` and `.bin`; every covariance row equals the library run's sample bit for bit; no
  covariance, no file; each `--hours` refusal; a repeat gives equal bytes. Stdout adds "no process
  noise (ADR 0036)".
- T-0203 (merged): campaign output (ADR 0039 T6): `apsis_io::campaign::{event_columns, write_csv}`.
  Both files open with `# apsis-campaign 1 <centre> <orientation>`, `GENERATOR`, seed, count, the
  plan and physics digest, the variations' postcard SHA-256, `t0_et_ns`, `end_et_ns`, forces and
  integrators as JSON and the three notes. Columns: `<sc>.dx_m`.., `<sc>.drag_coefficient`,
  `<sc>.maneuver<i>.magnitude`, `.pointing_a_rad`, `.pointing_b_rad`, `<sc>.burn<i>.start_s`;
  outputs `<sc>.x_m`.., `<sc>.propellant_kg`, `<sc>.<detector>.first_s`. NaN is written `NaN` (an
  event that never fired, r of a constant column). Both files are compared whole with hand-written
  text (statistics of offsets 0, 10, 20 in closed form, Wilson of 3/3 and 2/3) and parsed back to
  the bits. `apsis-io` gained `postcard` (workspace pin, one manifest line). Lesson: before a
  contract names a digest or an encoding, check the crate lists what computes it.
- T-0205 (merged): **`apsis monte-carlo <scenario> --runs <n> --out <f.csv> [--threads <t>]`**: one
  nominal run on a plan without covariances, forked once at the plan start, the `Branch` cloned per
  k (`Branch` derives `Clone`), `apply`, `predict`, `record`, `summarize`, `write_csv` to `<f.csv>`
  and `<stem>.summary.csv`; stdout repeats the header and gives each spacecraft's mean end state
  and covariance. The first failing k in index order ends it: exit 1, no file (a failed second
  write removes the first). Tests (two spacecraft, n = 200): every row equals the library's branch
  bit for bit; the summary equals `write_csv` of `summarize` byte for byte; 1 thread, 8 threads
  and a repeat give equal bytes and stdout; each refusal by its message. Missed mutants, named:
  the `NotFinite` guard (three: unreachable, the integrator fails before an output is not finite)
  and the covariance drop (not visible in outputs: cost only).
- T-0206 (merged): **Phase 4's milestone runs in the gate**: `apps/apsis-cli/tests/milestone.rs` on
  `scenarios/leo-campaign.toml` (24 h LEO, 8 x 8 field, Sun and Moon, drag, radiation pressure, a 2 m/s
  maneuver, a 5 N 300 s burn, an umbra detector; state, drag coefficient, magnitude, pointing and
  burn start varied). 300 futures, all finite; the summary compares them (a sensitivity above
  3 / sqrt(n) is seen); the campaign takes 7.6 s on all cores (11.3 s inside the gate; bound 864 s,
  1/100 of one future's span); a repeat and `--threads 8` give identical bytes. About 116 s of CPU
  for the 300 futures: 0.39 s a simulated day on one core. The test adds about 58 s to the gate
  (three campaigns). The cost is not in the field degree, the output step or the tolerance (the
  worker varied each): T-0207 profiles it.
- T-0207 (merged): the performance figures, `docs/benchmarks.md` "Prediction" and
  `apsis-sim/benches/prediction.rs` (the world built by hand: `apsis-sim` may not load scenarios; a
  scratch driver showed the same plan digest and end-state bits as the file). On
  `scenarios/leo-campaign.toml`: a fork 111 ns (807 instructions); one 24 h future on one core 324 ms,
  2.3719e9 instructions, about 835 steps, **2.7e5 times real time: the 100x and 1000x targets are
  met**; a campaign 3.07 futures/s on 1 thread, 40.7 on 32 (12.6x); a branch 312 B plus 1256 B of
  heap, 0.54 kB of resident set each; the nominal run with a covariance 3.89x. Wall figures at load
  31 to 91, instruction counts within 0.13 %. Profile of one future (inclusive, overlapping):
  `Ephemeris::state` 75.4 %; the shadow function 59.2 % (radiation edges 33.8 %, `SolarRadiation`
  20.3 %, the umbra detector 5.3 %); `hifitime` `Epoch::from_et_seconds` 30.1 %, built about 43
  times per SPK evaluation inside `anise`'s Chebyshev evaluation; `Propagator::roots` 27.3 %; third
  bodies 17.7 %; the field 11.6 % (10.0 % the Earth rotation, the 8 x 8 sum about 1 %); drag
  10.5 %. Nothing optimised.
- **Phase 4 is complete (2026-12-12).** Every roadmap item is ticked and the milestone runs in the
  gate (`apps/apsis-cli/tests/milestone.rs`). ADRs 0035 to 0039 are fully built. `tasks/` is empty.
  **Wait for the user before turning Phase 5 items into contracts.** Carried forward, none blocking:
  - Performance, largest first: ephemeris queries are 75 % of a future (cache the Sun and Moon
    states a step stage shares between third bodies, radiation, shadow and detectors; the 43
    `Epoch` constructions per SPK evaluation are inside `anise`: an upstream issue or a direct
    Chebyshev evaluation, an ADR either way); the shadow root search; parallel scaling stops at
    12.6x on 32 threads (unexplained: memory bandwidth, the shared ephemeris, or the loaded
    machine); Phi costs 4.3x (the rest is in the stepper crate).
  - The milestone test adds about 58 s to the gate (three 300-run campaigns).
  - `propagator.rs`: the dead `near - t` passed to `method.init` in a retake; retakes are not
    counted against `max_steps`; edges closer together than a step are stepped through after a
    rejected retake (check against ADR 0029).
  - Drag partials: a backward run restarting exactly on an edge takes the side it leaves.
  - Component failures as a branch change come with Phase 6's components.
  - Process: orphaned test processes of a deleted worktree ran for hours (three `branch_changes`
    tests of T-0191, 87 % CPU each, found by T-0207 and stopped by the lead): after a merge, check
    `pgrep -fa nextest` for runs whose worktree is gone; a `retro` item for `cargo xtask merge`.
    Contracts near 350 lines met the turn limit three times: keep tasks near 200. Amend the
    contract on `main` before telling a worker a changed limit, tolerance or test. Check that a
    crate lists what a contract asks it to compute. `.claude/ledger.jsonl` was not read this phase.
- T-0179 (merged): ADR 0038 running branches in parallel. No crate: `apsis_sim::branch::predict(threads, n,
  cancel, branch: Fn(k), drain: Fn(k, Run))` on `std::thread::scope` with a shared counter, results in
  index order, the same bits for any thread count; no kept or global pool; `Run::cancel_on(&AtomicBool)`
  read atop `next_sample`, unfinished slots `Err(RunError::Cancelled)`; a `RunError` or `BranchError`
  fills its slot; a panic is re-raised. **The roadmap's "`rayon`" is replaced by this ADR.** Prototype
  (256 forks of `leo-gravity`, 6 h): 4.33 to 4.78 s on 1 thread, 0.63 to 0.71 s on 8 (6.5 to 6.9
  times), bit-identical to serial; measured at load average 44 to 71 (our own workers), so rough. One
  task, about 200 lines (`branch.rs`, `run.rs`, `tests/predict.rs`), after ADR 0035's branch tasks.
- T-0180 (merged): ADR 0039 Monte Carlo campaigns (80 lines by exception: five decisions). `apsis_sim::
  campaign`: branches fork at sample 0; variations drawn in declared order with fixed counts (`State` by
  `multivariate`, log-normal `Scale` of Cd, Cr, dry mass or propellant and `Magnitude` of a delta-v or
  thrust, `Pointing`, burn `Start`); new `Branch::displace` (amends ADR 0035) and a public
  `snapshot::digest`; per-branch `Outcome` (inputs; end state, propellant, first event per detector);
  `summarize`: shifted mean, sd, type 7 quantiles, Wilson interval, Pearson r of every input with every
  output as the sensitivity (blind to non-monotone and interaction effects), 6 x 6 covariance; the first
  failing branch ends the campaign with no file; `[monte_carlo]` in the scenario, a spacecraft
  `covariance`; `apsis predict` writes `<stem>.covariance.csv`, `apsis monte-carlo` a branches and a
  summary CSV, each headed by generator, seed, count, digests, forces, "no process noise". No statistics
  crate. Reference: sample covariance against Phi P Phi^T (Wishart 5 sigma), Mahalanobis against
  chi-square, `summarize` against `numpy` to 1e-13. Eight build steps T1 to T8 in the ADR, after ADR
  0035's, 0036's and 0038's tasks. **All five Phase 4 ADRs are merged; what remains is building.**
- **Phase 3 is complete (2026-12-11).** Every roadmap item is ticked and the milestone runs in the gate
  (`crates/apsis-io/tests/orekit_arc.rs`: five multi-day arcs against Orekit within 0.1 m and 1.2e-4 m/s).
  No task is open and no later phase is started: the user's scope ended with Phase 3. Wait for the user
  before turning Phase 4 items into contracts. What Phase 3 leaves open is in the bullets below (state
  edges, the density scatter against Orekit, the per-step cost) and in "Next".
- T-0167, T-0168 (merged, 177f9da): line of sight between spacecraft in the run (ADR 0033):
  `apsis_core::sight::LineOfSight`, `Ephemeris::radii`, `Propagator::roots`, `apsis_sim::run::PairDetector`,
  `StateEvent::other`, `pairs` on `Run::new` and `Run::resume`. 18 (leo_polar) and 28 (leo_geo) events equal
  CSPICE `gfoclt`, largest epoch difference 1.22e-7 s against 1e-6 s; samples and checkpoints bit-identical
  with and without pairs; numerics-validator `VALID`; 512 tests. Mutants on the merged tip: 312 tested, 100
  caught, 190 unviable, 19 timeouts (loops that never end), 3 missed and equivalent (`bisect` `>` to `>=`,
  `span` `<` to `<=`, `max_check` to 1.0, which only samples more finely). Snapshot `VERSION` stays 11.
  Limit not in ADR 0033 (it is at its line cap): at the shared end of two consecutive overlaps the value
  comes from two interpolants that agree to rounding, so a root within rounding of a step end may be
  reported twice or not at all; documented on `search` in `run.rs`, not fixed.
- T-0169 (merged, 08d1502): line of sight in the scenario file (`{ line_of_sight = { name, between, body,
  margin_m } }` into `Scenario.pairs`, `DetectorKind::LineOfSight` last), the events file (`EVENTS_VERSION`
  2, column `other`), the CLI (`&s.pairs` on new and resume) and `scenarios/leo-crosslink.toml` (28 events
  over 24 h). Snapshot `VERSION` 12: only the version byte and the trailer of the pinned bytes moved. The
  loader asks for ITRF93 coverage only when the body's radii are unequal (lead decision: the ADR's comment
  names no exception, the model needs axes only then), so a Moon pair loads without `earth_bpc`. Two
  review passes; the second found the untested resume path, digest and unknown `other` name, all now
  tested. `slice.rs` removes its stale file. Mutants: 32 tested, 0 missed.
- T-0170 (merged, d8a3e54): benchmark rows `dop853_1e-12_srp` (85.7 ms), `_drag_nrlmsise00` (118 ms) and
  `_full` (20 x 20 field, Sun, Moon, radiation pressure, NRLMSISE-00 drag: 284 ms per 24 h, 3.04e5
  simulated s per wall s); every row of `docs/benchmarks.md` re-measured in one run. Two runs of the same
  code differed by up to 34 % in a row (the machine is a desktop in use and the runs go through the
  background slice), so the table is rough. Against the commit of the old table (b92c04b) measured the
  same day: `rk4_10s` is 38 to 44 % slower (771 us to 1.06 and 1.11 ms, spread 4.7 %), about 40 ns a step;
  no other row is clearly slower. The propagator changes in between are the edges (T-0162, T-0163) and
  `roots` (T-0168); the cause is not confirmed and not fixed: see Phase 4's performance item.
- Tests build at opt-level 2 (6cc8479): the gate's test step takes 18 s (was 548 s), a whole mutation run
  of 312 mutants 881 s, a hung mutant about 51 s (was 1646 s).
- Decided after T-0163 (lead): state edges (heights, the antimeridian) keep their documented remainder, one
  step's b12 h |da| per crossing (2e-8 m/s at 300 km, millimetres over 6 h). A fix needs either sides passed
  to `ForceModel::accelerate` (the `nrlmsise00` crate picks its branch itself) or a stage error estimate the
  integrator crate does not expose: not built in Phase 3. `Exponential` gets no edges: 3 to 6 mm over 6 h.
- Tooling: `cargo xtask mutants` runs four mutants at a time, waits three times the baseline on a hang (was
  five; 82 % of a T-0163 run went to 19 hangs) and takes a commit: `cargo xtask mutants <commit>` mutates
  only what changed since. One full run per task, after review and validation; then only the range.
- Tooling: the Stop hook ran its own verify beside a worker's cargo run in one worktree (shared
  `target/tmp`, "a file changed"); fixed in `.claude/hooks/stop.py` (it skips while a cargo run is live).
- Open: Apsis's density against Orekit's at single rows of the arcs differs by up to 6e-6 (rms 1.2e-6; mean
  1e-7, centimetres). ADR 0034 suspects the reference's truncated constants at the antimeridian and
  midnight; unchecked. Look at it when `orekit_arc.rs` is tightened.
- The ADR notes are done (lead, f2254e3): ADR 0021 points at ADR 0028 for the restart; ADR 0029 states the
  version it merged as (9). Every dataset in `crates/apsis-io/datasets.toml` states its licence.
- **Scope now (user, 2026-12-09: "continue through all of phase 3"):** all of Phase 3, no later phase; the
  earlier pause after drag and radiation pressure is lifted.
- Fidelity profiles (ADR 0031, T-0144, merged): profiles are defined in the file (`profiles = [{ name,
  forces, integrator }]`), the top-level pair is `default`, a spacecraft's `profile` selects one; no
  built-in names; the integrator moves from `Plan` into `SpacecraftConfig`; `Physics::forces` becomes one
  list per spacecraft; names are not digested; one `VERSION` bump. Step 1 merged (T-0151); step 2 is T-0153, the scenario keys.
- `scenario.rs` order (one open task at a time): the profiles keys (T-0153, `VERSION` 8), then the
  NRLMSISE-00 keys, minor bodies, line of sight; each bumps `VERSION` by one at merge.
- Minor bodies (ADR 0032, T-0149, merged): a kernel is a manifest dataset or a user file `{ path, sha256 }`;
  new dataset `mar099s` (Phobos, Deimos; 67 594 240 bytes, sha256 997dc93b...e4e1ff: the ADR has it whole);
  `ephemeris.bodies` gives a GM or radius the constants lack; `Ephemeris::load` must refuse a segment not in
  J2000 or of a type anise does not evaluate (anise 0.10.6 returns an ecliptic kernel's values as J2000,
  silently; Horizons' type 21 is unsupported). To build: (1) mechanic: pin `mar099s`; (2) pair in
  `apsis-core`: `load` refusals, `Body`, `with_bodies`, positions against CSPICE; (3) pair: scenario keys.
- Line of sight between spacecraft (ADR 0033, T-0150, merged): a pair detector in the run loop; `advance`
  steps the track whose step ends earliest; ellipsoid grown by a margin; events gain `other`,
  `EVENTS_VERSION` 2. Three tasks with their owned files: `/home/davidyoung/claude-scratch/apsis-T-0150/tasks.txt`
  (tests with the call-site edits, model, scenario and output); after T-0151 on `run.rs`. The reference
  script must print the tangent-height rate per crossing (the accuracy argument needs 20 m/s or more).
- Lesson: reference-test tasks against Orekit (generator, fixtures and tests in one) overran the 60-turn
  limit twice (T-0118, T-0121): split the generator and fixtures from the tests next time.
- To write, to complete Phase 3 (the user's instruction: finish Phase 3 in full, start no later phase,
  defer only what cannot reasonably be built now): the NRLMSISE-00 and space-weather ADR; station masks
  and availability; fidelity profiles; minor bodies from kernels; line of sight between spacecraft (ADR 0026
  deferred it: look again); the Orekit arc with drag and SRP (the milestone); `docs/benchmarks.md`
  re-measured on a quiet machine (the 2026-12-09 rows were taken with workers running: existing rows came
  out 30 % slower than the day before).

## Next

- Only one open task may own a given `lib.rs` or the root `Cargo.toml` at a time.
- Phase 2 is complete (mode changes and commands moved to Phase 6, ground tracks and access to Phase 3).
- Carried over from Phase 1 by decision:
  - body-fixed and ecliptic axes wait for the Phase 3 Earth BPC (ADR 0008); LVLH beside RTN with its first
    consumer;
  - `kepler::propagate` accuracy on fast hyperbolas (5.4 cm on a 661 s arc, ADR 0014): find the cause;
  - a run-wide `max_steps` budget (today per segment and per resume);
  - a cross-check of the N-body reference against Orekit or GMAT (neither was usable on this machine);
  - the propagator maps every integrator failure to `StepSizeUnderflow`.

## Lessons for contracts

- A test task is compiled and linted against the model's stub (`tasks/<model id>.stub/`, see `task-contract`),
  but its tests cannot run until the model exists. After the model worker commits, the lead rebases
  `task/<model>` onto `task/<tests>` and runs `cargo xtask check -p <crate>` and `cargo xtask mutants` in the
  model worktree; missed mutants that need a new reference test go to the test worker.
- State singular-case and threshold conventions in both contracts; the T-0009 worker had to invent one.
- One concern per dependency ADR: T-0004 covered five and hit the turn limit.
- Size `max_lines` from the public API, not the logic: every public field and function needs a doc line, and
  each acceptance test is about ten lines. Three contracts in a row were set too low and had to be raised.
- Iterative solvers go to `numerics-engineer`, not `implementer`. Their contracts name the hard regions (near
  singular, near periodic, extreme eccentricity) and require explicit test cases there: property tests run with
  a fixed seed (`PROPTEST_RNG_SEED=0`) and sample too few orbits to find a failure rate of one in 10^4.
- A worker's claim that a missed mutant is equivalent is a claim: `numerics-validator` found four of ten were
  not. Ask the validator to judge each one.
- An ADR contract that says "prototype every serious candidate" has no bound: the Lambert ADR prototyped seven
  crates and its own solver and hit the 80-turn limit. Cap the candidates (three) and name the cases.
- A tolerance copied from an ADR holds only for that ADR's orbit and span. T-0046 needed four rounds: state in
  the contract which measurement applies to the test's own orbit, or have the validator measure it.
- Reference tests taken from published cases cover ordinary geometry only. For an iterative solver the
  contract must name the edges of each branch as rows (Lambert: `tof` at 1.005 and 1.0 x T_min, lambda near -1
  at M >= 1), and the validator must be sent the worker's mutant claims: the fixed validator prompt carries
  none of the report.
- proptest writes regressions beside the test file (`tests/<name>.proptest-regressions`), not in
  `proptest-regressions/`; with the fixed seed, pin a found failure as an explicit case instead.

- Before touching a worker's worktree, confirm the worker has reported and `git status` there is clean: a lead
  `git reset --hard` discarded a fix the worker had just re-applied.
- Exact equality on epochs built by ET arithmetic cannot hold across a scale change: an epoch is whole
  nanoseconds and the scale offset is not. Time tests assert text-to-text identity, or 1 ns.

- A worker's "equivalent mutant" on a comparison is often a missing boundary case: `1 + e * cos` against
  `1 + e / cos` was called equivalent and a hyperbola told them apart. Check each claim by hand.
- Size a model's `max_lines` from its stub: the stub's line count plus the logic. Scenario loading needed 300
  where the contract allowed 230 and the stub alone was 104.

- A stub's manifest lists only what the library itself will name; crates only the tests need go under
  `[dev-dependencies]`. The CLI worker added dummy type annotations to keep two such crates "used".
- State times in a contract from the ADR, not from memory: durations are ET seconds and burn epochs UTC text, so
  "the burn falls on a sample" was false by 5.9 us and cost a round trip.
- `tasks/` disappears when its last contract merges: `mkdir -p tasks` before writing the next one, and never
  dispatch in the same message as the commit that creates the contract.
- A test task edits no file under `src/`: `xtask` builds `apsis-io`, so a source call site changed for a new
  signature stops `verify` on the test branch (T-0167). When a model changes a signature, the stub holds
  every source file that calls it, edited, and the model task owns those files.
- One `cargo xtask mutants` run per task, after review and validation; after a later change, only
  `cargo xtask mutants <commit>`. T-0163 ran the whole branch four times.
- Tests build at opt-level 2 (`[profile.dev]`, 6cc8479): unoptimised, the gate's test step took 548 s and a
  hung mutant 1646 s; optimised, 18 s after a 42 s build, all tests unchanged. When a run is slow, measure
  where the time goes before tuning its flags.
- Size a test contract by its behaviours, about 15 lines each plus 40 for helpers, not by a round number: the
  first four Phase 6 contracts (T-0270, T-0271, T-0273, T-0275) were all too tight. Workers then merged
  behaviours into one test, skipped rustfmt, or dropped a test (T-0270). Ask in review what was trimmed to fit.
- A tolerance of "the last printed digit" is checked against the reference's own equations before dispatch: the
  US76 table misses its equations by up to 0.99 of a digit, and the chosen crate then missed the table by 1.004.
- "Reuse function X" in a contract is checked at the first input the caller gives it: `campaign::turn` is NaN at
  a zero angle, where every search of ADR 0052 starts.

## Roadmap

### Phase 1 - Simulation core

Decisions first, then the first vertical slice, then the rest of the core.

- [x] ADR: crate layout and layering: ADR 0001.
- [x] ADR: ODE integration: ADR 0002.
- [x] ADR: ephemeris, frames and time: ADR 0003.
- [x] ADR: units and state representation: ADR 0004.
- [x] Core types: Cartesian state, Keplerian elements and conversions (T-0006, T-0008, T-0009).
- [x] Time (T-0007; UT1 waits for Phase 3): epochs and time scales, continuous internal time, UTC only at boundaries. Reference: `hifitime` and
      SPICE leap-second data. Per ADR 0003: epochs in `TimeScale::ET`, never hifitime `TDB` (6.9 us off SPICE);
      the boundary parser rejects second 60 (hifitime reads it as 59); no arithmetic on UTC-scale epochs.
- [x] Reference frames (T-0033, T-0019): barycentric and body-centred J2000 through `Ephemeris::transform`, RTN.
      Body-fixed and ecliptic axes wait for the Phase 3 BPC, LVLH for its first consumer (ADR 0008). Reference: SPICE.
- [x] Analytical two-body propagation (T-0010, T-0011).
- [x] Numerical integration: RK4, DOPRI5 and DOP853 behind one propagator interface (T-0016, T-0017).
- [x] Composable force models as traits; point-mass gravity first (ADR 0006; T-0014).
- [x] Impulsive maneuver (T-0018, T-0019). Reference: Hohmann transfer delta-v, Vallado.
- [x] Scenario loading from TOML with a versioned schema (ADR 0009; T-0034, T-0035).
- [x] Trajectory export: CSV and a versioned binary format (ADR 0010; T-0027, T-0028).
- [x] Headless CLI: `apsis run` and `apsis validate` (ADR 0012; T-0039).
- [x] **First vertical slice** (T-0038, T-0039; benchmark in T-0043) (`BRIEF.md` section 20): load a scenario, propagate 24 h, execute a scheduled
      maneuver, export the trajectory, validate against a reference, benchmark.
- [x] Dataset management (ADR 0007; T-0015, `cargo xtask fetch`): manifests with source, version, retrieval
      time, validity, SHA-256 and licence; `cargo xtask fetch` with pinned, cached, offline use.
- [x] Ephemerides through `anise` (ADR 0008; T-0032, T-0033): Sun, planets, major moons; immutable and shared by `Arc`. Reference: SPICE.
- [x] N-body propagation with third-body gravity (T-0036, T-0037). Reference: published reference trajectories, GMAT or Orekit.
- [x] Simulation clock (`Realtime`, `Accelerated`, `Unbounded`) and deterministic event scheduler (ADR 0011;
      T-0024, T-0030, T-0031); simulation
      time, wall time, step size and output rate independent. Reference: deterministic replay.
- [x] Criterion benchmarks for propagation (T-0043; `docs/benchmarks.md`), reporting simulated seconds per wall second with hardware, scenario,
      models and tolerances stated.

**Milestone:** Earth-orbit and interplanetary trajectories propagate to within stated tolerance of reference
solutions, in the gate.

### Phase 2 - Spacecraft and mission engine

- [x] ADR: entity and component model: ADR 0013 (T-0044), plain structs; immutable vehicle configuration in an
      `Arc` slice, separate from mutable `WorldState`.
- [x] Spacecraft entity with rigid body and mass properties (translation only): T-0048, and the run over a
      world, T-0057.
- [x] Propulsion: finite-duration burns, thrust and specific impulse, mass depletion (ADR 0016; T-0053 to
      T-0059; in the scenario schema since T-0073). Reference: the rocket equation and an independent
      integration; GMAT was not usable.
- [x] Mission events driven by the scheduler: maneuvers and burns (ADR 0015, 0016). Mode changes and
      commands moved to Phase 6 by the user's decision: a mode has no meaning before subsystems exist.
- [x] Eclipse detection (umbra and penumbra) as integrator events (ADR 0018; T-0063 to T-0071). Reference:
      CSPICE `gfoclt`. Open: the run loop reacting to located events.
- Ground tracks, line of sight and access windows: moved to Phase 3 by the user's decision (they need
  Earth-fixed axes).
- [x] Scenario definitions for LEO, GEO, lunar and interplanetary cases; JSON alongside TOML (ADR 0020;
      T-0072 to T-0074).
- [x] World-state snapshot and restore; versioned checkpoint format (ADR 0019, 0022; T-0066, T-0067, T-0083,
      T-0084).
- [x] Replay of a recorded run (ADR 0022; T-0084). Reference: bit-identical output on one platform.
- [x] Lambert targeting (ADRs 0014, 0017; T-0051, T-0052). Reference: published Lambert test cases (Vallado,
      Curtis, Battin, Der, GMAT) and the Kepler round trip.

**Milestone:** a complete spacecraft mission runs reproducibly without a GUI, and replays identically from a
checkpoint.

### Phase 3 - High-fidelity environment

- [x] Earth orientation: ITRF93 from NAIF's combined Earth BPC, pinned in the manifest (ADR 0023; T-0087 to
      T-0089). No UT1 in Phase 3. Reference: CSPICE frame transformations.
- [x] Ground-station access windows (ADR 0026; T-0110 to T-0115). Ground tracks: by decision left
      to consumers through `transform` and `geodetic` (T-0089, tested against CSPICE). Line of sight between
      spacecraft (ADR 0033; T-0150, T-0167 to T-0169). Reference: CSPICE `gfposc` and `gfoclt`.
- [x] Gravity: J2, then J3 and J4, then spherical harmonics of configurable degree and order, up to EGM2008
      (ADR 0025; T-0098 to T-0100, T-0105, T-0106, T-0108, T-0109 Orekit arc, T-0116 benchmarks).
      Reference: EGM reference cases; GMAT or Orekit.
- [x] Atmosphere: exponential model, then NRLMSISE-00 through a validated crate; space-weather ingestion
      (F10.7, Ap) (ADR 0029; T-0130, T-0134, T-0136, T-0139, T-0140, T-0145, T-0147, T-0148, T-0157).
      Reference: the model's published cases; Orekit.
- [x] Atmospheric drag force model (ADR 0027; T-0118, T-0119, T-0124 to T-0126, T-0129), with the
      exponential atmosphere.
- [x] Solar radiation pressure with eclipse shadowing (ADR 0028; T-0121 to T-0123, T-0127, T-0128, T-0135,
      T-0137, T-0138, T-0141).
- [x] Ground infrastructure: stations with masks and availability (ADR 0030; T-0131 to T-0133, T-0142,
      T-0143, T-0146).
- [x] Fidelity profiles: named sets of force models and tolerances selectable per scenario and per vehicle
      (ADR 0031; T-0144, T-0151, T-0153).
- [x] Minor bodies configurable from kernels (ADR 0032; T-0149, T-0152, T-0154, T-0155, T-0159).

**Milestone:** high-fidelity Earth-orbit propagation matches GMAT or Orekit over multi-day arcs within stated
tolerance.

Met (T-0109, T-0166): `crates/apsis-io/tests/orekit_arc.rs`, five three-day arcs against Orekit, each within
0.1 m and 1.2e-4 m/s. Phase 3 is complete (2026-12-11).

### Phase 4 - Predictive engine

- [x] Independent branches forked from an immutable snapshot; shared read-only environment; the live simulation
      is never mutated by a prediction.
- [x] Branch modifications: maneuvers, burns, configuration, displacement, end, output, detectors (station
      availability). Component failures come with Phase 6's components: there is none to fail yet.
- [x] Parallel branch execution: bounded threads, cancellation, resource limits (ADR 0038: scoped threads,
      no `rayon`).
- [x] Prediction versioning and invalidation when the live state updates.
- [x] Estimated state type: state, covariance, epoch, frame, provenance.
- [x] State-transition matrix and covariance propagation. Reference: finite-difference check; Orekit.
- [x] Monte Carlo: parameter sampling with a named seeded generator, deterministic per-branch seeds, stable
      ordering of aggregated results. Reference: statistical reference distributions.
- [x] Sensitivity analysis and statistical aggregation; outputs report uncertainty and model assumptions.
- [x] CLI: `apsis predict` and `apsis monte-carlo`.
- [x] Performance: prediction latency, steps per second, memory per branch, Monte Carlo throughput, parallel
      scaling, error against reference; target 100x real time for a representative orbital scenario, then 1000x.
      Start with the per-step cost Phase 3 added: `rk4_10s` went from 771 us to about 1.1 ms per 24 h (40 ns
      a step) between b92c04b and d8a3e54; and measure on a machine with nothing else running.

**Milestone:** hundreds of alternative mission futures run and compare faster than real time, reproducibly.

Met (T-0206, T-0207): `apps/apsis-cli/tests/milestone.rs`, 300 futures of `scenarios/leo-campaign.toml` compared
in 7.6 s, byte-identical on a repeat and on 8 threads; one future runs 2.7e5 times real time on one core.
Phase 4 is complete (2026-12-12).

### Phase 5 - Real-time digital twin

- [x] ADR: service boundary: modular monolith first; what justifies a separate worker or server.
- [x] CCSDS Orbit Data Messages: OPM, OMM, OEM read and write. Reference: CCSDS example messages.
- [x] SGP4 propagation with explicit TEME handling. Reference: Vallado SGP4 verification vectors.
- [x] Public catalogue ingestion from Space-Track or CelesTrak (GP/OMM); never treated as precise ephemerides.
- [x] Telemetry ingestion on `tokio`: timestamped, out-of-order, missing and stale data, provenance, connection
      recovery, historical replay. The physics engine never depends on the network.
- [x] Measurement models and updates; extended and unscented Kalman filters. Reference: Orekit orbit
      determination; filter consistency tests. The extended filter only: ADR 0045 rejected the unscented.
- [x] Orbit determination and state reconciliation into the current best estimate. Sequential only: batch
      orbit determination has no ADR and is not built.
- [x] Continuous predictive execution from the live estimate.
- [x] Remote service API: Protobuf and gRPC (`prost`, `tonic`); `apsis serve`.

**Milestone:** a digital twin stays synchronised with a real orbital object from available observations and
continuously predicts its future state.

Met (T-0264): the twin of Sentinel-1C, ADR 0048. Its limits: the fixes are a smoothed orbit product from the same
tracking as the truth, the bounds are 2x the prototype's values, and the predicted covariance is about tenfold too
wide. Phase 5 is complete (2026-12-16).

### Phase 6 - Vehicle dynamics and launch

- [x] Six-degree-of-freedom dynamics with quaternion attitude. Reference: Basilisk; torque-free motion and
      momentum conservation.
- [ ] Attitude control: reaction wheels and thrusters, actuator limits, sensor noise, control laws.
      (The controller is merged and validated; not yet in the run or the scenario file.)
- [x] Subsystems with configurable fidelity: power generation and battery, thermal, communications, data
      storage, flight-software modes, failures.
- [x] Mode changes and commands as scheduled mission events, with the flight-software modes above (moved
      from Phase 2).
- [ ] Constraint evaluation: power, access, thermal and orbital limits.
      (In the run, files, CLI, campaign and session: done. Left: the margin as an optimiser quantity.)
- [ ] Launch vehicles on the same entity model: stages, engines, propellant, changing mass and inertia.
- [ ] Ascent: thrust curves and throttle, drag, guidance programs, staging, fairing separation, payload
      deployment, all as scheduled events. Reference: a published ascent trajectory.
- [x] Maneuver and mission-plan optimisation.

**Milestone:** a launch-to-orbit-to-operations mission simulates end to end.

### Phase 7 - Native 3D interface

- [ ] ADR: viewer architecture: the viewer consumes snapshots and submits commands; it never owns physical
      state, and interpolation never touches integration.
- [ ] Bevy renderer for Solar System, planet-centred and spacecraft views.
- [ ] Floating origin and camera-relative coordinates over the `f64` state (evaluate `big_space`); true-scale
      and labelled illustrative modes.
- [ ] Trajectories, ground tracks, maneuver and thrust vectors, access lines, launch trajectories, uncertainty
      envelopes.
- [ ] `egui` controls: simulation speed, scenario branching, event timeline.
- [ ] Telemetry and analysis plots with `egui_plot`.
- [ ] NASA imagery assets recorded in dataset manifests; `apsis viewer`.

**Milestone:** the complete platform is operable from the native desktop application.

### Across all phases

- [ ] Numerical reproducibility within stated tolerances across supported platforms.
- [ ] Optional YAML scenario support.
- [ ] Public Rust API matching the shape in `BRIEF.md` section 12, with a crate-level example per crate.

## Open tooling decisions

- **Mutation testing as a gate.** `cargo xtask mutants` is advisory today: workers run it before `DONE`. A trial
  on a weak test caught it (9 arithmetic mutants missed) and also flagged one equivalent mutant (`>` against
  `>=` on a tie). After the first numerical task, decide whether to move it into `cargo xtask verify`, with
  equivalent mutants excluded in `.cargo/mutants.toml`.

- **A mutant that times out fails `cargo xtask mutants`.** T-0047: `||` to `&&` in a loop's stop test hangs
  the tests; cargo-mutants counts it as caught but exits non-zero. Decide: a per-mutant timeout treated as
  caught in `xtask`, before mutation testing becomes a gate.

## Dependency findings (checked 2026-12-08; inputs to the ADRs)

| Crate | Finding |
|---|---|
| `differential-equations` | Chosen in ADR 0002, pinned =0.7.1, Apache-2.0. Built-in events are too coarse. |
| `ode_solvers` | Rejected: DOP853 is first order on time-dependent equations (issue #44); no events. |
| `anise` | Chosen in ADR 0003, pinned =0.10.6, MPL-2.0, no default features. Re-evaluate 1.0 on release. |
| `hifitime` | Chosen in ADR 0003, pinned =4.3.2, MPL-2.0. Defect: TAI to UTC applies each leap second about 36 s early; worked around in `time::format_utc`. Second defect: the leap table is compared in f64 seconds, so the last 238 ns before a leap second take the next offset; worked around in `time::leap_offset` (T-0242). Neither is reported upstream. Re-check both on upgrade. |
| `satkit` | Rejected as an owner in ADR 0003 (own time type, implicit downloads). Still a candidate for
  NRLMSISE-00 and SGP4; gravity to degree and order 70 only. |
| `nyx-space` | AGPL-3.0: banned in `deny.toml`. |
| `bincode` | Discontinued: banned. Use `postcard` with a version header for checkpoints. |
| `rand` | No cross-version stream guarantee: pin `rand_chacha` exactly and name the generator. |
| `ccsds-ndm` | The only broad CCSDS ODM parser; version 0.0.x, test before trusting. |
| `nalgebra`, `rayon`, `tokio`, `serde`, `clap`, `proptest`, `approx`, `criterion` | Active; usable as the brief suggests. |
