# 0035. Prediction branches

Status: accepted
Date: 2026-12-12

## Decision
- **Branch** (new `apsis_sim::branch`) owns a clone of the live `Plan` and a `RunCheckpoint`, borrows the run's `&'a`
  force, detector and pair slices, and starts as `Run::resume`. `Run::fork(&self)` forks at the last sample, t0 (none
  before the first), keeping no borrow of the run; a checkpoint or snapshot forks by `Run::resume(..)?.fork()`; `None`
  once the run has returned `None`. Models take `&self`, config has no `&mut`: nothing writes into the live run.
- **Bit for bit**: unchanged, it is `resume` of the live plan and checkpoint; with changed events, end or output, the
  uninterrupted run with them written in (`resume` recomputes each `segment_end` as `segment_at` does, equal if
  unchanged, and retakes the step from `step_start` under it); `configure`d, `Run::new` from the world at t0, no pairs.
- **Changes** act after t0, so applied events keep their indices; `configure` gives the branch its own config `Arc` and
  restarts that track at t0. **Areas move into `Segment`**, as `Drag` and `SolarRadiation` bake them in (`scenario.rs`
  `build`): forces read only the config and **stay borrowed**. `observe` swaps detectors (windows: `Access`, ADR 0030).
  Phase 6 failures: a config field or `Event` variant, no hook. `start` refuses what `resume` does.
- **Versioning**: `Origin` is SHA-256 of postcard(plan), once per `Run::build`, and t0. Stale when the live plan
  differs (a replan; Phase 5 telemetry resumes on a new plan) or the live t0 reached `until`, the earliest changed
  epoch. Invalidation is that test; cancelling is the `rayon` ADR's. A counter would have no owner across replans.
- **Returns** the `Run` (samples, events, `finish` for the `World`); `Provenance` is read before `start`. A fork is
  four `Vec`s and an `Arc` count: about 430 B a spacecraft, 90 B an event, from the field types. **`Branch` is `Send +
  Sync`**; `Run` stays `!Send` (its `Box<dyn Stepper>` has no `Send` bound) and is built by the worker in `start`.

```rust
pub struct Branch<'a> { plan: Plan, at: RunCheckpoint, forces: &'a [Vec<Box<dyn ForceModel>>],
    detectors: &'a [Vec<Detector>], pairs: &'a [PairDetector], provenance: Provenance }
#[derive(Clone, Copy, Debug, PartialEq)] pub struct Origin { pub plan: [u8; 32], pub fork: Option<Epoch> }
#[derive(Clone, Copy, Debug, PartialEq)] pub struct Provenance { pub origin: Origin, pub until: Option<Epoch> }
#[derive(Debug, PartialEq, thiserror::Error)] pub enum BranchError { Outside, NoSuchEvent, Spacecraft, Output }
impl Provenance { pub fn current(&self, live: &Origin) -> bool; } // same plan, live.fork before until
impl<'a> Branch<'a> { // Outside: an event not in (t0, end], an end at or before t0 or before an event
    pub fn schedule(&mut self, event: Event) -> Result<(), BranchError>; // until = min(until, epoch)
    pub fn cancel(&mut self, event: &Event) -> Result<(), BranchError>; // and NoSuchEvent; same until
    pub fn configure(&mut self, id: SpacecraftId, config: SpacecraftConfig, propellant: f64)
        -> Result<(), BranchError>; // Spacecraft: no such id, burning at t0, an area added or dropped; t0 + 1 ns
    pub fn set_end(&mut self, end: Epoch) -> Result<(), BranchError>;
    pub fn set_output(&mut self, output: Duration) -> Result<(), BranchError>; // Output: <= 0 or t0 off its grid
    pub fn observe(&mut self, detectors: &'a [Vec<Detector>], pairs: &'a [PairDetector]);
    pub fn provenance(&self) -> Provenance; pub fn start(self) -> Result<Run<'a>, RunError>; }
impl<'a> Run<'a> { pub fn fork(&self) -> Option<Branch<'a>>; pub fn origin(&self) -> Origin; } // keeps slices
pub struct Segment { /* epoch, frame, mass, thrust */ pub drag: Option<DragArea>, pub radiation: Option<RadiationArea> }
impl Drag { pub fn new(atmosphere: Arc<dyn Atmosphere>, ephemeris: Arc<Ephemeris>) -> Self; } // NaN, no area
impl SolarRadiation { pub fn new(ephemeris: Arc<Ephemeris>) -> Result<Self, EphemerisError>; } // NaN, no area
```
**Tests** (`apsis-sim/tests/branch.rs`, `tests/run.rs`'s world and burns, a pair), bit for bit: unchanged at every
sample against the uninterrupted run; an added maneuver (on a sample, off grid, in the step holding t0, beside another's
burn), a cancel, an end, an output against the plan written so; `configure` against `Run::new` at t0; live samples while
branches drain against a run without; each refusal; `Send`. **Tasks**: (1) areas into `Segment`, ~150 lines:
`apsis-core` `force.rs`, `atmosphere.rs`, `radiation.rs`, `propagator.rs`, each `Segment` literal and model call in
tests and benches, `scenario.rs`, `run.rs`, `snapshot.rs` (`VERSION` 13), results unchanged. (2) Fork, ~200: `run.rs`,
`snapshot.rs`, new `branch.rs`, `lib.rs`, `tests/branch.rs`. (3) Changes, ~250: `branch.rs`, `tests/branch.rs`.

## Why
Rule 2, BRIEF section 9. ADR 0015 resumes bit for bit, so recomputing one derived field makes each change a resume.

## Rejected
- Rebasing the plan at t0: `interleave` orders tracks by seconds from the start, so pair events could move.
- `Arc<dyn ForceModel>` per branch with caller-rebuilt `Drag`: two copies of each area that can disagree.
- Collecting every sample: memory grows with branches times samples; the caller keeps what it needs.
