# 0015. The run over a world

Status: accepted
Date: 2026-12-08

## Decision
`Run` advances its `World` as one track per spacecraft: ADR 0011's segment loop with its own propagator, forces,
events and cursor. **Independence rule:** a track's segments end only at its own spacecraft's event epochs and at
`end`, its propagator sums only that spacecraft's forces, and samples read its dense output without cutting a step,
so each trajectory is bit-identical to a run of that spacecraft alone. ADR 0011 holds per track: it takes its own
events in the stable-sorted schedule order, so one spacecraft's same-epoch events apply in input order; landing is
unchanged. The start is the orbits' common epoch. `InvalidPlan` adds to ADR 0011's cases an empty world, orbit epochs
that differ, an event naming an id not in the world, and `forces` or (on `resume`) a checkpoint whose length is not
the world's. `next_sample` advances every track to the sample epoch, writes each orbit into the run's `World` and
lends its `WorldState`; `finish` returns the `World` at `end`, after its events, ready to fork. **Forces** are one
list per spacecraft, indexed by id: a shared model is one `Box` per list (`ThirdBody` shares its `Arc<Ephemeris>`);
drag, radiation pressure or a finite burn (ADR 0016) is an entry on one list. `RunCheckpoint` (`Clone`, serde) is ADR
0013's `WorldState` at the last sample plus each track's ADR 0011 position: the snapshot task serialises it. A
`WorldState` alone starts a new run, deterministic but not bit-identical to the uninterrupted one (step sizes
restart). A state event (T-0047) is located per track after each step and ends that track's segment at its root.
Tracks step serially in id order; sharing no mutable state, they would give identical results under `rayon`, but
Phase 4 parallelises branches first.

```rust
pub enum Event { Maneuver(SpacecraftId, ImpulsiveManeuver) } // Copy + serde; Schedule unchanged
impl Event { pub fn epoch(&self) -> Epoch; pub fn spacecraft(&self) -> SpacecraftId;
    pub fn apply(&self, s: &CartesianState) -> Result<CartesianState, ManeuverError>; } // ADR 0016 may widen s
pub struct Plan { pub world: World, pub end: Epoch, pub output: hifitime::Duration, // Clone + Debug
    pub integrator: Integrator, pub schedule: Schedule }
pub struct SpacecraftCheckpoint { pub segment: Segment, pub segment_end: Epoch, // Copy + serde
    pub step_start: Checkpoint, pub next_event: usize } // index into this spacecraft's own events
pub struct RunCheckpoint { pub world: WorldState, pub spacecraft: Vec<SpacecraftCheckpoint>, pub next_sample: u64 }
pub enum RunError { InvalidPlan, Propagation(PropagationError), Maneuver(ManeuverError) } // unchanged
impl<'a> Run<'a> { // forces[i] acts on SpacecraftId(i)
    pub fn new(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>]) -> Result<Self, RunError>;
    pub fn resume(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>], at: RunCheckpoint) -> Result<Self, RunError>;
    pub fn next_sample(&mut self) -> Result<Option<&WorldState>, RunError>; // None once past `end`
    pub fn checkpoint(&self) -> RunCheckpoint; pub fn world(&self) -> &World; // at the last sample, or plan.world
    pub fn finish(self) -> Result<World, RunError>; } // at `end`, after its events
```

Call sites: `crates/apsis-sim/src/schedule.rs` (`Event`, test helper); `crates/apsis-sim/src/run.rs` (the above,
a private `Track`); `crates/apsis-sim/tests/run.rs` (a one-spacecraft `World`, `SpacecraftId(0)`, `vec![forces()]`,
spacecraft 0's samples, cloned checkpoints, new `InvalidPlan` cases, the prototype as a test); `fn run` in
`apps/apsis-cli/src/lib.rs` (one spacecraft named by the file stem, masses 0.0 until a schema bump, `&[forces]`,
writes spacecraft 0). Trajectory formats (ADR 0010) and `apps/apsis-cli/tests/slice.rs` do not change.

## Why
Rule 2 and BRIEF section 2: a spacecraft's prediction must not depend on what else is in the world. Prototype (not
merged) on `apsis-core` and `apsis-sim::world`, 24 h, 60 s output, DOP853 rtol = atol = 1e-12: r = 6878 km at 1.005
circular speed, i = 51.6 deg; 26 560 km circular, i = 55 deg, plus a 1e-7 m/s^2 force; 7000 km at 1.3 circular
speed, i = 63.4 deg. Six burns, interleaved: off-grid on 0 and 2, one on a sample epoch, one off-grid epoch for one
on 0 and two on 2. Resumed after every sample against straight: 1442 of 1442 bit-identical. Each spacecraft
against a one-spacecraft world and against today's single-state `Run`: bit-identical, the burnless one too.

## Rejected
- Cutting every track at every event epoch: in the prototype no spacecraft then matched its run alone.
- One propagator over a stacked 6N state: one step size and error norm for all couples every trajectory.
- A shared force slice plus per-spacecraft extras: the propagator takes one slice, so it would concatenate.
- `next_sample` returning an owned `Vec`: an allocation per sample; the caller clones what it keeps.
