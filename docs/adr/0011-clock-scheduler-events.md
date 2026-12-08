# 0011. Simulation clock, scheduler and events

Status: accepted
Date: 2026-12-08

## Decision
A run in `apsis-sim` is a pull loop: `Run::next_sample` steps the `Propagator` only as far as the next sample
needs; the CLI paces its pulls with `ClockMode::release_at`, a pure map from simulation to wall time compared
with its own elapsed wall time. The run never sees a clock, so no mode can change the trajectory. Samples sit at
`start + k * output` in exact `hifitime` nanoseconds, read from the dense output of their step, and never feed
back, so step size and output rate are independent. `Schedule` stable-sorts events by epoch once; the run walks
it with a cursor. **Ordering:** same-epoch events apply in input order, each to the previous result, before the
sample at that epoch (samples are right-continuous); events at `end` apply before the final state, after it never.
**Landing:** a segment ends at the next event epoch or `end`, `Propagator::step` cuts its last step to that `dt`
bit-exactly, the end state is labelled with the event epoch itself, and a fresh segment starts there.
`RunCheckpoint` holds the propagator checkpoint from before its current step; `resume` retakes that step to
rebuild the dense output for pending samples. Phase 2 adds state events in `apsis_core::event`: `locate` brackets
a sign change over the last step and bisects `interpolate` to f64 resolution; an event that changes the dynamics
restores from the step-start checkpoint with `dt` at the root, landing as a scheduled one does. Phase 1 builds
the clock, the schedule of maneuvers and the run.

```rust
pub enum ClockMode { Realtime, Accelerated { factor: f64 }, Unbounded } // clock; factor finite, > 0
impl ClockMode { // wall time after the run began to release a sample `sim` after its start; None: at once
    pub fn release_at(&self, sim: hifitime::Duration) -> Option<std::time::Duration>; }
pub enum Event { Maneuver(ImpulsiveManeuver) } // schedule; Event and ClockMode are Copy + serde
impl Event { pub fn epoch(&self) -> Epoch;
    pub fn apply(&self, s: &CartesianState) -> Result<CartesianState, ManeuverError>; }
pub struct Schedule(Vec<Event>); impl Schedule { pub fn new(events: Vec<Event>) -> Self; } // sorts, stable
pub struct Plan { pub initial: CartesianState, pub end: Epoch, pub output: hifitime::Duration, // run
    pub integrator: Integrator, pub schedule: Schedule }
pub struct RunCheckpoint { pub segment: Segment, pub segment_end: Epoch, pub step_start: Checkpoint,
    pub next_event: usize, pub next_sample: u64 } // Copy + serde
pub enum RunError { InvalidPlan, Propagation(PropagationError), Maneuver(ManeuverError) }
impl<'a> Run<'a> { // InvalidPlan: end before start, output not positive, an event before start
    pub fn new(plan: Plan, forces: &'a [Box<dyn ForceModel>]) -> Result<Self, RunError>;
    pub fn resume(plan: Plan, forces: &'a [Box<dyn ForceModel>], at: RunCheckpoint) -> Result<Self, RunError>;
    pub fn next_sample(&mut self) -> Result<Option<CartesianState>, RunError>; // None once past `end`
    pub fn checkpoint(&self) -> RunCheckpoint;
    pub fn finish(self) -> Result<CartesianState, RunError>; } // state at `end`, after its events
pub trait EventFunction: Send + Sync { fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64; }
impl Propagator<'_> { pub fn locate(&mut self, g: &dyn EventFunction) -> Result<Option<f64>, PropagationError>; }
```

## Why
BRIEF section 2: simulation time, wall time, step size and output rate independent, and restore deterministic.
Prototype (not merged) on `apsis-core`: LEO r = 6878 km, 1.005 circular speed, i = 51.6 deg, 24 h, 60 s output, a 10 m/s
transverse burn off the grid at 7:13:37.123456789; also two burns at 12 h, and burns at the start and at `end`.
Every case, rerun with a resume in each arc or after every sample, gave bit-identical samples and final state;
the final state is also bit-identical at 7 s and 3600 s output. Two traps: a checkpoint after the step loses its
pending samples (`OutsideStep`); `segment.epoch + dt s` truncates to the ns below for 2.6 % of random ns
durations under a day, failing `ImpulsiveManeuver::apply`'s epoch check. Max position error against
`kepler::propagate` chained through the same burn, before / after it: DOP853 rtol = atol = 1e-12 6.9e-5 / 1.5e-4 m
(velocity 7.1e-8 / 1.5e-7 m/s), 1e-13 6.7e-6 / 1.2e-5 m; RK4 h = 10 s 8.6e-2 / 4.1e-1 m.

## Rejected
- Interpolating past an event and restarting: RK4's cubic Hermite output loses the method's order (ADR 0006).
- Cutting steps at output epochs: the output rate would change the trajectory.
- A `WallClock` trait with a real and a fake implementation: a pure `release_at` is testable without one.
- Event priorities or a binary heap: input order is already deterministic; a heap is not stable for equal epochs.
