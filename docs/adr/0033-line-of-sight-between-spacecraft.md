# 0033. Line of sight between spacecraft

Status: accepted
Date: 2026-12-09

## Decision
A pair detector in the run loop, built now. **Quantity** (new `apsis_core::sight`): the body's pck00011 `RADII` (a, b,
c) grown by the margin h, an ellipsoid in its fixed axes (Earth: ITRF93, ADR 0023; equal radii, as the Moon: a sphere,
no axes; else refused). R from J2000 to them, D = diag(1/(a+h), 1/(b+h), 1/(c+h)), q_i = D R (r_i - body(t)) at one
t, **no light time** (ADR 0026); d = q_b - q_a, s = (-q_a . d / d . d).max(0.0).min(1.0), g = |q_a + s d| - 1: g < 0
exactly when the segment meets the grown ellipsoid, rising is acquisition, `max` drops equal positions' NaN. One body
per detector, as `Eclipse`. **Where:** ADR 0026's obstacle is `Run::advance` (`apsis-sim/src/run.rs`): tracks reach
the sample serially in id order and `Propagator::interpolate` covers only the last step (`OutsideStep`). With any
`PairDetector`, `advance` steps the track whose step ends earliest (s from the start, ties to the lower id) while that
end is before the epoch, then calls today's `state_at` per track: each track takes exactly today's steps, and every
current step's start is at or before every current end. After a track of a pair steps, the pair is searched on [max a,
min b] of its two current steps, on both interpolants; these intervals tile time and depend on the two tracks only, not
on output rate or world. A boundary is a step end; a root there has the state before the event (ADR 0021). Parameter:
the first track's segment seconds u, the second's u + (epoch_a - epoch_b).to_seconds() clamped to its step;
`locate`'s parts and bisection become `propagator::roots`, bit for bit. **Determinism:** samples and `RunCheckpoint`
are bit-identical with or without pairs (a test); records are not state: a resume retakes both steps, whose overlap
the run searched too, and drops records at or before the last delivery (ADR 0021). **Record:** a `StateEvent` with
`other`, the first spacecraft's state at the root's ns below, after the tracks', stable by epoch. **Accuracy:** roots
to adjacent f64; error is position error over tangent-height rate (to ~3 km/s in LEO): 8.9e-6 m (DOP853 1e-13, ADR
0026) over 100 m/s is 1e-7 s. `value` NaN if a lookup fails; `new` gives a new `EphemerisError::NoAxes(body)`.
```rust
pub struct LineOfSight { ephemeris: Arc<Ephemeris>, body: i32, axes: Option<i32>, scale: Vector3<f64> } // sight
impl LineOfSight { pub fn new(e: Arc<Ephemeris>, body: i32, margin: f64) -> Result<Self, EphemerisError>; // m >= 0
    pub fn value(&self, a: &CartesianState, b: &CartesianState) -> f64; pub fn max_check(&self) -> f64 { 60.0 } }
impl Ephemeris { pub fn radii(&self, body: i32) -> Result<Vector3<f64>, EphemerisError>; } // m; radius() is .x
pub fn roots(t0: f64, t1: f64, max_check: f64, g: impl FnMut(f64) -> Result<f64, PropagationError>) // propagator
    -> Result<Vec<(f64, bool)>, PropagationError>; // Propagator::locate calls it, unchanged bit for bit
pub struct PairDetector { pub id: u32, pub pair: [SpacecraftId; 2], pub function: LineOfSight } // apsis_sim::run
pub struct StateEvent { /* ADR 0021's fields */ pub other: Option<SpacecraftId> } // pair[1]; state is pair[0]'s
// Run::new, Run::resume: pairs: &'a [PairDetector] after detectors; InvalidPlan: a pair id unknown or named twice
pub enum DetectorKind { /* ... */ LineOfSight { between: [SpacecraftId; 2], body: i32, margin: f64 } } // apsis_io
```
```toml
detectors = [{ line_of_sight = { name = "crosslink",  # id and name as every detector (ADR 0024); into Scenario.pairs
  between = ["relay", "leo"],  # two distinct spacecraft; the row's spacecraft is the first, `other` the second
  body = 399, margin_m = 100000.0 } }]  # required; finite, >= 0; semi-axes grow by it (0.34 km off at 100 km)
# refused at detectors[i].line_of_sight.<key>: no ephemeris; between unknown, repeated or not two; body without RADII,
# radii unequal and not 399, uncovered at start or end, 399 without ITRF93 there; margin_m; name invalid or taken
```
Events `EVENTS_VERSION` 2: `et_ns,spacecraft,other,detector,...`, `other` empty off pairs. Digest: snapshot `VERSION`+1.
**Tasks:** (1) tests, ~150 lines: `apsis-sim/tests/sight.rs`, `tests/data/sight.{py,csv}`, on (2)'s stub. (2) model,
~250: `apsis-core/src/{sight,ephemeris,propagator}.rs`, `apsis-sim/src/run.rs`, `other: None`, `&[]` at each literal
and call (ADR 0021's list). (3) scenario and output, ~200: `apsis-io/src/{scenario,trajectory}.rs`, `apsis-io/tests/
{events,sight}.rs`, `apps/apsis-cli/{src/lib,tests/events}.rs`, `apsis-sim/src/snapshot.rs` and its fixture.

## Why
BRIEF section 3. Reference: CSPICE `gfoclt` ANY, front EARTH ELLIPSOID in ITRF93 (pinned BPC), back the second
spacecraft POINT, observer the first, NONE, `gfstol` 1e-9, type 5 SPKs: LEO pair in two planes, LEO with GEO, 24 h,
point-mass Earth, DOP853 1e-13; margin 100 km by `pdpool` of BODY399_RADII; Moon sphere, coplanar circular orbits:
cos(dtheta(t)/2) = R/r, dtheta linear. **Tests hold 1e-6 s** (ADR 0026, 0030). Ellipsoid: 21.4 km flattening is s.

## Rejected
- An `EventFunction` of one track holding the other's: track 1 steps past track 0's last, only interpolable, step.
- After the run, on samples: accuracy set by `output`. Each output step on both dense outputs: gone at the sample.
- Keeping each step's interpolant: a stepper copy per step. A sphere of `RADII[0]`: 21.4 km off at the poles.
