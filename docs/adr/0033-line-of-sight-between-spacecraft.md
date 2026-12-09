# 0033. Line of sight between spacecraft

Status: accepted
Date: 2026-12-09

## Decision
- **Quantity** (new `apsis_core::sight`): the body's pck00011 `RADII` (a, b, c), each grown by the margin h, an
  ellipsoid in its fixed axes (Earth: ITRF93, ADR 0023; equal radii, as the Moon: a sphere, no axes). R from J2000 to
  those axes, D = diag(1/(a+h), 1/(b+h), 1/(c+h)), q_i = D R (r_i - body(t)), both at one t, **no light time** (ADR
  0026); d = q_b - q_a, s = (-q_a . d / d . d).max(0.0).min(1.0), g = |q_a + s d| - 1, dimensionless: g < 0 exactly
  when the segment meets the grown ellipsoid; rising is acquisition; `max` drops equal positions' NaN. One body each.
- **Where:** `Run::advance` (`apsis-sim/src/run.rs`) brings tracks to the sample serially in id order, and
  `Propagator::interpolate` covers only the last step (`OutsideStep`). With any `PairDetector`, `advance` steps the
  track whose step ends earliest (s from the start, ties to the lower id) while that end is before the epoch, then
  calls today's `state_at` per track: each track takes exactly today's steps, and every current step starts at or
  before every current end. After a track of a pair steps, the pair is searched on [max a, min b] of its two current
  steps by `propagator::roots` (`locate`'s 60 s parts and bisection, bit for bit) in the first track's segment seconds
  u, the second's u + (epoch_a - epoch_b).to_seconds() clamped to its step: intervals tile time, from the pair alone.
- **Determinism:** samples and `RunCheckpoint` are bit-identical with or without pairs (a test); no field is added.
  Restored propagators stand at `step_start`; `advance` retakes both steps bit for bit (ADR 0011), so the pair's first
  non-empty interval is their overlap, searched when the later was first taken: same roots. The last delivery epoch is
  in both steps: undelivered records are in that overlap or later (none lost), earlier ones dropped (none repeated).
- **Record:** a `StateEvent` with `other` = pair[1], the state pair[0]'s at the root's ns below; a segment boundary is
  a step end, so a root there has the state before the event (ADR 0021); delivered after the tracks', stable by epoch.
- **Accuracy:** roots go to adjacent f64 on the interpolants, so the time error is the position error d over the
  tangent-height rate h' at the crossing: the slowest crossing is the worst, unbounded as h' -> 0 (a touch with no sign
  change is no event). d = 8.9e-6 m (DOP853 1e-13, 24 h, ADR 0026) over h' >= 20 m/s is 4.5e-7 s; with one ulp of ET
  seconds (1.2e-7 s) and the 1 ns label, under 1e-6 s. The reference script prints h' per crossing, all >= 20 m/s.
```rust
pub struct LineOfSight { ephemeris: Arc<Ephemeris>, body: i32, axes: Option<i32>, scale: Vector3<f64> } // sight
impl LineOfSight { pub fn new(e: Arc<Ephemeris>, body: i32, margin: f64) -> Result<Self, EphemerisError>; // m
    pub fn value(&self, a: &CartesianState, b: &CartesianState) -> f64; pub fn max_check(&self) -> f64 { 60.0 } }
// new: NoRadius(body) without RADII, new NoAxes(body) for unequal radii off 399; value: NaN if a lookup fails
impl Ephemeris { pub fn radii(&self, body: i32) -> Result<Vector3<f64>, EphemerisError>; } // m; radius() is .x
pub fn roots(t0: f64, t1: f64, max_check: f64, g: impl FnMut(f64) -> Res<f64>) -> Res<Vec<(f64, bool)>>; // propagator
pub struct PairDetector { pub id: u32, pub pair: [SpacecraftId; 2], pub function: LineOfSight } // apsis_sim::run
pub struct StateEvent { /* ADR 0021's fields */ pub other: Option<SpacecraftId> }
// Run::new, Run::resume: pairs: &'a [PairDetector] after detectors; InvalidPlan: a pair id unknown or named twice
pub enum DetectorKind { /* ... */ LineOfSight { between: [SpacecraftId; 2], body: i32, margin: f64 } } // apsis_io
```
```toml
detectors = [{ line_of_sight = { name = "crosslink",  # id and name as every detector (ADR 0024); into Scenario.pairs
  between = ["relay", "leo"],  # two distinct spacecraft; the row's spacecraft is the first, `other` the second
  body = 399, margin_m = 100000.0 } }]  # required; semi-axes grow by it (0.34 km off a 100 km height surface)
# ScenarioError::Invalid at detectors[i].line_of_sight.<key>: ephemeris (none; ITRF93 uncovered at start or end);
# between (not two, unknown, repeated); body (LineOfSight::new fails, or uncovered at start or end); margin_m (not
# finite, < 0); name (invalid or taken). Missing or mistyped keys: Toml / Json.
```
Events `EVENTS_VERSION` 2: `et_ns,spacecraft,other,detector,...`, `other` empty off pairs. Digest: snapshot `VERSION`+1.

## Why
Reference: CSPICE `gfoclt` ANY, front EARTH ELLIPSOID in ITRF93 (pinned BPC), back the second spacecraft POINT,
observer the first, NONE, `gfstol` 1e-9, type 5 SPKs (LEO pair in two planes, LEO with GEO, 24 h; margin 100 km by
`pdpool` of BODY399_RADII); Moon sphere, coplanar circles: cos(dtheta(t)/2) = R/r. **Tests hold 1e-6 s.** Ellipsoid:
a sphere of a = 6378.1366 km, not c = 6356.7519 km, puts a polar tangent point 21.4 km high: 7 s at ~3 km/s (LEO).

## Rejected
- An `EventFunction` of one track holding the other's: track 1 steps past track 0's last, only interpolable, step.
- After the run, on samples: accuracy set by `output`. Each output step on both dense outputs: gone at the sample.
- Keeping each step's interpolant: a stepper copy per step. A sphere of `RADII[0]`: 21.4 km off at the poles.
