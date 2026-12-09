# 0028. Solar radiation pressure

Status: accepted
Date: 2026-12-09

## Decision
Module `radiation` in `apsis-core`: the cannonball force a = nu P Cr A / m along d = r - s, Sun to spacecraft,
P = L / (4 pi c |d|^2), L = 3.828e26 W the IAU 2015 B3 nominal solar luminosity (4.5404e-6 N/m^2 at 1 au); NaN without
the Sun or the centre's radius. s is ADR 0018's apparent Sun from the centre (s at t - |s(t)|/c scaled to |s(t)|). Only
the centre occults: nu = 1 - `Discs::new(r, s, radius(centre), radius(10)).shadow_fraction()`, 1 about the Sun. **A step
ends on each shadow edge** (amended by T-0123): the force's edges are the `Eclipse` penumbra and umbra values about
`s.frame.centre` (60 s `max_check`, none about the Sun); an accepted step crossing one `EDGE_MARGIN` or more after its
start is retaken from its start, DOP853 re-initialised, to end on the first. Nothing is stored: `Checkpoint`, `Run`, ADR
0021's detectors (never cutting) and the ADR 0019 digest are unchanged. Cr and the Sun-facing area are a spacecraft's,
beside `drag`; mass `s.mass_at(t)`. Snapshot `VERSION` 5 after ADR 0027's 4 (one bump if together).
```rust
pub const SOLAR_LUMINOSITY: f64 = 3.828e26; // radiation.rs, W, IAU 2015 B3
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RadiationArea { pub coefficient: f64, pub area: f64 } // Cr, dimensionless; m^2 facing the Sun; both > 0
pub struct SolarRadiation { /* ephemeris, cr_area, sun_radius, edges: [Box<dyn EventFunction>; 2] */ } // ForceModel
impl SolarRadiation { pub fn new(ephemeris: Arc<Ephemeris>, area: RadiationArea) -> Result<Self, EphemerisError>; }
pub trait ForceModel: Send + Sync { fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>);
    fn edges(&self) -> &[Box<dyn EventFunction>] { &[] } } // force.rs, new: a step ends on each sign change
const EDGE_MARGIN: f64 = 1e-3; // propagator.rs, s; `Propagator::step` keeps its signature, its doc gains the rule
pub(crate) fn apparent_sun(e: &Ephemeris, from: FrameId, epoch: Epoch) -> Option<Vector3<f64>>; // event.rs, m
pub struct SpacecraftConfig { /* name, dry_mass, drag (ADR 0027) */ pub radiation: Option<RadiationArea> } // apsis-sim
// apsis_io: Force::SolarRadiation ("solar_radiation"), ForceTerm::SolarRadiation (unit, last); snapshot VERSION 5
```
Scenario: `"solar_radiation"` in `forces`, any centre; `[[spacecraft]]` keys `radiation_coefficient` (Cr, 1 absorbs,
2 mirrors) and `radiation_area_m2` (m^2 facing the Sun, not `drag_area_m2`). Refused: `forces[i]` repeats it, needs an
ephemeris, the Sun from the centre at start and end, a centre with radii or the Sun; the two `spacecraft[n]` keys:
finite and positive, required by solar_radiation, need it.

## Why
BRIEF 3. Prototype `/home/davidyoung/claude-scratch/apsis-T-0120/` against Orekit 13.1.9 `SolarRadiationPressure` (same
constants, the apparent Sun by JPype, its penumbra snapped to 0 or 1 within 1e-10 rad): |da|/|a| lit 8e-15, LEO penumbra
1.9e-10, umbra 0. Light time turns the direction 1.0e-4 rad: mid-penumbra nu 0.512, not 0.500.
- Edges, study `/home/davidyoung/claude-scratch/apsis-T-0123/`: T-0121's day of `leo-24h` (point mass, SRP, 60 edges,
  36 m of effect) missed Orekit by 0.65 m. Largest position difference from Apsis retaking at rtol = atol = 1e-15:
  retaking at 1e-12, 1e-13, 1e-14: 0.070, 0.11, 0.18 mm; Orekit (restarting from its dense output at `EclipseDetector`
  roots) at 1e-6, 1e-8, 1e-9 (the fixture), 1e-10, 1e-11, 1e-12 m: 294, 0.35, 1.90, 0.60, 0.11, 0.14 mm; 10 s largest
  step 0.061 mm, threshold 1e-13 s 0.43 mm (1e-10 s as 1e-7 s; its snap is 1e-7 s of a pass). Both converge to one arc
  within 0.2 mm; the fixture holds 1.9 mm of Orekit's error. Apsis without restarts, 1e-11 to 1e-15: 7.1, 0.66, 0.66 m,
  3.3, 1.2 cm (nu'' is unbounded at an edge, unseen by DOP853's estimate); T-0121's 6.6 cm restarted from the crossing
  step's dense output: 3.7, 6.4, 1.9 cm, 0.51 mm. GEO (2 min penumbrae, the fixture 2.2 um from converged): retaking
  0.013 mm, 7.5e-10 m/s, without 0.070 mm. No margin: retaken steps re-found their edge up to 19 times a day, as
  soon as 4.6e-13 s on (under the ulp of t); a kink 1 ms in costs 1e-16 m/s. Resuming at each of 1075 LEO and 283
  GEO checkpoints gave the rest bit for bit. Cost at 1e-13, median of 31: LEO day 37.5 to 66 ms, GEO 20.9 to 45 ms.
- Tests (`apsis-core`, data), that set-up with the apparent Sun: the six accelerations within 1e-13 relative in light
  and at 1.5 au, 1e-9 in penumbra, 0 in umbra; every sample at rtol = atol = 1e-13: GEO within 0.1 mm and 1e-8 m/s
  (measured 0.013 mm, 7.5e-10), the LEO day within 5 mm and 5e-6 m/s (2.0 mm, 2.1e-6; 1.9 mm of it the fixture's).

## Rejected
- No change: the LEO error is not set by the tolerance and grows with the arc; no bound to state. A step cap at 1e-13:
  60 s 3.3 cm, 30 s 8.4 cm, 10 s 1.6 mm (314 ms), 1 s 0.033 mm (3.0 s); not monotone, and under 9 s for every orbit.
- Restarting from the dense output (Orekit): keeps the crossing step's error. Edges from `Run` or the scenario: a
  segment, an ns epoch and force-owned events in `Run` per edge; the propagator owns the step, the force its edges.
- 4.56e-6 N/m^2 at 1.4959787e11 m (Orekit), 1367 W/m^2 (GMAT): 0.43 % above the 1361 W/m^2 measured since 2008 that IAU
  2015 B3 adopts; 12.3 m over three days of GEO. The geometric Sun: drops the aberration, shadows 1.26 s off at GEO.
- More occulters: rare Moon shadows; a list later is an added field. One area for drag and radiation: two directions.
