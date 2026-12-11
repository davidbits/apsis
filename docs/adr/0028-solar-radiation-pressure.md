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
start and before the segment's end (T-0128) is retaken to end on the near side of the first, at or before the last f64
bisection leaves there (T-0163; a zero at a step's end that began earlier is cut at its first zero). A step ending
under 1 ms before an edge is retaken once to its near side. A step whose start has an edge within `CARRY` = 1 us
ahead (tested along y + v d) carries the state to its first far-side f64 along y + d y' + [a; 0] d^2/2 and restarts the
method there, a fresh first derivative: the gap errs by |a'| d^2/2 (|a'| = mu v / r^3), 4.4e-15 m/s in LEO. So beyond 1
ms of a segment's ends no stage samples the far side of a time edge. Each of these remains, at one step's b12 h |da|
(below): a state edge, cut in time only, whose side a stage chooses from its predicted state; an edge within 1 ms of a
segment's start (its first step, or a restore, which takes the uninterrupted run's steps) or end; an edge after an aimed
step the method rejected. The carry reads the checkpoint only, so a restore carries as the run did. Nothing is stored:
`Checkpoint`, `Run`, ADR 0021's detectors, the digest are unchanged. Cr, area a spacecraft's; mass `s.mass_at(t)`.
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
Scenario: `"solar_radiation"` in `forces`; `[[spacecraft]]` keys `radiation_coefficient` (Cr) and `radiation_area_m2`
(not `drag_area_m2`). Refused: a repeat, no ephemeris, no Sun from the centre at start and end, a centre without radii
but the Sun; the two keys: finite and positive, required by solar_radiation, need it.

## Why
BRIEF 3. Against Orekit 13.1.9 `SolarRadiationPressure` (`<scratch>/apsis-T-0120/`): |da|/|a| lit 8e-15, LEO
penumbra 1.9e-10 (Orekit's snapped within 1e-10 rad), umbra 0; light time: mid-penumbra nu 0.512.
- Edges, `<scratch>/apsis-T-0123/`: a LEO day (point mass, SRP, 60 edges, 36 m of effect) missed Orekit by 0.65 m
  without them. Against Apsis at 1e-15, retaking at 1e-12 to 1e-14: 0.070 to 0.18 mm; Orekit at 1e-9 m (the fixture,
  restarting from dense output) 1.90 mm; without restarts 7.1 m to 1.2 cm (nu'' unbounded at an edge). GEO: 0.013 mm.
  No margin: edges re-found up to 19 times a day. Every checkpoint resumes bit for bit. LEO day at 1e-13 37.5 to 66 ms.
- Near side, T-0163 (ADR 0034): DOP853's estimate h E5^2 / sqrt(n (E5^2 + 0.01 E3^2)) passed a step ending past a jump
  8.9e-7 m/s off, b12 h |da|. LEO day at 1e-13: 1079 to 1082 steps, 2.013 to 2.007 mm from Orekit. Twelve 3e-7 m/s^2
  time jumps at 1e-15: without the aim 12 crossings stepped through, 2.1e-7 m from the run split by hand; with it 6.1e-9
  m. Validation: steps ending at 300 km keep up to 2.02e-8 m/s, 64 % and 42 % of the summed step error in 6 h at 1e-12;
  a 3e-7 m/s^2 jump at |r| = a, six orbits: 8.2, 9.7, 1.4 cm at 1e-12 to 1e-14 (point mass alone 1.4 to 2.1 cm); after
  a rejected aim, 2 of 12 state-edge crossings at 1e-15 (starts 0.65 and 0.38 ms before), none at 1e-10 to 1e-14.
- Tests (`apsis-core`, data): accelerations within 1e-13 relative lit, 1e-9 in penumbra, 0 in umbra; at 1e-13 GEO
  within 0.1 mm, 1e-8 m/s, the LEO day within 5 mm, 5e-6 m/s (2.0 mm, 1.9 of it the fixture's).

## Rejected
- No change: the LEO error is not set by the tolerance and grows with the arc; no bound to state. A step cap at 1e-13:
  60 s 3.3 cm, 30 s 8.4 cm, 10 s 1.6 mm (314 ms), 1 s 0.033 mm (3.0 s); not monotone, and under 9 s for every orbit.
- Restarting from the dense output (Orekit): keeps the crossing step's error. Edges from `Run`: a segment per edge.
- 1367 W/m^2 (GMAT): 0.43 % above IAU's 1361, 12.3 m in 3 days of GEO. Geometric Sun: 1.26 s off. Moon occults: rare.
