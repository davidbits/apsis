# 0028. Solar radiation pressure

Status: accepted
Date: 2026-12-09

## Decision
New module `radiation` in `apsis-core`: the cannonball force a = nu P Cr A / m along d = r - s, Sun to spacecraft,
P = L / (4 pi c |d|^2), L = 3.828e26 W the IAU 2015 B3 nominal solar luminosity (4.5404e-6 N/m^2 at 1 au). s is ADR
0018's apparent Sun from the central body (s at t - |s(t)|/c scaled to |s(t)|), one function with `Eclipse`'s: the force
carries sunlight's aberration by the centre's motion, its shadow edges are the `Eclipse` events. Only the central body
occults: nu = 1 - `Discs::new(r, s, radius(centre), radius(10)).shadow_fraction()`; centre 10 gives nu = 1, d = r. **No
step boundaries at shadow edges:** nu is C1 (the covered area grows as depth^1.5), DOP853's error control absorbs it;
`Run` and ADR 0021 are unchanged. Cr and the area facing the Sun are a spacecraft's, beside `drag`; mass `s.mass_at(t)`.
Needs the Sun from the centre and two `pck00011` radii. Snapshot `VERSION` 5, after ADR 0027's 4 (one bump if together).
```rust
pub const SOLAR_LUMINOSITY: f64 = 3.828e26; // radiation.rs, W, IAU 2015 B3
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RadiationArea { pub coefficient: f64, pub area: f64 } // Cr, dimensionless; m^2 facing the Sun; both > 0
pub struct SolarRadiation { ephemeris: Arc<Ephemeris>, cr_area: f64, sun_radius: f64 } // ForceModel; m^2, m
impl SolarRadiation { pub fn new(ephemeris: Arc<Ephemeris>, area: RadiationArea) -> Result<Self, EphemerisError>; }
// a += nu L / (4 pi c) cr_area / s.mass_at(t) d / |d|^3, m/s^2; NaN if the Sun or radius(s.frame.centre) is not found
pub(crate) fn apparent_sun(e: &Ephemeris, from: FrameId, epoch: Epoch) -> Option<Vector3<f64>>; // event.rs, m
pub struct SpacecraftConfig { /* name, dry_mass, drag (ADR 0027) */ pub radiation: Option<RadiationArea> } // apsis-sim
// apsis_io: Force::SolarRadiation ("solar_radiation"), ForceTerm::SolarRadiation (unit, last); snapshot VERSION 5
```
```toml
forces = ["point_mass", { third_body = 10 }, { third_body = 301 }, "solar_radiation"]  # at most once, any centre
[[spacecraft]]
radiation_coefficient = 1.5   # Cr; finite and > 0 (1 absorbs, 2 mirrors); required with solar_radiation, else refused
radiation_area_m2 = 20.0      # m^2 facing the Sun, independent of drag_area_m2; the same rule
```
Refusals: `forces[i]` repeats solar_radiation, needs an ephemeris, needs the Sun from the central body at start and end,
needs a central body that is the Sun or has radii; `spacecraft[n].radiation_coefficient`, `.radiation_area_m2`: finite
and positive, required by solar_radiation, need it. `lunar-orbit` (301, 1737.4 km) and `mars-cruise` (10) qualify.

## Why
BRIEF 3. Prototype (not merged), `/home/davidyoung/claude-scratch/apsis-T-0120/`, against Orekit 13.1.9
`SolarRadiationPressure`, `IsotropicRadiationSingleCoefficient(20 m^2, 1.5)`, 1000 kg, given (1 au, L / (4 pi c au^2)),
Earth `OneAxisEllipsoid(6378136.6, 0, GCRF)`, the Sun its DE440 (geometric) or a JPype provider of the apparent Sun, at
`AbsoluteDate(J2000 TDB, et, TDB)` (`shiftedBy` counts TAI seconds: 3.4e-10 off). Its penumbra is the same disc overlap
(acos form, Sun 6.957e8 m) snapped to 0 or 1 within 1e-10 rad; it restarts at the edges (`EclipseDetector`, 60 s). At
2025-03-20T00:00 UTC, |da|/|a| apparent (geometric): LEO 6878 km lit 7.9e-15 (1.2e-15), GEO lit 8.0e-15 (9.6e-16), LEO
penumbra 1.9e-10 (3.9e-10), GEO penumbra 2.4e-12 (5.2e-14), LEO umbra both exactly 0, 1.5 au heliocentric 0. Three days
of GEO from local noon at the equinox (three eclipses), point mass, Sun, Moon, SRP (2.84 km of effect), DOP853 rtol =
atol = 1e-13, against Orekit at 1e-9 m: 1.64 mm (0.89 geometric) and 1.1e-7 m/s at most over 433 samples; restarting
at the 12 edges 0.042 mm; rtol 1e-14 without, 0.043 mm; Orekit 1e-6 against 1e-9 m, 0.65 mm. 26.0 ms (276 steps),
60.7 ms restarting, 7.8 ms (214) without SRP; a call 2.9 us (1.4 us geometric).
- Light time: the direction turns 1.0e-4 rad in LEO and GEO alike (the Earth's 29.8 km/s), mid-penumbra nu 0.512
  against 0.500, edges 0.080 s (LEO) and 1.26 s (GEO, ADR 0018) apart; 0.13 m over the GEO arc.
- Tests (`apsis-core`, data), that set-up with the apparent Sun: the six accelerations within 1e-13 relative in light
  and at 1.5 au, 1e-9 in penumbra, 0 in umbra; the arc within 1 cm and 1e-6 m/s at every sample.

## Rejected
- 4.56e-6 N/m^2 at 1.4959787e11 m (Orekit), 1367 W/m^2 at 149 597 870.691 km (GMAT, "IERS 1996"): 0.43 % above the
  1361 W/m^2 measured since 2008 that IAU 2015 B3 adopts; 12.3 m over the arc. Tests pass ours to Orekit instead.
- The geometric Sun (Orekit, GMAT): drops the 1e-4 rad aberration; the shadow sits 1.26 s at GEO off `Eclipse` events.
- Restarts at shadow edges (Orekit): 1.6 mm in three days for 2.3 times the run time and force-owned events in `Run`.
- More occulters (Orekit's `addOccultingBody`): a three-disc overlap for a Moon shadow a GEO satellite meets a few
  times a year, and an Earth shadow a lunar orbiter meets at lunar eclipses. A list later is an added field.
- One area for drag and radiation: one faces the flow, the other the Sun; GMAT too keeps `DragArea` and `SRPArea`.
