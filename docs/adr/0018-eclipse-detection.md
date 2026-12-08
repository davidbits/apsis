# 0018. Eclipse detection

Status: accepted
Date: 2026-12-08

## Decision
Module `event` holds `Eclipse`, an `EventFunction` negative in the umbra, or in the penumbra and umbra, of a sphere lit
by a spherical Sun (Montenbruck and Gill 2000, 3.4.2): seen from the spacecraft, a = asin(R_sun/|s - r|), b =
asin(R_body/|r|), c = angle(-r, s - r) by atan2, r and s the spacecraft and Sun from the body; penumbra c - (a + b),
umbra c - (b - a). `shadow_fraction` is their eq. 3.87, atan2 angles and a - x = (a + b - c)(b + c - a)/2c. Sun: the
apparent direction from the body, s at t - |s(t)|/c scaled to |s(t)| (light time, aberration to first order). Off-centre
frames: r = y - body(t). A failed lookup is NaN, no event; scenarios check coverage and reject the Sun as the body.
Radii: `RADII[0]` of NAIF's `pck00011.tpc`, a new dataset parsed as `gm_de440.tpc` is (ADR 0008): Sun 695 700 km (IAU
2015 B3), Earth 6 378.1366 km, Moon 1 737.4 km. The event function sets the step bound: `locate` samples dense output
at most `max_check` apart and bisects the first sign change; `Eclipse` returns 60 s, so every pass of 60 s is seen.

```rust
pub trait EventFunction: Send + Sync { fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64;
    fn max_check(&self) -> f64 { f64::INFINITY } } // s, one sign change per sub-interval trusted; amends ADR 0011
impl Ephemeris { pub fn load(kernels: &[&Path], gm: &Path, pck: &Path) -> Result<Self, EphemerisError>;
    pub fn radius(&self, body: i32) -> Result<f64, EphemerisError>; } // RADII[0], m; EphemerisError::NoRadius(i32)
pub struct Discs { pub sun: f64, pub body: f64, pub separation: f64 } // event.rs; a, b, c, rad
impl Discs { pub fn new(r: &Vector3<f64>, sun: &Vector3<f64>, body_radius: f64, sun_radius: f64) -> Self; // m
    pub fn penumbra(&self) -> f64; pub fn umbra(&self) -> f64; pub fn shadow_fraction(&self) -> f64; } // rad, [0, 1]
#[derive(Clone, Copy, Debug, PartialEq, Eq)] pub enum Shadow { Umbra, Penumbra }
pub struct Eclipse { ephemeris: Arc<Ephemeris>, body: i32, shadow: Shadow, body_radius: f64, sun_radius: f64 }
impl Eclipse { pub fn new(ephemeris: Arc<Ephemeris>, body: i32, shadow: Shadow) -> Result<Self, EphemerisError>; }
```
```toml
[pck00011]
url = "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/pck00011.tpc"
version = "pck00011.tpc, NAIF 2022-12-27, IAU WGCCRE 2015 sizes and orientations"
retrieved = 2026-12-08T19:32:43Z
sha256 = "3dff7b1dbeceaa01f25467767d3fa25816051c85d162d1edf04acb310ee28bb1"
size_bytes = 131226
licence = "NAIF rules of use: free use, unmodified redistribution (naif.jpl.nasa.gov/naif/rules.html)"
```

## Why
Prototype (not merged): point-mass Earth, DOP853 rtol = atol = 1e-13, `locate` each step, 24 h from 2025-03-20 TDB
(equinox); LEO 6878 km at 51.6 deg, GEO. Reference: `gfoclt` (CSPICE N0067, `gfstol` 1e-9 s, spheres) on a `prop2b`
SPK (6e-7 m), the Sun a body on `spkezr` LT+S from Earth (0.12 mm): the apparent cone. Seconds, Apsis (`gfoclt`):

| Case | Penumbra entry | Umbra entry | Umbra exit | Penumbra exit | Max diff, all passes |
|---|---|---|---|---|---|
| LEO, 1st of 15 | 1751.699009 (..009) | 1760.139422 (..423) | 3897.357470 (..470) | 3905.797815 (..816) | 3.9e-7 |
| GEO | 40878.809005 (..005) | 41007.211725 (..729) | 45055.119357 (..356) | 45183.520244 (..248) | 4.4e-6 |

- Trust: geometric Sun against plain `gfoclt`, 1.2e-7 s on all 64; LT+S against s(t - tau), 1.4e-10 rad: to 1e-5 s.
- Sun: a geometric one moves each boundary 0.080 s in LEO, 1.26 s in GEO; back-dating the distance too, 1e-4 s at GEO.
  `shadow_fraction` against `mpmath`, 208 penumbra points: 2.2e-14 (the acos form: 1.8e-4, < 0). Value: 2.2 us.
- Step bound: largest step 91 s in LEO, 1363 s in GEO; umbra 2137 and 4048 s, penumbra transit 8.4 and 128 s. No
  eclipse is shortest: the first GEO eclipse of a season lasts 0 to about 21 min, under one step. 60 s costs 1440
  values (3 ms) a day per function; a pass under 60 s at a GEO season edge has a chance near (60/1264)^2 = 0.2 %.

## Rejected
- Geometric Sun: 1.26 s off at GEO to save a 1.1 us lookup. `gfoclt`'s LT (body centres): 0.133 s off in LEO.
- Closed form on a circular orbit: circular only, and the Sun moves 2e-4 rad over a LEO eclipse, about 0.1 s.
- Radii as crate constants: an entry per body beside the PCK the SPICE test loads. From the caller: no authority.
- Capping the step (`h_max`): an event changes the trajectory; GEO takes 1440 steps, not 80. Caller sampling: no model.
