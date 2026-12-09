# 0026. Ground stations, access windows and ground tracks

Status: accepted
Date: 2026-12-09

## Decision
A station is a WGS 84 geodetic point and a minimum elevation; its name lives in the scenario. New module
`apsis_core::access`: `Station`, and `Access`, an `EventFunction`: geometric elevation above the ellipsoid normal minus
the mask, rad, positive while visible, so rising (ADR 0021) is acquisition. At t, R from `Ephemeris::rotation(3000, t)`:
rho = R r - p, p the station in ITRF93, r the spacecraft from the Earth's centre (y - Earth(t) off centre 399, as
`Eclipse`); in J2000, r - R^T p: the station's inertial position at t. NaN if R fails. **No light time**: its sign is
the link's direction, out of scope. **No refraction**: at a fixed mask it is a fixed angle, so a refracted mask is a
geometric one (Bennett 1982: 5 deg is 4.835 deg). `max_check` 60 s: every pass of 60 s or more is seen. Azimuth or
terrain masks fit later as a continuous mask(az). **Line of sight is deferred**: a detector sees one track and tracks
step apart, so a spacecraft pair needs a run-loop change, with its first consumer; a body behind the Earth is `Eclipse`
with a point source. **Ground tracks stay with consumers**: `transform` into `EARTH_ITRF93`, then `geodetic` (T-0089);
the CLI adds no file or column. Optional `stations`: schema 2 (ADR 0024). `DetectorTerm`'s enum tag changes the digest:
snapshot `VERSION` 3 (old files: `UnsupportedVersion(2)`, not `PlanMismatch`). Events CSV: station as detector.

```rust
// apsis_core::frame (ADR 0023): Geodetic gains Serialize. SPICE georec's closed form, through anise try_latlongalt:
// N = a / sqrt(1 - e^2 sin^2 lat); ((N + h) cos lat cos lon, (N + h) cos lat sin lon, (N (1 - e^2) + h) sin lat)
impl Geodetic { pub fn itrf93(&self) -> Vector3<f64>; } // m, from the Earth's centre in ITRF93 axes
#[derive(Clone, Copy, Debug, PartialEq, Serialize)] // apsis_core::access; min_elevation rad, in (-pi/2, pi/2)
pub struct Station { pub location: Geodetic, pub min_elevation: f64 }
impl Access { pub fn new(ephemeris: Arc<Ephemeris>, station: Station) -> Self; } // keeps p = itrf93() and up
impl EventFunction for Access { // value: asin(up . rho / |rho|) - min_elevation, rad; max_check, s
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64; fn max_check(&self) -> f64 { 60.0 } }
// apsis_io::scenario, was DetectorTerm { name, body, shadow }; both derive Clone, Debug, PartialEq, Serialize
pub struct DetectorTerm { pub name: String, pub kind: DetectorKind } // an access detector's name is its station's
pub enum DetectorKind { Eclipse { body: i32, shadow: Shadow }, Access(Station) }
```
```toml
stations = [{ name = "turin", latitude_deg = 45.0, longitude_deg = 7.5,  # top level; name unique, [A-Za-z0-9_-]+
  height_m = 300.0, min_elevation_deg = 5.0 }]   # lat [-90, 90], lon [-180, 180], height finite, mask (-90, 90)
detectors = [{ eclipse = { name = "umbra", body = 399, shadow = "umbra" } },  # refused at detectors[i].access.<key>:
  { access = { station = "turin" } }]  # station: unknown, name taken; ephemeris: none, ITRF93 or Earth uncovered
ephemeris = { kernels = ["de440s", "earth_bpc"], gm = "gm_de440", pck = "pck00011" }  # at the start or the end
```

## Why
Prototype `/home/davidyoung/claude-scratch/apsis-T-0107/`: `leo-24h` minus its burn, 24 h, station 45 N 7.5 E 300 m,
mask 5 deg, `Run`, DOP853 at 1e-13 (8.9e-6 m off `kepler::propagate`). Reference `ref/ref.py`: CSPICE `gfposc`, NONE,
LATITUDE > 5 deg in a TK frame on ITRF93 (-lon, -(90 - lat), 180 about 3, 2, 3) at a station SPK; orbit SPK type 5.
- **7 of 7 passes**, 14 events, directions right, 342.7 to 605.5 s; largest difference **9.7e-8 s at starts, 1.1e-7 s at
  ends**, alike at `max_check` infinite, 300, 60, 30 and 10 s. One ulp of ET seconds in 2025, 1.2e-7 s, bounds the
  reference: **tests hold 1e-6 s** at start and end. `itrf93` against `georec`: 1.3e-9 m.
- Light time: `LT+S` (reception) +6.4 to +7.7 ms per boundary, `XLT+S` (sending) as much back; geometric (Orekit's
  `ElevationDetector`) is the midpoint; 1.3 s at the Moon. Refraction (9.9 arcmin, 0.85 to 1.41 mrad/s): 2.0 to 3.4 s.
- `max_check`: the shortest pass, 342.7 s peaking 0.0972 rad over the mask, gives curvature k = 8 x 0.0972 / 342.7^2 =
  6.6e-6 rad/s^2; a pass of d s peaks k d^2 / 8 over it, 0.17 deg at 60 s: no usable contact. A 24 h run: 0.90 ms with
  no detector; with `Access` 3.80 ms unsampled, 4.95 at 60 s, 12.4 at 10 s. A value: 1.07 us, mostly R.

## Rejected
- anise `azimuth_elevation_range_sez`: the same elevation (2.5e-16 rad) at 4.68 us, through the `Almanac` that
  `Ephemeris` hides. Hand-written geodetic to ITRF93: four lines anise has, beside the `geodetic` it serves.
- Light time to first order, rho - (v - w x p) |rho| / c: picks a link direction nobody models yet, for 7.7 ms.
- Orekit 13.1.9 as reference: its own EOP, not the BPC, puts 0.25 m (3e-5 s, ADR 0023) between the two.
- A station inside each access detector: availability (Phase 4) and measurements (Phase 5) name stations too.
- Ground track columns: trajectory `VERSION` 3 for every reader, for data the samples fix. A file: twice the output.
