# 0025. Earth gravity field

Status: accepted
Date: 2026-12-09

## Decision
Own code, no new crate: module `gravity` in `apsis-core` sums fully normalised harmonics by the Cunningham V/W recursion
(Montenbruck and Gill 2000, eqs. 3.29 to 3.33, normalised), one order column at a time from V00 = R/r, factors and
coefficients premultiplied at load into 8 f64 per (n, m) in evaluation order: no allocation, finite on the axis. One
model: J2 is degree 2 order 0, J2 to J4 degree 4 order 0, then any degree and order to the file's 2190 (verified to
360). Dataset `egm2008`: ICGEM's EGM2008 `.gfc`, tide-free as published, as Orekit and GMAT use it without tides; its GM
3.986004415e14 m^3/s^2 and R 6 378 136.3 m serve its coefficients only. The field starts at degree 2 (C00 skipped), so
the central term is counted once, by `PointMass` with `Ephemeris::gm(399)`: DE440's TDB-compatible GM, as time is ET.
`apsis-io` locates and opens the file; core reads to the first record above `degree`, (N+1)(N+2)/2 - 2 records (2554,
270 KB, for 70), kept as (N+2)(N+3)/2 terms (168 KB). A call adds R^T field(R r), R = `Ephemeris::rotation(orientation,
s.epoch + t)`; a failed rotation or non-finite t adds NaN (ADR 0018); the scenario checks the rotation at start and end.
```rust
pub struct Harmonics { pub gm: f64, pub radius: f64, degree: usize, order: usize, terms: Vec<[f64; 8]> } // gravity.rs
impl Harmonics { // needs `norm fully_normalized`; gm m^3/s^2 and radius m from the header
    pub fn read_gfc(gfc: impl BufRead, degree: usize, order: usize) -> Result<Self, GravityError>;
    pub fn acceleration(&self, r: &Vector3<f64>) -> Vector3<f64>; } // body-fixed m to m/s^2, degrees 2..=degree
#[derive(Debug, thiserror::Error)] pub enum GravityError { Io(#[from] std::io::Error), Header(&'static str), // key
    Record(usize), Truncation { degree: usize, order: usize, max: usize } } // line; 2 <= degree <= max, order <= degree
pub struct GravityField { harmonics: Arc<Harmonics>, ephemeris: Arc<Ephemeris>, orientation: i32 } // ForceModel
impl GravityField { pub fn new(harmonics: Arc<Harmonics>, ephemeris: Arc<Ephemeris>, orientation: i32) -> Self; }
// apsis-io: ForceTerm::GravityField { degree, order, gm, radius }, egm2008's sha256 after pck (snapshot VERSION bump);
// centre 399 is (`egm2008`, 3000); `forces[i]` errors: no ephemeris or point_mass, no field or rotation for the centre
```
```toml
forces = ["point_mass", { gravity_field = { degree = 70, order = 70 } }]  # J2: degree = 2, order = 0
[egm2008]
url = "https://icgem.gfz.de/getmodel/gfc/c50128797a9cb62e936337c890e4425f03f0461d7329b09a8cc8561504465340/EGM2008.gfc"
version = "EGM2008 (Pavlis et al. 2012), ICGEM gfc of 2017-01-04, tide-free, fully normalised, degree 2190"
retrieved = 2026-12-09T09:27:13Z
sha256 = "ab5b524da073e63b5bdceb7ca47a0de07a26dd44a1c5798f39fc98dc80af70fd"
size_bytes = 252140870
licence = "NGA public release, redistributed by ICGEM; cite Pavlis et al. 2012, doi:10.1029/2011JB008916"
```

## Why
Prototype (not merged), release: 20 ITRF93 points 6478 km to GEO, four on the pole axis, five equatorial. References,
agreeing to 1.3e-15: Orekit 13.1.9 `HolmesFeatherstoneAttractionModel.gradient` (NaN on the axis) and a 40-digit
`mpmath` Legendre sum in Cartesian form, differentiated by `mp.diff`. Largest |a - ref|/|ref| of the degree >= 2 part,
Orekit / mpmath: 2 x 0 7.6e-16 / 8.1e-16; 4 x 4 7.6e-16 / 8.1e-16; 20 x 20 1.5e-15 / 1.2e-15; 70 x 70 4.1e-15 / 4.2e-15;
360 x 360 2.1e-14 / -. Per call at LEO, us (ours, satkit, brahe, geopotential, astrodyn): 2 x 2 0.047, 0.036, 0.11,
0.18, 0.09; 20 x 20 0.83, 0.75, 1.6, 3.2, 1.1; 70 x 70 7.6, 7.9, 15.9, 34.4, 10.9; 360 174, -, 391, 879, 260; allocs
0, 0, 1, 6, 0. `locate` hashes 252 MB in 140 ms. 24 h LEO (`leo-24h` orbit, DOP853 1e-12, best of 5): point mass
0.44 ms, J2 12.6 ms, J2 to J4 12.8, 20 x 20 22.0, 70 x 70 156.5 (18 290 calls); `rotation` is 1.04 us and 3 allocations
(anise), 94 % of the J2 run. End position from J2 only: point mass 1009 km, J2 to J4 753 m, 20 x 20 5748 m, 70 x 70
6002 m. Zero-tide C20 moves 70 x 70 by 8.7 m, EGM2008's TT-compatible GM in the central term by 19.8 m (2e-10 m/s^2 on
degrees >= 2). Tests: degree 2 against a = -1.5 J2 GM R^2/r^5 (x(1 - 5z^2/r^2), y(1 - 5z^2/r^2), z(3 - 5z^2/r^2)) from
an inline `.gfc`, 2e-15; on `egm2008`, 4 x 0 and 4 x 4 (2e-15), 20 x 20 (4e-15), 70 x 70 (1e-14) against
`tests/data/gravity_<n>x<m>.csv`: Orekit at its 16 points, mpmath at all 20, both scripts beside them.

## Rejected
- `satkit` 0.25.0 (MIT OR Apache-2.0, 81 crates): capped at degree 70. `brahe` 1.10.0 (MIT): 212 crates. `geopotential`
  0.3.8 (MIT): 6 allocations a call, 4.5 times slower at 70. `astrodyn_gravity` 0.2.0 (MIT OR Apache-2.0; 14 crates,
  `glam`, `uom`): no `.gfc` reader. `nyx-space`, `principia`: AGPL. Pines: V/W is finite on the axis.
- Closed-form J2 to J4: 0.04 us beside a 1 us rotation. Central term in the field: 19.8 m a day. Zero-tide: departs from
  Orekit and GMAT. NGA's zip: an unzip crate. ICGEM calculator, `pyshtools`: grids. Cached R: restore not bit-identical.
