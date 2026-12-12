# 0042. SGP4 and the TEME frame

Status: accepted
Date: 2026-12-12

## Decision
`sgp4` =2.4.0 (MIT, default features; adds `chrono` 0.4.46, MIT OR Apache-2.0) propagates catalogue elements in a new
module `apsis_core::catalogue`. The input is `sgp4::Elements`, from TLE text (`Elements::from_tle`) or from OMM mean
elements (ADR 0041's reader). Model: Vallado's improved mode, WGS 72 fixed as GP elements are fitted with it
(`sgp4::WGS72`: ae 6378.135 km, mu 398600.8 km^3/s^2, J2 0.001082616): `Constants::new(sgp4::WGS72,
sgp4::iau_epoch_to_sidereal_time, e.epoch(), e.drag_term, Orbit::from_kozai_elements(&sgp4::WGS72, ..)?)`, then
`propagate`; never `from_elements` (WGS 84) or AFSPC mode. Minutes since the elements: the TAI difference of the epochs
(Vallado's UTC dates drop leap seconds between; none since 2017). Output: m, m/s in TEME of date, `FrameId::EARTH_TEME`,
anise's `EARTH_TEME_LEGACY` (IAU-76/80, eqeq94, parent J2000, no EOP corrections). To J2000, with a BPC and an SPK
loaded (ADR 0023): `ephemeris.transform(&c.state, FrameId::EARTH_J2000)`. SGP4 is a free evaluator, not a run track
(ADR 0015). `Catalogue` carries catalogue accuracy, with no covariance because GP publishes none. A numerical run may be
seeded only by taking `.state` explicitly, with SGP4's km error. `max_age` bounds the elements (GP states no validity).
```rust
impl FrameId { pub const EARTH_TEME: Self = Self { centre: 399, orientation: orientations::EARTH_TEME_LEGACY }; }
pub struct Sgp4 { constants: sgp4::Constants, epoch: Epoch, max_age: Duration } // catalogue.rs; Clone + Debug
pub struct Catalogue { pub state: CartesianState, pub elements: Epoch } // Copy, Debug, serde; element epoch, ET
pub enum CatalogueError {                  // thiserror; Vallado's error code in brackets
    Elements(#[from] sgp4::ElementsError), // e outside [0, 1) at the element epoch (1)
    Diverged(#[from] sgp4::Error),         // propagated e outside [0, 1) (1, 3); semi-latus rectum < 0 (4)
    Decayed { epoch: Epoch },              // |r| < 6378.135 km (6); the crate does not check it
    Stale { epoch: Epoch } }               // |epoch - element epoch| > max_age
impl Sgp4 { pub fn new(elements: &sgp4::Elements, max_age: Duration) -> Result<Self, CatalogueError>;
    pub fn epoch(&self) -> Epoch;          // of the elements, ET, from `elements.datetime` (UTC)
    pub fn teme(&self, epoch: Epoch) -> Result<Catalogue, CatalogueError>; } // EARTH_TEME, m, m/s
```
`[workspace.dependencies]`: `sgp4 = "=2.4.0"`. Datasets (ADR 0007), retrieved 2026-12-12T14:32:24Z from
`raw.githubusercontent.com/brandon-rhodes/python-sgp4/2.27/sgp4/`:
- `sgp4_ver_tle`: `SGP4-VER.TLE`, 8616 B, sha256 `d246d1d9d768ace445a38a965713fa9ba52d80fd8a41a0502ff83d7acffe2881`.
- `sgp4_tcppver`: `tcppver.out`, 140162 B, sha256 `687bf28dbe52df86e8e60ab5cb4a08d1aa3dbcaf4e63b1f7ab95f044fbe3833b`.
CelesTrak's `AIAA-2006-6753.zip` holds the same TLE file but STK `.e` files, not `tcppver.out`. Terms (architect's
wording): free with Vallado et al., AIAA 2006-6753; redistributed under MIT. The lead declares the module first.
- **T1 tests** own `crates/apsis-core/tests/catalogue.rs` (about 200 Rust lines) and `crates/apsis-io/datasets.toml`.
  Pair blocks with TLEs by order (20413 appears twice). 666 states within 1 cm and 1e-5 m/s; 33334 `Diverged` at 0;
  after the last row `Diverged` for 22312, 28350, 33333 and `Decayed` for 28872, 29141, 20413. Repair 11801 (column
  63 blank) and 33333 to 33335 (checksums). Also `Stale`, the TEME example (1 m, 1e-3 m/s), the Orekit literals.
- **T2 model** owns `crates/apsis-core/src/catalogue.rs` (about 90 lines), `src/frame.rs` (+2) and both `Cargo.toml`s.

## Why
Prototype (not merged): `sgp4` 2.4.0 and anise 0.10.6, over all 33 cases and 667 rows of `tcppver.out`.
- 666 states: largest |dr| 4.2 mm (23333, deep space, t = 0), |dv| 2e-6 m/s; near-Earth under 0.05 mm. The file prints
  1e-8 km and 1e-9 km/s, so 4.2 mm is the implementation's. Row 667 (33334, t = 0) is a stale line the C++ code printed
  after its error; the crate fails there, e = -122.217 (code 3). Past each last row it stops as listed; the three
  decays return |r| = 6353.6, 6354.2, 5297.3 km. AFSPC mode: 964 m off on 23599. OMM JSON of 00005: bit-identical.
- TEME to J2000, AIAA 2006-6753 Rev 3 App. C (Example 3-15's method; book not consulted), 00005 at 4320 min, to 0.1 mm:
  `EARTH_TEME_LEGACY` 0.82 m, 0.47 mm/s (8.9e-8 rad, mostly z: omitted dpsi, deps size); IAU 2006 `EARTH_TEME` 1.34 m.
- Orekit 13.1.9 `TLEPropagator`, TEME to GCRF, 00005 at 4320 min: expect the 23 mas frame bias plus Orekit's
  nutation corrections, about 2e-7 rad (2 m at 10 200 km). Tolerance 5e-7 |r|.
- Determinism: `f64` sin, cos, atan2, powf, sqrt. Its `libm` feature is lost here (`nalgebra` enables `num-traits/std`,
  which wins), so it uses host libm like every model: same binary and host, same bits.

## Rejected
- `satkit` 0.25.0: its SGP4 works through its own `Instant`, a second owner of time (ADR 0003).
- `sgp4-rs` 0.4.1: bindings to Vallado's C++, so a C build and host maths; last release 2024-07.
- Own SGP4 or IAU-76/80 rotation: the crate matches to 4.2 mm; 0.8 m is inside SGP4's km. A run track, `Provenance`
  variant or assumed covariance: SGP4 has no forces, and GP publishes no covariance.
