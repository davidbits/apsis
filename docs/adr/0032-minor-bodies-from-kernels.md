# 0032. Minor bodies from kernels

Status: accepted
Date: 2026-12-09

## Decision
A minor body (asteroid, comet, small moon not in `de440s`) is any NAIF id an SPK in `ephemeris.kernels` holds, usable
unchanged as `{ third_body = id }`, `central_body.naif_id` or `eclipse.body`; ids are the kernel's (Horizons writes
16 Psyche as 20000016, `gm_de440` has 2000016). A `kernels` entry is a dataset name (ADR 0007) or a user file `{ path,
sha256 }` (amends ADR 0020's "never paths"), hashed on every load; a relative `path` is the scenario file's in `load`,
the current directory's in `parse`. List order is load order: a later kernel wins where segments overlap, as in SPICE.
The digest holds bytes, not names or paths: `Physics::datasets` is the SHA-256 of each kernel in list order, from the
manifest or the file, then `gm`, `pck`, `egm2008` as today; a moved file resumes, an edited one is `PlanMismatch`. New
dataset `mar099s` (Phobos 401, Deimos 402 w.r.t. the Mars barycentre; GM in `gm_de440`, radii in `pck00011`):
`https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/satellites/mar099s.bsp`, NAIF 2025-06-02, 67 594 240 bytes,
SHA-256 `997dc93ba640e476da7a494d2237dcdeb145e528db37be8ccee588c615e4e1ff`, 1995-01-01 to 2050-01-01 ET, NAIF rules of
use. `ephemeris.bodies` gives what `gm` and `pck` lack: a GM for a third body or a `point_mass` centre, a radius for an
eclipse body or the centre under `solar_radiation` (a third body needs none). `Ephemeris::load` refuses an SPK segment
not in J2000 (frame 1) or of a type anise 0.10.6 does not evaluate: it does 1, 2, 3, 8, 9, 12, 13, not 21, which
Horizons writes for every small body (until anise reads it, NAIF `mkspk` turns Horizons vectors into type 13).

```toml
forces = ["point_mass", { third_body = 401 }, { third_body = 20000016 }]
[ephemeris]  # gm and pck as today
kernels = ["de440s", "mar099s", { path = "kernels/psyche.bsp", sha256 = "<64 hex>" }]  # dataset names, user files
bodies = [{ naif_id = 20000016, mu_m3_s2 = 1.53e9, radius_m = 111.0e3 }]  # each value optional, one at least
# Refused at the key: kernels[i].path unreadable; kernels[i].sha256 not 64 hex or not the file's (both shown); bodies[i]
# naif_id repeated, or neither value; mu_m3_s2, radius_m not finite and positive, or given by `gm` or `pck` already (one
# source per value, ADR 0020); forces[i] a third body with no GM; central_body.naif_id, forces[i], detectors[i].eclipse
# .body with a gap in [start, end] across its `spk_summaries`, SSB excepted (today: both ends looked up). From load:
# EphemerisError::Segment, "body 20000016 w.r.t. 10: SPK type 21 in frame 1".
```
```rust
// apsis_core::ephemeris. Body derives Clone, Copy, Debug, PartialEq, Serialize.
pub struct Body { pub naif_id: i32, pub gm: Option<f64>, pub radius: Option<f64> } // m^3/s^2, m
impl Ephemeris { pub fn with_bodies(self, bodies: &[Body]) -> Self; } // into gm and radii; the scenario checks overlap
pub enum EphemerisError { /* as today, and */ Segment { body: i32, centre: i32, frame: i32, data_type: i32 } }
```
Schema stays 2 (additive keys, ADR 0024). `Physics` gains `pub bodies: Vec<Body>`, so snapshot `VERSION` + 1 (7 on
`main` today); trajectory and events versions unchanged. Tests: CSPICE `spkgeo` of 401, 402 from `de440s` and `mar099s`,
1e-14 relative (ADR 0008); Phobos's `ThirdBody` on a Mars orbiter against mu (d/|d|^3 - s/|s|^3) in 50-digit mpmath on
those; `mar099s` by path bit-identical to it by name; refusals on few-kB SPKs (`spkw08` in ECLIPJ2000, `spkw15`).

## Why
Missions bring their own SPKs, which the built-in manifest cannot name without a rebuild. Prototype (not merged),
`/home/davidyoung/claude-scratch/apsis-T-0149/`, anise 0.10.6 with `de440s` against spiceypy 8.4.0 (CSPICE N0067) at
ET 804556800, 820000000, 850000000 s (2025-06-30, 2025-12-26, 2026-12-08 UTC):

| Kernel | Body; SPK type, frame | anise 0.10.6 |
|---|---|---|
| `mar099s.bsp` | 401 w.r.t. 499, 402 w.r.t. 399; 2, J2000 | bit-identical to `spkgeo`, 18 of 18 components |
| NAIF `codes_300ast_20100725.bsp` | 2000001; 13, ECLIPJ2000_DE405 | CSPICE's ecliptic values bit for bit, as J2000: 1.5e8 km off |
| JPL Horizons SPK of 16 Psyche | 20000016; 21, J2000 | `Type21ExtendedModifiedDifferenceArray not supported` |
| NAIF `ceres_1900_2100.bsp` (old) | 2000001; 2, J2000, big-endian | refused at load, endian mismatch |

## Rejected
- Manifest only: a mission kernel needs a rebuild. Paths only: the repo's tests pin nothing `fetch` can get.
- `codes_300ast`: its frame needs a text FK anise loads only converted; NAIF calls its 2010 orbits inaccurate. JPL
  `sb441-n16.bsp` (16 asteroids; type 2, J2000 by its summaries): 616 MB per fetch, about 0.36 s per `locate`.
- Rotating other frames: a frame system for one kernel. A GM override: two sources. `bodies` in `load`: 20 call sites.
