# 0023. Earth orientation and body-fixed axes

Status: accepted
Date: 2026-12-09

## Decision
Earth-fixed axes are ITRF93 (NAIF orientation 3000) from NAIF's combined Earth BPC, new dataset `earth_bpc` (a key
that outlives re-pins): JPL EOP measured 1962-01-20 to 2026-08-06, predicted to 2126-11-03. It joins the `kernels`
list of `Ephemeris::load`; anise detects the type; no frames kernel. Outside coverage every ITRF93 lookup is
`EphemerisError::Lookup`, never IAU_EARTH. `state` and `transform` into ITRF93 work unchanged: R r and R v + (dR/dt) r,
velocity relative to the rotating axes, as `sxform`. Propagation stays in J2000 axes: validation rejects other segment
orientations, so ADR 0018's Sun at t - tau (0.036 rad off in ITRF93) and all forces stay inertial; rotating axes serve
output, ground tracks and forces through `rotation`. No UT1 time scale in Phase 3: the BPC holds UT1 - UTC and polar
motion; NRLMSISE-00 takes UTC (0.9 s is 0.004 deg of local time); `hifitime`'s `ut1` stays off. Geodetic: WGS 84
(NGA.STND.0036_1.0.0_WGS84, 2014) through anise's `CartesianState::latlongalt` (Heikkinen) on a frame with that
ellipsoid; no new crate: `anise = { version = "=0.10.6", default-features = false }` as today.

```rust
impl FrameId { pub const EARTH_ITRF93: Self = Self { centre: 399, orientation: 3000 }; } // Earth-fixed
impl Ephemeris { // load(kernels, gm, pck) unchanged (ADR 0018): `kernels` holds SPKs and BPCs in any order
    /// J2000 to `orientation` axes at `epoch`, and the angular velocity of those axes relative to J2000 in J2000
    /// axes, rad/s. Drag: v_rel = v - w x r. Gravity field: a = R^T field(R r).
    pub fn rotation(&self, orientation: i32, epoch: Epoch) -> Result<(Matrix3<f64>, Vector3<f64>), EphemerisError>;
}
pub const WGS84_RADIUS: f64 = 6_378_137.0; pub const WGS84_INVERSE_FLATTENING: f64 = 298.257223563; // frame.rs; m
pub struct Geodetic { pub latitude: f64, pub longitude: f64, pub height: f64 } // rad, rad in (-pi, pi], m
pub fn geodetic(itrf93: &Vector3<f64>) -> Geodetic; // position from the Earth's centre in ITRF93 axes, m
```
```toml
[earth_bpc]
url = "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/pck/earth_1962_260806_2126_combined.bpc"
version = "earth_1962_260806_2126_combined.bpc, NAIF 2026-08-07, JPL EOP latest.long measured to 2026-08-06"
retrieved = 2026-12-09T08:54:47Z
valid_from = "1962-01-20T00:00:42 ET"
valid_to = "2126-11-03T00:01:09 ET"
sha256 = "cc87ad1a495cf598800ba403763d350f087ac0b97da9fec603278a3864c6a53e"
size_bytes = 31318016
licence = "NAIF rules of use: free use, unmodified redistribution (naif.jpl.nasa.gov/naif/rules.html)"
```

## Why
Prototype (not merged): anise 0.10.6 via `apsis-core` against CSPICE N0067 (`spiceypy` 8.4.0) on this BPC, 20 epochs
first to last day (2016 leap second, last datum, today), LEO 6878 km at 51.6 deg and GEO. `transform` against `sxform`:
1.6e-6 m (3.9e-14 relative), 1.6e-10 m/s; matrix 3.8e-14; angular velocity against `xf2rav` 7.7e-19 rad/s. WGS 84
`latlongalt` against `recgeo`: 3.7e-16 rad latitude, 9.9e-16 rad longitude, 1.9e-9 m height. A day outside: `Lookup`,
SPICE `FRAMEDATANOTFOUND`. Rotation 1.0 us, `transform` 2.0 us, load 37 ms. ECLIPJ2000 stays refused (`UnknownId 17`).
Budget (angle; at 6378 km; at GEO): BPC against IERS 2010 (ADR 0003) 4.0e-8 rad (8.2 mas), 0.25 m, 1.7 m; anise against
CSPICE 3.8e-14 rad, 2.4e-7 m, 1.6e-6 m; prediction (a kernel against its successor's data) 30, 60, 124 and 345 days past
the last datum: 1.6, 3.7, 8.4, 8.7 urad; 10, 23, 54, 55 m; 65, 154, 354, 366 m. Phase 3 tolerances met in the measured
span: ground tracks 1 m (0.25 m); access times against Orekit 1 ms (0.25 m at 7.5 km/s: 3e-5 s); a degree-70 field
turned 4e-8 rad shifts LEO acceleration by m x 4e-8 x |a_C22| = 2 x 4e-8 x 6e-5 = 5e-12 m/s^2, under 0.2 m in 3 days.
So the milestone cannot go below 1 m in LEO or 2 m for GEO in ITRF93. Predicted epochs carry the forecast (55 m after a
year): operations load a newer BPC into the same list; tests use measured epochs. NAIF re-issues yearly (2024-08-27,
2025-08-26, 2026-08-06) and moves the old file to `pck/a_old_versions/`: the url follows, sha256 unchanged.

## Rejected
- Daily `earth_000101_YYMMDD_YYMMDD.bpc`, `earth_latest_high_prec.bpc`: replaced daily, not archived; no pin lasts.
- `earth_620120_260806.bpc` (measured only): fails after 2026-08-08. `..._predict.bpc`: no history; both: two pins.
- UT1 through `hifitime`: no Phase 3 consumer. IERS 2010 CIO rotation (`sofars`): 0.25 m, inside every tolerance.
- `map_3d` 0.1.7, `nav-types` 0.5.2, hand-written Bowring: anise already matches `recgeo` to 2e-9 m.
