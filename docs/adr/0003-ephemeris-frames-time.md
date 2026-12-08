# 0003. Ephemeris, frames and time

Status: accepted
Date: 2026-12-08

## Decision
`hifitime` owns time and `anise` owns everything read from SPICE kernels, including Earth orientation and TEME.
The epoch type is `hifitime::Epoch` in `TimeScale::ET`, NAIF's TDB, so integrator seconds and kernel lookups use
the same scale as SPICE. UTC appears only when parsing and formatting at boundaries, never in arithmetic. `FrameId`
is a `Copy` pair of NAIF ids (centre, orientation) that becomes `anise::Frame::new` at the ephemeris boundary;
`anise` frames carry km^3/s^2 and stay out of the state. One `Almanac`, built once from pinned kernels, is shared
as `Arc<Almanac>`. `anise` is built with `default-features = false`: no network loading or analysis features.

| Concern | Owning crate | Exact version | Licence |
|---|---|---|---|
| Epochs, TAI, TT, TDB (ET), UTC and leap seconds | `hifitime` | 4.3.2 | MPL-2.0 |
| UT1 time scale (feature `ut1`, JPL EOP2 file); not prototyped | `hifitime` | 4.3.2 | MPL-2.0 |
| Planetary and lunar ephemerides from SPK | `anise` | 0.10.6 | MPL-2.0 |
| Inertial and body-fixed frames from PCK, BPC, FK | `anise` | 0.10.6 | MPL-2.0 |
| Earth orientation (IERS EOP via JPL's high-precision Earth BPC, ITRF93); not prototyped | `anise` | 0.10.6 | MPL-2.0 |
| TEME for SGP4 (`EARTH_TEME_FRAME`, dynamic frame) | `anise` | 0.10.6 | MPL-2.0 |

## Why
BRIEF section 4 names SPICE kernels as the authority and `anise` as the Rust interface; one owner per concern
needs one time type, and `anise` is built on `hifitime`. Prototype (not merged): `anise` 0.10.6 and `hifitime`
4.3.2 against CSPICE N0067 (`spiceypy` 8.4.0) and JPL Horizons, kernels `naif0012.tls`, `de440s.bsp` and
`earth_latest_high_prec.bpc` of 2026-12-07 (SHA-256 recorded in the prototype).
- **UTC to TDB across 2016-12-31T23:59:60:** `to_et_seconds` equals SPICE `str2et` to f64 resolution (0 ns at
  23:59:58, :59, 00:00:00, :01). Two traps: the label 23:59:60 parses to 23:59:59 (1 s early), and subtracting
  two UTC-scale epochs gives 1 s across the leap second against 2 s in TAI. Hence UTC only at boundaries, and
  the boundary parser rejects second 60. `hifitime` `TimeScale::TDB` (Fairhead) is 5.3 us from SPICE's TDB here.
- **Earth to Moon, DE440s, J2000, 2025-06-01T12:00:00 TDB:** against SPICE `spkezr`, 0.34 um and 0.35 nm/s.
  Against Horizons (DE441, ICRF), 2.216 m, the DE440s to DE441 difference (SPICE itself is 2.216 m from Horizons).
  The same epoch parsed as `hifitime` TDB instead of ET lands 6.9 us away: 7.0 mm.
- **J2000 to ITRF93, same epoch:** against SPICE `pxform`, 9.1e-16 rad (5.0e-10 rad, 3.2 mm at the equator, with
  a `hifitime` TDB epoch). For Phase 3: `satkit`'s IERS 2010 GCRF to ITRF with IERS `finals2000A.all` differs
  by 8.2 mas (0.25 m at the equator), the size of the J2000 frame bias and the IAU 1980 against 2000A models.
- **Determinism and sharing:** `Almanac` is `Send + Sync`; four threads sharing one `Arc<Almanac>` return
  bit-identical states.
- **Dependencies:** `cargo tree -i hifitime` resolves one `hifitime` 4.3.2, used by `anise` and Apsis. `anise`
  pins `nalgebra` =0.35, which matches ADR 0004. Both licences pass `deny.toml`.

Not prototyped, from source and kernel metadata: the Earth BPC is NAIF's fit of JPL EOP2 (`latest.long`, from
IERS data) with predictions about three months ahead, so Phase 3 ingests a pinned, dated BPC through the dataset
manifest instead of parsing Bulletin A and B. `hifitime` reads UT1 from the same JPL EOP2 file. Its lookup takes
the last record without interpolating and returns zero UT1 offset outside the table, so the UT1 task must wrap it
with an explicit range check. TEME rotates in `anise` but has no reference check yet; Phase 5 validates it against
Vallado's SGP4 vectors. The SGP4 propagator itself is not decided here.

## Rejected
- `satkit` 0.25.0: its own `Instant` time type and `numeris` linear algebra, a JPL binary ephemeris rather than
  SPK, and implicit global data downloads with zero EOP as a silent fallback; a second owner for every concern.
- `anise` 1.0.0-beta: beta. Re-evaluate after 1.0 is released.
- `rust-spice` 1.0.1 (CSPICE bindings): global, thread-unsafe C state cannot be shared through `Arc`.
- `sofars` 0.6.3 with our own IERS 2010 reduction and EOP parser: hand-rolled work that `anise` already covers
  to 0.25 m; reconsider only if Phase 3 tolerances need sub-mas Earth orientation.
- `nyx-space`: AGPL-3.0, banned.
