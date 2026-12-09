# 0030. Station masks and availability

Status: accepted
Date: 2026-12-09

## Decision
A mask is a table of (azimuth, minimum elevation) points, **linear in azimuth and wrapping at 360 deg**, as Orekit
13.1.9's `ElevationMask` (2.48 deg at azimuth 0 on the points below, ours too); one point is today's uniform mask, bit
for bit. Azimuth is from north, clockwise towards east, in the plane normal to the WGS 84 ellipsoid at the station:
atan2(e . rho, n . rho), ADR 0026's rho, n and e the local north and east in ITRF93. `Access`'s value m is the
elevation minus the mask at that azimuth, rad. **Continuity:** elevation is continuous, the mask closes at 360 deg, and
azimuth jumps only through the zenith, 90 deg, above every point; so a sign change between samples brackets a real
crossing, which ADR 0021's bisection takes to adjacent f64, kinks or not. **`max_check` stays 60 s**: it bounds
intervals, not passes. A pass may cross 2k times; `locate` samples at most 60 s apart, so every interval of one sign,
visible or masked, of 60 s or more holds a sample and both its edges are found; a shorter masked gap merges two
contacts, a shorter glimpse is lost: ADR 0026's guarantee, per interval. **Availability** is optional UTC windows on
the station, acting **in the value**: g = min(m, w), w the signed s to the nearest window edge, positive inside. An
access event is then a contact: rising at the later of rise and window start, setting at the earlier of set and
window end, with the dense-output state there; the 60 s rule holds for windows too. No windows: always available
(today); an empty list: never (w = -inf). **Events file:** format unchanged (`EVENTS_VERSION` 1), rows named by the
station, now contacts. **Determinism:** windows are configuration, not state: `RunCheckpoint` and `StateEvent` are
unchanged; a resume retakes the step and g is a pure function of (t, y, station). In `Station` they are digested:
other windows on resume are `PlanMismatch` (ADR 0024). **Phase 4** can give a branch's `Access` other windows after
the fork, as `Run::resume` takes any detectors (ADR 0021); nothing of it is built now.
```rust
#[derive(Clone, Debug, PartialEq, Serialize)] // apsis_core::access; loses Copy: scenario.rs clones it per list
pub struct Station { pub location: Geodetic, // replaces min_elevation: f64; the scenario checks both, as it did
    pub mask: Vec<(f64, f64)>, // (azimuth, min elevation) rad, azimuth strictly increasing in [0, 2 pi), elevation
    pub availability: Option<Vec<Range<Epoch>>> } // in (-pi/2, pi/2); [start, end) apart; None: always; Some([]): never
impl Station { pub fn min_elevation(&self, azimuth: f64) -> f64; } // rad at azimuth rad; NaN for an empty mask
// value: m = asin(up . rho / |rho|) - min_elevation(az.rem_euclid(TAU)); w = max over windows of min(t - a, b - t),
// a = (start - s.epoch).to_seconds(), b likewise, so linear in t; g = if w < m { w } else { m } (f64::min drops NaN).
// Call sites: apsis-core access.rs, benches/propagation.rs, tests/access.rs; apsis-io scenario.rs, tests/stations.rs.
```
```toml
stations = [{ name = "turin", latitude_deg = 45.0, longitude_deg = 7.5, height_m = 300.0, min_elevation_deg = 5.0 },
  { name = "alps", latitude_deg = 45.0, longitude_deg = 7.5, height_m = 300.0,  # one of min_elevation_deg, mask_deg
    mask_deg = [[20.0, 2.0], [185.0, 5.0], [220.0, 35.0], [255.0, 5.0]],  # [azimuth, elevation], non-empty; azimuth
    # in [0, 360), strictly increasing (unsorted or duplicate refused), elevation in (-90, 90): stations[i].mask_deg[j]
    availability_utc = [["2025-06-01T12:00:00Z", "2025-06-01T18:00:00Z"],  # optional; UTC text as epoch_utc
      ["2025-06-02T00:00:00Z", "2025-06-02T06:00:00Z"]] }]  # start < end, start > previous end (overlapping or
# touching refused): stations[i].availability_utc[j]; outside the run allowed. Snapshot VERSION + 1 over main's.
```

## Why
Prototype `/home/davidyoung/claude-scratch/apsis-T-0131/`: ADR 0026's orbit, station and run behind the mask above.
Reference `ref/ref.py`: CSPICE `gfuds` (`gfstol` 1e-9, 5 s step) on elevation minus `numpy.interp(azimuth, period=360)`
in ADR 0026's TK frame (X north, Y west, Z up, checked against n and e; azimuth atan2(-y, x)); a 1 s scan agrees.
- **15 of 15 events**, directions right, one pass masked for 103.7 s behind the 35 deg point (four crossings); largest
  difference **1.11e-7 s rising, 6.9e-8 s setting**, alike at `max_check` 300, 60, 30, 10 s. One ulp of ET seconds,
  1.2e-7 s, bounds the reference: **tests hold 1e-6 s** against the `gfuds` output kept as CSV.
- A one-point mask gives today's `Access` value bit for bit at 2000 epochs; a value: 1.17 us, today 1.20 us.
- Windows need no external reference: an edge inside a pass is the contact's to 1e-6 s; other rows are unchanged.

## Rejected
- A step mask: bisection finds the jump, but duplicate azimuths need a side rule. A step is two close points.
- `max_check` from the mask (narrowest feature over the fastest azimuth rate): unbounded near the zenith.
- Availability as own events (rows at times unrelated to the orbit; consumers still intersect) or left to consumers
  (a Phase 4 branch changing availability would change no output). Edges as scheduled events: they cut segments.
- Orekit as test reference: its own EOP puts 3e-5 s between the two (ADR 0026).
