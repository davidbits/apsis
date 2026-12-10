# 0034. NRLMSISE-00's jumps as integrator edges

Status: accepted
Date: 2026-12-10

## Decision
**Edges.** `Drag` ends a step on each density jump by ADR 0028's `ForceModel::edges` and `EDGE_MARGIN`, unchanged. Per
`nrlmsise00` 0.2.0's source and `SpaceWeather::drivers`, each is an edge (no size threshold: two are measured):
- 3-hour UTC slots, `Weather::Record`: `drivers` takes ap by slot `min(s / 10800, 7)`, F10.7, its mean, daily Ap by day.
- UTC midnight, any weather: `Input::day_of_year` is an `i32` from `utc_day`, so the annual terms step by `DR`
  (1.72142e-2 rad); `seconds_of_day` wraps (86400 `SR` is 2 pi - 4.5e-6 rad) and solar time drops 24 h.
- seven geodetic heights, `ALTL` and `alt < 300.0` in `model.rs`, below which a species' mixed correction applies:
  N2 160, He 200, Ar 240, O2 250, O 300 (and the lower-thermosphere temperatures), H 320, N 450 km.
- the antimeridian: `geodetic` longitude goes from pi to -pi, solar time drops 24 h, and the reference's truncated
  constants are not periods (24 `HR` = 2 pi + 1.47e-5 rad, 360 `DGTR` = 2 pi + 2.7e-6 rad): the diurnal and longitude
  terms jump, near 1e-5 of the density (estimated, 3e-5 rad at amplitudes under 0.5). T-0148 missed the truncation.
- Not edges: `za` = 123.435 km, 72.5 km (no orbit lasts a revolution); `Exponential`, out of scope, keeps none: its 28
  bands jump 7e-7 to 8e-5 in value above 100 km and 0.6 to 32 % in slope.

**Where.** The atmosphere says where it jumps; `Drag::new` (signature unchanged) builds one edge per jump:
```rust
#[derive(Clone, Copy, Debug, PartialEq)] // atmosphere.rs; Height: m above WGS 84; the others UTC or longitude 180
pub enum Jump { Height(f64), Antimeridian, Midnight, ThreeHourly }
pub trait Atmosphere: Send + Sync { fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64;
    fn jumps(&self) -> Vec<Jump> { Vec::new() } } // Nrlmsise00: the 7 heights, Antimeridian, Midnight (Constant)
impl ForceModel for Drag { fn edges(&self) -> &[Box<dyn EventFunction>] { &self.edges } } // or ThreeHourly (Record)
```
`Drag` gains a private `edges: Vec<Box<dyn EventFunction>>`. `Height(h)`: `geodetic(R r).height - h`, R from
`rotation(3000, epoch)`, NaN without; `Antimeridian`: ITRF93 y where x < 0, else NaN; `max_check` 60 s. `Midnight`,
`ThreeHourly`: 1 or -1 by parity of slot `mjd` or `8 mjd + min(s / 10800, 7)` (`utc_day`), `max_check` 43200, 5400 s.

**Cost.** About 1500 steps a day at 1e-12 (ADR 0027), each 12 or more drag calls of 4.1 us (49 us). Checks: `locate`
reads each state edge at both step ends (one part under 60 s), 8 x 2 x 1.1 us (`rotation`, `geodetic`) = 18 us a step,
plus two `utc_day`s. Restarts: a discarded step and up to three bisections of about 52 reads, about 0.25 ms; at 300 km
31 crossings of 300 km a day, 16 of the antimeridian, slots 1 or 8: about 14 ms. Near +40 ms on ADR 0029's 85 ms a day.
`max_check` need not follow the dwell: a pass beyond a height under 60 s is under 18 m deep (h'' = 0.040 m/s^2, 298 to
313 km twice a revolution); its two jumps go unseen, at most jump x drag x 60 s (2.7e-7 m/s at 300 km), once.

**Determinism and snapshot.** Edges are pure in (segment, t, y), from the plan's `ForceTerm::Drag { model, activity }`:
`Checkpoint`, the plan digest stay; a restore continues bit for bit. Snapshot `VERSION` is main's plus one at merge: an
older snapshot would resume with steps its run never took, and earlier stepping changes refused older snapshots too.

**Tests.** `apsis-core/tests/drag_edges.rs` (data): `jumps` of both weathers and `Exponential`; a 300 km day on the
record and on constants, ends off slots: no edge root over `EDGE_MARGIN` inside an accepted step, a step ending on each
kind (|h - 300 km|, |y| < 1 mm; epoch within 1 us of a slot and of midnight), resuming at each checkpoint bit for bit.
`apsis-io/tests/orekit_arc.rs` at 1e-12: drag within 0.1 m, all within 0.3 m (expected: the 1e-14 column, 0.033 and
0.091 m, to 1 cm); Apsis at 1e-11, 1e-12, 1e-13 against 1e-15 decreasing, 1e-12 within 0.01 m (drag), 0.03 m (all).
`EDGE_MARGIN` needs nothing: samples are dense output (`run.rs`), so slots on a 600 s grid cut steps as any edge, and
a slot on a segment's end (plan end, event) is within its margin, where the step lands exactly.

## Why
T-0158 against Orekit (3 mm), rtol = atol 1e-11 to 1e-14: drag 0.317, 0.315, 0.076, 0.033 m; all 4.97, 10.39, 0.319,
0.091 m. Not monotone: steps across jumps, which DOP853's estimate can miss inside a step (ADR 0028). Ending on a jump
keeps one stage across (c = 1, b12 = 4.47e-2 in `differential-equations` 0.7.1), seen (er12 = -2.24e-2) and bounded.

## Rejected
- Tighter tolerance: 1.8 times the steps per factor 100, still not monotone. Size threshold: five heights unmeasured.
- One height edge alternating sign at all seven: 240 and 250 km in one 60 s part of a perigee pass cancel unseen.
- `Atmosphere` building `EventFunction`s: needs `Drag`'s ephemeris. Edges from `Run`: ADR 0028. Wrapping solar time or
  longitude elsewhere: any wrap of a truncated period jumps.
