# 0034. NRLMSISE-00's jumps as integrator edges

Status: accepted
Date: 2026-12-10

## Decision
**Edges.** `Drag` ends a step on each density jump by ADR 0028's `ForceModel::edges` (amended: near side, restart). Per
`nrlmsise00` 0.2.0's source and `SpaceWeather::drivers`, each is an edge (no size threshold: two are measured):
- 3-hour UTC slots, `Weather::Record`: `drivers` takes ap by slot `min(s / 10800, 7)`, F10.7, its mean, daily Ap by day.
- UTC midnight, any weather: `Input::day_of_year` is an `i32` from `utc_day`, so the annual terms step by `DR`
  (1.72142e-2 rad); `seconds_of_day` wraps (86400 `SR` is 2 pi - 4.5e-6 rad) and solar time drops 24 h.
- seven geodetic heights, `ALTL` and `alt < 300.0` in `model.rs`, below which a species' mixed correction applies:
  N2 160, He 200, Ar 240, O2 250, O 300 (and the lower-thermosphere temperatures), H 320, N 450 km.
- the antimeridian: `geodetic` longitude goes from pi to -pi, solar time drops 24 h, and the reference's truncated
  constants are not periods (24 `HR` = 2 pi + 1.47e-5 rad, 360 `DGTR` = 2 pi + 2.7e-6 rad): the diurnal and longitude
  terms jump, near 1e-5 of the density (estimated, 3e-5 rad at amplitudes under 0.5). T-0148 missed the truncation.
- Not edges: `za` = 123.435 km, 72.5 km (no orbit lasts a revolution); `Exponential` (out of scope) keeps none.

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
plus two `utc_day`s, twice again for the checks 1 us and 1 ms on. Restarts: a discarded step, bisections of about 52
reads, about 0.25 ms; at 300 km 31 crossings of 300 km a day, 16 of the antimeridian, slots 1 or 8: about 14 ms.
`max_check` need not follow the dwell: a pass beyond a height under 60 s is under 18 m deep (h'' = 0.040 m/s^2, 298 to
313 km twice a revolution); its two jumps go unseen, at most jump x drag x 60 s (2.7e-7 m/s at 300 km), once.

**Determinism and snapshot.** Edges are pure in (segment, t, y): `Checkpoint` and the plan digest stay; a restore
continues bit for bit. Snapshot `VERSION` 11: an older snapshot would resume with steps its run never took.

**Tests.** `apsis-core/tests/drag_edges.rs` (data): `jumps` of both weathers and `Exponential`; a 300 km day on the
record and on constants, ends off slots: each edge root within 1 ms of a step's end (|h - 300 km|, |y| < 1 mm; epoch
within 1 us of a slot and of midnight), resuming at each checkpoint bit for bit; 1e-11, 1e-12 and 1e-13 each within
0.01 m of 1e-15, itself good to ~1 mm. `edges.rs`: a step across a jump ends before it and the method restarts at it,
as two segments do. `orekit_arc.rs` at 1e-12, measured: drag 0.035 m, all 0.043 m (0.033 and 1.41 m ending on jumps).

## Why
T-0158 against Orekit (3 mm), rtol = atol 1e-11 to 1e-14: drag 0.317, 0.315, 0.076, 0.033 m; all 4.97, 10.39, 0.319,
0.091 m: steps across jumps, which DOP853's estimate can miss (ADR 0028). Ending on a jump was not enough (T-0163): the
c = 1 stage sampled the far side, and the estimate h E5^2 / sqrt(n (E5^2 + 0.01 E3^2)) passed it, E3 >> E5: at the
storm's 12:00 slot, |da| 3.1e-7 m/s^2, h 64.6 s, 8.9e-7 m/s = b12 h |da| (b12 4.47e-2), 4.8 cm in 6 h. End against
1e-15 at 1e-11, 1e-12, 1e-13, record and constants: ending on jumps 0.227, 0.045, 7.8e-4 and 7.3e-4, 5.3e-3, 1.4e-3 m;
near side and restart 1.1e-3, 1.4e-3, 2.1e-3 and 1.2e-3, 6.6e-4, 2.5e-4 m. That holds for slots and midnight only: the
heights are cut in time, and a stage's predicted height still crosses (ADR 0028). Steps ending at 300 km keep up to
2.02e-8 m/s, b12 h |da| with |da| 4.6e-9 m/s^2, 64 % and 42 % of the summed step error at 1e-12: the millimetre floor.

## Rejected
- Tighter tolerance: 1.8 times the steps per factor 100, still not monotone. Size threshold: five heights unmeasured.
- One height edge alternating sign at all seven: 240 and 250 km in one 60 s part of a perigee pass cancel unseen.
- `Atmosphere` building `EventFunction`s: needs `Drag`'s ephemeris. Wrapping longitude elsewhere: any wrap jumps.
