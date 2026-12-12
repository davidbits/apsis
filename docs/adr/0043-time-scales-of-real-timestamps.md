# 0043. Time scales of real timestamps

Status: accepted
Date: 2026-12-12

## Decision
An Earth-centred segment (`frame.centre == 399`) advances in TT; every other centre advances in ET (NAIF's TDB) as
today. TT enters as a correction term, not a second epoch scale: the integrator variable stays ET seconds since the
segment epoch (ADR 0002, 0003) and an Earth-centred segment's whole derivative is multiplied by dTT/dET, the exact
derivative of hifitime's ET - TT = K sin E (its public `NAIF_K`, `NAIF_EB`, `NAIF_M0`, `NAIF_M1`). Epochs, samples,
event roots, burn stops, mass flow (3.4e-10 relative) and snapshots stay ET. No version bumps: snapshot `VERSION` 15
(ADR 0019 bumps on encoding only; its pinned bytes pass unchanged), trajectory and events 2, campaign 1.
Boundary: ADR 0041 owns it, in its task T2 (`crates/apsis-io/src/ccsds.rs`): UTC, TAI, TT, GPS through hifitime to
ET, TDB read as ET, other systems and UTC second 60 refused, TAI labels written. This ADR adds nothing to it: the rate
lives in the dynamics only, so no epoch conversion depends on the centre; observations take the same rule. No further
task.

```rust
pub fn tt_rate(et: f64) -> f64 { // time.rs; dTT/dET at `et` s past J2000 ET, within 3.5e-10 of 1
    let m = NAIF_M0 + NAIF_M1 * et;
    1.0 - NAIF_K * NAIF_M1 * (m + NAIF_EB * m.sin()).cos() * (1.0 + NAIF_EB * m.cos()) }
impl Rhs<'_> { fn rate(&self, t: f64) -> f64 { // propagator.rs
    if self.segment.frame.centre == 399 { tt_rate(self.segment.epoch.to_et_seconds() + t) } else { 1.0 } } }
// ODE<Vector6>::diff ends `*dydt *= self.rate(t);`, ODE<Variational>::diff ends `dxdt.phi *= self.rate(t);`
```

## Why
Orekit and operational products advance a geocentric orbit in TT. Error left in 3 days along-track at 7.61, 3.07, 1.02
km/s (worst ET - TT drift 86.9 us, this arc's 72.1 us bracketed; TT from NAIF's two-term ET, as in SPICE):

| Option | LEO 6878 km | GEO | Lunar distance |
|---|---|---|---|
| ET (TDB) everywhere, as today | 0.66 m (0.55) | 0.27 m (0.22) | 0.089 m (0.073) |
| TT for geocentric, TDB otherwise; or the dTT/dET term (chosen) | 0 | 0 | 0 |

Prototype (scratch, not merged): `orekit_arc.rs`'s field arc (point mass plus EGM2008 20 x 20, 3 days, DOP853 1e-12)
against Orekit 13.1.9 regenerated at equal physical instants. The generator change, in `arc` and `transition`:
`et0 = sp.str2et(epoch)`, dates `epoch.shiftedBy(STEP_S * k - (d(et0 + STEP_S * k) - d(et0)))`, `d` NAIF's ET - TT
from the LSK (`gdpool` `DELTET/K`, `DELTET/EB`, `DELTET/M`): 3 lines added, 2 changed. Largest of 433 epochs:
before (ET) 0.5552 m, 6.2e-4 m/s (0.0350 m at equal elapsed seconds, today's test); after (rate) 0.0350 m, end
0.0100 m, 3.9e-5 m/s: the term costs integration nothing. Expected: `POSITION_M` stays 0.1, `EPOCH_S` 3e-7 (ET now
equal to 1.2e-7 s). Whole suite with the rate: 591 pass, 39 move; snapshot, determinism and acceleration tests do not.
- Kepler or closed form at ET elapsed, now at `(end.to_tt_duration() - start.to_tt_duration()).to_seconds()`:
  `apsis-core` `propagator.rs` unit 1, `tests/burn.rs` 2, `tests/transition.rs` 3 (Phi unscaled in the prototype);
  `apsis-sim` `tests/run.rs` 6, `tests/events.rs` 2; `apsis-cli` `tests/slice.rs` 1.
- Generated, the generator's Earth-centred integration gains the rate: `burn.rs`, `transition.rs` (one each, above),
  `access.rs` 2, `nbody.rs` 1, `radiation.rs` 2, `sight.rs` 2, `orekit_arc.rs` 5, `orekit_transition.rs` 1.
- `tests/edges.rs` 11: synthetic step edges, not about the Earth; moved to an SSB-centred frame instead.
Tasks, in order, each green on `main`:
1. `tt_rate`, tested: its 3-day integral is hifitime's TT elapsed to 1 ns. Owns `apsis-core/src/time.rs`, 25 lines.
2. Step-edge tests to an SSB-centred frame: owns `apsis-core/tests/edges.rs`, 5 lines.
3. The switch in one commit: owns `apsis-core/src/propagator.rs`, the 12 other test files above, their 8 generators
   (`orekit_arc.py`, `radiation_`, `nbody_`, `burn_`, `transition_`, `access_`, `access_mask_reference.py`, `sight.py`)
   and 15 data files: 90 Rust lines, 45 Python.

## Rejected
- ET everywhere: 0.55 to 0.66 m in LEO against TT products over 3 days, above the Orekit tolerance of 0.1 m.
- TT epochs in `Segment`: every epoch subtraction (samples, events, burn stops) mixes scales, hifitime's TT to ET is
  a Newton solve rounded to 1 ns against ADR 0011's bit-exact landing, and the epoch text bumps the snapshot.
- A TT rate for Moon-centred segments: TT is not lunar time (IAU 2024 lunar coordinate time); not decided here.

## Amendment: transition reference
T-0225, rate on, at 72000, 79200, 86400 s: Orekit's harvester is wrong, not Apsis. Runs differenced fourth order at
300 m and 0.3 m/s, DOP853 1e-14 (noise floor 1e-7). Apsis Phi vs Apsis runs: 3.2e-6, 3.4e-6, 3.7e-6, smooth (ADR 0036's
omitted jump term). Apsis runs vs Orekit runs (100 m): 4.3e-7, 4.9e-7, 5.4e-7. Apsis runs vs Orekit harvester: 3.2e-6,
1.8e-6, 6.1e-6. Old against new Orekit harvester Phi, mapped to equal instants: 2.2e-10, 4.9e-6, 9.8e-6. Why: Orekit's
default finite-difference density gradient spans a NRLMSISE-00 height step once after 72000 s; steps up to 30 s bring
it to Apsis's Phi (7.4e-8), steps ending at 75600 and 86400 s change it by 2e-10 or less. Rule:
1. In `crates/apsis-io/tests/data/orekit_arc.py`, `force_models`, build drag as `DragForce(atmosphere(weather),
   IsotropicDrag(DRAG_AREA_M2, CD), False)` (automatic differentiation), then regenerate `orekit_transition_drag.csv`.
2. Check: the five `orekit_arc_*.csv` come out byte-identical, and the transition rows' states unchanged.
3. `orekit_transition.rs` keeps 1e-6 at all 13 rows; expected largest difference 5.2e-9 (measured).
