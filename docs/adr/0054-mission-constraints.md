# 0054. Mission constraints

Status: accepted
Date: 2026-12-17

## Decision
A constraint is a margin g(t) in its quantity's unit, >= 0 while met, evaluated **in the run on each step's dense output
as taken** (the only one kept, ADR 0033), never cutting a step (ADR 0021): samples, events and the old checkpoint fields
keep their bits; with none, a step or sample loops over an empty slice. New `pieces` cuts each step, pair overlap or
substep (ADR 0050) at g's `roots` as `locate` does (60 s samples, adjacent f64, ns labels: ends 1e-6 s off CSPICE) and
gives a level's piece g's least by golden section about its least sample to under 1e-3 s: epoch 1e-3 s, value the
interpolant's + |g''| 1.25e-7 s^2 (1e-6 m of altitude). Pieces are delivered as events, by end (a resume drops those
ending by the last delivery), into one `Tally` per constraint in `RunCheckpoint`, so resumes and branches agree.
Violation: *level*, a run of negative pieces, worst its least g; *duration*, a negative run over L, from start + L to
its end, worst L - length there; *total*, a whole 86 400 s ET window from the plan start with contact (g >= 0) under L,
worst total - L at its end; `None`: open at the tally's first epoch (counted from there) or the end. Least margin: the
least worst. A campaign appends each least margin and first violation start (s after t0; 0 open, NaN none): its
`fraction` is P(violation), Wilson (ADR 0039). `Quantity::Margin(k)`, a level's least over (fork, epoch], is smooth
where the argmin is unique, kinked where minima tie, the band switches side or a moved segment edge holds it; noise 1e-6
m vs ~1 m per 1e-3 m/s. Durations, totals jump (a stretch appears, merges, drops under 60 s): refused there.
```rust
#[derive(Clone, Copy, Debug, PartialEq)] pub struct Piece { pub from: f64, pub to: f64, pub at: f64, pub value: f64 }
pub fn pieces(t0: f64, t1: f64, max_check: f64, least: bool, g: impl FnMut(f64) -> Res<f64>) -> Res<Vec<Piece>>;
// apsis_core::propagator, s; least false: at = from, value = g(from), whose sign is the piece's. apsis_sim::constraint:
pub enum Level { Altitude(f64), Element(Element, f64), Range(SpacecraftId), Subsystem(subsystem::Quantity) }
// |r| - radius m about the frame centre, osculating a m, e, i rad by to_keplerian(mu), |r - r_other| m, J, bit, K
pub enum Limit { Band(Level, f64, f64), LongestGap(Vec<Access>, f64), LongestEclipse(Eclipse, f64), // [min, max]
    LeastContactPerDay(Vec<Access>, f64) } // s, of max over `Access`es or `Eclipse`; MAX_CHECK = 60.0 s for all
pub struct Constraint { pub spacecraft: SpacecraftId, pub limit: Limit } // Violation.constraint is its place
pub struct Violation { pub constraint: usize, pub start: Option<Epoch>, pub end: Option<Epoch>, pub worst: f64,
    pub at: Epoch } pub struct Tally { /* private */ } // both Copy, serde; Tally Default, in RunCheckpoint.constraints
impl<'a> Run<'a> { pub fn constrain(&mut self, c: &'a [Constraint]) -> Result<(), RunError>; // least: margin, epoch
    pub fn violations(&self) -> &[Violation]; pub fn least(&self) -> Vec<Option<(f64, Epoch)>>; } // by the last call
impl<'a> Branch<'a> { pub fn constrain(&mut self, c: &'a [Constraint]); } // fork copies; Prediction gains both lists
pub enum Quantity { /* ADR 0052's */ Margin(usize) } // apsis_sim::optimise; Element, Level: Serialize
pub struct ConstraintTerm { pub name: String, pub spacecraft: SpacecraftId, pub kind: ConstraintKind } // apsis_io
pub enum ConstraintKind { Band(Level, f64, f64), LongestGap(Vec<Station>, f64), LongestEclipse(i32, Shadow, f64),
    LeastContactPerDay(Vec<Station>, f64) } // in Physics, digested; Scenario.constraints: Vec<Constraint>
pub fn write_constraints_csv(violations: impl Write, margins: impl Write, names: &[String], terms: &[ConstraintTerm],
    v: &[Violation], least: &[Option<(f64, Epoch)>]) -> Result<(), TrajectoryError>; // trajectory
```
```toml
constraints = [  # optional, SCHEMA 2; name unique, [A-Za-z0-9_-]+; refused at constraints[i].<kind>.<key>
  { altitude = { name = "floor", spacecraft = "leo", at_least_m = 300e3 } },  # needs ephemeris and pck: the radius
  { element = { name = "tilt", spacecraft = "leo", quantity = "inclination_deg", at_least = 51.5, at_most = 51.7 } },
  { range = { name = "keepout", spacecraft = "chaser", to = "target", at_least_m = 200.0 } },  # semi_major_axis_m,
  { energy = { name = "dod", spacecraft = "leo", at_least_wh = 45.0 } },  # eccentricity; data: _bit; temperature: _k
  { gap = { name = "silence", spacecraft = "leo", stations = ["turin"], at_most_s = 43200.0 } },  # eclipse: body,
  { contact = { name = "daily", spacecraft = "leo", stations = ["turin"], at_least_s = 1800.0 } } ]  # shadow, at_most_s
```
**Refused** (`InvalidPlan`; file by path): after a sample; unknown spacecraft; range to itself; min >= max, NaN, both
infinite; angles but i; L not finite > 0 (contact <= 86 400 s); undeclared parts; tallies not 0 or n; file: at_least_s
on a duration, at_most_s on contact; no mu; stations empty or repeated; contact on a run under a day. **Files** (version
1): `<stem>.violations.csv`: constraint, spacecraft, start_et_ns, end_et_ns, worst, worst_et_ns (empty: open; resume
keeps rows ending by the cut); `<stem>.margins.csv`: constraint, spacecraft, unit, least, least_et_ns, violations. Exit
3: `apsis_cli::Violated(pub usize)`. Campaign columns `.margin_<unit>`, `.violated_s`. Snapshot `VERSION` + 1. **Tests**
(lunar two-body: ET, ADR 0043): `altitude_band_matches_kepler` (a 2500 km, e 0.2: t_p +- M*/n by Kepler's equation; ends
1e-6 s, worst 1e-5 m, its epoch 1e-2 s, open ends; a floor under rp: least only), `inclination_opens_at_burn` (i0 +
atan(dv/v), 1e-12 rad), `range_matches_circles` (cosine law; 1e-6 s, 1e-5 m), `longest_eclipse_at_zero_beta` (6878 km;
root of ADR 0018's c = b - a; 1e-3 s), `eclipse_matches_gfoclt`, `gap_and_contact_match_gfposc` (committed tables, 1e-6
s an edge); bitwise `no_bit_changes`, `resume_at_every_sample`; ADR 0050 forms `energy_follows_battery` 1e-6 s,
`temperature_follows_cooling` 1e-3 s; `margin_lifts_perilune` (vis-viva, 1e-6 m/s); `campaign_counts_violations`.
**Tasks** (lines; tests first): core T1 `tests/pieces.rs` 110, T2 `propagator.rs` 60; sim T3 `tests/constraints.rs` 150,
T4 `tests/passes.rs` 120, T5 `constraint.rs`, `lib.rs` 150 (0052 T2), T6 `run.rs`, `branch.rs`, `snapshot.rs` 120, T7
`tests/budgets.rs` 70, T8 `subsystem.rs` 40 (0050 T5); io T9 `scenario.rs`, `tests/constraints.rs` 220; io, cli T10
`trajectory.rs`, `lib.rs`, `main.rs`, `tests/constraints.rs` 200; sim, io T11 `tests/violated.rs` 60, T12 `campaign.rs`
60, T13 `tests/margin.rs` 60, T14 `optimise.rs`, `scenario.rs` 80 (0052 T4); net T15 `session.rs`, `wire.rs`, proto 100.

## Why
BRIEF 16, rules 2 and 6. No prototype: pieces are a pure function of the retaken step, as roots are (ADR 0021).

## Rejected
- Folding detector events: no worst, no margin. Samples: `output`'s accuracy. Cutting steps: moves bits. ADR 0050
  rules: no worst. Folding per consumer: four resume paths. Geodetic altitude (21.4 km at a pole), RAAN, w, nu: no
  closed form; wraps are false roots. Rolling 24 h windows: any pass edge starts one. Brent: kinked margins.
