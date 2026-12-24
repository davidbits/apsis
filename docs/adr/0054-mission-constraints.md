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

## Amendment: the tally
2026-12-19. A *call*: one `pieces(t0, t1, 60.0, least, g)` on a step or pair overlap; E(t) = its segment epoch +
`Duration::from_seconds(t)` (ns at or below); *met*: not negative; *first epoch*: E(from) of a tally's first piece.
1. **Core** (`constraint`, no run): `pub enum Fold { Level, Longest(f64), Daily(f64, Epoch) }` (Copy; L s; the plan
   start); `impl Tally { pub fn fold(&mut self, f: Fold, c: usize, epoch: Epoch, negative: bool, p: &[Piece]) ->
   Vec<Violation>; pub fn close(&mut self, f: Fold, c: usize, end: Epoch) -> Option<Violation>; pub fn least(&self) ->
   Option<(f64, Epoch)>; }`: `p` one call, `epoch` its segment's, `negative` its first piece's sign, `c` the place,
   `end` the plan's. The open run, window and first epoch show only through these.
2. **Margins** on the spacecraft's segment and step, ends as accepted (as `locate`). `Band(q, min, max)`: g = min(q -
   min, max - q), q's unit, least true; `Altitude(R)` |r| - R m, r in the segment frame, R its centre's equatorial
   radius; `Element(e, mu)` a m, e, i rad by `to_keplerian(state, mu)` (io gives R, mu); `Range(b)` |r - r_b| m on each
   overlap, read as ADR 0033's `search`; `Subsystem` J, bit, K on ADR 0050's substeps (T8). Least false, sign only: the
   max of `Access::value`s (rad, s off a window) or `Eclipse::value` rad. A piece: E(from), E(to), its sign.
3. **Sign** (all of 3 chosen), never from `value`: a call's first piece is `negative` = g(t0) < 0 (NaN met; least false:
   `p[0].value`, else the run reads g(t0) once more), each cut flips it (`roots`' limit: g 0 or NaN at a part end can
   hide a cut); from == to (t0 == t1, a root on t1) is skipped. **Level**: negative pieces in a row are one run; start
   E(from) of the first, None at the first epoch; end E(from) of the next met piece, None at `close`; worst, at: least
   `value` and its E(`at`); emitted then if worst < 0. `least`: least `value` of all pieces. Ties keep the first.
4. **`Longest(L)`**: runs, start and end as 3 (open: `close`'s `end`); l = (end - start).to_seconds(); l > L violates:
   start = run start + `Duration::from_seconds(L)` (None at the first epoch), end (None at `close`), worst L minus l, at
   the run's end. `least` (chosen): least L minus l of runs ended (at `close`, the open one too), at its end; else None.
5. **`Daily(L, s)`**: W_k = [s + k 86 400 s, s + (k + 1) 86 400 s) ET; met pieces add their overlap with each W_k as
   `Duration` (split at edges); W_k is judged once a piece has E(to) >= its end, if the first epoch <= its start
   (chosen: no partial window; `close` gives None): total < L violates, start, end W_k's, worst total minus L s, at its
   end. `least`: least total minus L judged, at its end.
6. **None**: `start` for a run open at the first epoch, `end` at `close`, never for totals; `Run::least` is each `least`
   after the last call: None as 4, 5 say, before any piece (sample 0 folds none) or if all are NaN.
7. **Delivery.** After a step its track calls `pieces` per constraint on it but `Range`; with a pair or `Range`,
   `interleave` runs and searches each `Range` where `search` would. Calls (epoch, `negative`, pieces) wait per
   constraint, in time order; `next_sample` folds by place each with E(last `to`) <= its point, whole (chosen), and the
   call returning None then `close`s each; `violations()`: that call's, by place, then emission (chosen). Resume drops
   calls ending by the last delivery (as events), retaking the one across it whole, so `Tally` holds: a piece folded,
   the open run (start, worst, at), `least`, the window (start, contact, whole); `RunCheckpoint.constraints`: n tallies
   or none (`Default`s). `Run::fork` copies slice and tallies; `Branch::constrain` sets the slice and empties them (from
   the fork; chosen); `Branch::start`: `resume`, then `constrain`. Snapshot `VERSION` + 1.
8. **Refused** by `Run::constrain`: after a `next_sample` call; `spacecraft` or b >= n; `Range` to itself or across
   frames (chosen); not min < max, or both infinite; `Element` but a, e, i; mu or R <= 0 or not finite (chosen); L <= 0
   or not finite; `Daily` with L > 86 400 s or a plan under it; no `Access`; `Subsystem` without its part (today all:
   `Run` refuses subsystems); tallies neither none nor n. `Branch::constrain` refuses nothing: `start` does.
9. **Tasks** (Rust lines, tests first). T3 `apsis-sim/tests/tally.rs` 160 on T5's stub: core: hand-made `Piece`s, each
   rule of 3 to 6 once, exact (`==`). T5 `constraint.rs`, `lib.rs`, `optimise.rs` (`Element`: `Serialize`) 170. T4 after
   T5, on T6's stub: run, the Decision's references and bounds; `tests/constraints.rs` 210: its first four tests,
   `no_bit_changes` (samples, events, checkpoints but `constraints`), `resume_at_every_sample` (and a fork at each),
   refusals; `tests/passes.rs` 120: `eclipse_matches_gfoclt`, `gap_and_contact_match_gfposc` on `apsis-core`'s tables.
   T6 `run.rs`, `branch.rs`, `snapshot.rs`, `constraint.rs` (margins) 200, after T4.

**Notes after T-0330 (2026-12-22, chosen).** For every level of a `Band`, a margin of exactly 0 is met: a level
resting on its bound starts or ends nothing, and a least margin of exactly 0 is reported as 0.0. `Call::new` adds
`f64::MIN_POSITIVE` to g before `pieces` and takes it off each piece's value; it rounds away for |g| above 4e-292
and `pieces` is unchanged. A root search that lands on g == 0 at an ordinary crossing therefore dates the start
at the first negative g: later by at most 7.4 us where the violation is deeper than 1e-6 of its unit, 108 us
where it is about 1e-10 deep. The 60 s sampling limit stands: two sign changes inside one 60 s part merge.

**Notes after T-0340 (2026-12-23, chosen).** A tally that starts empty at a fork counts from the fork. This
replaces, for such a tally only, item 7's "retaking the one across it whole": the retaken step's pieces are cut at
the fork epoch (the tally's first epoch, kept in its existing field: no new checkpoint field, `VERSION` unchanged),
the least is searched again over the kept part, and a violation in force at the fork is open (`start` `None`). It
holds for `Branch::constrain` and for `Run::constrain` on any fork or resume, for every kind of constraint. A
carried tally's first epoch is the plan's start: nothing is cut, and resumes and branches still agree with the
unbroken run bit for bit (27 111 resumes and as many forks, no difference). `Campaign::apply` empties the tallies,
so a draw counts from its fork; `Run::least` gives one entry per constraint given by the last `constrain`; a fork at
the plan's end reports no violation and no least. Before, 10 019 of 27 111 forks reported something from before the
fork. A campaign's start column on a resumed run that keeps its tallies covers only violations reported after the
resume, while its margin covers the whole run. Against a run restarted from the fork state, least margins agree to
the two trajectories' own difference (2.7e-4 m where they differ by 6.2e-4 m); subsystem edges differ by up to 7 ms
and 2.7 J there, from the restarted integration, not the cut.

## Amendment: the margin as a quantity
2026-12-24, for T13 and T14. *Measured*: `/home/davidyoung/claude-scratch/apsis-T-0351/repo`, `tests/margin_proto.rs`.
1. **Source.** `Quantity::Margin(usize)`: place k in the fork's constraints (`Branch::constrain`, else the forked
   run's). `optimise` keeps its signature. It copies each `Margin` condition's `Limit::Band`, in order, into a list of
   its own and gives every evaluation branch `constrain(&list)` (empty without a `Margin`): tallies count from the fork,
   no other constraint runs (a contact limit refuses a plan cut under a day). `finish` folds no tally: an evaluation
   calls `next_sample` to `None`, then reads `world()` and `least()`; outputs of 60 and 7000 s: same bits.
2. **Value.** The least g over (fork, `Problem::epoch`] in m, 1, rad, J, bit or K, negative if violated; bound and
   tolerance in that unit. The coast before the first maneuver counts, an impulse at the epoch does not. `least()` is
   None only if every g is NaN (the span is never empty): `NotFinite(i)` at x0 or in a Jacobian, else a rejected trial.
   `AtLeast(0)` holds the constraint, `AtLeast(b)` keeps a reserve, `Equal(0)` grazes it, `AtMost` is allowed. A
   solution may miss by the tolerance (-3.9e-8 m measured), and `apsis run` then exits 3: ask b >= 2 tolerances.
3. **Refused** by `optimise` before any run, after the controls: new `OptimiseError::NoMargin(usize)`, "condition {0}:
   no band of its spacecraft there": k out of range, a limit not a `Band`, `Condition::spacecraft` not the constraint's.
   One `Run::constrain` refuses (a subsystem level without the part): `OptimiseError::Run(RunError::InvalidPlan)` at x0.
4. **Derivatives.** ADR 0052's steps stay: 1e-3 m/s moves a perilune 6 m, against 1e-6 m of noise (2e-7) and h/2 of
   curvature (2e-6). At a tie (two passes, a band's sides, a segment edge) the row is one minimum's, or a mix by column:
   the search may end `Stalled` or `Budget`, as at |dv| = 0. A band's sides as two constraints, a condition each, are
   smooth; two passes under one floor have no cure. A least no variable moves (before the maneuver) is a zero row:
   `Stalled`. `apsis optimise --help` states these three and item 2's reserve.
5. **File.** `{ spacecraft = "leo", quantity = "margin", constraint = "floor", at_least = 1.0, tolerance = 1e-3 }`, in
   `margins.csv`'s unit (rad, J; not deg, Wh). Refused at `optimise.conditions[i].constraint`: missing, unknown, no
   band, beside another quantity; at `.spacecraft`: not the constraint's. `rewrite` keeps `constraints`. `fork_at_start`
   (T-0347) takes over `monte_carlo`'s `fork.constrain(&s.constraints)`.
6. **`margin_lifts_perilune`.** `tests/constraints.rs`'s lunar orbit (a 2500 km, e 0.2, from M = pi/2, T 11 216.77 s,
   ET), a zero RTN impulse at apolune, T/4; epoch T; `Altitude(R)` in [300 km, inf). Speed at ra v(rp) = sqrt(2 mu rp /
   (ra (ra + rp))): dv = v(R + 300 km + b) - v(a (1 - e)) = 6.349342470805 m/s at b = 0, 6.517339646674 at 1 km. d rp/dv
   is 5951 s: a tolerance of 1e-3 m is 1.7e-7 m/s, under 1e-6. Measured: `Converged` within 1.6e-11 m/s (T axis `Equal`,
   T and RTN `AtLeast`, from 0 and 20 m/s), 1 and 8 threads the same bits. Not run:
   - Tie: impulse at T/8, R and T free, |r| in [2020, 2980] km, `AtLeast(0)`, 1e-4 m, epoch T. Least with rp, ra at
     both: h = sqrt(2 mu rp ra / (rp + ra)), v_t = h / r, v_r by energy: 16.428902847516 m/s, both multipliers > 0.
     Never `Converged` over 1e-6 m/s above it; as two constraints `Converged` within 1e-6.
   - `NoMargin(1)`: k = len, a gap, another's band. `InvalidPlan`: energy, no battery. `NotFinite(0)`: inclination,
     falling from rest on the x axis. [gap of no station, floor] at k = 1: the bits of [floor] at 0. `least()` of a
     hand-made branch: altitude, inclination, range, a fork past a lower perilune. `Stalled`: a floor broken before the
     maneuver; an inclination band broken, the impulse at the epoch.
8. **A tie is not a minimum** (2026-12-24, from the validation of T-0353: of 2048 plans with a floor and a
   ceiling in one band, both binding, 21 ended `Converged` 2.1e-4 to 9.0e-4 m/s above the unique minimum; one
   column of the margin's row came from the floor, another from the ceiling, and the mixed row made the step look
   spent). With a `Margin` condition, before `Converged` the Jacobian is taken once more with the opposite step
   (x - h e_j for x + h e_j, and the reverse); if a margin row differs from its first by more than 1e-2 of its
   norm the search ends `Stalled`. Those runs count as evaluations; if the budget cannot hold them: `Budget`.
   Only a least-delta-v search is checked (`delta_v: true`): targeting's `Converged` claims no minimum. No run
   of the check leaves the box: a column whose opposite step would pass `min` or `max` is not retaken, its
   one-sided difference being the derivative the search can use there; it is left out of the difference
   only: both tests take the norm of the whole row, edge columns included (third validation, below). n runs at most. A retaken run that
   fails ends `Stalled`: an error would discard a plan that meets its conditions, ignoring it would claim a
   minimum nobody checked.
   **Only rows that hold the minimum are judged** (second validation): a margin row i is compared only if
   |l_i| |row_i| > 1e-9, l the KKT multipliers at the last step, and it ends `Stalled` if |difference over the
   retaken columns| > 1e-2 |row_i|, |row_i| the whole row's norm in both. A slack band's row is near zero, or the coast
   before the burn ties with the orbit after it, and says nothing about the minimum: judged, it turned 448 of
   596 true optima under a slack floor or inclination band into `Stalled`. With the rule all 448 return, the
   622 good plans stay, the 21 false ones and the 20 close encounters stay `Stalled`.
   **The whole row's norm** (third validation; the reviewer had asked for it and the lead had first decided
   against): with the norm over the retaken columns only, a row whose one large column is on a box edge was
   not judged (60 built plans `Converged` 3.3 to 275 m/s above the minimum in the box, the first at 957.930
   against 900.160 m/s), and a true optimum on the box max held by the floor ended `Stalled` (60 of 60, and
   still with the max up to 5e-4 m/s above the optimum). With the whole row in both tests the first 60 are
   `Stalled`, the second 60 `Converged`, and every other set keeps its status.
   Known and kept: with every variable on a box edge no column is retaken and a tie passes unchecked (60
   plans built to start on such a corner all `Converged`, the first at 415.2 against 37.7 m/s; none of the
   random edge plans met it). Of 66 close encounters left `Converged`, ten are 1e-6 to 4.3e-5 m/s above a
   local polish and three at another local minimum. In
   the validator's copy all 21 became `Stalled` and none of the other 622 `Converged` plans changed.
   It is a check on the derivative, not only on ties: the false plans' rows differed by 1.2 or more, the good ones
   by at most 7.5e-3; of 86 converged close encounters (5 km to 200 m of range) 20 differed by up to 0.11 and
   become `Stalled`, 14 of them within 6e-6 m/s of a local minimum. 1e-2 errs towards `Stalled`.
9. **Cost.** Without a `Margin` an evaluation ends by `finish` as before (same bits, same cost). With one it pulls
   every sample to the epoch: on a one-day span 1.01 times the instructions at a 3600 s output interval, 1.4 at
   60 s, 3.4 at 10 s, 25 at 1 s. A scenario optimised over a margin should not sample finely; the help says so.
7. **Tasks** (lines), tests first: T13 `apsis-sim/tests/margin.rs` 240, on T14's stub: 4 reference rows, 2 tie, 6
   refusal and place, 4 value, 2 `Stalled`, 2 thread. T14 `apsis-sim/src/optimise.rs` 80: items 1 to 3. T14b
   `apsis-io/src/scenario.rs`, `tests/scenario.rs`, `tests/data/optimise_refused.txt` 160: 5 refusals, 2 loads, 1
   `rewrite`. T14c, after T-0347, `apsis-cli/src/lib.rs`, `tests/optimise.rs` 90: solve, then `apsis run`; help.
