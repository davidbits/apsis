# 0052. Maneuver and mission-plan optimisation

Status: accepted
Date: 2026-12-17
Amended by ADR 0056 (2026-12-24): phase 1's step and the restoration use the eigen solver of item 6, not nalgebra's SVD.

## Decision
New `apsis_sim::optimise`, no crate. Closed list: **targeting** (`delta_v: false`, `Equal` only, conditions <=
variables) and **least delta-v** (`Equal`, `AtLeast`, `AtMost`); discrete plans are candidates run by `predict` and
sorted: no type. **Evaluation**: a branch from the fork, x applied as ADR 0039's `stage`, events after `epoch`
cancelled, `set_end(epoch)`, conditions from `finish` (after the events at `epoch`), always the scenario's forces.
**Derivatives**: forward differences, x and x + h e_j as n + 1 branches of one `predict`; h = 1e-3 m/s, 0.1 s, 1e-4.
Amended 2026-12-18: x - h e_j where x + h would pass `max`; an angle's difference is wrapped as its residual is. Not
Phi (ADR 0036): dv columns only; epochs need Phi at events and f(x-) - f(x+), burns switching terms, parameter
sensitivities and later mass, elements and range partials. **Targeting, phase 1**: damped minimum-norm Newton, rows over
tolerance, step -J+ r (nalgebra SVD) halved to 1/1024 until the residual norm drops, violated inequalities held at their
bound. **Least delta-v**: feasible reduced-gradient SQP from there: KKT [B J^T; J 0], J the equalities, inequalities at
bound and box edges the step crosses (added singly, rebuilt each iteration), B damped BFGS (Powell 0.2, Shanno-Phua
after step 1); the largest step in the box up to 1, halved to 1e-6, restored by <= 10 chord-Newton steps on free
columns, taken if within tolerance, in the box and lower. **Stop**: `Converged` (all within tolerance; SQP also max|d|
<= 1e-6), `Stalled` (none taken), `Budget`, `Cancelled` (`predict`'s flag; last x kept). A failing trial (`RunError`,
`BranchError`, non-finite) is rejected; at x0 or in a Jacobian it is the error. **Guess**: the plan as written.
**Bits**: slot order, serial algebra. Delta-v: |dv|; burns g0 isp ln(m0/m1) (ADR 0016).
```rust
pub enum Control { DeltaV(usize, usize), Epoch(usize), Start(usize), Duration(usize), Pointing(usize, usize) }
// event index in the nominal events() (ADR 0039). m/s, axis 0..3 in its axes; shift s, to the ns; shift s; s; tangent
// a (0) or b (1): F -> |F| unit(F^ + a u1 + b u2), ADR 0039's u1, u2. Clone, Debug, PartialEq; thiserror #[from].
pub struct Variable { pub control: Control, pub min: f64, pub max: f64 } // its unit; x0 inside
pub enum Element { SemiMajorAxis, Eccentricity, Inclination, Raan, ArgPeriapsis, TrueAnomaly } // m, -, rad
pub enum Quantity { State(usize), Relative(SpacecraftId, usize), Element(Element), Range(SpacecraftId) } // [r; v] m,
// m/s, plan frame; minus the other's; to_keplerian(mu), angles in (-pi, pi]; m. Power, access, thermal: new variants
pub enum Bound { Equal(f64), AtLeast(f64), AtMost(f64) }  pub enum Status { Converged, Stalled, Budget, Cancelled }
pub struct Condition { pub spacecraft: SpacecraftId, pub quantity: Quantity, pub bound: Bound, pub tolerance: f64 }
pub struct Problem { pub epoch: Epoch, pub variables: Vec<Variable>, pub conditions: Vec<Condition>,
    pub delta_v: bool, pub max_evaluations: u64 }
pub enum OptimiseError { Branch(BranchError), Run(RunError), NotFinite(usize) } // the condition, no mu included
pub struct Solution { pub status: Status, pub x: Vec<f64>, pub values: Vec<f64>, pub violated: Vec<usize>,
    pub delta_v: f64, pub evaluations: u64, pub events: Vec<Event> } // values per condition; the solved schedule
pub fn optimise(p: &Problem, mu: Option<f64>, s: &Schedule, fork: &Branch<'_>, threads: NonZeroUsize,
    cancel: &AtomicBool) -> Result<Solution, OptimiseError>; // apsis_io::scenario: Scenario.optimise: Option<Problem>
pub fn rewrite(text: &str, format: Format, solution: &Solution) -> Result<String, ScenarioError>; // toml::Table
```
```toml
[optimise]                          # optional, SCHEMA 2; `apsis optimise` refuses a file without it
epoch_utc = "2025-06-01T12:34:20Z"  # conditions read here, in (start, end]; refused: a controlled event after it
objective = "delta_v"               # or "none" (targeting); max_evaluations = 500 by default, refused 0
variables = [{ spacecraft = "chaser", maneuver = 0, control = "delta_v", axis = 0, min = -1e3, max = 1e3 },
  { spacecraft = "chaser", maneuver = 0, control = "epoch", min = -50.0, max = 1500.0 }] # burn = i: start,
conditions = [{ spacecraft = "chaser", relative_to = "target", quantity = "x_m", equal = 0.0, tolerance = 1e-3 },
  { spacecraft = "chaser", quantity = "inclination_deg", at_least = 51.0, tolerance = 1e-4 }] # y_m..vz_m_s, range_m
# duration, pointing_a, pointing_b; range_m takes to = "<name>". Refused: unknown name or event; a control its event
# lacks; axis not 0..2; min >= max, x0 outside; a repeat; more `equal` than variables; not one bound; tolerance not
# finite > 0; `to` itself; elements without mu; an eccentricity bound < 1e-4 or an angle e or i leaves undefined.
# apsis optimise <scenario> --out <solved.toml|.json> [--threads <t>]: forks at sample 0 without covariance, writes
# rewrite() (no comments, no [optimise]), reloaded to its bits; prints status, violations; exit 1 unless Converged
```
**Tests** (`apsis-sim/tests/optimise.rs`, two-body unless named; `tests/data/optimise_reference.py`, 40-digit `mpmath`):
Hohmann 6678.137 to 42164.17 km, bi-elliptic 7000 to 105000 via 210000 km (Vallado 4e Alg. 36, 37), 1e-6 m/s; OpenMDAO's
plane change (mu 398600.4418 km^3/s^2, 6778 to 42164 km, 28.5 deg): split 0 its 4221.581425832 m/s, optimum the script's
4196.3437702 m/s at 2.2310898 deg (OpenMDAO: 4196.344172), 1e-6 m/s, 1e-4 deg; rendezvous from 0 vs `lambert::solve`,
1e-6 m/s; forward vs central Jacobian, 1e-5; `leo-gravity` rendezvous converges, `apsis run` of its file meets them; 1,
8 threads, a repeat: same bits; a trial leaving the run rejected; cancel; `Budget` at 10; refusals. No primer vector.
**Tasks** (owned, lines, after): T1 `apsis-sim/tests/optimise.rs`, `tests/data/optimise_*`, 200; T2 `src/optimise.rs`
(types, evaluation, Jacobian, Newton), `src/lib.rs`, `src/campaign.rs` (`stage`, u1, u2), 180, T1; T3 SQP, 150, T2; T4
`apsis-io` `src/scenario.rs`, `tests/scenario.rs`, 200, T2; T5 `apsis-cli` `src/lib.rs`, `tests/optimise.rs`, 150, T3-4.

## Amendment 2026-12-23: the active set, edges and the stop of the SQP
From the validation of T-0343 (1300 convex one-impulse plans against the exact optimum by enumeration of active
sets, 240 two-impulse and burn plans against a search with these rules): 12 and 13 plans ended above the optimum
by up to 88 m/s, two of them `Converged`. Targeting (phase 1) is not changed by any item below and keeps its bits.
1. **Held rows.** A held row is an inequality at its bound or a box edge. One the step would cross from inside
   is held with the remaining distance as its right-hand side; of several, the one passed furthest is added
   first. (The worker's reading of "added singly", confirmed: in index order a vertex that is not a minimum
   could be reported.)
2. **Release.** After each solve of the KKT system, the held inequality or box row whose multiplier has the wrong
   sign (the step would gain by leaving the bound inward), the most wrong first, is dropped and the system
   solved again; equalities are never dropped. A dropped row returns in the same iteration only by item 1, and
   is then not dropped again in that iteration (no cycle). `Converged` needs every held row's multiplier
   rightly signed.
3. **Edges.** In the SQP a variable within 1e-9 (max - min) of an edge is on that edge, and an inequality
   within its tolerance of its bound is at its bound. (An SVD step leaves a held variable 1e-15 inside; the
   exact comparison then cut the next step to 1e-14 and the search stalled 3 to 88 m/s high.) x is not moved to
   the edge: only the test changes.
4. **Stop.** `Converged`: all within tolerance, item 2, and either max|d| <= 1e-6 or the predicted gain
   -g . d no larger than 4 ulp of the delta-v (the plane change ends at max|d| 5.7e-6, a further step gaining
   1e-14 m/s against a spacing of 9e-13). `Stalled` otherwise when no step is taken.
5. **No variables.** With `delta_v` and no variable the SQP is skipped: the targeting result is returned.
Second validation (commit a662e54; 5540 plans): items 1 to 5 cure the first defects; five plans still ended
`Converged` up to 112 m/s above the optimum, from two further causes. Items 6 to 9 answer them.
6. **The KKT solve.** Through `symmetric_eigen` of the (symmetric) KKT matrix: minimum norm, eigenvalues below
   the relative cutoff (1e-12) dropped, refined once (unrefined, 32 steps of the nonlinear set climbed by
   rounding and 31 fewer plans converged). Not nalgebra's SVD: in 0.35.0 its factors missed the matrix by over 1e-9
   relative in 2958 of 93 979 KKT solves, by up to 19 % (a 5 x 5, well conditioned: d[0] -813.54 for +145.03),
   and the step then pointed uphill. Phase 1's and the restoration's SVDs were never wrong in those runs and
   are not changed here (targeting keeps its bits); they are a follow-up to measure on `main`.
7. **A negative gain is not spent.** `Converged` needs -g . d >= -4 ulp, and then either max|d| <= 1e-6 or
   -g . d <= 4 ulp. A step whose predicted gain is below -4 ulp (inconsistent held rows give a compromise that climbs) never gives `Converged`.
8. **Edges of an infinite side.** Item 3's tolerance is 1e-9 (max - min) in a finite box, else
   1e-9 max(1, |edge|) on the finite side. Also: a row passed by under 1e-12 of the KKT solution's norm is
   not passed; a zero Jacobian row is scaled by 1.
9. **Release order** stays "most wrong first": observable (50 of 574 000 random cases; right in 40 of them,
   least wrong first in 12), a heuristic and not a guarantee.
10. **B is kept from singular.** The KKT matrix takes B + 1e-6 max(diag B) I. (|dv| has no curvature along
   itself, so B's eigenvalue there falls to 1e-15; item 6's cutoff then dropped the direction holding the whole
   gradient and the step looked spent: 4 of 16 000 plans `Converged` up to 25.5 m/s high.) The floor is added where the
   KKT matrix is built; the BFGS update keeps the unfloored B. It mixes units: a pointing curvature of 1e4 per
   rad^2 sets a floor thousands of times a burn start's own, and one plan of 240 with both free went from 624
   evaluations to `Budget`.
11. **The solve must hold.** `Converged` also needs |K s - rhs| <= 1e-6 |rhs| for the KKT system as solved.
   Items 8's tolerance applies to finite edges only (an infinite side has no edge to be on).
With items 6 to 11 in the validator's scratch copy: of 21 300 convex plans none `Converged` more than 1e-5 m/s
above the exact optimum, 14 ended `Stalled` or `Budget` above that; on the 240 nonlinear plans `Budget` endings
rose from 1 to 3; the inconsistent-rows case reaches its optimum.
Third validation (commit 1c9e2fa, VALID): of 26 300 convex plans none `Converged` more than 1e-5 m/s above the
exact optimum (worst 7.7e-6, the edge tolerance); 17 `Stalled` and 3 `Budget` above it; 173 of 240 nonlinear
plans `Converged`, each passing an independent first-order check; evaluations +2.5 % on the nonlinear set;
targeting bit-identical to before on 21 540 plans.
Known and kept: more rows held than the variables can satisfy gives an infeasible d and `Stalled` a little above
the optimum (about 6 of 4000 plans, up to 0.63 m/s). An impulse that should vanish can be left at about
1e-3 m/s, the plan `Converged` up to 3e-4 m/s high for each (the gradient's 1e-3 step rounds off the kink of
|dv|). A condition's tolerance is worth delta-v: 1e-9 on an inclination was 2e-4 m/s. A wall the run refuses (a trial that fails) gives the search
no gradient: it ends `Stalled` at the wall (0.24 m/s high in the tests' case); put such a wall in the variable's
box, where the search converges on it. The edge tolerance can end a plan 1e-5 m/s high. |dv| has a kink at 0, and a plan with an impulse under 0.05 m/s may end `Stalled` (54 of the 240
plans; their distance from the optimum is not measured). A local optimum only, as before.

## Why
BRIEF 3, 12, 16; rule 2. Prototype `<scratch>/apsis-T-0268/proto/`, release, 8 threads, tolerances 1 mm, 1e-6 m/s.
**Plane change**, two-body, 6678.137 km at 28.5 deg to equatorial 42164.17 km, 6 RTN controls, 5 equalities, analytic
4231.307146776 m/s: own 103 evaluations (Newton 39), -1.7e-9 m/s, 9 ms; `slsqp` 157, -1.4e-6 (tolerance edge), 8 ms;
`cobyla` 156, +7.1e-10, 26 ms. From x = 0: own a feasible local optimum, 5491 m/s; both crates infeasible (3.5e10 tol).
**LEO**, `leo-gravity` (20 x 20, Sun, Moon, DOP853 1e-12), dv at 60 and 2060 s to a target 20 km up, 10 deg ahead
(Lambert misses by 20.5 km): own Newton 3 iterations, 31 evaluations, 33-60 ms; from 0: 4, 39, same 990.320441 m/s;
`slsqp` 214, 0.45 s, `RoundoffLimited`, from 0 570 `MaxEvalReached`; `cobyla` 157, 0.81 s, from 0 3149, 14.6 s,
infeasible. First epoch free: own 70, 956.322864913 m/s, epoch at its bound, 0.10 s (1 thread 0.29 s, same bits);
`slsqp` 520 on the edge; `cobyla` 234, 1.0 s, +7e-8. Forward step on a dv column vs central 1e-2: 1e-1 1.6e-5, 1e-2
1.5e-6, **1e-3 1.3e-7**, 1e-4 4.3e-6, 1e-6 1.7e-4 (integrator noise). Own code ~300 lines (Newton 30, SQP 95).

## Rejected
- `slsqp` 1.0.2, `cobyla` 1.0.4 (MIT by `license-file`: `deny.toml` needs a clarify): c2rust NLopt, 4088 and 3046
  `unsafe` lines, inequalities only (an equality is two), no Newton phase: the failures above; `cobyla` is serial.
- `argmin` 0.11.0 (MIT OR Apache-2.0, not prototyped): no constrained solver; its Gauss-Newton is singular at m < n.
- Phi: see Decision; n parallel branches cost one evaluation of wall time. Lambert guess: `Collinear` at 180 deg.
