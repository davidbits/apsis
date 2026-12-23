# 0056. Singular value decomposition

Status: accepted
Date: 2026-12-24

## Decision
No SVD from nalgebra: both sites go through `symmetric_eigen`. **`optimise.rs` `step`** (Newton and restoration)
becomes `solve`, the SQP's own solver, on K = [0 J; J^T 0] with right side [r; 0]: K's eigenvalues are +-sigma(J) and
K^+ = [0 J+^T; J+ 0], so the last n entries are -J+ r, with the same cutoff (1e-12 of the greatest), refined once.
**`control.rs` `pinv`** becomes V diag(1 / l or 0) V^T of the Gram matrix itself, l dropped up to 1e-9 of the trace,
zero if not finite.
**Bits**: targeting's may move, by rounding; no pinned number and no test moves (below); rule 2's tests compare runs of
one build. This amends ADR 0052 ("nalgebra SVD" in phase 1; item 6's last sentence) and ADR 0053 (X^+ is no longer
`pseudo_inverse`). **Nothing free and a missed condition**: K is then m x m zeros, every eigenvalue is dropped, the step
is empty and the search ends `Stalled` after 12 runs (`Budget` if fewer are allowed) instead of panicking. No special
case: a plan with every variable held at its edge already ends that way.
**Rule for a decomposition taken from a library**: one function per crate calls it, with a unit test against exact
answers on a rank-deficient and a badly scaled matrix, asserting the *solution*, not that the factors recompose (both
residuals below were small beside wrong solutions). A check in the code only where a wrong answer would be reported as
right: today `Converged` alone (ADR 0052 item 11); Newton and the restoration re-run the plan and refuse a step that
does not help. `clippy.toml` bans nalgebra's `svd` and `pseudo_inverse`; reconsider at a release that contains PR 1638.

## Why
Prototype `/home/davidyoung/claude-scratch/apsis-T-0348/`: `proto/` (`proto pinned | random | valid | time <dump> |
worst <dumps> | <dumps>`), `repo/` (this tree; `ZSTEP`, `ZPINV` choose the remedy, `ZDUMP`, `ZGRAM` write the matrices),
`final/` (the decided code). Plans: the validator's `zval` on its A, A1, F, G4, H, J (14 300, one impulse) and B (240,
nonlinear).
1. **Cause.** nalgebra's last 2 x 2 step, `compute_2x2_uptrig_svd`, cancels: open issues 1612 and 1650. Not 1313 (`f32`
   bidiagonalisation, closed in 2023). Pinned 5 x 5 (condition 153): residual 0.10. Smallest: [1, 1e-9; 0, 2], 4.5e-10;
   far wrong in small integers: [-4, -4, 5; -4, 4, 6; 2, 6, -2] (rank 2), 0.19. 0.35.0 is the newest release. Of the
   open fixes PR 1638 gives 1e-15 on the 5 x 5, PR 1651 still 6.7e-4. A 0.35.1 would be usable (`anise` 0.10.6 wants
   `=0.35`, `differential-equations` `^0.35`; `hifitime` has no nalgebra; nalgebra wants `approx` `^0.5`), a 0.36 would
   not. A `Matrix3` takes another path (eigenvectors of X^T X, then QR): it squares a Gram matrix's condition, and
   neither PR touches it.
2. **Factors**, |U S V^T - A| / |A|, and the solution against a one-sided Jacobi SVD (matrices with a singular value
   at the cutoff left out of the solution columns, and of the Gram rows):

| Class | n | SVD > 1e-12, > 1e-9, worst | eigen, worst | solution: SVD, worst | eigen, worst |
|---|---|---|---|---|---|
| J, reference tests | 511 | 0, 0, 1.3e-14 | 3.5e-15 | 3.0e-14 | 5.6e-15 |
| J, plans | 60 249 | 7, 0, 2.6e-11 | 3.4e-15 | 0.13 (note) | 0.19 (note) |
| J, random, mixed units | 200 000 | 1348, 250, 1.5e-3 | 6.0e-15 | 5.6e3 | 3.2e-9 |
| J, random, zero rows and columns | 200 000 | 1463, 193, 9.1e-3 | 4.9e-15 | 1.2e3 | 2.2e-9 |
| J, random, two rows nearly parallel | 200 000 | 23 625, 12 181, 0.28 | 4.8e-15 | 1.0e2 | 2.2e-3 |
| Gram, `control_law.rs` | 71 | 0, 0, 4.5e-16 | 9.3e-17 | 4.2e-16 | 1.5e-16 |
| Gram, valid random, live wheels | 199 994 | 3, 0, 3.9e-12 | 4.0e-15 | 2.4e-7 | 3.2e-8 |
| Gram, valid random, live couples | 219 447 | 4330, 101, 1.8e-8 | 4.3e-15 | 0.97 | 1.5e-7 |

   Note: 10 restoration trials of one plan whose conditions contradict, the exact step near 0: both miss it by 1e-13
   m/s. The other plans' steps are within 1e-9 by SVD, 1e-12 by eigen (`proto worst`). Of the couples' pseudo-inverses
   275 are over 1e-3 wrong by SVD, none by eigen, though |X X+ X - X| / |X| stays under 5e-8. The controller is the
   worse site: moments of 1e-4 beside 1 N m are enough. None of 660 760 K hung.
3. **Remedies.** `step`, us, on B's and on the one-impulse matrices; same bits as today on the 56 solves of
   `tests/optimise.rs`, on targeting's 14 540 plans; the SQP's `Converged`, one-impulse and B:

| `step` by | us | tests | plans | `Converged` |
|---|---|---|---|---|
| SVD (today) | 0.65, 0.43 | 56 | 14 540 | 14 238, 173 |
| **`solve` of K** | 1.24, 0.78 | 26 | 6452 | 14 241, 171 |
| SVD, else `solve` if the residual is over 1e-12 | 0.68, 0.50 | 56 | 14 538 | 14 238, 173 |
| `symmetric_eigen` of J J^T | 0.30, 0.24 | 24 | 6157 | 14 242, 173 |
| nalgebra 0.35.0 + PR 1638 | not timed | not run | 13 424 | 14 238, 173 |

   With `solve`, targeting converges on all 14 540 plans as today; x moves by at most 2.7e-8 (B: 1.4e-6) of max(1, |x|),
   the run count on 25. SQP runs: -0.1 %, B +1.9 %; `Converged` stays within 7.7e-6 m/s of the exact optimum
   (A, A1, F: 2300 plans). The 34 tests of `tests/optimise.rs`, `optimise.rs`'s 27 and `control_law.rs`'s 14 pass
   unedited but for `step`'s borrowed argument. No benchmark covers either site; a step stands beside runs of a branch
   (`branch_24h`: 324 ms), and `pinv` falls from 0.62 to 0.41 us.

**Tasks**, T1 and T2 in any order, then T3:
- T1 `crates/apsis-sim/src/optimise.rs`: `step`, the two doc comments that name the SVD. 3 cases: J the rank-2 matrix of
  item 1, r = (57, 30, -42), step (4, 4, -5) to 1e-14 (the SVD: 3.77, 3.86, -4.69); no variable and a missed
  `Equal`: `Stalled`, 12 runs; the same with `max_evaluations` 1: `Budget`.
- T2 `crates/apsis-core/src/control.rs`, `crates/apsis-core/tests/control_law.rs` (its comment on the SVD): `pinv`.
  2 unit cases: a = (1, 2, 2) / 3, b = (2, 1, -2) / 3, X = a a^T + 1e-8 b b^T gives a a^T + 1e8 b b^T to 1e-6 (the
  SVD errs by all of it); a NaN entry gives zero.
- T3 `clippy.toml`: `disallowed-methods`, `nalgebra::Matrix::svd` and `nalgebra::Matrix::pseudo_inverse`, reason
  "ADR 0056". No test: tried in the prototype, it flags today's `control.rs` and passes the decided code.

## Rejected
- SVD behind a residual check: keeps the bits, but factors good to 1e-12 still gave random steps up to 16 % wrong (eigen
  0.2 %), its second path ran on 7 of 60 249 plan matrices, and the empty matrix would need its own case.
- J J^T: squares the condition; 81 047 of 572 874 random steps over 1e-3 wrong, up to 3e-7 on B.
- QR of J^T: no answer for a zero row, which a met inequality leaves: 33 916 of 60 245 plan matrices refused.
  LU was not run: J is not square, so it needs J J^T.
- PR 1638 as a git patch: unreleased and unreviewed, moves the bits too, and leaves `Matrix3` and the panic.
