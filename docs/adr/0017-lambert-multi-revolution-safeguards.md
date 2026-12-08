# 0017. Lambert: safeguards at one or more revolutions

Status: accepted (amends 0014)
Date: 2026-12-08

## Decision
ADR 0014 stands except where its iteration was found unsafe. Four rules replace its text:
1. **Branch.** At M >= 1 the time of flight T(x) has one minimum, at x_min. `LongPeriod` returns the root with
   x >= x_min and `ShortPeriod` the root with x <= x_min, always. The iteration keeps a bracket on its side of
   x_min, narrowed at every step by the sign of T(x) - tof, and bisects the bracket when a Householder step
   would leave it, so one branch can never return the other's transfer.
2. **Minimum time.** x_min and T_min come from an iteration that cannot diverge: it keeps a bracket on the sign
   of dT/dx and falls back to bisection when a step leaves it. It converges for every lambda in (-1, 1).
   `tof` below T_min by more than 2 eps relative is always `BelowMinimumTime`; `tof` at or above the reported
   `minimum` never is (the margin covers the two roundings between seconds and the time scale).
3. **x = 1.** The move off x = 1, made when the derivatives are 0/0 there, does not count as a converged step.
4. **`NoConvergence`** remains possible only for near-coincident points at M = 0 (ADR 0014) and is otherwise a
   defect. The iteration caps at M >= 1 are whatever rules 1 and 2 need (30 and 100; worst measured 18 and 43);
   ADR 0014's counts (3 at M = 0, 7 at M >= 1) are measurements for |lambda| <= 0.9 and `tof` at least 1.0001
   T_min, not limits.
5. **Stopping.** A step below the tolerance that points out of the bracket ends the iteration only when
   |T(x) - tof| is at rounding level; otherwise the iteration goes on. A bracket edge is an earlier iterate
   known not to be the root and is never returned as one.
At `tof` equal to T_min the two roots merge and x is known only to about the square root of rounding, but T is
flat there, so the transfer still arrives: the round-trip tolerance is 1e-11 |r2| as at any M >= 1 (validator:
at most 3.4e-12 over lambda in (-1, 1), M = 1 to 5).

## Why
Validation of the first implementation (T-0052), in an independent double-precision port:
- `ShortPeriod` silently returned the `LongPeriod` transfer for lambda <= -0.9999 (M = 1), -0.9968 (M = 2),
  -0.9982 (M = 3) with `tof` within about 1 % of T_min: co-orbital phasing. Example: equal radii 7000 km, r2
  0.2 degrees behind, prograde, M = 2, `tof` 1.005 x 5991.22 s gave x = 0.198435 on both branches.
- Halley from x = 0 for T_min diverged for lambda <= -0.9886 (M = 1), -0.9962 (M = 2), -0.9981 (M = 3), the
  long way within 1.32 degrees of 360 at equal radii for M = 1. Equal radii 7000 km, r2 1 degree behind,
  prograde, M = 1, `tof` 3442 s (T_min 3824.6 s by golden-section search) gave `NoConvergence`; across that band
  138 calls returned a wrong minimum and 79 solvable calls returned `BelowMinimumTime`.
- `tof` exactly T_min at lambda = 0.5, M = 1 gave `NoConvergence` after 15 iterations.
- With the x = 1 move counted as converged, the exact parabolic time gave energy -0.019 m^2/s^2 against ADR
  0014's 6e-8; not counted, 3.0e-8.
The reference tests reached none of this: no multi-revolution case near T_min or with lambda near -1.

Second validation: rule 1 first read "halving towards x_min", which drifts to x = -1 at M = 2, lambda =
-0.9996838, 1.01 T_min; the bracket with bisection replaced it. Rule 5 was added when a mutated initial guess
(lambda = 0.99968377, T = 4.87e-4, M = 0) was returned as converged with a 30 % error in T.

## Rejected
- Documenting the regions as unsupported: a wrong transfer returned without an error is not a limit.
- Solving both branches and picking by |v1|: twice the work to hide a step that crosses x_min.
