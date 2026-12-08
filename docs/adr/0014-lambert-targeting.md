# 0014. Lambert targeting

Status: accepted
Date: 2026-12-08

## Decision
`apsis-core::lambert` is a hand-written Izzo solver (Revisiting Lambert's problem, CMDA 121, 2015) of about 190
lines; no `[workspace.dependencies]` line, as `nalgebra` and `thiserror` are listed. Departures from the paper:
lambda = sqrt(r1 r2) cos(theta/2) / s and sigma = 2 sqrt(r1 r2) sin(theta/2) / c from theta = atan2(|r1 x r2|,
r1.r2), not from the chord; at M = 0 and T >= T00 the guess is raised to x_a = -sqrt(1 - (pi/T)^(2/3)) when
lambda >= 0, as T(x) <= pi (1 - x^2)^-1.5 puts the root left of x_a; Householder steps stay in x > -1 (x < 1 at
M >= 1) by halving towards the edge, move 1e-9 off x = 1 when the derivatives are 0/0, stop at
|dx| < tol min(1 + x, 1) (tol 1e-5 at M = 0, 1e-8 above, Izzo section 5) or fail after 15; Battin only at M = 0.

```rust
pub enum Motion { Prograde, Retrograde } // sense of the angular momentum about the frame's +z axis
pub enum Revolutions { Zero, LongPeriod(NonZeroU32), ShortPeriod(NonZeroU32) }
pub struct Transfer { pub v1: Vector3<f64>, pub v2: Vector3<f64> } // m/s at r1 and r2, frame of the inputs
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum LambertError { NonPositiveTime(f64), Collinear, BelowMinimumTime { minimum: f64 }, NoConvergence }
pub fn solve(r1: Vector3<f64>, r2: Vector3<f64>, tof: f64, mu: f64, motion: Motion,
             revolutions: Revolutions) -> Result<Transfer, LambertError>; // m, m, s, m^3/s^2; minimum in s
```

Rules: `tof` <= 0 or NaN gives `NonPositiveTime`. `|r1 x r2| <= 1e-15 |r1| |r2|` (0 or 180 degrees to rounding,
collinear, a zero or NaN position) gives `Collinear`; above it the plane is r1 x r2 and the transfer solves.
`Prograde` is the short way when `(r1 x r2).z >= 0`, else the long way; `Retrograde` the opposite. Hyperbolic
and parabolic transfers are `Zero` only; `tof` equal to the parabolic time gives |energy| <= 6e-8 m^2/s^2. At
M >= 1, `tof` below T_min(M) gives `BelowMinimumTime` (Der 2011 geometry, 5 h, M = 1: 28755.16 s); `LongPeriod`
is the higher-energy branch (larger |v1|). `NoConvergence` occurs only for near-coincident points at M = 0 with
`tof` near 0.36 periods. `mu > 0` is the caller's invariant, as in `kepler::propagate`. One call, one branch.

## Why
Prototype against the lamberthub test set (tests/test_all_solvers.py, test_multirev_solvers.py,
test_robust_solvers.py: Vallado 4e Ex 7-5, Curtis 3e Ex 5.2, Battin Ex 7.12, GMAT hyperbolic, Der Astrodynamics
102 I and II, Der 2011 Ex 1 and 2a at M = 0 to 2), round trip through `kepler::propagate`, release build:
- Velocity: worst 1.4e-5 m/s (2.3e-9) on the 8 to 9 digit Der cases, bar Der 102 II M0 retrograde v2 (9.1e-3)
  and Der Ex 1 M1 long-period v2 (5.2e-4), identical in every candidate. Vallado 7.5e-4 m/s, Curtis 4.2e-2, GMAT
  retrograde 2.9e-2, Battin 0.10: printed precision. GMAT prograde is unusable: its v1 misses its r2 by 59.6 km.
- Round trip: published worst 7.0e-7 m (Der Ex 2a M1 long-period). Random, 1e5 per M, radii 6600 to 42000 km:
  M = 0 (tof 0.01 to 1 period) 5.4 cm, 2.8e-9 |r2|, on a 661 s hyperbola where the solution meets Kepler's
  equation to 3.6e-8 m and Gooding to 1.1e-12, so the miss is `kepler::propagate`'s; M = 1 to 3 (tof M to M + 2
  periods) 1.3e-5 m, 4.0e-13 |r2|. 1e-1 to 1e-15 rad off 0 and 180 degrees, 400 random planes each: 2.6e-12 |r2|.
  Near-parabolic, tof (1 +- 1e-9 to 1e-1) t_p: 3.3e-6 m. Near-coincident points, M = 0, tof 1e-3 to 10 periods:
  11 `NoConvergence` in 200 000 (lambert_izzo 5154, Gooding 36 394).
- Iterations 1 to 3 at M = 0, 3 to 7 at M >= 1, at most 4 near 0 and 180 degrees; 224 ns per solve. Test
  tolerances: Der velocities 1e-8 relative (2e-6 for the two above), textbooks at printed precision, round trip
  1e-8 |r2| at M = 0, 1e-11 |r2| at M >= 1 and near 0 and 180 degrees.

## Rejected
- `lambert_izzo` 2.0.0 (MIT OR Apache-2.0; arrayvec, num-traits): the chord form misses by 7.6e-8 |r2| near 0 and
  180 degrees, the exact parabolic time fails, `long_period` is the lower-energy branch (18 654 of 18 654 cases);
  a patched fork reaches 2.8e-12 but is 1760 lines to maintain against 190.
- `gooding-lambert` 0.2.0 (MIT): rejects angles within 1.4e-5 rad of 180 degrees, misses by 2.5e-8 |r2| near 0.
- `spacelab-astro` 0.4.1 (MIT OR Apache-2.0; spacelab-core): 1.0e-6 |r2| near 0 and 180 degrees, 1443 ns.
- `ricemath-orbit` 0.1.1 (MIT OR Apache-2.0): misses by 3 |r2| near 180 degrees; 5231 ns per solve.
- `lambert-bate` 0.1.0 (MIT, last release 2022): zero revolutions only; NaN within 1e-8 rad of 180 degrees.
- `pykep-core` 0.1.6 (MPL-2.0, not prototyped): lambert_izzo's chord form; pins `differential-equations` 0.6.
- `keplerian` 0.5.1 (AGPL-3.0-only), `falak` 1.0.0 (GPL-3.0-only), `nyx-space` (AGPL-3.0): licence.
- All branches per call (lambert_izzo): a 32-pair array or a `Vec` for what one loop over `solve` gives.
