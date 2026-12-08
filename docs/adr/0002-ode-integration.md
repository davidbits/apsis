# 0002. ODE integration

Status: accepted
Date: 2026-12-08

## Decision
Apsis integrates ODEs with `differential-equations` = "=0.7.1" (Apache-2.0, allowed by `deny.toml`), feature
`nalgebra`, state `SVector<f64, N>`. It provides fixed-step RK4 (`ExplicitRungeKutta::rk4`), DOPRI5 and DOP853
(`dopri5`, `dop853`) with dense output. Apsis drives the crate's step API (`OrdinaryNumericalMethod::step` plus
`Interpolation::interpolate`) and hand-rolls one thing: the event loop. After each accepted step it evaluates
every event function (eclipse, burn start and stop, sphere-of-influence change), and on a sign change locates
the root on the step's dense output to f64 resolution. A checkpoint is the plain triple (t, y, h). The integrator
time is seconds since the segment epoch, so f64 resolves 1e-9 s; frames and time are ADR 0003.

## Why
Requirements: RK4, DOPRI5, DOP853, dense output, located events, determinism, mid-run restore, no per-step
allocation. Prototype (built outside the repo): planar Kepler orbit, mu = 398600.4418 km^3/s^2, a = 26600 km,
100 orbits, rtol = atol = 1e-12 (RK4: h = T/20000), compared against the analytical Kepler solution. Cells are
e = 0.1 / e = 0.7. Order is from fixed-step halving over one orbit. Event: first true-anomaly zero crossing
against the analytical periapsis time. Wall times: release build, one desktop core.

| Crate, method | Position error, km | Energy drift | Order | Event error, s | Wall, ms |
|---|---|---|---|---|---|
| `differential-equations` RK4 | 4.2e-4 / 4.6e-4 | 1.7e-13 / 8.7e-13 | 4.11 | 2.1e-9 / 1.6e-9 | 104 / 104 |
| `differential-equations` DOPRI5 | 2.8e-3 / 3.7e-3 | 6.9e-11 / 7.7e-10 | 4.75 | 1.4e-8 / 6.5e-10 | 8 / 10 |
| `differential-equations` DOP853 | 3.3e-4 / 3.6e-3 | 2.7e-11 / 2.7e-10 | 8.50 | 7.5e-9 / 1.1e-9 | 3 / 5 |
| `ode_solvers` 0.6.2 RK4 | 4.2e-4 / 4.7e-4 | 2.3e-14 / 5.4e-13 | 4.11 | no events | 100 / 102 |
| `ode_solvers` DOPRI5 | 2.1e-3 / 2.8e-3 | 1.8e-10 / 2.0e-10 | 4.75 | no events | 9 / 11 |
| `ode_solvers` DOP853 | 3.3e-4 / 3.5e-3 | 2.7e-11 / 2.6e-10 | 8.51, 1.00 if f(t) | no events | 2 / 3 |
| `diffsol` 0.20.3 Tsit5(4) | 2.1e-3 / 5.1e-3 | 1.8e-10 / 3.8e-10 | 4.86 | 1.6e-9 / 3.8e-10 | 15 / 20 |

The event error has two parts. Root location on the dense output is within 1e-9 s: bisection to f64 resolution
on the DOPRI5 and DOP853 interpolant agrees with the crate's root to 1.8e-12 s. The absolute event time is then
bounded by the trajectory's phase error at the chosen tolerance, which is what misses 1e-9 s at 1e-12. Tighter
tolerances shrink it (Apsis bisection, error against analytical periapsis time, e = 0.1 / e = 0.7):

| Method | rtol = atol = 1e-13 | rtol = atol = 1e-14 |
|---|---|---|
| DOPRI5 | 1.3e-9 / 7.3e-11 s | 1.1e-10 / 4.5e-12 s |
| DOP853 | 6.4e-10 / 1.2e-10 s | 4.0e-11 / 8.2e-12 s |

The crate's built-in `Event` takes one scalar function and stops Brent at max(1e-14, 1e-12 |t|) s, a hard-coded
tolerance that misses by 1.5e-9 s on RK4 at t = 5.4e3 s and grows with t; hence the Apsis event loop.

Requirements for the chosen crate:
- Fixed-step RK4 - met (order 4.11). DOPRI5 5(4) and DOP853 8(5,3) - met (4.75 and 8.50; DOP853 keeps 8.50 on
  the time-dependent y' = y cos t).
- Dense output - met: `Interpolation` over the last step (DOP853 7th-order, DOPRI5 4th-order, RK4 cubic Hermite).
- Event root location to 1e-9 s on the dense output - met by the Apsis event loop (1.8e-12 s). Absolute event
  time to 1e-9 s - met for DOP853 at rtol = atol <= 1e-13 and DOPRI5 at 1e-14, unmet at 1e-12 (up to 1.4e-8 s);
  a scenario's tolerance sets it. The built-in `Event` alone is unmet (one function, tolerance 1e-12 |t|).
- `f64` state with `nalgebra` (`SVector<f64, 6>`, 0.35) - met. Bit-identical reruns on one platform - met.
- Snapshot and restore mid-propagation - met: a fresh method started from (t, y, h) at mid-run ends
  bit-identical to the uninterrupted run for RK4, DOPRI5 and DOP853; the method is also `Clone`.
- No allocation per step - met: 0 in 2e6 RK4 steps, 1 per adaptive run. Set `max_steps` (default 10000).

## Rejected
- `ode_solvers` 0.6.2: DOP853 drops to first order on time-dependent equations (measured 1.00, issue #44).
- `diffsol` 0.20.3: no RK4 or Dormand-Prince tableau.
- Hand-rolling the integrators: `differential-equations` meets every requirement except the event loop.
