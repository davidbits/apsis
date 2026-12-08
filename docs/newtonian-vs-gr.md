# Investigation: Newtonian vs general-relativistic dynamics

Question: what would it cost Apsis to model general relativity, and how much does leaving it out change a
trajectory? This is a scratch investigation, not a decision: nothing in `crates/` changed, and no ADR follows
from it yet.

## Summary

- Relativity is computationally almost free. The Schwarzschild post-Newtonian term costs about 5 ns per force
  evaluation, the same as point-mass gravity, and is below measurement noise once harmonics or third bodies
  are in the force list.
- It does not change the adaptive step count, so the only cost is the term itself.
- Leaving it out moves a LEO satellite about 2.6 m per day along track from a fixed initial state, and Mercury
  about 15 000 km over 24 years.
- First post-Newtonian order is accurate enough for any solar-system orbit; its error against exact GR is
  about 2 GM/(c^2 r).
- Cost is therefore no argument against relativity. What remains is priority (every planned force is larger)
  and the validation the binding rules require.

## Where Apsis stands

The engine is Newtonian: `force::PointMass` and `force::ThirdBody` today, with harmonics, drag and radiation
pressure planned. Relativity enters only through data: epochs are in TDB (ADR 0003) and DE440 positions were
fitted by JPL with relativistic equations. No document records the choice; this note supplies the numbers.

## Models compared

| Model | Definition |
|---|---|
| Newtonian | `a = -mu r / r^3` |
| Post-Newtonian (first order, Schwarzschild) | `a += mu / (c^2 r^3) * [(4 mu / r - v^2) r + 4 (r.v) v]`, IERS Conventions 2010 eq. 10.12, beta = gamma = 1 |
| Lense-Thirring, de Sitter | Second and third terms of the same equation; Earth J = 9.8e8 m^2/s, analytic circular Sun |
| Exact geodesic | Test particle in the Schwarzschild metric, Schwarzschild coordinates and coordinate time |

With `rs = 2 mu / c^2`, `rd` the radial speed and `vt` the transverse velocity, the exact geodesic is
`a = [-mu (r - rs) / r^3 + 1.5 rs rd^2 / (r (r - rs)) - rs vt^2 / r^2] rhat + [rs rd / (r (r - rs))] vt`.

## Method

A throwaway crate outside the repository linked the real `apsis-core` `ForceModel` and `Propagator` and
added the models above as extra `ForceModel` implementations. Timings are medians of interleaved rounds on
one pinned core of a Ryzen 9 5900XT, default release profile, with a paired ratio per round. The machine was
in use (load average 4 to 6, powersave governor), so single samples scatter widely; conclusions rest on
medians.

Harmonics were a plain unnormalised Cunningham recursion with only C20 non-zero and no Earth rotation: the
arithmetic of a full field, checkable against closed-form J2. A tuned implementation would be several times
faster. Sun and Moon came from DE440s through `force::ThirdBody`.

## Controls

| Control | Result |
|---|---|
| Newtonian apsidal advance, expected 0 | about 1e-12 rad per orbit: the noise floor |
| Mercury perihelion advance under post-Newtonian | 42.981 arcsec per century (accepted value 42.98) |
| Exact geodesic against quadrature of the Schwarzschild orbit equation, periapsis from 1e7 to 20 GM/c^2 | 1e-9 to 1e-12 relative from 1e5 GM/c^2 inwards; 7e-7 at 1e7 (noise floor of a 1.6e-6 rad signal) |
| Cunningham harmonics against closed-form J2, degrees 2 to 70 | 1.3e-15 relative |

## Cost of one force evaluation

Median ns per evaluation through the `dyn ForceModel` slice, 1024 Earth-orbit states.

| Force set | Newtonian | + post-Newtonian | + post-Newtonian, Lense-Thirring, de Sitter |
|---|---|---|---|
| Point mass | 5.3 | 10.3 | 28.7 |
| + J2, closed form | 8.9 | 14.7 | 32.5 |
| + harmonics 8x8 | 303 | 310 | 325 |
| + harmonics 20x20 | 1555 | 1546 | 1553 |
| + Sun and Moon | 1995 | 1999 | 2022 |
| + harmonics 20x20, Sun and Moon | 3569 | 3554 | 3627 |
| + harmonics 70x70, Sun and Moon | 19809 | 20013 | 19822 |

Point mass and post-Newtonian fused into one call: 8.3 ns. The exact geodesic, which replaces the point mass:
13.5 ns. Exact GR for one non-spinning central body is thus as cheap as the approximation; many-body exact GR
was not tested.

## Full propagation

100 orbits, DOP853 with rtol = atol = 1e-12. The time ratio is the run with post-Newtonian over the run
without. The realistic set is point mass, harmonics 20x20, Sun and Moon. The position difference is between
the post-Newtonian and Newtonian point-mass runs from the same initial state.

| Regime | Span | Ratio, point mass | Ratio, realistic set | Position difference |
|---|---|---|---|---|
| LEO, 400 km | 6.4 days | 1.17 | 0.99 | 16.8 m |
| GPS | 50 days | 1.13 | 1.01 | 17.7 m |
| GEO | 100 days | 1.17 | 1.02 | 16.8 m |
| Molniya, e = 0.72 | 50 days | 1.18 | 0.99 | 1.1 km |
| Mercury, heliocentric | 24 years | 1.17 | not run | 15 340 km |

- Accepted steps were identical or within 4 of several thousand, for DOP853 from 1e-8 to 1e-13 and DOPRI5 at
  1e-10, in every regime.
- On a bare point mass the overhead is 12 to 18 % with adaptive methods and 31 to 37 % with RK4, not 100 %:
  the integrator spends about 33 ns per evaluation around a 5 ns force.
- About 17 m per 100 near-circular orbits agrees with 100 * 2 pi * 6 GM/c^2 = 16.7 m.
- At a tolerance of 1e-8 the integration error (194 m in LEO) exceeds the relativistic signal; the signal
  is resolved from 1e-10 down.

## Batch, thread and precision shapes

- Hand-written batch kernels on one core: 1.5 ns per state Newtonian against 3.0 ns with post-Newtonian, flat
  from 16 to 524 288 states, structure-of-arrays and array-of-structures alike.
- At 4.2 million states the work is memory-bound and the ratio falls to 1.25 to 1.39; from 8 threads up it is
  1.00.
- Ensemble of 512 LEO trajectories on 32 threads: 32 613 against 27 552 trajectories per second on a bare
  point mass; 381 against 377 with the realistic set.
- In `f32`, adding the post-Newtonian term leaves 99.91 % of acceleration components bit-identical. Relativity
  needs `f64`.

## Accuracy of post-Newtonian against exact GR

Relative error of the post-Newtonian apsidal advance, eccentricity 0.2, post-Newtonian turning points
converted from harmonic to Schwarzschild radius before comparison.

| Periapsis, GM/c^2 | 1e7 | 1e5 | 1e4 | 1e3 | 100 | 20 |
|---|---|---|---|---|---|---|
| Relative error | 5e-7 | 2e-5 | 2e-4 | 2e-3 | 2e-2 | 1e-1 |

The first column is at the control's noise floor. Mercury's perihelion is at 3e7 GM/c^2 of the Sun, so the
higher orders are out of reach of any solar-system mission.

## Side findings

- `force::ThirdBody` costs about 1 microsecond per body per evaluation, almost all of it the ephemeris
  lookup: roughly 190 times the point mass, and a far larger performance target than relativity.
- Integrator overhead, not the force, sets the speed of a point-mass propagation.

## Limits

- One machine, under load; no `target-cpu=native`.
- The harmonics are a cost proxy, and the de Sitter term used an analytic Sun.
- Position differences come from a fixed initial state. In orbit determination the fit absorbs part of the
  effect; that was not measured.
- The scratch crate was not kept. The formulas above are enough to repeat the work.

## If relativity is added

It fits the existing trait unchanged: `ForceModel::accelerate` already receives velocity. The work is one
`ForceModel`, a reference test against Orekit or GMAT with tolerances tight enough to resolve a 1e-9
relative effect, and velocity partials once the state-transition matrix exists. An ADR should record the
scope first.
