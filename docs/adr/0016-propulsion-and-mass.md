# 0016. Propulsion and mass

Status: accepted
Date: 2026-12-08

## Decision
Mass stays out of the integrated state: under constant thrust and specific impulse it is exact in closed form,
m(t) = m0 - mdot t, mdot = |F| / (Isp g0), g0 = 9.80665 m/s^2. `Segment` carries the mass at its t = 0 and the
thrust firing over the whole segment; forces still see `[r; v]` and read `s.mass_at(t)`. The propagator's rhs adds
`F / mass_at(t)` after the force slice, F rotated by the RTN columns of y for `Axes::Rtn` (a degenerate r x v gives
NaN, so `StepSizeUnderflow`). Burn start and stop are scheduled discontinuities (ADR 0011): `Event` gains
`Burn(FiniteBurn)` at `start`, naming its spacecraft as ADR 0015 decides. Applying it fixes the stop once in closed
form, `start + min(duration, propellant / mdot)` truncated to the ns below, so depletion needs no `locate`; the run
keeps that stop beside the segment in its checkpoint and ends a segment at the earliest of next event, stop and
`end`. A segment starts with `mass = dry_mass + propellant_mass`, `thrust` set while a burn is active; only a
thrusting segment's end writes `propellant_mass = (propellant_mass - mdot * dt).max(0.0)`, dt the propagator's.
`Run::new` rejects overlapping burns on one spacecraft and a burn on a dry mass not positive. The rhs is a pure
function of (`Segment`, t, y), both in the run checkpoint, so restore mid-burn is bit-identical.

```rust
pub struct Segment { pub epoch: Epoch, pub frame: FrameId, // force
    pub mass: f64, pub thrust: Option<Thrust> } // kg at t = 0, dry plus propellant; firing over the segment
impl Segment { pub fn mass_at(&self, t: f64) -> f64; } // kg, mass - mass_flow * t
pub trait ForceModel: Send + Sync { // unchanged; drag and radiation pressure read s.mass_at(t)
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>); }
pub struct Thrust { pub force: Vector3<f64>, pub isp: f64, pub axes: Axes } // maneuver; N in axes; s
pub const G0: f64 = 9.80665; impl Thrust { pub fn mass_flow(&self) -> f64; } // m/s^2 exact; kg/s, |F|/(isp G0)
pub struct FiniteBurn { pub start: Epoch, pub duration: Duration, pub thrust: Thrust } // both Copy + serde
impl FiniteBurn { pub fn stop(&self, propellant_mass: f64) -> Epoch; } // depletion-limited, ns below
// propagator: Checkpoint, restore, interpolate, state unchanged; InvalidConfig also when mass, mass_at(dt)
// or mass_flow is not finite and positive. Propagator::new takes the same arguments as propagate.
pub fn propagate(state: &CartesianState, mass: f64, thrust: Option<Thrust>, f: Forces, i: &Integrator, dt: f64)
    -> Res<CartesianState>;
```
Call sites: `Segment` literals, `propagate`, `Propagator::new` in `apsis-core` `force.rs`, `propagator.rs`, tests
`{propagator,nbody}.rs` and the bench; `apsis-io` `scenario.rs` and its test; `apsis-sim` `run.rs`, `schedule.rs`.

## Why
Prototype (not merged): a copy of `Propagator` on `differential-equations` =0.7.1, DOP853 rtol = atol = 1e-12,
release, Ryzen 9 5900XT; 400 N, Isp 300 s, m0 1000 kg with 200 kg propellant.
- Field-free, inertial, against the rocket equation: 1000 s, 12 steps, delta-v 429.939374 m/s off by 4.2e-12 m/s
  (9.7e-15 relative), displacement ve (T - mf/mdot ln(m0/mf)) off by 2.7e-8 m, mass from the integrated delta-v
  within 1.3e-12 kg of the closed form. 2000 s asked: stop at 1470.9975 s, 1.4e-11 m/s, propellant left exactly 0.
- LEO (6878 km, 1.005 circular, i = 51.6 deg, point mass), RTN force (10, 400, -50) N for 1200 s, 21 steps,
  against an independent 30-digit `mpmath` RK4, Richardson-extrapolated (n = 3000 and 6000 agree to 3.6e-14 m):
  position 1.3e-6 m, velocity 1.4e-9 m/s, final mass 835.525116906132 kg within 1e-13 kg.
- Restore from (`Segment`, `Checkpoint`) after each of the 20 steps in the burn: 20 of 20 bit-identical.
- 24 h point-mass benchmark, median of 25 interleaved rounds: today 435 us; this design 431 us, bit-identical
  (750 steps); mass as a 7th component 474 us (+9 %, 743 steps), its error norm moving the coast by 9.0e-6 m.
- Growth: drag and radiation pressure read `mass_at`; the Phase 4 transition matrix widens y to 42 and mass adds
  no row; scheduled throttle curves stay closed form per segment. Only state-fed throttle would put mass into y.
- Test reference: the rocket equation (delta-v, displacement, depletion) and the LEO case from an independent
  extended-precision script, `crates/apsis-core/tests/data/burn_reference.py`. GMAT is not installed and its
  finite-burn tutorial gives only a targeted duration, so no published state stands in (open Orekit/GMAT item).

## Rejected
- Mass as a 7th state component: +9 %, shifts every trajectory, changes `ForceModel`, `Checkpoint`, `interpolate`
  and `EventFunction` for a quantity of t alone. A separate mass quadrature: error where a closed form is exact.
- Thrust as a `ForceModel` in the slice: the slice is shared per scenario, so each burn would need its own list.
- Depletion as a state event through `locate`: bisection costs steps; the closed form lands to the ns.
