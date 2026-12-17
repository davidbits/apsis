# 0049. Rigid-body attitude dynamics

Status: accepted
Date: 2026-12-17

## Decision
**State**: `orientation` rotates body axes into the segment frame's inertial axes (ADR 0008), v_frame = q * v_body;
`rate` is the body's angular velocity against them in body axes, rad/s. Files and serde keep `nalgebra`'s `coords`
order, scalar last (`qx, qy, qz, qw`). Pinned: q = [0, 0, 0.7071067811865476, 0.7071067811865476] (+90 deg about z) maps
body (1, 0, 0) to frame (0, 1, 0) within 1e-15. **Split integration**: after each final orbit step (edges and carries
settled) a second stepper over [q coords; rate], with the spacecraft's `Integrator` but its own error norm (7
components) and steps, steps the attitude to the step's end on the orbit's dense output (accepted states at its ends),
landing as the orbit does. Orbit to attitude (gravity gradient): at the dense output's order, never lagged; a coasting
orbit reads no attitude, so keeps its steps and bits. Attitude to orbit (`Axes::Body` thrust): exact, as a body-axes
burn's segment is one joint 13-state system, all in the norm (`InvalidConfig` with a covariance: Phi stays 6 x 6). q is
never normalised inside a segment (checkpoints hold raw coords, the rhs and readers use q / |q|, segments start from the
stored `UnitQuaternion`), so resume, replay and dense output are one pure function of the same bits. Time: the orbit's
dTT/dET factor (ADR 0043). `attitude(t)` retakes the sub-step holding t from its start checkpoint (a reused `Vec`).
**Mass**: the body origin is the centre of mass, fixed (lever arms: ADR 0053); I(t) = I_dry + m_p(t) J, J per kg of
propellant, closed form by `mass_at` (ADR 0016), in Euler's equation; no rate-of-inertia or jet-damping term (at most
the burned fraction of I on a burn's rates). `MassProperties::new` refuses a tensor not symmetric to the bit, a dry
tensor not positive definite or J not semidefinite (eigenvalues), a largest principal moment over half the trace (the
triangle inequality, 1e-12 relative slack for a lamina); physical tensors are a convex cone, so every I(t) is physical.
**Torques**: `ForceModel` gains a default no-op `torque`; force slices stay as they are. Now: `PointMass`'s gravity
gradient 3 mu / r^5 (r_B x I r_B). Later: `ThirdBody` (1e-7 of it in LEO), `GravityField` (1e-3), drag, radiation,
magnetic, actuators (ADR 0053). **`Axes::Body`: yes**: `Thrust` gains only the variant, rotated by the attitude at each
evaluation; a body-axes `ImpulsiveManeuver` turns inertial at its epoch (`jacobian` I). Without attitude:
`InvalidConfig`, `InvalidPlan`, a scenario refusal; `restore` also refuses `inertia` without `attitude`.
```rust
pub struct Attitude { pub orientation: UnitQuaternion<f64>, pub rate: Vector3<f64> } // attitude.rs; Copy, serde
pub struct MassProperties { dry: Matrix3<f64>, per_kg: Matrix3<f64> } // kg m^2, m^2; Copy, serde through `new`
impl MassProperties { pub fn new(dry: Matrix3<f64>, per_kg: Matrix3<f64>) -> Result<Self, InertiaError>;
    pub fn at(&self, propellant_mass: f64) -> Inertia; } // start = dry + propellant_mass * per_kg
pub enum InertiaError { NotSymmetric, NotPositiveDefinite, Triangle } // thiserror
pub struct Inertia { pub start: Matrix3<f64>, pub per_kg: Matrix3<f64> } // kg m^2 at t = 0, m^2; Copy, serde
pub struct Segment { /* epoch, frame, mass, thrust, drag, radiation */ pub inertia: Option<Inertia> } // force.rs
impl Segment { pub fn inertia_at(&self, t: f64) -> Option<Matrix3<f64>>; } // start + per_kg (mass_at(t) - mass)
pub trait ForceModel: Send + Sync { /* accelerate, edges, partials */ // adds N m, body axes, about the centre of mass
    fn torque(&self, s: &Segment, t: f64, y: &Vector6<f64>, q: &UnitQuaternion<f64>, l: &mut Vector3<f64>) {} }
pub enum Axes { Inertial, Rtn, Body } // maneuver.rs; ManeuverError::NoAttitude from `apply` on Body
impl ImpulsiveManeuver { pub fn to_inertial(&self, q: &UnitQuaternion<f64>) -> Self; } // Body by q, others unchanged
pub struct Checkpoint { /* t, y, h, phi */ pub attitude: Option<RawAttitude> } // propagator.rs; `new`: None
pub struct RawAttitude { pub q: Quaternion<f64>, pub rate: Vector3<f64>, pub h: f64 } // at t, unnormalised; Copy, serde
impl Propagator<'_> { pub fn attitude(&mut self, t: f64) -> Res<Option<Attitude>>; } // as `interpolate`, q / |q|
pub struct SpacecraftConfig { /* .. */ pub mass_properties: Option<MassProperties> } // apsis-sim world.rs
pub struct SpacecraftState { /* .. */ pub attitude: Option<Attitude> } // WorldError::Attitude: one without the other
```
**Output**: attitude adds `qx`, `qy`, `qz`, `qw`, `wx_rad_s`, `wy_rad_s`, `wz_rad_s` after `propellant_kg` (binary
records 120 B, flagged); trajectory `VERSION` 3, snapshot 16, events unchanged. `[[spacecraft]]` keys: `inertia_kg_m2`,
`propellant_inertia_m2` (default 0), `attitude` with `quaternion` [qx, qy, qz, qw] and `rate_deg_s` (body). Refused: any
without `inertia_kg_m2` and `attitude` both, |q| off 1 by over 1e-6, `InertiaError`, `body` axes without `attitude`.

## Why
Prototype `<scratch>/apsis-T-0265/proto/`, `differential-equations` =0.7.1, release, DOP853 1e-12: LEO 6878 km, i = 51.6
deg, point mass, gravity gradient, I = diag(100, 150, 200), tumbling along (1, 1, 1) at 1 deg/s (16 n) / 6.4 deg/s (100
n), 24 h; error against the joint system at 1e-14 (split meets it to 3.0e-11 rad at 1e-14). Joint: 4380 / 27821 steps,
65703 / 417318 orbit evaluations, 1.3e-8 / 4.2e-7 rad, 6.74, 6.70 / 42.8, 44.7 ms. Split: orbit 750 / 750 steps,
bit-identical to the orbit alone, attitude 4928 / 29274 steps, 8.3e-9 / 2.9e-7 rad, 5.70, 5.71 / 31.9, 32.6 ms (two
runs, best of 7, load 8 to 14). Restores after orbit step 1, 37 or 400 are bit-identical for both. |q| - 1 is -3.5e-11
after 24 h. Full force set (284 ms a day, `docs/benchmarks.md`): joint about 1.7 s (5.8 times the evaluations).
**Tests**, `apsis-core/tests/attitude.rs`, hourly over 24 h: (1) the pinned example. (2) Torque-free, (0.8, 0, 0.6)
deg/s, 51.6 periods, DOP853 1e-13, against Landau-Lifshitz section 37 (`ellipfun`, `quad` of the precession rate,
40-digit `mpmath` on the exact f64 inputs, `tests/data/torque_free.py`): rate 5e-12 rad/s (measured 9.0e-13), precession
2e-9 rad (4.5e-10). (3) Near the separatrix, z rate 0.009873083068980677 rad/s, 1 - m = 2e-6, 15.5 periods: 2e-9 rad/s
(3.7e-10 to 4.4e-10 at 1e-12 to 1e-14: f64 noise amplified at the saddle). (4) Inertial momentum, energy, every step:
1e-11 relative (1.9e-12, 1.2e-12). (5) Gravity gradient, the prototype case against `bsk` ==2.12.2 (ISC) `Spacecraft`,
`GravityGradientEffector`, RK4 0.05 s, its seconds as TT (`tests/data/gravity_gradient_bsk.py`, CSV), DOP853 1e-12: [BN]
2e-8, rate 3e-11 rad/s, position 1e-3 m (measured 7.0e-9, 1.3e-11, 1.2e-4; at 1e-14, 5.1e-12 and 1.3e-13). (6) Orbit
bits unchanged by attitude; restore at every step bit-identical. (7) A body-axes burn along a principal spin axis meets
`tests/burn.rs`'s rocket-equation bounds. (8) Refusals; `inertia_at`. NESC TM-2015-218675 dropped: case 02 (tumbling
brick) is 30 s of torque-free tumble, cross-tool data only. **Tasks** (owned, Rust lines): T1 `attitude.rs` types, unit
tests (150); T2 tests (2) to (6), `tests/attitude.rs`, `tests/data/torque_free*`, `gravity_gradient_bsk*` (200); T3
`force.rs` field, `inertia_at`, `torque`, every `Segment` and `Checkpoint` literal (120); T4 the split, `propagator.rs`
(200); T5 test (7) (80); T6 `Axes::Body`, the joint segment, `maneuver.rs`, `propagator.rs` (150); T7 `world.rs`,
`run.rs`, `branch.rs`, `snapshot.rs`, a resume test (200); T8 `scenario.rs`, `trajectory.rs`, the CLI,
`scenarios/leo-tumble.toml` (200).

## Rejected
- Joint always: orbit steps at the attitude's rate (5.8 times the evaluations at 1 deg/s, 37 at 6.4), new orbit bits.
- Attitude outside the norm (as Phi), or q held over an orbit step for body thrust: 2 rad a step at 1 deg/s, unchecked.
