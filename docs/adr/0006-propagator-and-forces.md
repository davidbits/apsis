# 0006. Propagator and force-model interface

Status: accepted
Date: 2026-12-08

## Decision
Module `force` holds a `ForceModel` trait that adds a model's acceleration into an accumulator. It gets a
`Segment` (epoch of integrator time 0, frame of y), `t` in seconds since that epoch, and the raw `[r; v]`. A
model needing absolute time or orientation (third body, drag) computes `segment.epoch + t` itself and owns its
data (`Arc<Almanac>`). `PointMass` is the first model. The dynamics are a slice `&[Box<dyn ForceModel>]`,
built once per scenario and summed in slice order, so model order is deterministic input. Module `propagator`
puts RK4, DOPRI5 and DOP853 behind `propagate`, configured by plain data in `Integrator`; it loops over
`Propagator::step`, which cuts the last step to land on `dt` (Hairer's DOP853: within 1 % of the end, go to
it). Dense output and the ADR 0002 checkpoint surface on `Propagator`: `interpolate` over the last accepted
step for the later event loop; `checkpoint` and `restore` with (t, y, h) for Phase 2 snapshots and Phase 4
forks. A discontinuity such as a burn ends a segment; the next starts from the state there.
`kepler::propagate(state, mu, dt)` stays a free function of the same shape. Errors: a `thiserror` enum.

```rust
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Segment { pub epoch: Epoch, pub frame: FrameId }
pub trait ForceModel: Send + Sync {
    /// Adds the acceleration, m/s^2 in `s.frame`, at `s.epoch + t` s for y = [r; v] into `a`.
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>);
}
pub struct PointMass { pub mu: f64 } // m^3/s^2, at the frame origin
pub enum Method { Rk4 { step: f64 }, Dopri5 { rtol: f64, atol: f64 }, Dop853 { rtol: f64, atol: f64 } }
pub struct Integrator { pub method: Method, pub max_steps: usize } // Copy + serde, as is Checkpoint
pub struct Checkpoint { pub t: f64, pub y: Vector6<f64>, pub h: f64 }
type Forces<'a> = &'a [Box<dyn ForceModel>];
type Res<T> = Result<T, PropagationError>;
pub fn propagate(state: &CartesianState, f: Forces, i: &Integrator, dt: f64) -> Res<CartesianState>;
impl<'a> Propagator<'a> { // the method is a Box<dyn> over the crate's step API: one allocation
    pub fn new(state: &CartesianState, f: Forces<'a>, i: &Integrator, dt: f64) -> Res<Self>;
    pub fn restore(s: Segment, f: Forces<'a>, i: &Integrator, dt: f64, at: Checkpoint) -> Res<Self>;
    pub fn step(&mut self) -> Res<bool>; // true once t = dt
    pub fn interpolate(&mut self, t: f64) -> Res<Vector6<f64>>; // within the last step only
    pub fn checkpoint(&self) -> Checkpoint;
    pub fn state(&self) -> CartesianState;
}
```

## Why
Force sets come from scenarios and fidelity profiles at run time, branches share them across threads, and the
per-stage call must cost nothing. Prototype (not merged): these traits on `differential-equations` =0.7.1,
release, Ryzen 9 5900XT; LEO a = 6878 km, e = 0.01, i = 51.6 deg, mu = 3.986004418e14 m^3/s^2; DOP853 at
rtol = atol = 1e-12, 49 steps per orbit. After one period the analytical state is the start state.
- Position error after one orbit: 1.88e-5 m, bit-identical to calling the crate directly.
- Allocations: 0 per step (0 in 4938 steps); 2 per `propagate` call, the crate's 1 plus the boxed method.
- Overhead against the bare crate (concrete ODE and DOP853, same end-step rule): +0.4 % to +1.6 %, 68.0
  against 67.0 ms for 2000 one-orbit calls, best of 15, interleaved, five runs. `restore` from a checkpoint
  at step 20 ends bit-identical to the uninterrupted run.

## Rejected
- `acceleration(..) -> Vector3` summed by the caller: +11 % with `Iterator::sum`, +7 % with `fold`.
- Generic or tuple composition: runtime force sets need an enum anyway; `dyn` is within 1.6 % of bare.
- An absolute `Epoch` per call: point mass would pay `hifitime` arithmetic at every stage. Epoch and frame
  stored in each model: one model value could not serve many segments and branches.
- A trait shared with `kepler::propagate`: Kepler has no forces, tolerances, steps or checkpoints to share.
- Stepping past `dt` and interpolating: RK4's cubic Hermite output loses the method's order at the end state.
