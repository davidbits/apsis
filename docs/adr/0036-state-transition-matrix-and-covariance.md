# 0036. State-transition matrix and covariance propagation

Status: accepted; amended 2026-12-12 (T-0189: a central drag stencil across a declared jump cost 1.4e-4 of Phi a day)
Date: 2026-12-12

## Decision
**Partials**, (a) with (b) as default: `ForceModel::partials` adds [da/dr | da/dv]; by default central differences of
`accelerate`, steps cbrt(eps) max(|r|, 1) m, cbrt(eps) max(|v|, 1) m/s (42 m, 0.045 m/s in LEO). `PointMass`,
`ThirdBody`: analytic (mu/d^3)(3 u u^T - I). `GravityField`: one `rotation`, `Harmonics::acceleration` differenced in r
(analytic needs the recursion to degree n + 2, a new model). `SolarRadiation`: differenced in r. `Drag`, both
atmospheres (`nrlmsise00` is a black box): the default. Thrust: none inertial; RTN differences its rhs term.
**Integration**: a private `Variational { y: Vector6, phi: Matrix6 }` through the same crate method and step control,
Phi outside the error norm (Orekit's default): its `differential_equations` =0.7.1 `State` has `len()` = 6, all the
error norm, divisor n, first step and stiffness test read; `map_components_mut` and the arithmetic cover all 42, so Phi
gets dense output too. **Bits**: y is unchanged, measured and by construction (element-wise arithmetic, a norm of y
only). **Discontinuities**: the steps are the plain run's, so edges and restarts apply as they are; Phi is continuous; a
carry adds d Phi' (d < 1 us). An impulsive maneuver maps Phi to M Phi: M = I inertial, else differences of `apply`.
Burns switch at fixed epochs, mass is closed form in t: no saltation term, nor at time edges; state edges where a jumps
(NRLMSISE-00 heights, antimeridian, near 1e-5 of drag) omit it; `Drag` keeps its stencil on the state's side (T-0189).
**Covariance**: P1 = Phi P0 Phi^T, no process noise (Phase 5). Consider parameters, sensitivities: 6 x k beside Phi.
```rust
pub trait ForceModel: Send + Sync { /* accelerate, edges */ // force.rs; M36 = Matrix3x6<f64>, 1/s^2 and 1/s
    fn partials(&self, s: &Segment, t: f64, y: &Vector6<f64>, jac: &mut M36) {
        difference(self, s, t, y, true, jac) } } // adds; da/dv columns only if `velocity`
pub fn difference<F: ForceModel + ?Sized>(f: &F, s: &Segment, t: f64, y: &Vector6<f64>, velocity: bool, jac: &mut M36);
pub struct Checkpoint { pub t: f64, pub y: Vector6<f64>, pub h: f64, // propagator.rs; Copy + serde as now
    pub phi: Option<Matrix6<f64>> } // dy(t)/dy(origin); `restore` integrates it iff Some, `new` passes None
impl Propagator<'_> { pub fn transition(&mut self, t: f64) -> Res<Option<Matrix6<f64>>>; } // as `interpolate`
impl ImpulsiveManeuver { pub fn jacobian(&self, s: &CartesianState) -> Result<Matrix6<f64>, ManeuverError>; }
pub struct Covariance([f64; 21]); // estimate.rs; upper triangle by rows, SI, state's frame; serde through `new`
impl Covariance { pub fn new(p: &Matrix6<f64>) -> Result<Self, CovarianceError>; // symmetric bit for bit, Cholesky
    pub fn matrix(&self) -> Matrix6<f64>; pub fn propagate(&self, phi: &Matrix6<f64>) -> Self; } // (Phi P) Phi^T upper
pub enum CovarianceError { NotSymmetric, NotPositiveDefinite } pub enum Provenance { Given, Predicted { from: Epoch } }
pub struct EstimatedState { pub state: CartesianState, pub covariance: Covariance, pub provenance: Provenance }
impl EstimatedState { pub fn predict(&self, to: CartesianState, phi: &Matrix6<f64>) -> Self; } // all Copy, serde
pub struct SpacecraftState { /* orbit, propellant_mass */ pub covariance: Option<Covariance> } // apsis-sim
```
No new crate. The run starts Phi = I at the plan start for a spacecraft with a covariance, keeps it in
`step_start.phi`, applies M at maneuvers and gives each sample P0 propagated by `transition`. `Given` is supplied;
`Predicted` is propagated without noise from the first `Given` epoch. Tasks in order (owned, Rust lines): T1 tests
`apsis-core/tests/transition.rs`, `tests/data/transition_*` (180); T2 partials, `force.rs`, `gravity.rs`, `radiation.rs`
(90); T3 `propagator.rs` (150), `apsis-sim` `run.rs` literals, `snapshot.rs` `VERSION` 13; T4 `estimate.rs` (the lead
declares it), `maneuver.rs` (110); T5 `apsis-io/tests/orekit_transition.rs`, `data/orekit_arc.py` (120); T6 the run,
`apsis-sim` `world.rs`, `run.rs`, `snapshot.rs` `VERSION` 14 (120). Scenario keys and output come with `apsis predict`.

## Why
Prototype `<scratch>/apsis-T-0172/proto/`, release: the benchmark orbit (6878 km, 51.6 deg) from 2025-06-01, 24 h, point
mass and 8 x 8 EGM2008, DOP853 1e-12, best of 5. Plain 18.1 ms, 751 steps, the bits of `propagate`. (b), 12 calls: 236
ms (13x; 264 ms in a first run), 751 steps, **6-state bits unchanged**. (c), 13 runs at 1 m, 1e-3 m/s: 244 ms (13.5x).
**Largest difference 2.95e-8** of the largest entry in its 3 x 3 block (1.8e-7 at 0.1 m, 1.8e-8 at 10 m: (c)'s step
noise). Symplectic residual max|Phi^T J Phi - J| (Phi_rv to 1.6e5 s): (b) 4.5e-5, (c) 4.8e-4. The chosen overrides
(analytic point mass, one rotation, r only): 47.6 ms (2.6x), residual 5.2e-7, 1.2e-8 from (b), same bits. Tests, of
each block's largest entry: two-body over 24 h, Battin 1999 ch. 9's closed form by a 40-digit `mpmath` script beside its
CSV, 1e-8; an 8 x 8, drag and radiation LEO day against (c) from `propagate`, 1e-6; Orekit 13.1.9 `MatricesHarvester`
on `orekit_arc.rs`'s `drag` arc, generator beside it, 1e-6; the case above, residual under 1e-4, |det - 1| under 1e-9;
y bit-identical with and without Phi at every checkpoint of a radiation and NRLMSISE-00 day; restore gives Phi's bits.

## Rejected
- (c): 13x always, ten times the residual, 13 runs through every segment. Analytic partials everywhere: new models.
- Phi in the error norm: y changes. A pass on dense output: rhs twice. A full `Matrix6`: P asymmetric. Noise: Phase 5.
