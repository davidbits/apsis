# 0045. Measurement models and filters

Status: accepted
Date: 2026-12-12

## Decision
**Measurements**, two. A position fix (GNSS, in the orbit's frame): h = r, H = [I 0], R = sigma^2 I3. A two-way range
received at the epoch, R = sigma^2, **with light time**: downleg c tau_d = |r - v tau_d - s|, bounce r_b = r - v tau_d,
upleg c tau_u = |r_b - s + w (tau_d + tau_u)|, three fixed-point steps each from 0 (contraction |rho'|/c < 3e-5); h = c
(tau_d + tau_u) / 2; H = [g^T, -tau_d g^T], g the mean of the two unit lines of sight, d tau/dx neglected (relative
rho'/c). The station's [s; w] at reception is in the observation, from `Station::inertial` at the boundary. **Filter**:
EKF only, on the 6 orbit components (`Covariance` stays 21 values), own code on `nalgebra` =0.35.0 (Apache-2.0), already
in the workspace (no new `[workspace.dependencies]` line), static matrices: S = H P H^T + R, nu = z - h(x), NIS = nu^T
S^-1 nu by `Cholesky` of S; NIS above the gate, chi-square at 0.9973 (3 sigma), 9.0 for a range and 14.156 for a fix, is
`Outlier`. Else K = P H^T S^-1, x+ = x + K nu, **Joseph** P+ = (I - K H) P (I - K H)^T + K R K^T (right for any K, ours
from an approximate H; a sum of two congruences), stored `Covariance::new(&((P+ + P+^T) * 0.5))`: its mirror bits
differ, and a + b = b + a. **Process noise**: white acceleration of density q per spacecraft, m^2/s^3, isotropic,
**default none**. Over h s of free motion Q(h) = q [h^3/3 I3, h^2/2 I3; h^2/2 I3, h I3] (Bar-Shalom, Li, Kirubarajan
2001, 6.2.2), within 7.4e-4 of the dynamics' own at h = 30 s but 6.5e-2 at 300 s and half the position sigma after a 1.7
h gap (Why), so the twin **maps it by Phi**, in the prior only: pieces end at t_k = start + 30 k s and at t, Phi_k the
cut run's Phi at t_k, P- = Phi (P0 + sum_k Phi_k^-1 Q(t_k - t_k-1) Phi_k^-T) Phi^T: 7.4e-4 at any gap; a singular Phi_k
is `Update(Covariance(NotPositiveDefinite))`. Samples and forks stay noise-free `Predicted`. **Twin**: `Observe(id, z)`
at t is `Estimate`'s path: the plan cut at t gives id's prior, the update replaces its orbit and covariance, the plan
restarts there. Refused, plan unchanged, recorded with digest `None` (ADR 0040): another frame or no covariance,
`Spacecraft`; an outlier, `Update(Outlier { nis })`; t before the plan start, `Outside`. The plan starts at the last
accepted update of any spacecraft and ADR 0044 reorders nothing, so **an observation arriving after a later one, from
any source, is lost**, not reordered: accepted, since it is refused `Outside` and recorded with digest `None`, so each
loss shows in the session record. **Batch** determination: a later ADR; first estimates come by `Estimate` (OPM, OMM).
**Bits**: fixed-order f64 on static `SMatrix` (no `matrixmultiply`, ADR 0037), no FMA, correct `sqrt`, fixed iteration
counts.
```rust
// apsis_core::filter, a new module the lead declares. All Clone, Copy, Debug, PartialEq; the first two serde.
pub enum Measurement { // sigma: standard deviation, m, > 0; frame: the observation's
    Position { r: Vector3<f64>, sigma: f64 },                 // m, per axis
    Range { station: Vector6<f64>, range: f64, sigma: f64 } } // [s; w] m, m/s at reception; two-way, m
pub struct Observation { pub epoch: Epoch, pub frame: FrameId, pub measurement: Measurement } // reception, ET
pub struct Update { pub state: CartesianState, pub covariance: Covariance, pub nis: f64 }
#[derive(thiserror::Error)] pub enum UpdateError { Outlier { nis: f64 }, Covariance(#[from] CovarianceError) }
pub fn range(y: &Vector6<f64>, station: &Vector6<f64>) -> (f64, RowVector6<f64>); // h m, H
pub fn process_noise(q: f64, h: f64) -> Matrix6<f64>;                             // Q(h), SI
pub fn update(prior: &CartesianState, p: &Matrix6<f64>, m: &Measurement) -> Result<Update, UpdateError>; // M = 1, 3
impl Station { pub fn inertial(&self, ephemeris: &Ephemeris, frame: FrameId, epoch: Epoch) // access.rs; J2000 axes
    -> Result<Vector6<f64>, EphemerisError>; } // [R^T p + earth; omega x R^T p + earth'], R, omega from `rotation`
pub enum Input { Estimate(..), Schedule(Event), Cancel(Event), Observe(SpacecraftId, Observation) } // apsis_sim::twin
impl<'a> Twin<'a> { pub fn new(plan: Plan, forces: .., detectors: .., pairs: .., process_noise: &'a [f64]) -> Self;
    pub fn prior(&self, id: SpacecraftId, t: Epoch) -> Result<(World, Matrix6<f64>), RunError>; } // world at t, P-
// process_noise: q per spacecraft, m^2/s^3, empty: none; the session digests it with the physics.
pub enum RunError { /* ADR 0040's variants */ #[error(transparent)] Update(#[from] UpdateError) } // apsis_sim::run
impl Run<'_> { pub(crate) fn transition(&mut self, id: SpacecraftId, epoch: Epoch) // Phi_k, from the plan start;
    -> Result<Option<Matrix6<f64>>, RunError>; } // None without a covariance; epochs not decreasing
```
**Tests**: (a) `apsis-core/tests/filter.rs`: a fix on `tests/covariance.rs`'s prior, sigma 10 m, against a 40-digit
`mpmath` information form beside its CSV, 1e-12 of sqrt(P_ii P_jj); gates either side by an ulp; range H within 1e-4 of
differences; P+ symmetric in bits. (b) Orekit 13.1.9 two-way `Range`, benchmark orbit (6878 km, 51.6 deg, 2025-06-01),
Turin `GroundStation`, 60 s above 5 deg for a day, station PV in EME2000 per row (no EOP gap, ADR 0026): h within 1e-3 m
(a tau^2/2 < 2.1e-4 m), H 1e-4 relative. (c) Orekit `KalmanEstimator`, Cartesian, zero process noise, point mass, (d)'s
prior and ranges from Orekit: posteriors within 0.1 m, 1e-4 m/s, sigmas 1e-3 relative (H's 2.2e-5 on 1.4 km first
corrections; propagation 0.01 m, ADR 0043). (d) The prototype's case by `Observe`, 50 branches: mean end e^T P^-1 e (6
dof), mean NIS in two-sided 99% chi-square bands (Wilson-Hilferty), under 1% rejected, every end inside 3 sigma. (e)
`Observe` is `Estimate` of `update` on `prior`, bit for bit; refusals keep the digest. (f) `prior`, q = 1e-8, P0 1 m, 1
mm/s, point mass and J2, at 300, 6120, 21600 s against numpy RK4 (1 s) of dP/dt = A P + P A^T + G q G^T beside its CSV:
1e-3 of sqrt(P_ii P_jj); q = 0 gives the run's covariance bits. **Tasks** (owned, Rust lines), no new crate: 1 tests
(a), `filter_linear.{py,csv}` (180); 2 model `apsis-core/src/filter.rs`, `access.rs` (175); 3 (b) `apsis-io/tests/
orekit_range.rs`, `data/orekit_range.*` (90); 4 tests (d)-(f) `apsis-sim/tests/filter.rs`, `twin.rs`,
`data/lyapunov.{py,csv}` (230); 5 model `apsis-sim/src/twin.rs`, `run.rs` (110); 6 (c) `apsis-io/tests/
orekit_kalman.rs`, `data/orekit_kalman.*` (130). Order: 1-2 (a pair), 3, 4-5 (a pair), 6.

**Amendment: the other spacecraft at a restart** (T-0232's validation). The plan restarts at every accepted `Observe`
or `Estimate`, and a cut run's covariances are noise-free, so the spacecraft that were not updated would lose the noise
they had gathered since the old start: observing A every 30 s would cap B's noise at 30 s of it. At a restart at t every
other spacecraft with a covariance and q > 0 therefore takes its own `prior(j, t)` as its covariance; with q = 0 or no
entry its covariance is the cut run's, bit for bit as before.

## Why
Prototype `<scratch>/apsis-T-0222/proto/`, this update between `Twin::apply(Estimate)`s: 6878 km at 1.0005 circular
speed, 51.6 deg, point mass and J2 (truth = model, q = 0), DOP853 1e-12, 6 h; 45 N 7.5 E 300 m, uniform Earth spin, 5
deg mask; range every 30 s in view, sigma 5 m; prior 100 m, 0.1 m/s per axis, error drawn; `Draws::branch(2026, k)`.
Branch 0, 56 ranges, 3 passes, 1 rejected: **end position error 87.9 m against 3 sigma 138.7 m** (3 sqrt(tr P_rr));
**NIS mean 1.101 over 55 against 1** (95%: 0.66 to 1.41). 50 branches: mean end e^T P^-1 e 6.107 in [4.813, 7.337]; mean
NIS 0.9885 over 2792 in [0.9324, 1.0703]; 8 of 2800 rejected (0.27% expected); all ends inside 3 sigma. Same bits twice.
Geometric range: 45.4 m off. A 1 km, 1 m/s prior, 26 km at the first pass: the EKF fails (e^T P^-1 e 2.0e4). Process
noise (`../q/`), against Lyapunov by RK4, 1 s: unmapped Q(dt) off by 7.4e-4, 6.5e-2, 0.37 of sqrt(Q_ii Q_jj) at 30, 300,
900 s, position sigma 0.51 of it at 6120 s; mapped in pieces of 60, 30, 10 s, to 6 h: 2.9e-3, 7.4e-4, 8.2e-5.

## Rejected
- `adskalman` 0.18.0 (MIT, Apache-2.0): x+ our bits, P+ 3.9e-12 off but asymmetric (1206), S hidden. `nyx-space`: AGPL.
- UKF, alone or beside: 13 sigma-point runs per update for one run with Phi; its gain is km-level priors, batch's job.
- (I - K H) P: holds for the optimal K only, which an approximate H does not give; asymmetric, can lose definiteness.
- Q(t - start) unmapped: half the sigma after a gap. Q integrated in `run.rs`: every covariance run's bits change.
- Late data re-run from kept plans: plans kept per session and every later update redone, for no source yet.
- Range-rate: Doppler counts over an interval, a model of its own. Cd or Cr: a larger `Covariance`, Phi and snapshot.
