# 0045. Measurement models and filters

Status: accepted
Date: 2026-12-12

## Decision
**Measurements**, two. A position fix (GNSS, given in the orbit's frame): h = r, H = [I 0], R = sigma^2 I3. A two-way
station range received at the epoch, R = sigma^2, **with light time**: downleg c tau_d = |r - v tau_d - s|, bounce
r_b = r - v tau_d, upleg c tau_u = |r_b - s + w (tau_d + tau_u)|, each three fixed-point steps from 0 (contraction
|rho'|/c < 3e-5: under 1e-15 s left); h = c (tau_d + tau_u) / 2; H analytic, [g^T, -tau_d g^T], g the mean of the
downleg and upleg unit lines of sight, d tau/dx neglected (relative rho'/c). The station's [s; w] at reception rides in
the observation, made at the boundary by `Station::inertial`; extrapolating it linearly to emission costs 1.5e-5 m.
**Filter**: EKF only, on the 6 orbit components (`Covariance` stays 21 values), own code on `nalgebra` static
matrices: S = H P H^T + R, nu = z - h(x), NIS = nu^T S^-1 nu by `Cholesky` of S; NIS above the gate, chi-square at
0.9973 (3 sigma), 9.0 for a range and 14.156 for a fix, is `Outlier`. Else K = P H^T S^-1, x+ = x + K nu, **Joseph**
P+ = (I - K H) P (I - K H)^T + K R K^T (right for any K, ours from an approximate H; a sum of two
congruences, robust to rounding), stored `Covariance::new(&((P+ + P+^T) * 0.5))`: mirror bits differ; a + b = b + a.
**Process noise**: white acceleration of spectral density q per spacecraft, m^2/s^3, isotropic, dt = t - plan start,
s (Bar-Shalom, Li, Kirubarajan 2001, 6.2.2): Q = q [dt^3/3 I3, dt^2/2 I3; dt^2/2 I3, dt I3], added **in the twin
only**: P- = Phi P0 Phi^T (the run's, ADR 0036) + Q. Samples and forks stay noise-free `Predicted`. **Twin**:
`Observe(id, z)` at t is `Estimate`'s path: the plan cut at t gives id's prior, the update replaces its orbit and
covariance, the plan restarts there. Refused, plan unchanged: t before the plan start, `Outside` (no kept plans: ADR
0044's reorder window orders inputs first); another frame or no covariance, `Spacecraft`; an outlier, `Update(Outlier
{ nis })`, recorded as every refusal, digest `None` (ADR 0040). **Batch** determination: a later ADR; first estimates
come by `Estimate` (OPM, OMM; ADR 0041, 0042). **Bits**: fixed-order f64 on static `SMatrix` (no `matrixmultiply`, ADR
0037), no FMA contraction, correctly rounded `sqrt`, fixed iteration counts.
```rust
// apsis_core::filter, a new module the lead declares. All Clone, Copy, Debug, PartialEq; the first two serde.
pub enum Measurement { // sigma: standard deviation, m, > 0; frame: the observation's
    Position { r: Vector3<f64>, sigma: f64 },                 // m, per axis
    Range { station: Vector6<f64>, range: f64, sigma: f64 } } // [s; w] m, m/s at reception; two-way, m
pub struct Observation { pub epoch: Epoch, pub frame: FrameId, pub measurement: Measurement } // reception, ET
pub struct Update { pub state: CartesianState, pub covariance: Covariance, pub nis: f64 }
#[derive(thiserror::Error)] pub enum UpdateError { Outlier { nis: f64 }, Covariance(#[from] CovarianceError) }
pub fn range(y: &Vector6<f64>, station: &Vector6<f64>) -> (f64, RowVector6<f64>); // h m, H
pub fn process_noise(q: f64, dt: f64) -> Matrix6<f64>;                            // Q, SI
pub fn update(prior: &CartesianState, p: &Matrix6<f64>, m: &Measurement) -> Result<Update, UpdateError>; // M = 1, 3
impl Station { pub fn inertial(&self, ephemeris: &Ephemeris, frame: FrameId, epoch: Epoch) // access.rs; J2000 axes
    -> Result<Vector6<f64>, EphemerisError>; } // [R^T p + earth; omega x R^T p + earth'], R, omega from `rotation`
pub enum Input { Estimate(..), Schedule(Event), Cancel(Event), Observe(SpacecraftId, Observation) } // apsis_sim::twin
impl<'a> Twin<'a> { pub fn new(plan: Plan, forces: .., detectors: .., pairs: .., process_noise: &'a [f64]) -> Self; }
// q per spacecraft, m^2/s^3, empty: none (the session digests it with the physics). RunError gains Update(UpdateError).
```
**Tests**: (a) `apsis-core/tests/filter.rs`: a fix on `tests/covariance.rs`'s correlated prior (100 m, 0.1 m/s,
0.4^|i-j|), sigma 10 m, against a 40-digit `mpmath` information-form script beside its CSV, 1e-12 of sqrt(P_ii P_jj);
Q against Bar-Shalom's matrix, 1e-15 relative; gates 9.0 and 14.156 either side by an ulp; range H within 1e-4 of
central differences; P+ symmetric in bits. (b) Orekit 13.1.9 `Range` (two-way) on the benchmark orbit (6878 km, 51.6
deg, 2025-06-01) seen from Turin (`GroundStation`, WGS 84), 60 s above 5 deg over a day, its station PV in EME2000
written beside each row so EOP cannot differ (ADR 0026): h within 1e-3 m (it shifts Keplerian-ly through tau, we
linearly: a tau^2/2 under 2.1e-4 m), H within 1e-4 relative (2.2e-5 neglected). (c) Orekit `KalmanEstimator`,
Cartesian, zero `ConstantProcessNoise`, point mass, the prototype's ranges from Orekit's seeded generator, the same
prior: each posterior within 0.1 m, 1e-4 m/s, sigmas 1e-3 relative (2.2e-5 of H on 1.4 km first corrections, 0.03 m;
propagation 0.01 m, ADR 0043). (d) The prototype's case by `Observe`, 50 branches: mean end e^T P^-1 e (6 dof), mean
NIS inside two-sided 99% chi-square bands (Wilson-Hilferty, within 1e-3 of exact here), under 1% rejected, every end
inside 3 sigma. (e) `Observe` is `Estimate` of `update` on the cut prior plus Q, bit for bit; refusals keep the digest.
**Tasks** (owned, Rust lines), no new crate: 1 tests (a), `filter_linear.{py,csv}` (180); 2 model `apsis-core/src/
filter.rs`, `access.rs` (175); 3 (b) `apsis-io/tests/orekit_range.rs`, `data/orekit_range.*` (90); 4 tests (d), (e)
`apsis-sim/tests/filter.rs`, `twin.rs` (200); 5 model `apsis-sim/src/twin.rs`, `run.rs` (80); 6 (c) `apsis-io/tests/
orekit_kalman.rs`, `data/orekit_kalman.*` (130). Order: 1-2 (a pair), 3, 4-5 (a pair), 6.

## Why
Telemetry corrects the twin (`BRIEF.md` 8, Phase 5). Prototype `<scratch>/apsis-T-0222/proto/`, release, this update
between `Twin::apply(Estimate)`s (`Observe`'s path): 6878 km at 1.0005 circular speed, 51.6 deg, point mass and J2
(truth is the model, q = 0), DOP853 1e-12, 6 h; 45 N 7.5 E 300 m on a uniformly turning Earth, 5 deg mask; range every
30 s in view, sigma 5 m; prior 100 m, 0.1 m/s per axis, its error drawn; `Draws::branch(2026, k)`. Branch 0, 56 ranges
in 3 passes, 1 rejected: **end position error 87.9 m against 3 sigma 138.7 m** (3 sqrt(tr P_rr)), e^T P^-1 e 11.7 (99%:
16.8); **NIS mean 1.101 over 55 against 1** (95%: 0.662 to 1.407). 50 branches: mean end e^T P^-1 e 6.107 in [4.813,
7.337]; mean NIS 0.9885 over 2792 in [0.9324, 1.0703]; 8 of 2800 rejected (0.29%, 0.27% expected); all ends inside 3
sigma. Same bits twice; 11.4 ms an arc. Geometric range is up to 45.4 m off (9 sigma). Joseph's P+ had unequal
mirrored bits in 1204 entries. A 1 km, 1 m/s prior is 26 km at the first pass: the EKF fails (e^T P^-1 e 2.0e4).

## Rejected
- `adskalman` 0.18.0 (MIT OR Apache-2.0, `nalgebra` ^0.35), run beside ours: equal x+ bits, P+ within 3.9e-12, but
  P+ unequal in bits (1206 entries: `Covariance::new` refuses), S and nu hidden (the gate redoes them), a 4-method
  trait per measurement around five lines. `nyx-space`: AGPL.
- UKF, alone or beside: 13 sigma-point runs per update for one run with Phi; its gain is km-level priors, batch's job.
- (I - K H) P: holds for the optimal K only, which an approximate H does not give; asymmetric, can lose definiteness.
- Q in `run.rs`: changes every covariance run's bits; unmapped by Phi, Q(dt) is wrong over a 6 h horizon.
- Late data re-run from kept plans: memory per session, and a second ordering beside ADR 0044's window.
- Range-rate: Doppler counts over an interval, a model of its own. Cd or Cr: a larger `Covariance`, Phi and snapshot.
