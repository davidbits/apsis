# 0039. Monte Carlo campaigns and their results

Status: accepted
Date: 2026-12-12

## Decision
A **campaign** (`apsis_sim::campaign`) forks branch k = 0..n at sample 0 of the nominal run (ADR 0035), runs them as ADR
0038 does and, per variation **in declared order**, reads from `Draws::branch(seed, k)` (ADR 0037) `u64`s counted by its
variant, never by a value or map order: appending one keeps earlier bits. **Sampled**, z normal: *state* + L z, L of the
spacecraft's `Covariance` in its state's frame, by new `displace`; *scale* of Cd, Cr, dry mass, propellant (`configure`)
and *magnitude* of a delta-v or burn force: factor `exp(sigma z)` (log-normal: stays positive); *pointing* of either: d
turned by hypot(a, b) toward a u1 + b u2, a, b = sigma z rad, u1 = unit(d x e), e the axis least along d, u2 = d x u1;
*start* of a burn: + sigma z s, to the ns; events by `cancel`, `schedule`; `libm` `exp`, `sin`, `cos`. Uniform, space
weather (Phase 5), sensor noise (6) wait. Branches carry no covariance; the lowest failing k stops all. **Outputs**:
each spacecraft's end state (plan frame), propellant; each detector's and pair's first event, s after t0 (NaN: none):
8 (m + o) + 48 B a branch. **Aggregates** of a column over its v non-NaN values in k order: mean x_0 + sum(x_k - x_0) /
v; sd, Pearson r, each spacecraft's 6 x 6 covariance two-pass, v - 1; quantiles Hyndman-Fan 7 (numpy `linear`); sem sd
/ sqrt(v); fraction v / n (the detector fired), Wilson 95 %. **Sensitivity**: r of each input with each output; blind
to non-monotone and interaction effects and to which correlated input acts. CSVs (ADR 0010) and stdout open with `#`
lines: format, frame, `GENERATOR`, seed, count, plan digest, variations' SHA-256, t0, end, forces, integrator (JSON),
"no process noise (ADR 0036)", "|r| < 3/sqrt(n) is noise", what is not varied; stdout adds means and covariances.
```rust
pub enum Scale { Cd, Cr, DryMass, Propellant } pub struct Campaign { pub seed: u64, pub variations: Vec<Variation> }
pub enum Variation { State(SpacecraftId, Covariance), Scale(SpacecraftId, Scale, f64), Magnitude(usize, f64),
    Pointing(usize, f64), Start(usize, f64) } // sigma > 0; inputs dy[6], factor, factor, a b, s; Schedule::events
pub struct Statistics { pub valid: u64, pub mean: f64, pub sd: f64, pub quantiles: [f64; 9], pub fraction: [f64; 3],
    pub correlation: Vec<f64> } // p = 0, .01, .05, .25, .5, .75, .95, .99, 1; v / n, Wilson low, high; per input
pub struct Summary { pub columns: Vec<Statistics>, pub covariance: Vec<Matrix6<f64>> } // [i]: SpacecraftId(i)
pub struct Outcome { pub inputs: Vec<f64>, pub outputs: Vec<f64> } pub fn summarize(o: &[Outcome], n: usize) -> Summary;
pub enum CampaignError { Branch(u64, BranchError), Run(u64, RunError), NotFinite(u64) } // thiserror; k first
impl Campaign { pub fn apply(&self, k: u64, s: &Schedule, w: &World, b: &mut Branch) -> Result<Vec<f64>, BranchError>; }
pub fn record(run: Run<'_>, events: &[(SpacecraftId, u32)]) -> Result<Vec<f64>, RunError>; // the outputs
impl Branch<'_> { pub fn displace(&mut self, id: SpacecraftId, by: &Vector6<f64>) -> Result<(), BranchError>; } // 0035
pub fn write_csv(branches: impl Write, summary: impl Write, s: &Scenario, c: &Campaign, o: &[Outcome], m: &Summary)
    -> Result<(), TrajectoryError>; // apsis_io::campaign; Scenario.campaign: Option<Campaign>; snapshot::digest pub
```
```toml
[monte_carlo] # optional, SCHEMA 2 (ADR 0024); count: --runs. Refused at monte_carlo.variations[i].<key>, as follows
seed = 2026   # required. [[spacecraft]] covariance = 6 rows of 6, m^2, m^2/s, m^2/s^2, state's frame; `predict` too
variations = [ { spacecraft = "s", vary = "state" },  # in order; an unknown target, or a vary it lacks or repeated
  { spacecraft = "s", vary = "drag_coefficient", sigma = 0.1 }, # radiation_coefficient, dry_mass, propellant; no area
  { spacecraft = "s", maneuver = 0, vary = "pointing", sigma_deg = 0.5 }, # magnitude; burn = i; zero vector; at t0
  { spacecraft = "s", burn = 0, vary = "start", sigma_s = 2.0 } ] # sigma not finite, > 0, its unit; P not SPD
# apsis predict <scenario> --hours <h> --out <f.csv|.bin>    # as run; <stem>.covariance.csv: et_ns,spacecraft,c11..c66
# apsis monte-carlo <scenario> --runs <n> --out runs/leo.csv [--threads <t>]   # and runs/leo.summary.csv; columns:
# branch,s.dx_m,..,s.dvz_m_s,s.drag_coefficient,s.maneuver0.pointing_a_rad,..,s.x_m,..,s.propellant_kg,s.umbra.first_s
# column,valid,mean,sd,sem,q0,q0.01,..,q1,fraction,fraction_low,fraction_high,r_s.dx_m,..   (a row an output)
```
**Tests**: two-body LEO, a period, ADR 0037's covariance, n = 1e4: each S_ij within 5 sqrt((C_ii C_jj + C_ij^2) / (n -
1)) of C = Phi P Phi^T, each mean within 5 sqrt(C_ii / n) of the nominal y; Mahalanobis d^2 to y against chi^2_6 = 1 -
e^(-x/2) (1 + x/2 + x^2/8), KS sqrt(n) D < 1.949 (alpha 0.001); `summarize` against numpy and `mpmath`, 1e-13; branch
0 by hand, bitwise; appending; 1 and 8 threads, a repeat: same bytes; refusals. **Tasks** (Rust lines): `branch.rs`,
`tests/branch.rs` (60); `tests/campaign.rs`, data (200); `campaign.rs`, `lib.rs` (250); `apsis-io` `scenario.rs`,
`campaign.rs`, `lib.rs`, `snapshot.rs` (280); after ADRs 0036, 0038: `tests/monte_carlo.rs` (150), `apsis-cli` (250).

## Why
Rule 2, `BRIEF.md` 10. Shifted by x_0, a 1e6-term sum errs by 2e-10 sigma (Higham 4.2); unshifted, 8e-4 m on 7e6 m.

## Rejected
- `statrs` 0.19.1: type 8, in place, no Wilson. One-at-a-time differences: local. Normal factors: can go negative.
