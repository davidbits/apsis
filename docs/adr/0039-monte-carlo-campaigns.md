# 0039. Monte Carlo campaigns and their results

Status: accepted
Date: 2026-12-12

## Decision
- **Campaign** (`apsis_sim::campaign`): branch k = 0..n forks at sample 0 of the nominal run (ADR 0035), runs as ADR
  0038 runs one. That plan has `covariance: None` on every spacecraft: no branch integrates Phi (ADR 0036).
- **Draws**: branch k reads `Draws::branch(seed, k)` (ADR 0037). All variations draw in declared order, then apply, each
  a fixed count even when its value changes nothing: State 6 normals (one `multivariate`, zero mean, L factored once),
  Pointing 2 `normal`s, the others 1. No value or map order moves a count: appending one keeps every earlier bit.
- **Sampled**, z standard normal: *State* + L z (m, m/s, state's frame) by new `displace` (amends ADR 0035: adds at
  t0, restarts and refuses as `configure`); *Scale* of Cd, Cr, dry mass or propellant (`configure`) and *Magnitude* of
  a delta-v or burn force (`cancel`, `schedule`): x0 `exp(sigma z)`; *Pointing* of either: d turned by hypot(a, b)
  toward a u1 + b u2, a, b = sigma z rad, u1 = unit(d x e), e the event axis least along d (first on ties), u2 = d x
  u1; *Start* of a burn: + sigma z s, to the ns. `libm` (`exp`, `sin`, `cos`) is in `apsis-sim` already, and only it
  needs it. Waiting: uniform, space weather (Phase 5), sensor noise (6). Never: maneuver epochs, `isp`, areas, gravity.
- **Events**: the `usize` of `Magnitude`, `Pointing`, `Start` is the global index in the nominal `Schedule::events()`
  (the `Event` names its spacecraft): where `spacecraft = "s", maneuver = i` (`burn = i`) lands after the epoch sort.
- **Failure**: the first k in ADR 0038's index-ordered results whose `apply` (a start moved to t0 or before, or past the
  end), run (overlapping burns) or output (not finite) fails ends the campaign: its `CampaignError`, no file, exit 1.
- **Outputs** of a branch: per spacecraft its end state (m, m/s, plan frame) and propellant (kg); per detector and
  spacecraft, and per pair, the first event in s after t0, NaN if none. With m inputs: 8 (m + o) + 48 B a branch.
- **Aggregates** of a column over its v non-NaN values, summed in k order: mean m = x_0 + sum(x_k - x_0) / v; sd,
  Pearson r and each spacecraft's 6 x 6 covariance two-pass about the means over v - 1; Hyndman-Fan type 7 quantiles
  on a `total_cmp` sort (p = 0, 1: min, max); sem = sd / sqrt(v), the mean's interval m +- 1.96 sem; fraction p = v / n
  (the detector fired), Wilson 95 %: (p + z^2/2n +- z sqrt(p (1 - p) / n + z^2/4n^2)) / (1 + z^2/n), z = 1.959963985.
- **Sensitivity**: r of every input with every output; blind to non-monotone, interaction and correlated-input effects.
- **Record**: both CSVs (ADR 0010) and stdout open with `#` lines: format version, frame, `GENERATOR`, seed, count,
  `snapshot::digest` of plan and physics, the variations' postcard SHA-256, t0, end, forces and integrator as JSON, "no
  process noise (ADR 0036)", "|r| < 3/sqrt(n) is noise", what is not varied. Stdout adds the means and covariances.
```rust
pub enum Scale { Cd, Cr, DryMass, Propellant } pub struct Campaign { pub seed: u64, pub variations: Vec<Variation> }
pub enum Variation { State(SpacecraftId, Covariance), Scale(SpacecraftId, Scale, f64), Magnitude(usize, f64),
    Pointing(usize, f64), Start(usize, f64) } // f64: sigma > 0; inputs dy[6], factor, factor, a and b, s
pub struct Outcome { pub inputs: Vec<f64>, pub outputs: Vec<f64> } // one branch
pub struct Statistics { pub valid: u64, pub mean: f64, pub sd: f64, pub quantiles: [f64; 9], pub fraction: [f64; 3],
    pub correlation: Vec<f64> } // p = 0, .01, .05, .25, .5, .75, .95, .99, 1; v / n, Wilson low, high; per input
pub struct Summary { pub columns: Vec<Statistics>, pub covariance: Vec<Matrix6<f64>> } // [i]: SpacecraftId(i)
pub fn summarize(outcomes: &[Outcome], spacecraft: usize) -> Summary; // not outcomes.len(): outputs 7i..7i+6 are i's
pub enum CampaignError { Branch(u64, BranchError), Run(u64, RunError), NotFinite(u64) } // thiserror; k first
impl Campaign { pub fn apply(&self, k: u64, s: &Schedule, at: &World, b: &mut Branch<'_>)
    -> Result<Vec<f64>, BranchError>; } // draws, then displace, configure, cancel and schedule; the inputs
pub fn record(run: Run<'_>, events: &[(SpacecraftId, u32)]) -> Result<Vec<f64>, RunError>; // the outputs
impl Branch<'_> { pub fn displace(&mut self, id: SpacecraftId, by: &Vector6<f64>) -> Result<(), BranchError>; }
pub fn write_csv(branches: impl Write, summary: impl Write, s: &Scenario, c: &Campaign, o: &[Outcome], m: &Summary)
    -> Result<(), TrajectoryError>; // apsis_io::campaign; Scenario.campaign: Option<Campaign>; snapshot::digest pub
```
```toml
[monte_carlo] # optional, SCHEMA 2 (ADR 0024); refused: --runs 0 or no table. At variations[i].<key>, as noted:
seed = 2026   # required. [[spacecraft]] covariance: 6 rows of 6, m^2, m^2/s, m^2/s^2; symmetric bitwise, pos. definite
variations = [ { spacecraft = "s", vary = "state" },  # in order; unknown target; a vary it lacks or repeated on it
  { spacecraft = "s", vary = "drag_coefficient", sigma = 0.1 }, # radiation_coefficient, dry_mass, propellant; no area
  { spacecraft = "s", maneuver = 0, vary = "pointing", sigma_deg = 0.5 }, # magnitude; burn = i; zero vector; at t0
  { spacecraft = "s", burn = 0, vary = "start", sigma_s = 2.0 } ] # sigma not finite and > 0 or not in its unit
# apsis predict <scenario> --hours <h> --out <f.csv|.bin>    # as run; <stem>.covariance.csv: et_ns,spacecraft,c11..c66
# apsis monte-carlo <scenario> --runs <n> --out runs/leo.csv [--threads <t>]   # and runs/leo.summary.csv; columns:
# branch,s.dx_m,..,s.dvz_m_s,s.drag_coefficient,s.maneuver0.pointing_a_rad,..,s.x_m,..,s.propellant_kg,s.umbra.first_s
# column,valid,mean,sd,sem,q0,q0.01,..,q1,fraction,fraction_low,fraction_high,r_s.dx_m,..   (a row an output)
```
**Tests**: two-body, 6878 km, DOP853 1e-12, a period, `state` of ADR 0037's covariance, n = 1e4, C = Phi P Phi^T, y
nominal: |S_ij - C_ij| < 5 sqrt((C_ii C_jj + C_ij^2) / (n - 1)) (Wishart), |m_i - y_i| < 5 sqrt(C_ii / n); Mahalanobis
d^2 to y against chi^2_6, 1 - e^(-x/2) (1 + x/2 + x^2/8): KS sqrt(n) D < 1.949 (alpha 0.001). A 1000-row `summarize`
against `numpy` `mean`, `std(ddof=1)`, `cov(ddof=1)`, `quantile`, `corrcoef`, 40-digit `mpmath` Wilson: 1e-13 relative.
Branch 0 by hand, bitwise; appending keeps earlier inputs; 1 and 8 threads, a repeat: same bits, bytes; each refusal.
**Tasks** (owned files, Rust lines, after), `apsis-sim` unless named: T1 `src/branch.rs`, `tests/branch.rs`, 60, ADR
0035's; T2 `tests/campaign.rs`, `tests/data/summary_*`, 200, T1; T3 `src/campaign.rs`, `src/lib.rs`, 150, T2; T4
`src/campaign.rs` (`summarize`), 120, T3; T5 `apsis-io` `src/scenario.rs`, `tests/scenario.rs`, `apsis-sim`
`src/snapshot.rs`, 200, T3; T6 `apsis-io` `src/campaign.rs`, `src/lib.rs`, `tests/campaign.rs`, 150, T4, T5; T7
`tests/monte_carlo.rs`, 150, T4, ADRs 0036, 0038; T8 `apsis-cli` `src/lib.rs`, `tests/monte_carlo.rs`, 250, T6, T7.

## Why
- Rule 2, `BRIEF.md` 10. Shifted by x_0, a 1e6-term sum errs by 2e-10 sigma (Higham 4.2); unshifted, 8e-4 m on 7e6 m.
- Pearson r: no extra run, global over the spread sampled, computed in the covariance's pass.
- Type 7: `numpy.quantile`'s and R's default, so the reference and users' own tools agree with the file.

## Rejected
- `statrs` 0.19.1 (MIT): type 8 by in-place selection, no Wilson. Kahan summation: the shift already suffices.
- 1 + sigma z: non-positive in 0.3 of 1e6 branches at sigma 0.2. Truncation by rejection: value-dependent draw counts.
- One-at-a-time finite differences: 2m extra runs, local at the nominal, blind to the spread actually sampled.
