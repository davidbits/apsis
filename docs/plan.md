# Plan

The lead keeps this file current: update it after every merge.

## Done

- Tooling: workspace, `xtask` gate and merge train, hooks, agents, skills.
- T-0001: `crates/apsis-core` scaffolded (empty lib, lowest layer in `layers.toml`); workspace members include `crates/*`. Dry run of the dispatch loop.

## Next

1. **ADR: crate layout and layering** (`architect`). Start from `BRIEF.md` sections 17, 18 and 20; adopt it
   only if nothing simpler scales. Output: the ADR, then the lead fills in `layers.toml`.
2. **ADR: ODE integration** (`architect`). Needs RK4, adaptive Dormand-Prince, dense output and event
   detection (eclipse, burn start and stop, sphere-of-influence change). Prototype candidates on a Kepler orbit.
3. **ADR: ephemeris, frames and time** (`architect`). Boundary between `anise`, `hifitime` and `satkit`;
   one owner per concern.
4. **First vertical slice** (`BRIEF.md` section 20): load a scenario, propagate 24 h, execute a scheduled
   maneuver, export the trajectory, validate against a reference, benchmark. Reference tests come before each model.

## Open tooling decisions

- **Mutation testing as a gate.** `cargo xtask mutants` is advisory today: workers run it before `DONE`. A trial
  on a weak test caught it (9 arithmetic mutants missed) and also flagged one equivalent mutant (`>` against
  `>=` on a tie). After the first numerical task, decide whether to move it into `cargo xtask verify`, with
  equivalent mutants excluded in `.cargo/mutants.toml`.

## Dependency findings (checked 2026-12-08; inputs to the ADRs)

| Crate | Finding |
|---|---|
| `ode_solvers` | RK4, DOPRI5, DOP853; no event detection. Candidates: `diffsol`, `differential-equations`. |
| `anise` | SPK, BPC, PCK, FK; MPL-2.0. 0.10 is stable, 1.0 is beta: pin 0.10. |
| `hifitime` | Active, MPL-2.0. |
| `satkit` | MIT/Apache. SGP4, NRLMSISE-00, IERS EOP, frames; gravity to degree and order 70 only. |
| `nyx-space` | AGPL-3.0: banned in `deny.toml`. |
| `bincode` | Discontinued: banned. Use `postcard` with a version header for checkpoints. |
| `rand` | No cross-version stream guarantee: pin `rand_chacha` exactly and name the generator. |
| `ccsds-ndm` | The only broad CCSDS ODM parser; version 0.0.x, test before trusting. |
| `nalgebra`, `rayon`, `tokio`, `serde`, `clap`, `proptest`, `approx`, `criterion` | Active; usable as the brief suggests. |
