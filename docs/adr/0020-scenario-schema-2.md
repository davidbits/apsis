# 0020. Scenario schema 2

Status: accepted
Date: 2026-12-08

## Decision
`SCHEMA = 2`; ADR 0009 holds otherwise (strict mirror, unknown keys rejected at their line, checks per spacecraft keyed
`spacecraft[i].<key>`). One start epoch (ADR 0015); `spacecraft[i]` is `SpacecraftId(i)` with masses, state and own
events, default none; one `forces` list, in order, for every spacecraft (burns are events, ADR 0016). `ephemeris` names
`Ephemeris::load`'s kernels and GM file in `datasets.toml`; a name `dataset::locate` refuses (unknown, missing: run
`cargo xtask fetch`, mismatched) fails `load`, no download; with it the central GM is `Ephemeris::gm` and `mu_m3_s2` an
error (ADR 0008). Any `schema` but 2, schema 1 included, is a `Version` error; `scenarios/` and fixtures migrate in one
commit. `apsis-io` depends on `apsis-sim`: `load` builds the `Plan` and forces, then `Run::new` on a clone, so `apsis
validate` (`ok <path>`, errors on stderr) accepts what `run` starts. `.json` is JSON, `.toml` TOML, else an error. New
checks: no spacecraft; a name repeated or not `[A-Za-z0-9_-]+`; dry mass, burn duration, `isp_s`, thrust not positive,
propellant negative (or any not finite); a burn outside the run or overlapping; a third body without `ephemeris`, at the
centre or uncovered at start or end (`forces[i]`); `point_mass` or Keplerian without a GM.

```toml
schema = 2
epoch_utc = "2025-06-01T12:00:00Z"      # every initial state is at this epoch
duration_s = 604800.0                   # ET (TDB) seconds, as are all durations
output_step_s = 600.0
frame_orientation = 1                   # J2000; the frame centre is the central body
central_body = { naif_id = 399 }        # mu_m3_s2 only without `ephemeris`
forces = ["point_mass", { third_body = 10 }, { third_body = 301 }]  # for every spacecraft, summed in this order
ephemeris = { kernels = ["de440s"], gm = "gm_de440" }                # datasets.toml names, never paths
integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }
spacecraft = [{ name = "geo-a", dry_mass_kg = 1500.0, propellant_mass_kg = 300.0, initial_state.cartesian = {
      position_m = [42164137.0, 0.0, 0.0], velocity_m_s = [0.0, 3074.6599, 0.0] },  # or keplerian, as schema 1
    maneuvers = [{ epoch_utc = "2025-06-02T00:00:00Z", axes = "rtn", delta_v_m_s = [0.0, 0.5, 0.0] }],
    burns = [{ start_utc = "2025-06-03T00:00:00Z", duration_s = 1200.0, axes = "rtn", thrust_n = [0.0, 0.0, 10.0],
      isp_s = 300.0 }] },
  { name = "geo-b", dry_mass_kg = 2000.0, propellant_mass_kg = 0.0, initial_state.cartesian = {
      position_m = [-42164137.0, 0.0, 0.0], velocity_m_s = [0.0, -3074.6599, 0.0] } }]
```

```rust
pub enum Format { Toml, Json } // load(path): by extension; parse(text, Format) -> Result<Scenario, ScenarioError>
pub struct Scenario { pub plan: Plan, pub forces: Vec<Vec<Box<dyn ForceModel>>>, // forces[i]: SpacecraftId(i)
    pub mu: Option<f64> } // central GM, m^3/s^2; None for a centre without one (the SSB). Not Debug, Clone or Eq
pub enum ScenarioError { /* ADR 0009's, and */ Json(serde_json::Error), Extension(PathBuf),
    Ephemeris(EphemerisError), Run(RunError) } // the mirror is private; a burn is Event::Burn(id, FiniteBurn)
```

JSON now: `serde_json = { version = "=1.0.157", features = ["float_roundtrip"] }` (MIT OR Apache-2.0, in `Cargo.lock`
already: 0 crates added). Call sites: root and `apsis-io` `Cargo.toml`; `apsis-io` `scenario.rs` and its test;
`scenarios/leo-24h.toml`; `apsis-cli` `lib.rs` (`run`: `Run::new(s.plan, &s.forces)`, spacecraft `n` to `--out` with
`.n` before the extension, a `final n` line each; `OFF_STEP`) and `tests/slice.rs`.

## Why
Prototype `/home/davidyoung/claude-scratch/apsis-T-0062/`: the example, its `[[spacecraft]]` form and a JSON twin parse
to equal mirrors and build a `Plan` `Run::new` accepts. Unknown key: TOML ``line 25, column 1 ... unknown field
`drymass_kg`, expected one of ...``, JSON ``... at line 24 column 41``; schema 1: `schema 1 is not supported: this
build reads schema 2`; empty cache: ``dataset `de440s` not found at ...: run `cargo xtask fetch` ``; a run to
2150-01-28 fails coverage. Of 10^6 random doubles as shortest decimals `serde_json` misreads 296 575 (12 307 of the
64 650 in 1e-20..1e20), `float_roundtrip` and `toml` none: without it a JSON twin is another scenario.

## Rejected
- Schema 1 reader: a second mirror for one file. Flat `datasets`: roles guessed. Plan built by the CLI: no `Run::new`.
