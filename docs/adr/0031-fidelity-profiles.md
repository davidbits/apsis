# 0031. Fidelity profiles

Status: accepted
Date: 2026-12-09

## Decision
A fidelity profile is a named pair of a force list and an integrator (method, tolerances, `max_steps`) in the scenario
file; Apsis ships no built-in names. The top-level `forces` and `integrator` stay required and are the profile
`default`; an optional `profiles` array adds others, each with both keys, no inheritance. A spacecraft's optional
`profile` names one, else `default`, so a file with neither key means what it does today: every shipped scenario parses
unchanged, `SCHEMA` stays 2 (ADR 0024). Per spacecraft the force list may differ (`Scenario::forces` is per spacecraft
already) and so may the integrator, which today cannot: `Plan::integrator` (`apsis-sim` `run.rs`) is one `Integrator`
that `restore` gives every `Track`'s `Propagator::restore`. Tracks are independent, so it moves into `SpacecraftConfig`
(`world.rs`) and `restore` takes the track's; nothing else in `Run` changes. Centre, frame, epoch, output step,
ephemeris and detectors stay scenario-wide. The digest covers each spacecraft's resolved force terms and integrator,
never a name, so files that resolve alike are one plan. Two digested encodings change, the `Plan`'s (`integrator`
moves into each `SpacecraftConfig`) and `Physics`' (`forces[i]` is `SpacecraftId(i)`'s list); the `RunCheckpoint`
body does not. A plain file's digest changes too: snapshot `VERSION` bumps once, to the next free number at merge.
```toml
forces = ["point_mass", { third_body = 10 }, { third_body = 301 }]        # profile `default`, required as today
integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }  # `default`'s integrator, required as today
profiles = [  # optional; name unique, [A-Za-z0-9_-]+, not `default`; forces and integrator both required
  { name = "survey", forces = ["point_mass", { gravity_field = { degree = 2, order = 0 } }],
    integrator.dopri5 = { rtol = 1e-9, atol = 1e-6, max_steps = 100_000 } },
  { name = "precise", forces = ["point_mass", { gravity_field = { degree = 70 } }, { third_body = 10 },
    { third_body = 301 }, { drag = { model = "exponential" } }],
    integrator.dop853 = { rtol = 1e-13, atol = 1e-13, max_steps = 1_000_000 } }]
[[spacecraft]]           # name, masses and state as today
profile = "precise"      # optional; absent means `default`. Area keys follow this spacecraft's own list:
drag_coefficient = 2.2   # both drag keys required because `precise` has drag; with profile = "survey" refused
drag_area_m2 = 10.0
# scenarios/leo-24h.toml has neither key: its spacecraft resolves to `default`, ["point_mass"] and its dop853.
```
Refusals: `profiles[i].name` repeated, `default` or not `[A-Za-z0-9_-]+`; an unknown profile key (serde, at its line).
`profiles[i].forces[j]` and `profiles[i].integrator.<control>` get the checks `forces[j]` and `integrator.<control>` get
today, needing no spacecraft: every profile, used or not. Per spacecraft, so never for an unused profile (built for
nobody, not digested): `spacecraft[n].profile` naming no profile; `spacecraft[n].drag_*`, `.radiation_*` required when
its list has the force, else refused. `Physics::datasets` lists the field's dataset if any resolved list has one.
```rust
pub struct SpacecraftConfig { pub name: String, pub dry_mass: f64, pub drag: Option<DragArea>, // apsis_sim::world
    pub radiation: Option<RadiationArea>, pub integrator: Integrator } // Plan (run.rs) loses `integrator`
pub struct Physics { pub forces: Vec<Vec<ForceTerm>>, pub datasets: Vec<String>, pub detectors: Vec<DetectorTerm> }
```

## Why
BRIEF lines 73, 244, 626: a constellation must not pay full dynamics per spacecraft. A LEO day (ADR 0025, 0027, 0028):
point mass 0.44 ms, J2 12.6, 70 x 70 156.5, drag 29 against 1.0, SRP 37.5 to 66. A track is independent of the world
(`run.rs` module doc): profiles add no physics, no external reference is needed. Reference, bit for bit: each shipped
scenario against its copy with the top-level pair as a profile on every spacecraft; spacecraft i of a mixed file against
a one-spacecraft file with its profile at top level; renamed or reordered profiles: equal digests, snapshots resume.

## Rejected
- Built-in `low`, `medium`, `high`: a list depends on the centre, datasets and area keys (an Earth `high` with 70 x 70,
  drag and SRP is refused by `lunar-orbit` and `mars-cruise`); a name redefined by a build changes a file.
- `[profiles.<name>]` tables: serde's map keeps the last of a repeated JSON key silently (TOML refuses it), so a JSON
  twin could differ; the array matches `stations` and `spacecraft` and gives `profiles[i]` keys.
- A top-level `profile = "<name>"`: a second way to write the default. Inheriting top-level keys: a merge rule for one
  line. Names in the digest: a rename refuses a snapshot of the same physics. Unused profiles refused: a switch deletes.
- `Option<Integrator>` overrides: two places for one setting. `Vec<Integrator>` in `Plan`: a length check `World::new`
  makes for config already. Detectors per profile: they change no trajectory.
