# 0001. Crate layout and layering

Status: accepted
Date: 2026-12-08

## Decision

Six crates, layered by the dependencies each may carry. `layers.toml`:

```toml
layers = [["apsis-core"], ["apsis-sim"], ["apsis-io"], ["apsis-net"], ["apsis-cli", "apsis-viewer"]]
```

| Crate | Owns | Created |
|---|---|---|
| `crates/apsis-core` | All physics as pure functions over immutable data: units, time, frames, states and elements, ephemerides, integrators, propagators (two-body, numerical, SGP4), force models, Earth and space environment, maneuvers and Lambert, STM and covariance, measurement models and filters, 6-DOF, vehicle and subsystem models, ascent guidance. No async, network, rendering or file-format crate. | exists |
| `crates/apsis-sim` | Authoritative mutable state: world and entities, clock, event scheduler, mission events, snapshot, restore and their checkpoint serialisation (`postcard`), replay, branching prediction, Monte Carlo and sensitivity (`rayon`, `rand_chacha`), reconciliation of the live estimate, constraints, fidelity profiles, optimisation. | Phase 1 |
| `crates/apsis-io` | Files, synchronous only: scenario schema (TOML, JSON, YAML), trajectory export (CSV, binary), dataset manifests and SHA-256 checks, CCSDS messages, data files Apsis parses itself. | Phase 1 |
| `crates/apsis-net` | The only async and network crate (`tokio`, `reqwest`, `tonic`, `prost`): telemetry ingestion, catalogue download, gRPC service. | Phase 5 |
| `apps/apsis-cli` | The `apsis` binary (`run`, `validate`, `predict`, `monte-carlo`, `serve`) and end-to-end tests. | Phase 1 |
| `apps/apsis-viewer` | Bevy and `egui` viewer, a separate binary so the CLI never builds Bevy. | Phase 7 |

Sibling ADRs decide how, not where: ODE integration (0002), ephemeris, frames and time (0003), units and state
representation (0004) all live in `apsis-core`. Reference tests, fixtures and Criterion benchmarks live in the
crate of the code they test. The first crate in `apps/` adds `apps/*` to the workspace members.

Phase 1 items, one crate each:
- `apsis-core`: core types, time, frames, two-body, numerical integration, force models, impulsive maneuver,
  ephemerides, N-body, and the Criterion propagation benchmarks (in `apsis-core/benches`).
- `apsis-sim`: simulation clock and event scheduler.
- `apsis-io`: scenario loading, trajectory export, dataset management (the `cargo xtask` download only
  consumes `apsis-io` manifests; it owns nothing).
- `apsis-cli`: headless CLI, and the first vertical slice, delivered as its end-to-end test.

## Why

The task is to keep physics free of network, I/O and rendering dependencies with the fewest crates. A crate
boundary is the only thing the `arch` gate enforces, so a crate is justified only by a dependency class or
an ownership rule the layers below must not see: format crates (`apsis-io`), async and network (`apsis-net`),
rendering (`apsis-viewer`), and mutable world state (`apsis-sim`, so physics cannot reach the world and stays
usable for standalone propagation). Everything else is pure computation with the same dependencies, so it
shares `apsis-core` and is split by module. Parallel tasks own disjoint modules; the lead declares them in
`lib.rs` first. A further crate needs an ADR showing a new dependency class or a measured build or test cost.

## Rejected

- **`BRIEF.md` section 17 (12 crates, 4 apps):** seven of its boundaries (core, astrodynamics, environment,
  vehicles, mission, estimation, prediction) separate code with the same dependencies, so the gate enforces
  nothing a module would not, while force models, frames and ephemerides cut across them.
- **`BRIEF.md` section 20 (core, astrodynamics, environment, simulation):** the same objection at Phase 1 scale.
- **One library crate:** the gate could no longer keep file formats and mutable world state out of physics.
- **Separate types crate below the physics:** no consumer needs the types without the physics.
- **`apsis-validation` crate:** it separates reference tests from their model and from `cargo xtask check -p`.
- **`apsis-server` and `apsis-worker` apps:** `apsis serve` is a subcommand; workers wait on the Phase 5
  service-boundary ADR.
