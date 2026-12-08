# 0013. Entity and component model

Status: accepted
Date: 2026-12-08

## Decision
No ECS: `apsis-sim::world` holds plain structs, no new dependency. Configuration is an immutable
`Arc<[SpacecraftConfig]>`, state a mutable `WorldState` that `serde` derives and `postcard` snapshots. The id is
the index into both, handed out in order and never reused (a vehicle that leaves keeps its slot), so iteration,
id and snapshot order are one order. A fork is `World::clone`: an `Arc` pointer copy and one copy of the state
`Vec`; a branch that changes configuration swaps in its own `Arc`. No `&mut` to configuration exists, so a
branch cannot change it by accident. A snapshot is the `WorldState` alone; restore pairs it with the scenario's
configuration, as `Run::resume` pairs a checkpoint with its `Plan`. New data is a field: immutable on
`SpacecraftConfig`, mutable on `SpacecraftState`, `Option<T>` where not every vehicle has it (Phase 6 power,
thermal, attitude); a new entity kind (launch vehicle, ground station) is a new id type with its own config
slice and state `Vec`. The `Run` owns its `World` and is its only writer: it steps spacecraft in id order, one
propagator each; events name a `SpacecraftId`.

```rust
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SpacecraftId(pub u32); // index into World::config and WorldState::spacecraft
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpacecraftConfig { pub name: String, pub dry_mass: f64 } // kg; fixed for a run
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpacecraftState { pub orbit: CartesianState, pub propellant_mass: f64 } // kg
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WorldState { pub spacecraft: Vec<SpacecraftState> } // the whole mutable world: the snapshot
#[derive(Clone, Debug)] // Clone is the fork
pub struct World { config: Arc<[SpacecraftConfig]>, state: WorldState }
impl World { // WorldError::LengthMismatch when config and state lengths differ
    pub fn new(config: Arc<[SpacecraftConfig]>, state: WorldState) -> Result<Self, WorldError>;
    pub fn config(&self) -> &Arc<[SpacecraftConfig]>; pub fn state(&self) -> &WorldState;
    pub fn spacecraft_mut(&mut self, id: SpacecraftId) -> Option<&mut SpacecraftState>; }
pub struct Plan { pub world: World, /* end, output, integrator, schedule as ADR 0011 */ } // was `initial`
impl Run<'_> { pub fn world(&self) -> &World; } // state after the last sample or event
```

## Why
Rule 2 and Phase 4 decide it: ids and order must survive restore, and hundreds of forks must be cheap. Prototype
(not merged), per candidate: 1000 LEO spacecraft, two-body steps, a thrusting flag on every 7th (a marker
component in an ECS), `postcard` =1.2.0, release, Ryzen 9 5900XT, 32 rayon threads. For all three, a second
snapshot after restore is byte-identical and a step after it matches the original's; iteration order is equal
across two processes, after restore and on rebuild; 500 forks stepped in parallel each equal a serial run.

| Candidate | snapshot | id order | next id after restore | 500 forks, best of 5 | bytes / fork | crates, build |
|---|---|---|---|---|---|---|
| plain structs | 83 002 B | yes | same, by construction | 3.2 ms | 96 040 | 0 |
| `hecs` 0.11.2 | 88 886 B | no | 5v1, original 5v2 after a despawn | 95.8 ms | 140 456 | 12, 2.9 s |
| `bevy_ecs` 0.20.1 | 89 874 B | no | 1v0, original 1001v0 | 37.5 ms | 222 290 | 60, 10.9 s |

An ECS iterates by archetype, so a marker reorders every sum over spacecraft; neither snapshots its allocator,
so an entity spawned after restore (a deployment, a stage) gets another id than in the uninterrupted run. Each
needs per-component snapshot code (`hecs`: two contexts, an arm per component; `bevy_ecs`: `bevy_scene`
reflection, or a row type and `spawn_at`) and has no world clone, so a fork rebuilds entity by entity.

## Rejected
- `hecs` 0.11.2 (MIT OR Apache-2.0, `column-serialize`): restore loses entity generations, so ids diverge.
- `bevy_ecs` 0.20.1 (MIT OR Apache-2.0, `std`, `serialize`): restore cannot reproduce its allocator, so ids diverge.
- `Vec<Spacecraft>` with an `Arc<SpacecraftConfig>` in each: the snapshot must skip and re-attach configs.
- Generational keys (`slotmap`): they solve id reuse, which append-only ids never need.
