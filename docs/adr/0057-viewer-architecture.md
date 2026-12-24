# 0057. Viewer architecture

Status: accepted
Date: 2026-12-24

## Decision
**1. Boundary: in process, on the existing session.** `apps/apsis-viewer` loads a `Scenario` and calls
`apsis_net::session::spawn` (ADR 0040), as `apsis serve` does. The engine runs on the session's std threads; the viewer
needs no `tokio` runtime, only its `sync` types. No trait: the modes of item 4 share a value, `Shown`, not a behaviour.
In: `Arc<(Plan, [u8; 32])>` and `Option<Arc<Prediction>>`, read from the two `watch` receivers once a frame. **What the
viewer gets is a whole prediction**, not a sample: `samples: Vec<WorldState>`, `events: Vec<StateEvent>`,
`violations: Vec<Violation>`, `least`, `stop`, `provenance`; the envelope is each sample's `covariance`; levels
are in each sample too, their `Change`s are E2. Names: `plan.world.config()[id].name`, `physics.detectors[detector].name`,
`physics.constraints[constraint].name`. Out: `apsis_sim::twin::Input` with a `Reply`, nothing else.

| Command | What crosses |
|---|---|
| speed, pause, reverse, seek | nothing: they move the viewer's `Cursor` |
| add, delete a maneuver, burn, mode command, failure | `Input::Schedule(Event)`, `Input::Cancel(Event)` |
| edit one | `Schedule` the new, then on its `Ok` reply `Cancel` the old: a refusal loses nothing |
| fork (what if) | a `Question` (E3): a second `Prediction`, drawn beside the first; adopting it submits its edits |

A refusal is shown as its `RunError` text. `try_send` never blocks a frame: on `Full` the command stays in the panel,
marked not sent. A `watch::Ref` is cloned and dropped at once: held, it blocks the twin's `send_replace`.
```rust
// source.rs; plain structs, no Bevy type in source, cursor, interpolate, command
pub struct Scene { pub physics: Physics, pub mu: Option<f64>, pub ephemeris: Option<Arc<Ephemeris>> } // before spawn
pub struct Shown { pub plan: Arc<(Plan, [u8; 32])>, pub prediction: Option<Arc<Prediction>>, // None: none out yet
    pub past: Vec<WorldState>, pub stale: bool } // past: item 2; stale: the prediction is of an older plan
pub struct Live { session: Session, pub shown: Shown }
impl Live { pub fn open(scenario: Scenario, record: File) -> (Scene, Self); pub fn poll(&mut self); // once a frame
    pub fn submit(&self, i: Input)
        -> Result<oneshot::Receiver<Result<[u8; 32], RunError>>, TrySendError<(Input, Option<Reply>)>>;
    pub fn close(self) -> Result<(), SnapshotError>; } // drops the inputs, joins the twin: a record error is shown
pub struct Cursor { pub at: Epoch, pub rate: f64 } // cursor.rs; simulated s per wall s, 0 paused, negative reverse
impl Cursor { pub fn advance(&mut self, wall: std::time::Duration, span: (Epoch, Epoch)); }
// interpolate.rs
pub struct Drawn { pub position: Vector3<f64>, pub velocity: Vector3<f64>, pub attitude: Option<UnitQuaternion<f64>>,
    pub covariance: Option<Matrix6<f64>>, pub propellant: f64, pub subsystems: Option<SubsystemState> }
pub fn world_at(plan: &Plan, samples: &[WorldState], at: Epoch) -> Vec<Drawn>; // by id; plan's world is sample 0
```
`stale` compares `provenance.origin.plan` with `snapshot::digest(&plan.0, &())`: `Origin` digests the plan alone, the
published digest the plan and its physics, so those two never match (prototype).

**2. Time.** Nobody paces the engine: it publishes a finished prediction and the viewer moves `Cursor` over it, `at +=
rate * wall`, clamped to [plan start, last sample]. ADR 0011's `release_at` paces the pulls of `apsis run --speed`; it
cannot pause, reverse or seek. **Between samples**: cubic Hermite on position and velocity; attitude, slerp between
each end turned at its own body rate (exact for a constant spin); covariance and levels linear; mode by step. For
display only: `Drawn` has no epoch or frame, so it is no `CartesianState` and cannot become an `Input`. Error, derived
and not measured: h^4/384 max|r''''|, 0.4 m on `leo-24h` (h = 60 s); an impulse inside the interval adds dv h/8, 75 m
there, so `world_at` takes the plan's maneuver out of the far end (v1 - dv, r1 - dv (t1 - tb)), interpolates, and adds
dv max(0, t - tb) back. A dv in RTN axes is turned into the frame with the RTN axes at tb: those of the
interval's start turned by |r x v| / r^2 (tb - t0) about the orbit normal (T-0361: the start's own axes fail). **A maneuver the run
skipped is not taken out** (T-0362's review): the run applies none after a thruster failure or in a mode with `thrust =
false` (ADR 0050), so `world_at` skips a maneuver when the plan has a `Failure::Thruster` for the craft at or before tb (a sample
carries no health), or when the mode at tb, the earlier sample's moved by the plan's
`Command`s in (t0, tb], has `thrust = false`. Known limit until E2: a mode a rule changes inside the interval is not in
the plan, and that one interval is drawn off by up to dv h/8. `world_at` is given the plan its samples came from, never
a newer one (V3: while `stale`, the plan kept with the prediction). Measured by T-0362's validation (400
random plans against 1 s runs; e to 0.7; 30, 60, 120 s output): coasting and inertial or body impulses within 0.98 of
the derived bound, attitude within 4.8e-9 rad; a skipped maneuver taken out cost 75.001 m and 5 m/s, hence the rule.
Kept, as the turned RTN axes are approximate: a single RTN impulse on an eccentric orbit up to 0.52 m over a 3.06 m
bound (second validation, 600 more plans; within 0.976 of the bound once 1/2 |theta''| tb^2 dv h/8 is added); an RTN impulse after another in the same interval up to 2.0 m over (the axes ignore the first). **Ahead**: at the last sample the cursor stops and the panel says why (end of plan, or `stop`);
nothing is extrapolated. While a new plan is predicted the old one stays, marked stale. **Seek and rewind** are a binary
search over samples: nothing is propagated and no snapshot read. On a recorded run (ADR 0022) the span is the file's. In
a live session an accepted estimate restarts the plan at its epoch: the viewer keeps the older samples as `past`, drawn
as what was predicted then, not as truth; a command before the plan start is refused by the engine (`Outside`).

**3. Determinism.** The viewer reaches the twin only by `Input`s, so the record is a function of the inputs in order; it
reads immutable `Arc`s. An epoch picked with the cursor is rounded to 1 s and is data in the record. The gate's test,
headless, `apps/apsis-viewer/tests/determinism.rs`: (a) one script of commands through `Live` with the app updating and
the cursor moving, and straight into `Session::inputs`: equal record bytes; (b) the plan's start and the prediction's
samples through `trajectory::write_binary` equal those of a plain `Run`; (c) a viewer that never polls: same record, and
the session ends. Which prediction a frame sees is timing, and is not tested.

**4. Modes, in order.** (i) **A scenario live in process**, first: it needs no engine change and gives `apsis viewer
<scenario>`; `--record <file>` keeps the session for `apsis replay --session`, else the record goes to `/dev/null`.
(ii) **A finished run's files**, for runs too long to repeat: `apsis_io::record` (E4) fills a `Shown` and there are no
`inputs`, so the commands are off. The files hold no covariance. (iii) **A remote session** of `apsis
serve`, last, where telemetry is ingested: a `tonic` client on its own thread fills the same `Shown`. The wire lacks
what E5 lists, and the viewer must be given the scenario too. It gets an amendment here once (i) and (ii) are in use.

**5. Layout.** `apps/apsis-viewer/src/`: `main.rs` (arguments), `lib.rs` (the Bevy app; resources wrapping the types
above), `source.rs`, `cursor.rs`, `interpolate.rs`, `command.rs`; drawing and panels as ADR 0058 lays them out. Only
`command.rs` and `interpolate.rs` match on `Event`, which Phase 6 will extend (ADR 0051 task 5). **No new crate,
`layers.toml` unchanged**: what the viewer and the CLI share is a run's files (`apsis-io`, E4) and the session
(`apsis-net`). **Needed from ADR 0058**: `Update` runs without window or GPU; this crate's tests run in the gate,
also when a lower crate changes; bodies and craft take `f64` metres in the scenario's frame; the wall step comes from
Bevy's `Time`. If it keeps the viewer out of the default gate, the four plain modules go to `crates/apsis-view`, a layer
`["apsis-view"]` between `apsis-net` and the apps: ADR 0001's measured build cost.

**6. Requests to the engine**, smallest first.

| | Crate, file | Request | Why | Can wait |
|---|---|---|---|---|
| E1 | `apsis-io` `scenario.rs` | `Scenario::ephemeris: Option<Arc<Ephemeris>>`, the one `load` built | bodies, Earth rotation, `Station::inertial`, with the user's kernels | yes: the viewer loads the pinned datasets, or marks the centre without a radius |
| E2 | `apsis-net` `session.rs` | `Prediction::changes: Vec<Change>`; the world at `end` when it is off the output grid, as `apsis run` writes | mode and level crossings on the timeline; the last partial step | yes |
| E3 | `apsis-net` `session.rs` | `Session::questions: std::sync::mpsc::Sender<Question>`, below | forks (BRIEF 11) without touching the plan or its record | until V7 |
| E4 | `apsis-io` new `record.rs`, from `apsis-cli` `lib.rs` | `Product`, the file names, `write_tracks` and its readers, moved, bytes unchanged | one reader of a run's files | until V6 |
| E5 | `apsis-net` proto, `wire.rs` | propellant, attitude, levels, `Change`s in `Prediction`; events in `Plan` | the remote mode | yes |
| E6 | `apsis-net` `session.rs` | publish a prediction in parts | long runs | until a shipped scenario's first prediction keeps the user waiting |

```rust
pub struct Question { pub plan: Arc<(Plan, [u8; 32])>, pub edits: Vec<Input>, // E3, apsis_net::session
    pub reply: oneshot::Sender<Result<Prediction, RunError>> } // Err: an edit refused
```
E3 is a third thread scoped on the scenario: it takes the newest `Question`, folds `edits` through a `Twin::new` of
`plan`, drains the fork as the predictor does and replies; `reply.is_closed()` between samples abandons it, so a dragged
slider costs one fork. The twin thread and the recorder never see it.

**7. Tasks**, in order, tests first; sizes in cases. V0 is ADR 0058's scaffold (root `Cargo.toml`, `lib.rs`, `main.rs`);
it also declares the four plain modules, empty, so tasks share no file. All V paths are under `apps/apsis-viewer/`.

| Task | Owns | Cases | Beside Phase 6 |
|---|---|---|---|
| V1 | `tests/interpolate.rs`, then `src/interpolate.rs` | 11: against the same run at 1 s output (ADR 0011: same trajectory) coasting, across a burn, a burn on a sample, at the start, two on one interval, a finite burn; both ends clamped; two craft; constant spin; mode step; one sample | yes |
| V2 | `src/cursor.rs` | 6: advance, pause, reverse, each end, seek | yes |
| V3 | `src/source.rs`, `tests/source.rs` | 7: opens, first prediction, stale then current, `past` kept, `stop` an error, accepted, refused | yes |
| V4 | `tests/determinism.rs` | 3: item 3 | yes |
| V5 | `src/command.rs` | 6: add, delete, edit, a picked epoch, `Full`, a refused edit keeps the old event | yes |
| E2, then E3 | `apsis-net` `src/session.rs`, `tests/{session,service}.rs`, the `Prediction` literal in `wire.rs` | 3; 6: equals the plan edited so, record unchanged, refused edit, newest wins, dropped reply, session ends | yes, except ADR 0053 T9 (`wire.rs`) |
| E1 | `apsis-io` `src/scenario.rs`, `tests/scenario.rs` | 2: with and without the table | no: between tasks on `scenario.rs` |
| E4 | `apsis-io` `src/{record,lib}.rs`, `tests/record.rs`, `apsis-cli` `src/lib.rs` | 4, the CLI's tests unchanged | no: ADR 0054 T14c and 0053 T12 edit the CLI |
| V6, after E4 | `src/source.rs`, `tests/files.rs` | 5: CSV, binary, a missing file, an unknown name, commands off | yes |
| V7, after E3 | `src/command.rs`, `tests/fork.rs` | 4: ask, supersede, adopt, discard | yes |
| C1 | `apsis-cli` `src/lib.rs`, `tests/viewer.rs` | 2: `apsis viewer` starts the `apsis-viewer` beside it; none there | no: as E4 |

**Lead's note on acceptance (2026-12-24).** Accepted as written, with one reservation: where items 5 and 7 say
"the Bevy app", read "the application of whatever stack ADR 0058 decides" (it is *proposed* until the surveys in
`docs/research/` and the spikes are in). `source`, `cursor`, `interpolate` and `command` name no UI type, so V0 as a
plain crate (no UI dependency) and V1 to V5 start now; drawing and panels wait for ADR 0058 and ADR 0059.

## Why
BRIEF 11 and rule 7. **Prototype** (not merged), `<scratch>/apsis-T-0354/`: a headless consumer of `Session` on
`scenarios/leo-24h.toml`; 43 inputs (one refused) sent with 0, 1, 5 or 20 ms between them, two viewers attached, one at
60 Hz, one spinning, cursors changing speed, pausing, reversing and seeking. **Record: 20 of 20 byte-identical** to the
session without a viewer (4224 bytes, SHA-256 `3eaee410...`), though the 60 Hz viewer saw from 1 to 42 of the
predictions. **Samples**: plan start and 1440 predicted samples, written, are `apsis run`'s file (92 243 bytes). 384
bytes a spacecraft sample. **Latency**, 400 inputs each, release, Ryzen 9 5900XT under other work (load average 125 on
32 threads, so the tails are its scheduler's). From publication to the consumer, median, p99 and max: spinning, under
0.1 us, 5.8 ms, 6.4 ms; at 60 Hz in any phase, 8.3, 17.1, 18.9 ms. From an input to its 24 h prediction in hand, min and
median: 1.9 and 3.5 ms spinning, 2.6 and 11.9 ms at 60 Hz. So the channel costs nothing beside the frame, and a day is
predicted within one: no stream of samples is needed. A `Waker` that `send_replace` wakes on the predictor's thread
stamps the publication, just after the value is out. Reproduce: in that directory (its `Cargo.toml` names this
repository by path) `cargo build --release`, then `target/release/apsis-t0354 <repo>/scenarios/leo-24h.toml out`.

## Rejected
- gRPC first: a second process and a runtime for one user, and the wire lacks subsystems, propellant and events (E5).
- One trait over in-process, files and remote: files take no commands; a common value needs no dispatch.
- A `Run` paced by the viewer's clock, a sample at a time: pause and seek become engine state, rewind needs snapshots.
- A fork as an `Input`: a question would enter the record. As a second `Session`: loads the ephemeris again.
- The viewer calling `Run` or `Branch` itself: the scenario is the twin thread's, and physics would run on the frame.
- Extrapolating past the last sample: a physical claim no model made. Linear: a h^2/8, 3.8 km off in LEO.
