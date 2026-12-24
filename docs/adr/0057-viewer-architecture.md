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

## Amendment: the run's files
2026-12-24, T-0398. The rule for all of it: **what needs the run is written; what is a function of a recorded row and
the scenario is evaluated from them by an engine function, and is in no file.** Measured on a patched copy of the
engine (not merged): `/home/davidyoung/claude-scratch/apsis-T-0398/`, `repo/proto` and `runs/{log,rows,tie}.txt`.

| Datum | In the engine today | Published by | File, columns | Bytes on `leo-24h` (1441 rows; its files today: 195 282) |
|---|---|---|---|---|
| outcome of a maneuver or burn | `run.rs` `Track::step_before`, dropped | `Run::outcomes`, `schedule::Outcome` | `<stem>.outcomes.csv`, item 1 | 201 with the digest, measured |
| digest of the plan | `snapshot::digest`, in no run file | the same function | that file's first line | in the 201 |
| margin of a band | `run.rs` `Track::margins`, `interleave`: pieces, folded, dropped | `constraint::margin`, new | none | 0 (no constraint); as a column 18 to 22 a row, measured elsewhere |
| array, battery power | `subsystem.rs` `Bus::net`, `hold`, dropped | `subsystem::power`, new | none | 0 (no subsystems); as two columns 27 a row, measured elsewhere |
| covariance | `run.rs` `Track::state_at`, in each sample; `run` drops it, `predict` writes it | `SpacecraftState::covariance` | `<stem>.covariance.csv`, as `predict`'s | 0 (it has none); 600 442 on `leo-campaign`, also 1441 rows, measured |
| wheels | `Run::held` (T-0394) | ADR 0053 L15 | `<stem>.<name>.control.csv`, its own | 0 (no control); about 125 a row for three wheels, derived |

1. **Outcomes.** The run publishes one `Outcome` for each scheduled maneuver and burn, when it is decided: a maneuver
   or an event not flown at its epoch, a burn at its end. `Run::outcomes()` is the last `next_sample` call's, by
   `end`, then spacecraft, as `changes()`.
   ```rust
   // apsis_sim::schedule; both Clone, Copy, Debug, PartialEq
   pub struct Outcome { pub spacecraft: SpacecraftId, pub index: usize, // among its maneuvers and burns, in schedule
       pub start: Epoch, pub end: Epoch, pub fate: Fate } // order, as `next_event`; end = start but for a burn flown
   pub enum Fate { Applied, Completed, Depleted, Cut, Open, Failed, Mode(u16), Empty }
   impl Fate { pub fn flown(self) -> bool; } // the first five
   ```
   ```text
   # apsis-outcomes 1 21 bfb82d1cc7737f33b46689523d22cb273e8482411405339108b92b17d1cd258d
   spacecraft,index,event,start_et_ns,end_et_ns,outcome
   leo,0,maneuver,802072869184887379,802072869184887379,applied
   ```
   `event`: `maneuver` or `burn`. `outcome`, in `Fate`'s order: `applied`; `burned:duration`, `burned:propellant`,
   `burned:thruster` (a failure ended it), `burned:open` (under way at the plan's end, `end` there);
   `skipped:thruster`, `skipped:mode:<name>`, `skipped:propellant` (it would last under 1 ns).
   - In `step_before`, at a boundary: a burn that does not go on is `Cut` before `burn_stop`, else `Depleted` if
     `burn_stop` is before start + duration, else `Completed`; it comes before the events there. A dead thruster is
     named before a mode without thrust. The burn under way is the last `Burn` before `next_event`, as burns do not
     overlap.
   - **No carried state**: all of it follows from the checkpoint and the plan, so snapshot `VERSION` stays. Measured:
     400 random plans (1624 events, every fate) resumed after each of their samples, 19 600 times: the same outcomes.
     Orbit bits unchanged. `leo-24h` cost 0.54 % more instructions (86 a sample): the prototype drains and sorts on
     every call; skip both when nothing is pending.
   - Why not keep the derivation: it is wrong now. A command to `nominal` and a battery failure that fires the rule to
     `safe` at one epoch: the run is in `safe` and skips the next maneuver; the viewer shows `nominal` for 2190 s and
     that maneuver as flown (`runs/tie.txt`). On the 1624 random events, none with such a tie, it agreed.
   - Rejected: rows for commands and failures: they always act, so a row repeats the plan. The event's value in place
     of `index`: two equal maneuvers at one epoch are not told apart. A column in the track: an outcome falls between
     rows, and every run's track changes. The burn's start in the checkpoint: a new `VERSION` for what the plan says.
2. **Digest.** `snapshot::digest(&plan, &physics)`, the one of snapshots, sessions and `LEO_DIGEST`, in the first line
   of `outcomes.csv` after the format's version and the `snapshot::VERSION` whose encoding it digests. `apsis run` and
   `predict` always write the file, with no rows for a plan without maneuvers and burns. Measured: a comment leaves
   it; a delta-v, a name, the output step or mu changes it; `predict --hours 24` of a 24 h scenario has it, `--hours
   12` not.
   ```rust
   // apsis_io::record; Product + `pub outcomes: Vec<Outcome>`; TrajectoryError + PlanMismatch
   pub struct Outcomes { pub rows: Vec<Outcome>, pub checked: bool } // false: digested under another snapshot VERSION
   pub fn outcomes_path(out: &Output) -> PathBuf;
   pub fn read_outcomes(s: &Scenario, path: &Path) -> Result<Option<Outcomes>, RecordError>; // None: there is no file
   ```
   - *Differs, same `VERSION`*: `PlanMismatch`, the run is refused: "not a run of this scenario as it is now: edited
     since, or cut by `apsis predict --hours`". *Another `VERSION`*: an edit cannot be told, so `checked` is false;
     rows are read, a name or index the scenario lacks is `UnknownName`, and the viewer says "plan not checked:
     written by another version". *No file*: `None`, "not computed: the run is older than its outcomes". In the last
     two the comparison of first rows stays the only check.
   - It proves the scenario, not the engine: a model corrected since gives the same digest. `apsis replay` tells that.
   - Rejected: a digest of the scenario's text: a comment would refuse a run. In each track's header: trajectory
     version 4, and every file of every run changes. A file of its own: a second file to find missing, for one line.
3. **Series.**
   - **Margins: a function, no file.** `constraint::margin(level: &Level, min: f64, max: f64, own: SpacecraftId,
     world: &WorldState) -> Option<f64>`, a band's g on a recorded world: the code of `Constraint::margin` and
     `value`, moved, not copied. 57 to 211 ns a row. The least falls between rows (-686 368 m at the rows of a 60 s
     run, -688 741 m in `margins.csv`), so a plot adds `margins.csv`'s least at its epoch. The least leaves out an
     impulse at the plan's end (ADR 0054), the last row does not. A gap, an eclipse or a daily contact has no margin
     at an instant, only a sign: "not computed: a limit on a duration".
   - **Power: a function, no file.** `subsystem::power(plan: &Plan, id: SpacecraftId, e: &Environment, s:
     &SpacecraftState) -> Option<Power>`, `pub struct Power { pub array: Option<f64>, pub battery: Option<f64> }`, W,
     `Some` where the part is declared: P_a, and E' as integrated, 0 while held at a bound. It takes the health from
     the plan's failures, so no caller repeats that rule. Measured: 18 948 rows of 400 random plans have the bits the
     run had inside its step. 4 to 7 us a row, so a day at 60 s is 10 ms and 1e6 rows are 7 s: a long run's is
     evaluated off the frame's thread, when first shown.
   - Rejected for both: columns. Every run would pay for what few plots show (power read in the run, with the
     outcomes: 2.9 % more instructions on `leo-power`), a resume would read them back, and older runs would lack them.
     If a reader outside Rust needs them, `write_tracks` can call the same two functions; `run.rs` need not change for
     it.
   - **Covariance: written.** It needs Phi, which only the run has. `write_tracks` writes `covariance.csv` when a
     spacecraft has a covariance, for `run` as for `predict`, whose bytes stay. New
     `trajectory::read_covariance_csv(input, spacecraft: &[String]) -> Result<Vec<(SpacecraftId, Epoch, Covariance)>,
     TrajectoryError>` builds them by `Covariance::pack`, made public: `new` would refuse a propagated one that
     rounding has made indefinite. It holds no process noise (ADR 0036): the viewer says so. Rejected: 21 fields in
     the binary track: a new layout for the few runs with a covariance. An option of `run`: the scenario has asked.
   - **Wheels.** L15's file fits as it is: a row a sample beside the track, there only with a control, absent in an
     older run. It needs no momentum column: h_i is a function of the wheel's row, its inertia and the track's body
     rate, so the rule above holds; L15 states whether its speed is relative to the body. Its paths and writers now
     belong in `record.rs` (E4), which L15's list of files lacks.
4. **Versions.** New: outcomes 1. Unchanged: trajectory 3 (and covariance), events 2, violations and margins 1,
   subsystem levels, changes, snapshot, scenario 2, the wire. **Byte for byte**: every file that `apsis run` writes
   today (with the engine patched, the 9 files of `leo-24h`, `leo-power` and `geo-pair` are equal), and its stdout.
   Every run gains `outcomes.csv`; one with a covariance gains `covariance.csv`.
   - *An older run* opens: outcomes and covariance read "not computed" with the reason, never as an empty list;
     margins and power are there, as they come from the rows.
   - *`--from`*: a record without `outcomes.csv`, or without `covariance.csv` where the scenario has one, is an error
     that names the file, as a missing events file is: the rows before the snapshot are nowhere else. Outcomes with
     `end` up to the cut are kept. *`replay`* refuses a differing digest before it propagates, compares rows (not the
     first line, whose `VERSION` may differ) and prints `identical <path> <n> outcomes` after the events, or `not
     recorded <path>`.
   - A spacecraft may not be named `outcomes`; nor `violations`, `margins` or `covariance`, whose files today
     overwrite its CSV track.
   - Rejected: refusing older runs: a file replaces a run too long to repeat. A version in the levels and changes
     files: nothing in them changes.
5. **Tasks**, after T-0394 (`run.rs`) and T-0396 (`apps/apsis-viewer/**`) are merged. TA test-author, NE
   numerics-engineer, IM implementer, BU builder; Rust lines, estimated, in brackets.

   | Task | Crate, files owned | Agent | After |
   |---|---|---|---|
   | R1 tests of item 1 | `apsis-sim`: `tests/outcomes.rs` (200) | TA | T-0394 |
   | R2 `Outcome`, `Run::outcomes`; tests = R1 | `apsis-sim`: `src/{schedule,run}.rs` (80) | NE | R1 |
   | R3 tests of `margin`, `power` | `apsis-sim`: `tests/recorded.rs` (150) | TA | T-0394 |
   | R4 `margin`, `power`; tests = R3 | `apsis-sim`: `src/{constraint,subsystem,run}.rs` (70) | NE | R2, R3 |
   | R5 the files, `--from`, `replay`, the names | `apsis-core`: `src/estimate.rs`; `apsis-io`: `src/{trajectory,record,scenario}.rs`, `tests/{record,trajectory,scenario}.rs`; `apsis-cli`: `src/lib.rs`, `tests/{replay,events,predict,constraints}.rs`; `Product` literals in `apsis-viewer` `tests/{files.rs,common/mod.rs}` (280) | IM | R2, T-0396 |
   | R6 `Prediction::outcomes: Option<Vec<Outcome>>`, `Some` from `drain` | `apsis-net`: `src/{session,wire}.rs`, `tests/session.rs`; the literal in `apsis-viewer` `src/source.rs` (40) | IM | R2, T-0396 |
   | R7 the viewer reads them | `apsis-viewer`: all | BU, surface | R4, R5, R6 |

   - Pairs, tests then model: R1-R2, R3-R4; a pair lands together. Side by side: R1 and R3; then R5 and R6 beside R4.
   - R1: each fate once, by hand (`Depleted`: start + floor(1e9 p / mdot) ns; `Cut`: the failure's epoch); a dead
     thruster in a mode without thrust; an impulse at the start, one off the grid at the end, a burn that begins where
     another ends; two craft at one epoch; the tie of item 1; after a resume at each sample; samples as without the
     accessor. R3: closed forms 1 AU from the Sun, lit, dark, full and failed; E's slope between rows; a band of each
     level.
   - **On `run.rs`.** T-0394 (its working copy, read 2026-12-24) and R2 both edit struct `Track`, its literal in
     `track()` and `step_before`: T-0394 the `segment_at` call after the event loop, R2 the loop and the burn's end
     just above it. R2 alone edits `Run`, `with_subsystems`, `next_sample`. R4 makes `sky` `pub(crate)`, no more. L9,
     L11 and ADR 0051 task 5 take `run.rs` in turn with R2 and R4; L11 changes `Bus::net`, so whichever of L11 and R4
     is second gives `power` the row's attitude. L14 and L15 take `scenario.rs`, `trajectory.rs`, the CLI and
     `record.rs` in turn with R5.
   - R5 reverses `predict.rs`'s assertion that `run` writes no covariance file, and copies `outcomes.csv` where
     `replay.rs` copies the events for a resume.
   - `None` in R6 comes only from an older run's files. Rejected: the option beside `Prediction` in `Shown`: two
     places to look. The wire waits for E5.
   - **R7 removes** from `events.rs` `skipped`, `burns`, `propellant`, `failed` and `DERIVED`, from `interpolate.rs`
     `skipped` (and with it item 2's known limit), and adds: outcomes on the timeline, `world_at` taking out only
     maneuvers `Applied`; the refusal and the two notes of item 2; `Scene::environment`, of a run's files only (a
     session keeps its own); the margin, power and sigma of `quantity.rs` and `inspect.rs`. At one epoch a `Change`
     holds over a `Command` (item 1's tie; its order is the reverse today). Without outcomes a maneuver is taken out
     as if applied and its row reads "not computed": exact without subsystems, else off by at most dv h/8 in that
     interval. Margins and power are evaluated at recorded rows, never at an interpolated state.

## Amendment: the live session
2026-12-25, T-0400. The rule of "the run's files" holds: what needs the run is published, what is a function of a
published row is evaluated by an engine function. *Measured* is by a patched copy of the engine at 5e8628ec (T-0394, the
controller in the run), not merged: `/home/davidyoung/claude-scratch/apsis-T-0400/`, `repo/` (its probes in
`repo/proto`), output in `runs/`. It replaces or keeps what was left of item 6:

| | Now |
|---|---|
| E1, E2, E4 | merged, kept |
| E3 `Question`, merged, and V7 | replaced by drafts (item 3): a `Question` predicts the whole plan before it answers; nothing uses it |
| E5 the wire | kept, as task S4; `Failure`s are on the wire already |
| E6 predictions in parts | replaced by item 1, for every prediction and not only long ones |
| C1 `apsis viewer` | kept, after V8 |

1. **Predictions as they grow.** The session publishes a prediction as the list of its parts so far, on the channel that
   held the finished one.
   ```rust
   // apsis_net::session
   pub type Parts = Arc<[Arc<Prediction>]>;                  // in order; empty before the first
   pub struct Prediction { /* as now: what this part adds; `least`: of the run up to the part's end */
       pub stop: Option<Result<(), RunError>> }              // Some in the last part only; `last` too
   pub struct Session { /* inputs, estimate, thread */ pub prediction: watch::Receiver<Parts>,
       pub drafts: Drafts, pub scenario: Arc<Scenario> }     // items 3 and 4; `questions` goes
   ```
   - **Grain**: a part closes when it holds 1/32 of the samples already out, at least 1 and at most 1024. So the first
     sample is out at once, a reader lacks at most 3 % of what is computed (or 1024 samples), a day at 60 s is 174
     parts, and where parts end is a function of the plan. Cost: an input to its whole prediction, 100 each, median 2.7
     ms against 2.3 in one answer on `leo-24h` (2.1 and 2.1 in another run), 205 against 199 on `leo-campaign`: under
     the runs' own spread. Never finer than a sample: an output step of 600 s shows ten points a revolution.
   - Each value holds all parts, so a reader that misses versions misses nothing, and "latest wins" stays.
   - A run's files are one part, so `Shown::prediction` is a `Parts` for both sources.
   - **Why not only finished ones**: with an estimate each second and a controller at 0.1 s, 0 of 8 predictions finished
     before the next estimate cancelled them: today such a session publishes nothing, ever. In parts, each showed its
     first 3.8 to 4.9 h.
   - **Stale.** An accepted input makes the prediction of the older plan *outdated*. The viewer keeps it, with its plan,
     beside the parts of the new one. At a cursor epoch it shows one world: the new prediction's if it has got there,
     else the outdated one's, marked so. No plot, difference or margin joins the two. An outdated prediction raises no
     alert. An alert it raised stays, marked outdated, until the new prediction has passed its epoch or ended: else each
     estimate would clear and raise them all. A least margin of an unfinished prediction reads "to <epoch>".
   - Rejected: a wall-clock grain: a part each frame is 225 000 parts an hour, the list copied for each. The samples in
     one growing vector: copied at each publication, or a lock the viewer can hold against the predictor. A channel of
     parts: one reader only, or a slow one fills it. A second channel beside the finished prediction: two answers to one
     question.
2. **An event replaced in one input.**
   ```rust
   // apsis_sim::twin; Clone, Debug, Default, PartialEq, serde
   pub struct Edit { pub remove: Vec<Event>, pub add: Vec<Event> }   // removals first, each the first equal event
   impl Edit { pub fn inverse(&self) -> Self; }                      // `add` removed, `remove` added
   pub enum Input { /* Estimate, Schedule, Cancel, Observe, */ Edit(Edit) }
   ```
   - One input, one frame of the record, one plan: whole or refused. Every epoch is in (start, end], as for `Cancel`. It
     is also refused if the plan after it does not run (what `Twin::fork` refuses). `Schedule` lacks that check: a
     second, overlapping burn is accepted, no prediction ever comes, and every later estimate is refused as
     `InvalidPlan` (measured). `Schedule` and `Cancel` stay as they are, or an old record would fold to other digests;
     the viewer sends only `Edit`.
   - `Edit` is the last variant, so older records read and keep their bytes (measured: the pinned record's digest) and
     `VERSION` stays; an older program refuses a record with an edit as `Corrupt`. `Input` is no longer `Copy`.
   - Rejected: `Replace(Event, Event)`: a draft that moves two burns would still pass through a plan that is neither.
     Schedule first, then cancel (item 1 of this ADR's Decision): between the two the plan has both burns. An
     `Input::Batch(Vec<Input>)`: estimates in it have no meaning as one edit.
3. **Drafts.** A draft is one `Edit` against the current plan, held by a handle.
   ```rust
   // apsis_net::session
   #[derive(Clone)] pub struct Drafts(/* private */);
   impl Drafts { pub fn open(&self) -> Draft; }
   pub struct Draft { /* private */ pub drafted: watch::Receiver<Option<Arc<Drafted>>> }
   impl Draft { pub fn set(&self, edit: Edit); }                     // the whole edit; replaces the one before
   pub struct Drafted { pub edit: Edit, pub on: Arc<(Plan, [u8; 32])>, // the edit it answers, the plan it is applied to
       pub plan: Arc<Plan>, pub outcome: Result<Parts, RunError> }     // the edited plan, for `world_at`; Err: refused
   // apsis_sim::branch
   impl Branch<'_> { pub fn edit(&mut self, e: &Edit) -> Result<(), BranchError>; // whole or not at all
       pub fn without_covariance(&mut self);                           // the orbits keep their bits (ADR 0036)
       pub fn plan(&self) -> &Plan; }
   ```
   - **Identity** is the handle; dropping it discards the draft. Several handles are drafts kept side by side. Undo
     inside a draft is `set` with an earlier value: the viewer keeps the stack, so it has no limit. Rejected: ids in a
     map of the session: two clients can collide, and a draft whose client died needs a rule to expire.
   - **Prediction.** Each draft has its own scoped thread. The predictor sets the constraints once, at its start, and
     keeps a `Branch` at the end of each part, tallies included: `constrain` again on a draft would clear them, and lose
     a violation under way at the fork. The draft takes the last one before its earliest epoch, runs it to the last
     sample before that epoch, keeps that fork while plan and epoch stay, applies the edit and grows as item 1. So it
     starts at the edit, not at the plan's start, and a newer `set` ends it after the sample under way. If the plan
     itself does not run, the fork is `Twin::fork` of the edited one. `provenance` gives the fork and the epoch the
     change begins; before the fork the plan's samples hold.
   - **No covariance.** It costs four times the time (item 6) and moves no bit of the orbit. A draft shows no sigma; the
     committed plan does.
   - **Commit** is `Input::Edit(edit)` on `inputs`. On `Ok` the viewer drops the handle, on `Err` the draft stays with
     the reason. Measured on eleven cases: the committed plan's samples after the fork have the draft's bits (orbit,
     levels, wheels). In the two with limits so have `least` and the violations, one of them begun before the fork. A
     draft is refused by the same `Twin::apply`, so what it shows can be committed unless the plan has moved since.
   - **Undo of a commit** is `Input::Edit(edit.inverse())`, a new input: it gives back the plan's digest (measured)
     unless events share an epoch, whose order may differ. It is refused once an epoch is at or before the plan's start.
   - **The estimate moves**: the twin tells every draft, which is then predicted again on the new plan (one revolution
     22 to 62 ms after the estimate was sent, 3 to 37 of it the twin's own; two drafts, `leo-campaign` without
     covariance). Once an epoch of the edit is past, or an event it removes has gone or been cut short, it is refused
     (`Outside`, `NoSuchEvent`): the viewer keeps its last prediction, outdated, with that reason, and the user changes
     or drops it. Rejected: dropping the past half of an edit: the user would commit something not shown. Freezing a
     draft on its old plan: it would compare with a plan nobody flies.
   - **What a draft cannot change**: anything outside the schedule (a mass, a constraint, a station). That is a new
     scenario file, as ADR 0059 item 4 has it. An estimate is a fact and has no draft.
   - **Over the service**: `rpc Draft(stream Edit) returns (stream Drafted)`. The call is the handle: ending it discards
     the draft. Every value the client needs to open it again is in its own `Edit`.
     ```proto
     message Edit { repeated Event remove = 1; repeated Event add = 2; } // Input: Edit edit = 5
     message Drafted { Edit edit = 1; bytes on = 2; string refused = 3; Prediction grown = 4; } // on: digest
     // Prediction + uint64 first = 9; bool ended = 10;  first: its first sample's index; 0 replaces the one before
     ```
     `Predictions` streams the same way: a message holds the parts this client has not had, as one `Prediction`. A late
     client gets what there is in one message, as today. Rejected: one unary call an edit: no growth, and a cancelled
     one is known only by its deadline.
4. **Margins, alerts, changes, the environment.**
   - *Margins and power*: `constraint::margin` and `subsystem::power` (R4) on published samples, off the frame's thread,
     as a part arrives. Nothing new is published. `least` holds the least between samples.
   - *The environment*: `Session::scenario`, an `Arc` of the scenario the session runs. It is shared already (every
     thread borrows it), so this is one line in `spawn`; read from outside while the session ran, it gave its
     environments (measured). `Scene` becomes that `Arc` for both sources (R7's `Scene::environment` goes), and
     `Live::open` clones nothing before `spawn`. Rejected: building a second `Environment` from `Physics`: a second copy
     of `scenario.rs`'s `build`. `power` in each sample: every prediction pays 4 to 7 us a row for a plot that is mostly
     closed. A remote viewer loads the scenario file itself.
   - *Changes* are in `Prediction` (E2) and so in each part; on the wire with S4. `outcomes` come with R6.
   - *Alerts* are the viewer's, from what is published: a `Violation` in a part, or `least[k] < 0` while the run that
     breaks it is still open. NOW is the start of the latest plan, the last accepted estimate's epoch: no wall clock.
     Violations that ended before NOW or hold it are warnings, later ones cautions. Two predictions' violations of one
     constraint that overlap in time are one alert, so an acknowledged one stays so. What an older prediction had before
     NOW is kept, cut there, as `past` is. Rejected: alerts as a session's stream: acknowledging is one user's state.
   - **Limit found.** A limit on a duration counts from the plan's start, and every accepted estimate is a new start. On
     `leo-power`'s orbit the gap of 15.3 h that a session predicts at first is 14.9, 11.9, 7.9 and 3.9 h after 1, 4, 8
     and 12 hourly estimates: a violation of `at_most_s = 43200` disappears though nothing changed. Bands are not
     affected. Until the twin carries its tallies (open question 1) the viewer writes "counted since <plan start>"
     beside such a limit and does not clear its alert when only the start has moved.
5. **A campaign's spread along time.**
   ```rust
   // apsis_sim::campaign
   pub struct Spread { /* the nominal samples; per sample and craft, sum d and sum d d^T, d = branch - nominal */ }
   impl Spread { pub fn new(nominal: Vec<WorldState>) -> Self; pub fn add(&mut self, branch: &[Vector6<f64>]);
       pub fn at(&self, sample: usize, id: SpacecraftId) -> Option<(Vector6<f64>, Matrix6<f64>)>; } // mean - nominal,
   // covariance over n - 1; None under 2 branches
   pub fn record_each(run: Run<'_>, events: &[(SpacecraftId, u32)], each: impl FnMut(&WorldState))
       -> Result<Vec<f64>, RunError>;                         // `record` becomes this with an empty `each`
   ```
   - The caller runs `predict` in chunks and adds each chunk's tracks in branch order. Measured, 200 branches of
     `leo-campaign`, 1440 samples: the same bits on 1, 8 and 16 threads and with chunks of 24 and 64; the last sample
     within 1.1e-15 of `summarize`'s covariance; 484 kB of sums and 4.4 MB a chunk of 64, whatever the number of
     branches; adding costs 5 ms of 4 to 59 s. d is taken from the nominal, so the sums are of the spread's size, not
     the orbit's.
   - `apsis monte-carlo` writes `<stem>.spread.csv`, version 1: `et_ns,spacecraft,dx_m,..,dvz_m_s,c11,..,c66`, the
     covariance as `covariance.csv` has it. The viewer turns it into RTN and draws `mean +- 3 sigma`, labelled "sample
     covariance of n": an along-track spread bends, and the mean's offset from the nominal shows it.
   - Rejected: quantiles along time: they need every branch's every sample (0.7 GB for 1e4 a day). A file per branch:
     one future is run again from (seed, k) in 0.3 s. Merging partial sums per thread: the bits would depend on the
     threads.
6. **The spike.** The 21 ms are not a measurement: `docs/benchmarks.md`, "Prediction", has 324 ms for a day of
   `leo-campaign` without covariance (60 s output, load 42 to 78), so 2.7e5 times real time, and 5.6e3 s / 2.7e5 is 21
   ms. Measured here: the delta-v of the plan's own maneuver is changed (2 h into the plan, 6 h in `leo-24h`), up to the
   samples of one revolution (5553 to 5929 s) past it in the caller's hands. Release build, Ryzen 9 5900XT, one core a
   draft, DOP853 at 1e-12, load average 16 to 31 on 32 threads, 60 edits a row (12 in the last; `Question` at most 30).
   Medians, in ms; in brackets the least.

   | Case (60 s output) | `Question`, as the engine is: whole plan | A fork at the edit, no session | Draft: first part | Draft: revolution | The same over gRPC, loopback |
   |---|---|---|---|---|---|
   | `leo-24h`: point mass | 1.7 | 0.11 | 0.02 | 0.21 [0.18] | 0.36 [0.26] |
   | `leo-power`, 6 h: point mass, subsystems | 18 | 4.9 | 0.9 | 5.5 [5.3] | 6.2 [5.4] |
   | `leo-campaign`, no covariance | 183 | 13.2 | 0.5 | **13.1 [12.1]** | **13.9 [12.4]** |
   | the same, the plan with its covariance | 752 | 52 with it | 0.7 | 13.1 [12.4] | 15.5 [12.6] |
   | `s1c-twin`: 40 x 40, NRLMSISE-00, covariance | 2364 | 183 with it, 28 without | 1.1 | 29.7 [27.3] | 29.1 [26.9] |
   | `leo-power`, three wheels, controller at 1 s | 93 | 24.2 | 1.4 | 23.8 [23.6] | 25.4 [23.8] |
   | `leo-campaign`, no covariance, wheels at 1 s | 516 | 32.5 | 0.8 | 32.9 [30.8] | 33.6 [31.2] |
   | the same, wheels at 0.1 s | 3071 | 203 | 4.1 | 378 [291] | 300 [251] |

   - **So**: at the profile the figure came from a revolution takes 13 ms, not 21, and a viewer that reads once a frame
     has it in the next one (median 16.7 ms at 60 Hz). As the engine is, the same edit takes 183 to 752 ms: `Question`
     starts at the plan's start and answers at its end. The service adds 0.1 to 2 ms.
   - **How firm**: every core is shared, and other work moves the figures. `leo-campaign` again, four times at load 26
     to 53: medians 12.6 to 22 ms in process, 12.9 to 24 over gRPC. At 60 Hz the 95th percentile is one frame in the
     table's runs and two to four in the pair at load 26. The row at 0.1 s: 222 [196] and 601 [207] in the run before.
     The brackets are the engine's own cost.
   - **It depends on** the forces (radiation pressure is 60 % of the 13 ms, by its shadow edges; without it 5.2; point
     mass and 8 x 8 field alone 1.3), the covariance (x 4), the controller (19 ms a revolution at 1 s, 190 at 0.1 s,
     whatever the forces), and hardly on the output step (10 s 13.7, 1 s 15.7). A tolerance of 1e-9 gives 8.3 ms and 3
     cm of error.
   - **Over a frame** are the 40 x 40 profile and every controlled craft. What keeps the picture moving is item 1: the
     first part is there in 0.02 to 4 ms and the rest follows, half a revolution a frame at 1 s. What would bring them
     under 16.7 ms: for the forces, a cheaper ephemeris read (75 % of `leo-campaign`'s instructions in
     `docs/benchmarks.md`, 29 points of them epochs built inside `anise`), its own ADR, not needed for step 6; for a
     controller at 1 s, half the cost of a `drive` piece; at 0.1 s nothing known. Rejected: a looser tolerance or fewer
     forces while dragging: the draft would not have the bits, nor the violations, of what is committed. ADR 0059's B,
     the linear preview, stays rejected: it is not needed.
7. **Tasks.** TA test-author, NE numerics-engineer, IM implementer, BU builder; Rust lines, estimated, in brackets.

   | Task | Crate, files owned | Agent | After |
   |---|---|---|---|
   | S1 parts, `Session::scenario` | `apsis-net`: `src/{session,wire,service}.rs`, `tests/{session,service}.rs`; `apsis-viewer`: `src/{source,recording,events}.rs`, `tests/{source,files}.rs` (200) | IM | |
   | S2 `Edit`, `Input::Edit`, `Branch::edit`, `without_covariance` | `apsis-sim`: `src/{twin,branch}.rs`, `tests/{twin,branch}.rs`; what copied an `Input`: `apsis-io` `tests/session.rs`, `apsis-net` `tests/{session,service,ingest}.rs`, `apsis-cli` `tests/session.rs`, `apsis-viewer` `src/command.rs` (180) | IM | S1 |
   | S3t tests of drafts | `apsis-net`: `tests/draft.rs` (200) | TA | S2 |
   | S3 drafts; `Question` goes; tests = S3t | `apsis-net`: `src/{session,lib}.rs`, `tests/session.rs`, the `Session` literals of `tests/service.rs` (220) | NE | S3t |
   | S4 the wire: `Input.edit`, `Draft`, growth, and E5: propellant, attitude, levels, wheels, changes, outcomes, `last`, a plan's events | `apsis-net`: `proto/apsis.proto`, `src/{wire,service}.rs`, `tests/{service,proto}.rs` (300) | IM | S3, R6 |
   | S5t tests of the spread | `apsis-sim`: `tests/spread.rs`, `tests/data/spread_*` (150) | TA | L9 |
   | S5 `Spread`, `record_each`; tests = S5t | `apsis-sim`: `src/campaign.rs` (90) | NE | S5t |
   | S6 `spread.csv` | `apsis-io`: `src/campaign.rs`, `tests/campaign.rs`; `apsis-cli`: `src/lib.rs`, `tests/monte_carlo.rs` (120) | IM | S5, R5 |
   | V8 step 5, a live window | `apsis-viewer`: all | BU, surface | S1 |
   | V9 step 5, margins and power as series, outcomes | `apsis-viewer`: all | BU, surface | V8, R7 |
   | V10 step 6 by typed values | `apsis-viewer`: all | BU, surface | V8, S3 |
   | V11 step 6 by handles | `apsis-viewer`: all | BU, surface | V10 |

   - Pairs, tests then model: S3t-S3, S5t-S5; a pair lands together. S1 is first and waits for nothing. S1 and S2 are no
     physical model: their tests are in the task. Until S4 the service sends a prediction when it is finished, its parts
     as one message, so a remote client still gets none under fast estimates.
   - **What unblocks the viewer.** *S1 alone*: V8 has the live session, predictions as they grow, outdated ones, the
     margin board from `least`, alerts, subsystem changes. *R4 and R6, through R7*: margins and power as plots, burns as
     flown. *S2 and S3*: V10, with the plan beside the draft on the board, commit and undo; V11 needs no more engine.
     *S4*: nothing of steps 5 and 6 in process; it opens mode (iii). *S5, S6*: step 7.
   - **Shared files.** No S task edits `run.rs`, `schedule.rs` or `apsis-core` (the prototype's diff has neither):
     T-0401, R2, R4, L9, L11 and ADR 0051 task 5 keep their queue, and S1, S2 and S3 run beside it. Where they do meet:

     | File | Functions | Order |
     |---|---|---|
     | `session.rs` | S1 replaces `drain` and `predict` by one `grow`; R6 adds a line to that loop and a field; S3 replaces `answer`, `Question` and `End`, and edits `serve`, `post` and `spawn` | S1, R6 when R2 is in, S3; R6 and S3 in either order |
     | `wire.rs` | S1 `prediction`; R6 the test's literal; S4 the rest, an arm of `input` with it. L12 is merged | S1, R6, S4 |
     | `branch.rs` | S2 adds three functions; L9 edits `restart`, `configure`, `displace` | either; not at once |
     | `twin.rs` | S2 `Input` and `apply`; the couples' pulses charged twice (`docs/plan.md`) and open question 1 `cut`, `restart` | S2 first |
     | `campaign.rs` | L9 `apply`; S5 `record` and new items | L9, S5 |
     | `apsis-cli` `lib.rs` | R5, L15, S6, C1 | R5, then any |
     | the viewer's `source.rs` | S1, R6 (a literal), then V8 and R7 | S1, then one at a time |

   - S1's tests: the parts joined are the samples, events, violations and changes of a plain `Run`, bit for bit; where
     they end; `least` of a part; a reader that looks once at the end; an error mid-way; the last part alone has `stop`.
     S2's: `Edit` equals the plan written so; refused whole, for each reason, the plan unchanged; an unrunnable plan;
     `inverse`; an old record's bytes. S3t: the draft's samples are the committed plan's (covariance, constraints,
     subsystems, a controller, an edit on a sample, between two, before the first part is out); a newer `set` wins; an
     estimate before and after the edit; two drafts; a dropped handle and the session's end stop the threads; the record
     is that of a session without drafts. S5t: a linear two-body campaign against Phi P Phi^T at every sample, within
     the Wishart bounds of ADR 0039; `summarize` at the end; 1 and 8 threads.

**Open questions.** (1) Should the twin carry its duration tallies across an estimate? Recommended: yes, a core pair on
`twin.rs` and `run.rs` after R4: `cut` folds the constraints to t without closing them and the new plan starts from
those tallies; `Daily` then needs its first window's start, which is the plan's today. (2) Should `Schedule` refuse a
plan that does not run? Kept, for old records; gRPC clients can still send it. (3) A remote viewer cannot tell that its
scenario file is the session's: S4 could send the digest of the starting plan. (4) Not measured: the viewer drawing
while it reads, more than two drafts at once, the memory of a fork per part, the service from a second machine.
