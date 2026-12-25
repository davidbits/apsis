# Plan

The resume point: what is true now, what is decided, what is next. The lead keeps it short and current: after
a merge, move the item from "Next" to "State" in one line. What merged, what was measured and what was learned
is in `docs/log.md` (search it with `rg`); decisions are in `docs/adr/`. The method is the `dispatch` skill.

## How to use this plan

- The roadmap below covers the whole scope of Apsis. Phases and items come from `BRIEF.md` and are a
  guideline: reorder, merge or replace them through an ADR. The binding rules in `CLAUDE.md` are not negotiable.
- Two tracks share `main`, the ADRs and the gate, and never a file: at most one open task owns a path.
  **Engine** (core tier): the rest of Phase 6. **Interface** (surface tier): Phase 7. When both want the same
  file or the machine, rule 6: the engine first.
- The interface consumes what the engine publishes. What it lacks becomes a core task; a builder never edits
  `crates/`.

## State (2026-12-24)

- **Phases 1 to 5 are complete**; their milestones run in the gate.
- **Phase 6**: attitude dynamics, subsystems, modes, commands, failures, constraints, optimisation, the
  attitude controller (library) and the ascent force (library) are merged and validated.
- **Phase 7**: ADRs 0057 (architecture), 0058 (stack: `eframe`/`egui` 0.38.1, `egui_tiles`, `egui_plot`
  0.39.0, our own renderer on `wgpu` 30; not Bevy) and 0059 (interaction design; its four recommended choices
  A are taken until v1) are accepted. Merged in `apps/apsis-viewer`: `cursor`, `interpolate`, `plot`, `view`,
  `source` (live and a finished run's files), `command`, and behind the feature `gui` a window of three
  regions that say "no run loaded", with `gui/picture.rs` rendering it to a PNG without a window. Engine
  requests E1 to E4 of ADR 0057 are merged.
- **The loop was changed on 2026-12-24** (`docs/research/retro-2026-12-24.md`, proposals A to H, all applied;
  measurements in the last entries of `docs/log.md`). Run for real in throwaway worktrees and a scratch clone:
  `start.sh`, the surface and core `verify`, the stamp, the stop hook, the tier refusal, the commit-size rule
  per tier, and `merge` over a moved `main`. **Not yet run: a real agent carrying a contract through it**
  (the harness calling the hooks, a `builder` reading its own pictures), and `mutants` since the change.
- Last batch check: whole gate ok at the T-0433 merge (2731d47f; 2026-12-25, 1950 tests, none skipped);
  batch review of what had skipped review (the lead's tooling fix, the serde pin): APPROVE. Merges since then: T-0425, T-0436, T-0406, T-0438, T-0437: **a batch check and a batch review (T-0425,
  T-0436, T-0437) were started at 9d9508da; record their results here** (log:
  `<session scratchpad>/batch-check-9.log`; if the session is gone, run `cargo xtask check` again).
- **Batch review of T-0425, T-0436, T-0437 (at 9d9508da): three findings, all in the viewer, to go into the
  next viewer task's contract (V10)**, each with the test named: (1) `src/source.rs` about 336: a stale
  `<stem>.covariance.csv` left by an earlier run into the same `--out` is shown as this run's sigma
  (`write_tracks` never removes it; only the epochs are checked): read it only when a craft of the plan
  has a covariance, test with a leftover file, and test the refusal "its rows are not at the epochs of
  the tracks"; (2) `src/events.rs` about 289, shown by `src/inspect.rs` about 335: a contact or eclipse
  spanning the latest prediction's reach is counted twice ("1 contacts in this run, 1 only in outdated
  predictions"): mark a detector's continuation as going on, as `add_violation` does; a detector case in
  the inspector test; (3) `src/events.rs` about 313 and 512: an outdated violation whose begin is unknown
  is said to have "begun at" the old plan's start and the alert takes that time: carry the unknown begin
  in `Cut::Since` and say "under way at T+... already: its begin is not known"; a test.
- **Paused by the user (2026-12-25): no new task is dispatched until the user says to go on.** In flight
  when paused: T-0435 and T-0439 (below). Carry each to its merge or leave its state here; a worker of a
  session that has ended cannot be resumed: its branch `task/<id>` and worktree stay, and a new worker
  continues from them.
- Batch review at the T-0403 merge (T-0396, T-0399): the last review's six findings are closed; two new ones,
  both in T-0405 (the map's bright track outside the timeline's window; a viewport closed by its cross stays
  the active one).
- **Interface step 1 is merged** (T-0384, 2411 Rust lines, the first real agent through the new loop):
  `apsis-viewer <scenario> --out <run>` shows a finished run around its body with play, rate, scrub and camera;
  `--picture <png> --at <s> --size <w> <h> --focus --distance --yaw --pitch` pictures any state. Pins added:
  `bytemuck`, `egui_kittest`, `image`; `egui_tiles` not yet (one viewport). Not run: the real window, frame
  time, runs near 1e6 samples. Pictures: `<scratch>/apsis-T-0384/`.
- **ADR 0053 has "Amendment: the loop"** (T-0385): `Propagator::drive` and `heading`, the run's order at one
  epoch, `Held`, the tests, and tasks L1 to L15 replacing T4 to T12. Accepted with it: an undriven segment keeps
  its bits but costs 0.06 to 0.30 % more instructions; a controlled day costs 0.34 s at 1 Hz (3.4 times the
  ADR's first estimate); a twin's update restarts the sample index at 0. Prototype: `<scratch>/apsis-T-0385/`
  (keep: the ADR cites it); `bsk` 2.12.2 runs in `<scratch>/apsis-T-0265/bsk/venv` (keep).
- Merged of the loop's tasks: L1 (T-0386, a couple's pulse ends at its cut) and L5 (T-0390, `Draws::sensor`:
  24 words a sample of the 32 reserved; past id 4094 or k 2^51 the position wraps into other draws, so the run
  must refuse them in L7).
- **Interface step 2 is merged** (T-0389, 2537 Rust lines): a run's events in lanes on the timeline (zoom to
  1 s, pan), previous and next event, markers and labels in the scene, the palette (Ctrl+P) with go-to by
  name; new arguments `--event`, `--timeline`, `--palette`. Pictures: `<scratch>/apsis-T-0389/` (its
  `leo-ops.toml` has every event kind and is not in the repo). Seen in them, for step 3's contract: the scene
  shows every event of the run at once, so labels pile on a small Earth (show those near the cursor or in
  the timeline's window); a zoomed lane with events only outside the window is blank with no hint; a marker
  can hide a craft's arrowhead. Engine request from it: the run's files do not record whether a scheduled
  maneuver or burn was applied nor when a burn really ended; the viewer infers both from the plan.
- L4 is merged (T-0391): `Held`, the `control` fields, `WorldError::Control`, `Failure::Wheel` and `Couple`,
  snapshot `VERSION` 21 (the plan's digests were repinned with it). Until L7 `controlled()` in `run.rs`
  refuses a controlled craft; a resumed `Held` without a control is not refused yet (L7). The wire and the
  scenario writer needed no arm for the new failures.
- **Interface step 3 is merged** (T-0392): object tree, inspector with units, plots on the timeline's cursor
  and window, tiled panels and named workspaces (`$XDG_CONFIG_HOME/apsis/viewer-workspaces.json`), one
  selection; `--do "<palette text>"`, `--workspaces <file>`. The batch review's items 1 and 3 are fixed and
  item 2's values read "derived from the plan". Pictures: `<scratch>/apsis-T-0392/`. Engine requests from it
  (the run's files lack them): covariance, constraint margins as series, array and battery power, wheel
  momentum, burn ends and flown flags. Detaching a panel needs `show_viewport_immediate`, a drag-out
  detector and the picture path drawing more than the root viewport: not built.
- **L2 and L3 are merged** (T-0387, T-0388): `Propagator::drive` and `heading`, 17 reference tests in
  `apsis-core` `tests/control_loop.rs`. Validation refused it twice before VALID; what was built differs from
  the amendment's item 1 and is recorded in the ADR under "As built" (fixed step kept across a cut, edges cut
  from 1 ns, roots only ahead of a carried start). `restores_keep_a_fixed_step_shorter_than_the_hold` makes
  6152 restores: put it among the tests `quick` skips if it is among the slowest.
- A gate hole was closed (`arch` now refuses a viewer test that uses the interface without
  `required-features = ["gui"]`): T-0392 merged such a file, and every core gate that builds the viewer as a
  dependent failed until T-0397.
- **Interface step 4 is merged** (T-0396): a frame per viewport (inertial, Earth-fixed, RTN of a craft; no
  LVLH), several scene viewports, the ground map, vectors, access lines, shadow arcs; the scene has at least
  half the window in every built-in workspace (Flight lost its plot, Plots its inspector). Pictures:
  `<scratch>/apsis-T-0396/`. Every timed test of the viewer now measures thread CPU time, best of several
  (`tests/common/cost.rs`; dev-dependency `rustix`, already in the lock): wall-clock limits failed the merge
  gate twice under the other workers' load. The crowded frame has the least room (10.8 of 16.667 ms). Engine
  requests from it: whether a detector's stretch is under way at the run's start; orientation of bodies other
  than Earth; the turning rate of RTN axes.
- T-0399 is merged: the batch review's six viewer findings (item 2 as "not computed" with the reason), the
  ground map's tracks limited to the timeline's window and four revolutions, markers never under a label;
  `tempfile` is now a direct dependency of the viewer (it was in the lock). **The interface now waits for the
  engine**: step 5 needs the live session's amendment (T-0400) and its tasks, R7 needs R2 to R6.
- **L6 and L7 are merged** (T-0393, T-0394): the attitude controller runs in `Run` (25 tests in `apsis-sim`
  `tests/control.rs`, the Basilisk row within 9.9e-13, 8.5e-15 rad/s and 1.1e-10 rad/s). Validated against
  an independent nanosecond loop: 471 random plans, 0 differ; resumes and forks bit for bit. A controlled day
  costs 0.25 s at T 1 s, 2.3 to 3.0 s at 0.1 s; an uncontrolled plan + 0.01 % instructions. `Run::held` is
  `None` until the run has taken an output sample. `configure` and `displace` refuse a controlled craft until
  L9. Not in the scenario file yet (L14) nor in a CSV (L15).
- **The RK4 restore defect is fixed** (T-0402, T-0403; validated): an undriven attitude in a segment whose
  forces have edges stores `Method::kept`'s step after a cut; bits moved only for RK4 with a split attitude
  and an edge. Snapshot `VERSION` stays 21 (no format change; a resume already ignored a stored short step).
  Left, already on `main` before: without an edge, a last step 1.01 steps long to within ulps can make 5 of
  49 600 aimed restores differ (q by 6.5e-9). The validator's remedy, `Method::kept` on every step, moved no
  r, v, q or w bit in 285 plans, only the stored `attitude.h`, and makes the `cut` condition in `turn`
  unnecessary: a small task on `propagator.rs` (tests first: the aimed case, in `attitude_restore.rs`).
- **ADR 0057 has "Amendment: the live session"** (T-0400, merged): predictions published in parts as they
  grow, one atomic `Edit`, drafts held by a handle (they replace `Question`, E3 and V7; parts replace E6; E5
  is S4; C1 stays), margins by the run's-files rule with `Session::scenario` giving the `Environment`, a
  campaign's spread along time. Its item 7 is the task table S1 to S6 and V8 to V11 with the order on shared
  files. The 21 ms were no measurement; measured, a one-revolution draft of `leo-campaign` without
  covariance at 60 s output: median 13.1 ms in process, 13.9 ms over gRPC loopback (12.6 to 22 ms under
  load); with a controller at 0.1 s, 0.3 to 0.4 s a revolution, no remedy known. Prototype kept at
  `/home/davidyoung/claude-scratch/apsis-T-0400/`. **S1 (implementer; `apsis-net` and the viewer's
  `source.rs`, `recording.rs`, `events.rs`) is first, waits for nothing and alone unblocks step 5 (V8)**:
  dispatch it when T-0405 has left the viewer. S2 after S1, then S3t with S3 (step 6).
  Decisions on its open questions, reversible: (1) the twin carries duration tallies across an estimate: yes,
  a core pair on `twin.rs` and `run.rs` after R4 (today a longest-gap violation disappears at each
  estimate); (2) `Schedule` keeps accepting what it did, for old records; S2's `Edit` refuses an unrunnable
  plan; (3) S4 sends the starting plan's digest. Defects it found: an overlapping `Schedule` is accepted,
  then no prediction comes and every estimate is refused (S2's `Edit` is the remedy; the old input stays);
  estimates faster than a prediction mean none is ever published (S1 fixes it).
- **The hang on tied epochs is fixed** (T-0401, reviewed twice): `Epoch`'s order is TAI's rounded to the ns
  and ties some ET epochs 1 ns apart; the run, the schedule, the twin and the branch now order every epoch
  by `schedule::et`, and `twin::mapped` counts in ET. A plan all in UTC, TDB or TAI gets the ET plan's bits
  (ADR 0003). 2000 random mixed-scale plans: `main` hung on 454, now none.
- **The stored attitude step is the configured one after every step** (T-0408, T-0409; validated): the last
  restore case is closed (0 of 49 600 aimed, 0 of 128 000 random). Accepted exception to "no bit moves": in
  10 of 6400 aimed runs the uninterrupted run's last q and w move (up to 1.0e-8) onto what a restore
  already gave; no pinned value moved.
- **S1 is merged** (T-0407, reviewed): a session publishes a prediction as its parts so far (first part in
  12 ms where the whole took 1.1 s, a day of `leo-campaign`), and `Session::scenario`. Limits: the viewer's
  `past` can have a gap if the plan changes again before the older prediction reaches the new start; until
  S4 a slow gRPC client can miss a finished prediction once a newer plan's first part replaces it. Next of
  the amendment: S2 (implementer; `twin.rs`, `branch.rs`, after T-0412 has left `branch.rs`), then S3t, S3.
- Open: **T-0404** (L13, 748 lines of tests of the controller's scenario keys, reviewed, fixed, done) under
  **T-0406** (L14, `scenario.rs`; contract and stub written, **not dispatched before L11 is merged**, and
  after T-0412 has left `scenario.rs`: rebase task/T-0404 on `main` first; the `"mode"` target is
  `{ mode = [axis, to] }`, a decision to add to ADR 0053's block); **T-0439** (implementer, L15: `<stem>.<name>.control.csv` and `scenarios/leo-pointing.toml`; then
  `reviewer`); next free slot: V10 (step 6 by typed values; the viewer is free; drafts and `Input::Edit` are merged); the viewer is free: V10 (step 6 by
  typed values) when a slot is;
  **T-0434** (test-author, A3: tests of launch in the run; then `reviewer`, then dispatch **T-0435**,
  numerics-engineer, A4, contract and stub written; then `reviewer` and `numerics-validator`).
  Next, when files free: S4 (the wire; write its contract from the tree: `proto/apsis.proto`, `wire.rs`,
  `service.rs`, tests; `Prediction::open` and outcomes too), A7 (test-author, `apsis-io` `tests/ascent.rs`;
  its model A8 needs a contract and stub first, after T-0406 has left `scenario.rs`), L15 after T-0406,
  V9 with R7 and V10 after T-0425, "tallies across an estimate" and A5 with A6 after A4.
- **T-0437 is merged** (gate only, in the batch review): `record.rs` reads every fate it writes; `fate_slot`
  is an exhaustive `match`, so a new `Fate` does not compile until it has a slot in `FATE_WORDS`.
- **S4 is merged** (T-0438, reviewed): `Input.edit`, `rpc Draft(stream Edit) returns (stream Drafted)`,
  `Predictions` part by part (`first`, `ended`; a late client gets what there is in one message), and on
  a prediction: outcomes (`Flown`), `open`, changes, `last`, a per-sample `craft` list, `Plan.start` (the
  starting plan's digest); `Axes` gains `BODY = 3`. A `Draft` call ends when the client closes its request
  side. An `Ascent` event fails the stream until A10. The newer-edit test relies on a 1000-day prediction
  outlasting a loopback round trip.
- **L13 and L14 are merged** (T-0404, T-0406; reviewed): `[spacecraft.control]`, its wheels and couples,
  the failures `wheel` and `couple`, read, refused and written back. As built against ADR 0053's block (a
  note is in the ADR): `target = { mode = [axis, to] }`; `rcs_propellant_kg` and `speed0_rpm` required; a
  tank not below the dry mass refused in the file only. Attitude control now lacks only L15 (the CSV).
- **Interface step 5 is whole** (T-0436, surface, 1111 lines, three pictures read; V9 with R7): burns and
  maneuvers as flown from the outcomes of a run's files or a session, an older run says what is not
  computed and its limit; margin and power plots by `constraint::margin` and `subsystem::power` at the
  rows; the viewer's own derivation is gone; a scenario edited after its run is refused by the outcomes
  digest. Its scenario with violations and subsystem changes is in the viewer's `tests/data/` (to ship
  under `scenarios/` in a core task). Left: at 1000 px the strip cuts "paused" once the workspace is
  changed; a low plot shows "least" but not "most"; in a session each new model evaluates open plots
  again (not measured on long runs).
- **T-0425 is merged** (surface, two pictures read): the live twin's ten review findings. A refused input
  and a session ended mid-prediction are said on uncut lines at 1000 px; the worst frame after 1e5 alerts
  is 6.5 to 11.5 ms and the worst idle frame 3.1 to 4.3 ms (CPU time, the suite beside it, load 64 to 93;
  before: 42 to 72 and 15 ms); the viewer reads `Prediction::open` and the fork's error, and drops its
  reader before joining. Left: the first strip line is still cut after the rate at 1000 px; a search
  typed into the palette still runs in the frame; the track upload moved off the UI thread is not
  measured (no GPU in a test); for up to a step an open violation shows on the lane with no alert listed.
- **A2 is merged** (T-0433, reviewed): `Event::Ascent`, `Action`, `Phase`, `SpacecraftConfig::vehicle`,
  `Fate::Grounded`, `IMPACT`, `Plan::separation`, `ForceTerm::Ascent`, `VERSION` 22. A run, a branch at
  `start()` and a twin (every input while its plan holds an `Ascent`) refuse a launch plan until A4 and A6.
  Three pins moved, not the ADR's two: the snapshot's bytes, `LEO_DIGEST` and the session's `RECORD` (its
  header and frames hold the plan's digest; the inputs' bytes are unchanged). Left for A4: a phase other
  than `Free` without a vehicle is not refused; a branch refuses a launch edit only at `start()`.
- **L10 and L11 are merged** (T-0423, T-0424; reviewed, VALID over 1000 random plans): `Array::normal_body`,
  the power of a body-fixed array from the attitude within each step, substeps cut by the hold and by the
  turn (`TURN`, 0.07 rad; the 8.4e-8 bound is for a turn about one axis). A controlled day with such an
  array costs 3.6 times one with a tracking array, an energy constraint on it about 8 times. Decided,
  reversible: `VERSION` stays 21 though the plan's digest now covers the field, so an older snapshot of a
  craft with an array is refused as `PlanMismatch` (A2 moves `VERSION`). Open defect on `main`, found by
  the validator, cause unknown: 2 of 400 random plans end in `StepSizeUnderflow`, both Sun-centred,
  force-free craft drifting at 1 mm/s (probe: `<session scratchpad>/v0424/`).
- **S3 is merged** (T-0430, T-0431; three reviews): `Session::drafts`, `Drafts::open`, `Draft::set`,
  `Drafted`; `Question` is gone. A draft never waits for the predictor and runs on from the nearest fork;
  a plan that fails before the edit is forked at its last sample; `open` of a part with no step yet is
  judged by `constraint::margin` at the fork (duration limits list nothing there). A LEO revolution's
  draft: first part 0.7 ms, revolution 15 to 17 ms at load 38 to 40 (ADR: 0.5 and 13.1 at 16 to 31), not
  measured again after the fix rounds.
- `serde` is pinned at 1.0.230 (T-0432; 1.0.229 was yanked for an MSRV mismatch between `serde_derive`
  and `serde_core`); no pinned byte or digest moved.
- **S6 is merged** (T-0429, reviewed): `apsis monte-carlo` writes `<stem>.spread.csv` (first line
  `# apsis-spread <version> <snapshot version> <digest> <centre> <orientation> <n>`; frame and n added to
  the ADR's columns), `apsis-io` `campaign::{write_spread_csv, read_spread, Spreads, SpreadRow}`; a failing
  nominal run is named as such; the run files' helpers (`upper`, `covariance_columns`, `digest`,
  `plan_header`) are shared in the crate. The viewer reads it in step 7.
- **R5 is merged** (T-0421, reviewed): a run writes `outcomes.csv` and `covariance.csv`; `--from` reads
  them and refuses covariance rows whose epochs differ from the samples; `replay` compares outcomes, not
  `covariance.csv` (the ADR does not ask); an older run without outcomes reads as `None`, `--from` on it
  fails naming the file. Added beyond the ADR: `TrajectoryError::Malformed(line)`, `record::covariance_path`.
- **S2 is merged** (T-0428, reviewed): `Edit`, `Edit::inverse`, `Input::Edit` (last variant; the pinned
  record keeps its bytes; `Input` is not `Copy`), `Branch::edit`, `Branch::without_covariance`,
  `Branch::plan`. Nothing converts an `Input` to a message, so `wire.rs` is unchanged until S4. The viewer's
  commands still send `Schedule` and `Cancel` (V10 moves them to `Edit`).
- **T-0426 is merged** (reviewed): a plan that cannot fork is published as a part whose `stop` is the
  error; each part has `open`, the violations open at its end with begin and worst so far, judged from
  completed integrator steps (up to a step late; a duration limit to the start of the step under way; a
  daily contact limit never listed); the fork is cancelled when every reader of the predictions is dropped.
  Decided, reversible: closing the inputs does not cancel (the service and the CLI send an estimate, close
  and expect the whole prediction). `Prediction::open` is not on the wire (S4) and the viewer does not read
  it yet (T-0425 items 5 and 8: read `open`, drop the reader before joining).
- **A1 is merged** (T-0427, reviewed, VALID): sunlight is finite and continuous at and below the equatorial
  radius (every value above it keeps its bits); a coasting stack more than 86 km + 1 m above the equatorial
  radius adds no force and turns no Earth: 1.013 times a plain craft, from 2.48. For A4: the exact `Impact`
  still turns the Earth at every call (1.31 times), the run wraps it with the height bound (1.017 in the
  worker's probe, `/home/davidyoung/claude-scratch/apsis-T-0427/`); a bad steering or aero index is silent
  above the air, so A8 refuses it at load. The validator's 600 random plans: 563 bit-identical, the 37
  others all with radiation pressure and all failing before the fix; one difference 176 m above the radius
  was not traced.
- **R6 is merged** (T-0422, reviewed): `Prediction` parts carry `outcomes: Option<Vec<Outcome>>`, joined in
  order by the reader, `Some` from a session. The viewer's three `source.rs` literals give `None` until R7.
- **ADR 0051 has "Amendment: the run"** (T-0420, merged): launch in the run as the engine is now; its item
  5 is the task table A1 to A11, replacing the ADR's tasks 5 to 11. Decisions in it: an impacted craft
  rests on the turning Earth with a row at every sample; no new `SpacecraftCheckpoint` field, `VERSION` 22;
  ADR 0053's refusal of a control holds for the stack and is lifted for a part from separation; a twin
  refuses updates while an ascent action lies ahead; the NESC bound is 6.7 m and 0.25 m/s (the spread of
  SIM 4 to SIM 5; SIM 6 is 92 m off, cause unknown, not a reference; NASA's page states no licence).
  Prototype kept at `/home/davidyoung/claude-scratch/apsis-T-0420/` (250 random launches, 50 818 resumes
  and forks, 0 differ). A1 is merged (T-0427). A2 (all the
  fields at once, 43 files) after L11 and A1; A4 after S2. Open in it: campaigns over the ascent itself,
  parallel engines, a controlled stack, the ground as terrain.
- **Interface step 5, first half, is merged** (T-0413, 3012 lines, pictures read): a scenario without
  `--out` opens a live session; the prediction grows as its parts arrive, an outdated one is marked until
  its successor covers it; the margin board (B), the alert list (A; holds 1 000 000, then drops the earliest
  and says so), now (N); arguments `--estimates`, `--record`, `--parts`. **For the next viewer task (V9 with
  R7: margins and power as plots by `constraint::margin` and `subsystem::power`, burns as flown from the
  outcomes, the derivation removed)**: at 1000 px wide the top strip is cut after "paused", so the
  prediction's reach and the alert count show only in the panes; the 1e5-alert test was loosened to the
  frame that brings the flood, best of ten (worst frames 17.8 to 27.5 ms under the whole suite's load, 8.6
  to 13.7 ms alone): bound the worst frame again by doing less in it; not built: acknowledging alerts, the
  5 s blink, sigma and covariance, detached windows; no shipped scenario has both violations and subsystem
  changes (pictures used a scratch copy of leo-power with an energy constraint: ship one). The engine does
  not publish: the begin of an open violation, or an open one less deep than an earlier; an error when a
  plan cannot fork (the viewer gives up after 60 s of silence); plans accepted between two reads of the
  `estimate` watch.
- **S5 is merged** (T-0418, T-0419; reviewed, validated): `campaign::Spread` (sums of d = branch - nominal;
  588 kB a day at 1440 samples whatever the branches; adding 200 branches 2.25 ms) and `record_each`. For
  S6 and the viewer: `add` panics on a branch whose length is not the nominal's (pass whole tracks); a
  variance that should be 0 can round below zero, growing with the branches (1.3e-14 d^2 at 200, 7e-13 at
  10 000, branches all off the nominal by d): clamp before a square root. `tests/spread.rs`'s header
  states its false-failure rate a little low for new seeds (nearer 5e-4 than 4e-4); the seed is fixed.
- **R3 and R4 are merged** (T-0416, T-0417; reviewed, validated): `constraint::margin` (4 to 68 ns a row)
  and `subsystem::power` (4.0 us a row; `None` for a mode the craft lacks, NaN when the Sun is lost) on a
  recorded row; `Tally::fold` orders a `Daily` window by ET. Accepted: `leo-constraints` + 0.77 %
  instructions (the run's margin calls the shared `Level::value`). As built, not in the ADR: `margin` is
  `None` for RAAN, argument of periapsis and true anomaly and does not check that a range's two craft share
  a frame; `power` reads contact at the row's instant, the run at a substep's middle.
- **L8 and L9 are merged** (T-0414, T-0415; reviewed twice, validated): `configure` and `displace` work on
  a controlled craft and keep the hold in force (596 of 596 bit for bit); a control `Controller::new`
  refuses is refused before anything is written; a campaign sets `stream` = k on every controlled craft and
  is refused while one burns (`BranchError::Spacecraft`, by `configure`); a twin's update on a sample
  charges its pulses once (was twice). The battery bounds check moved to `Track::starting` (a run's start
  and a resume; the retaken step never had an environment for an uncontrolled craft). A controlled campaign
  costs + 0.10 % a branch. `run.rs` `e.epoch() == s.epoch` was never a defect (`==` is exact within ET).
  **Next on `run.rs` after T-0417: L10 with L11 (`normal_body`)**: its stub needs `apsis-core`
  `subsystem.rs` with the field and every `Array` literal (one outside tests: `apsis-io` `scenario.rs`
  about 1067; tests in `apsis-sim` `run.rs`, `subsystem.rs`), so write it after T-0417 has merged; then
  T-0406 (L14).
- **R1 and R2 are merged** (T-0410, T-0411; reviewed): `schedule::Outcome`, `Fate`, `Run::outcomes()`; a
  checkpoint carries nothing new, `VERSION` 21, the benchmark + 0.0013 %. Undecided by the ADR and the
  tests: at the plan's end an `Open` burn is published after a maneuver of the same craft there. Next of the
  run's files: R3 with R4 (`constraint::margin`, `subsystem::power`; R4 takes `run.rs` after T-0415), R5
  (the files; `apsis-io`, `apsis-cli`, `estimate.rs`; it also owns `scenario.rs`, so before or after T-0406,
  not beside), R6 (`apsis-net`, 40 lines, any time now), then R7 in the viewer after T-0413.
- T-0412 is merged (reviewed): the optimiser, `Branch`'s staleness and the scenario's range checks order by
  ET. Left, no task: `constraint.rs` `Tally::fold` orders a `Daily` window by `Epoch`'s order (off by 1 ns
  on a tied pair; with the tallies-across-estimates pair after R4); `apsis-io` `ccsds/oem.rs` about 71
  (`span.contains`, parsed labels; a tie would only refuse a file).
- Found by T-0401's worker: `twin::mapped` counted its interval in the observation's scale (now in T-0401);
  hifitime's `to_time_scale(UTC)` is 1 s off in about the last 36 s before a leap second (seen 30 s before
  the 2016 one, read from its code, no task: confirm against SPICE before relying on UTC output there).
- Found by T-0394's validator, no task yet: a twin's update that lands on a sample epoch charges that
  sample's couple pulses twice (`Twin::cut` takes the sample at t, the new plan takes sample 0 at the same
  t): at most one hold's propellant per update. `twin.rs`, with L8/L9 or its own task.
- Queue on `run.rs`, one at a time after T-0401: R1 with R2 (outcomes), L8 with L9 (branches, campaigns,
  `stream`), R3 with R4, L10 with L11 (`normal_body`), ADR 0051 task 5 (launch). Beside them when free: L13
  with L14 (`scenario.rs`, after L11), R5, R6, L15 (with `record.rs`), then R7 in the viewer.
- **Batch review at the T-0395 merge (T-0392, T-0395, T-0397, `arch.rs`): CHANGES, seven findings, all in
  the viewer.** Finding 6 (the scene has under half the window, against ADR 0059 item 1) was sent to T-0396.
  The other six were T-0399's contract (merged):
  1. `source.rs:58-63`: with an impulse at the start, any initial velocity within |dv| of the first row
     passes, and a start impulse under about 1e-4 m/s can refuse a valid run. Require a zero difference
     (impulse skipped) or the impulse turned into the frame, tolerance scaled to |v|; tests in `tests/files.rs`.
  2. `quantity.rs:255-258`: `absent` reads the scenario's config, not the rows; a thermal node or mass
     properties added after the run shows `NaN K`. Read "not computed" from what the row lacks, or refuse.
  3. `gui/timeline.rs:315-343`: "derived from the plan" is dropped from a lane when the text does not fit.
     Put "derived" where it cannot be dropped (the lane's name) and assert it.
  4. `main.rs:141`, `gui/dock.rs:210`: the workspace file is truncated in place, and a cut default file stops
     every later start. Write to a temporary file and rename; for the default file start with the refusal in
     the strip and leave the file; keep the hard error for `--workspaces`.
  5. `gui/dock.rs:228-236`: `O` or `I` hides a panel that is behind a tab instead of bringing it forward.
  7. `inspect.rs:335,364`: no test of the `Part::Array` and `Part::Thermal` arms, nor of a failed save.
- **ADR 0057 has "Amendment: the run's files"** (T-0398, merged): outcomes of maneuvers and burns and the
  plan's digest in a new `<stem>.outcomes.csv`; `covariance.csv` from `run` too; margins and power as engine
  functions on recorded rows, in no file (accepted; columns stay the fallback if a reader outside Rust needs
  them); tasks R1 to R7, after T-0394 and T-0396. It found a viewer defect on `main`: a command and a rule
  firing at one epoch show the wrong mode and a skipped maneuver as flown (R7 fixes it). L15 must also own
  `apsis-io` `record.rs`. Open from it: how a live session gives the viewer its `Environment` for power.
  Prototype: `<scratch>/apsis-T-0398/` (keep: the ADR cites it).

## Next

Interface, in ADR 0059's build order (item 8), one surface task per step, each ending in pictures:

1. Steps 5 to 8 of ADR 0059 item 8, as written there. Before steps 5 and 6: the
   engine requests of ADR 0059 (predictions readable as they grow, an event replaced in one input, drafts in a
   session and over the service, margins as series, a campaign's spread along time) as an amendment of ADR
   0057 and core tasks, and a spike confirming a LEO revolution's draft in about 21 ms.
2. ADR 0057's remaining tasks: C1 on the CLI's `lib.rs`, E5 and E6, V7.

Engine, one at a time on `apsis-sim` `run.rs`:

1. ADR 0053's "Amendment: the loop", item 5: after T-0388 and T-0391: L6 to L15 (L6 and L12 first,
   side by side). The run and the scenario each need a refusal
   test that a control without `mass_properties` never reaches `command`.
2. ADR 0051 task 5: launch in the run (`run.rs` must drop rising `Impact` roots), then its remaining tasks.
3. ADR 0055, to be written: the Phase 6 milestone, a launch-to-orbit-to-operations mission end to end.

Small, when no task owns the files:

- `pieces` in `apsis-core` `propagator.rs` filters every 60 s part once per piece; the counting test's
  many-crossings row takes about 5 s; the benchmark drivers for the subsystem rows are described in
  `docs/benchmarks.md` but are not in the repo.
- A rounding helper in `apsis-core` `time.rs` (hifitime 4.3.2's `Epoch::round` and `Duration::round` are wrong
  for negative values with a fraction of 0.5 s or more), `catalogue.rs` and the viewer's `command.rs` on it,
  and `clippy.toml` banning both methods, with a line in an ADR.
- The perturbation harness for checking constructors (`<scratch>/apsis-T-0293/perturb.py`) into `cargo xtask`.
- Carried from Phase 1 by decision: `kepler::propagate` on fast hyperbolas (5.4 cm on a 661 s arc); a
  run-wide `max_steps`; a cross-check of the N-body reference against Orekit or GMAT; every integrator
  failure maps to `StepSizeUnderflow`; LVLH beside RTN with its first consumer.

Tooling, measured before it is changed again (`docs/research/dev-cpu.md`):

- `cargo xtask mutants` already gives each process 6 GB of address space (`prlimit`); T-0424's worker still
  saw an endless-loop mutant fill the shared slice's memory and reran under `systemd-run -p MemoryMax=12G`.
  Not measured by the lead: find which process grew (several at 6 GB each, or memory `--as` does not
  count) before adding a second cap.
- One test program per crate (its change 6): 117 linked test programs are rebuilt after any core edit.
- `SCCACHE_BASEDIRS` per call (its change 3): less needed now that a worktree starts from a copy of the
  compiled third-party crates; try only if a fresh worktree's first gate is still slow for core crates.

## Standing decisions and rules

- **The user looks at the interface only after v1.** The lead judges the look from pictures kept at each
  build step. No window is ever shown or focused: `cargo xtask viewer` opens one only in the hidden Hyprland
  workspace `special:apsis`; pictures (`--picture`) need no window.
- **The user's bar for the interface**: a simulator's instrument, not web conventions (Universe Sandbox is
  close in kind); offload to maintained crates at a high standard; the stack was chosen on performance, then
  ease of agentic use.
- **Legal and licence questions do not block building**: the user reviews them all after v1. Register: HYG 4.4
  (CC BY-SA 4.0; from Hipparcos, whose ESA terms are non-commercial); Yale BSC 5 (no licence stated); NASA Deep
  Star Maps 2020 (Hipparcos-2, Tycho-2, Gaia DR2); ETOPO 2022 (citation, no licence line); Solar System Scope
  textures (CC BY 4.0); the EGM2008 manifest licence string is the architect's wording. Crate licences stay
  gated by `deny.toml`.
- **CPU**: the user capped `background-apsis.slice` at 16 of 32 threads; `XTASK_WRAP` puts every gate step in
  it and the lead's own heavy commands use `--slice=background-apsis.slice`. The `sccache` server must have
  been started inside the slice (`cat /proc/$(pgrep -x sccache)/cgroup`), or its compiles escape the cap.
  Never share one `target` between worktrees (false passes, shown).
- **The `origin` remote is the user's and stays** (set up by the user). The lead never pushes and never
  removes or changes it.
- Keep `<scratch>/apsis-T-0348/` and `<scratch>/apsis-T-0351/repo`: ADRs 0056 and 0054 cite them.
- A worker from an earlier session cannot be resumed: remove its worktree, amend the contract with a "Fix
  round", and dispatch a fresh worker told to `git switch` the branch.

## Waiting on the user (none of it blocks)

- Station passes under 60 s (ADR 0054's sampling limit) need a decision.
- TDB against TT for a geocentric orbit at real timestamps (0.55 m along-track over a 3-day arc, T-0109).

## Roadmap

### Phase 1 - Simulation core

Decisions first, then the first vertical slice, then the rest of the core.

- [x] ADR: crate layout and layering: ADR 0001.
- [x] ADR: ODE integration: ADR 0002.
- [x] ADR: ephemeris, frames and time: ADR 0003.
- [x] ADR: units and state representation: ADR 0004.
- [x] Core types: Cartesian state, Keplerian elements and conversions (T-0006, T-0008, T-0009).
- [x] Time (T-0007; UT1 waits for Phase 3): epochs and time scales, continuous internal time, UTC only at boundaries. Reference: `hifitime` and
      SPICE leap-second data. Per ADR 0003: epochs in `TimeScale::ET`, never hifitime `TDB` (6.9 us off SPICE);
      the boundary parser rejects second 60 (hifitime reads it as 59); no arithmetic on UTC-scale epochs.
- [x] Reference frames (T-0033, T-0019): barycentric and body-centred J2000 through `Ephemeris::transform`, RTN.
      Body-fixed and ecliptic axes wait for the Phase 3 BPC, LVLH for its first consumer (ADR 0008). Reference: SPICE.
- [x] Analytical two-body propagation (T-0010, T-0011).
- [x] Numerical integration: RK4, DOPRI5 and DOP853 behind one propagator interface (T-0016, T-0017).
- [x] Composable force models as traits; point-mass gravity first (ADR 0006; T-0014).
- [x] Impulsive maneuver (T-0018, T-0019). Reference: Hohmann transfer delta-v, Vallado.
- [x] Scenario loading from TOML with a versioned schema (ADR 0009; T-0034, T-0035).
- [x] Trajectory export: CSV and a versioned binary format (ADR 0010; T-0027, T-0028).
- [x] Headless CLI: `apsis run` and `apsis validate` (ADR 0012; T-0039).
- [x] **First vertical slice** (T-0038, T-0039; benchmark in T-0043) (`BRIEF.md` section 20): load a scenario, propagate 24 h, execute a scheduled
      maneuver, export the trajectory, validate against a reference, benchmark.
- [x] Dataset management (ADR 0007; T-0015, `cargo xtask fetch`): manifests with source, version, retrieval
      time, validity, SHA-256 and licence; `cargo xtask fetch` with pinned, cached, offline use.
- [x] Ephemerides through `anise` (ADR 0008; T-0032, T-0033): Sun, planets, major moons; immutable and shared by `Arc`. Reference: SPICE.
- [x] N-body propagation with third-body gravity (T-0036, T-0037). Reference: published reference trajectories, GMAT or Orekit.
- [x] Simulation clock (`Realtime`, `Accelerated`, `Unbounded`) and deterministic event scheduler (ADR 0011;
      T-0024, T-0030, T-0031); simulation
      time, wall time, step size and output rate independent. Reference: deterministic replay.
- [x] Criterion benchmarks for propagation (T-0043; `docs/benchmarks.md`), reporting simulated seconds per wall second with hardware, scenario,
      models and tolerances stated.

**Milestone:** Earth-orbit and interplanetary trajectories propagate to within stated tolerance of reference
solutions, in the gate.

### Phase 2 - Spacecraft and mission engine

- [x] ADR: entity and component model: ADR 0013 (T-0044), plain structs; immutable vehicle configuration in an
      `Arc` slice, separate from mutable `WorldState`.
- [x] Spacecraft entity with rigid body and mass properties (translation only): T-0048, and the run over a
      world, T-0057.
- [x] Propulsion: finite-duration burns, thrust and specific impulse, mass depletion (ADR 0016; T-0053 to
      T-0059; in the scenario schema since T-0073). Reference: the rocket equation and an independent
      integration; GMAT was not usable.
- [x] Mission events driven by the scheduler: maneuvers and burns (ADR 0015, 0016). Mode changes and
      commands moved to Phase 6 by the user's decision: a mode has no meaning before subsystems exist.
- [x] Eclipse detection (umbra and penumbra) as integrator events (ADR 0018; T-0063 to T-0071). Reference:
      CSPICE `gfoclt`. Open: the run loop reacting to located events.
- Ground tracks, line of sight and access windows: moved to Phase 3 by the user's decision (they need
  Earth-fixed axes).
- [x] Scenario definitions for LEO, GEO, lunar and interplanetary cases; JSON alongside TOML (ADR 0020;
      T-0072 to T-0074).
- [x] World-state snapshot and restore; versioned checkpoint format (ADR 0019, 0022; T-0066, T-0067, T-0083,
      T-0084).
- [x] Replay of a recorded run (ADR 0022; T-0084). Reference: bit-identical output on one platform.
- [x] Lambert targeting (ADRs 0014, 0017; T-0051, T-0052). Reference: published Lambert test cases (Vallado,
      Curtis, Battin, Der, GMAT) and the Kepler round trip.

**Milestone:** a complete spacecraft mission runs reproducibly without a GUI, and replays identically from a
checkpoint.

### Phase 3 - High-fidelity environment

- [x] Earth orientation: ITRF93 from NAIF's combined Earth BPC, pinned in the manifest (ADR 0023; T-0087 to
      T-0089). No UT1 in Phase 3. Reference: CSPICE frame transformations.
- [x] Ground-station access windows (ADR 0026; T-0110 to T-0115). Ground tracks: by decision left
      to consumers through `transform` and `geodetic` (T-0089, tested against CSPICE). Line of sight between
      spacecraft (ADR 0033; T-0150, T-0167 to T-0169). Reference: CSPICE `gfposc` and `gfoclt`.
- [x] Gravity: J2, then J3 and J4, then spherical harmonics of configurable degree and order, up to EGM2008
      (ADR 0025; T-0098 to T-0100, T-0105, T-0106, T-0108, T-0109 Orekit arc, T-0116 benchmarks).
      Reference: EGM reference cases; GMAT or Orekit.
- [x] Atmosphere: exponential model, then NRLMSISE-00 through a validated crate; space-weather ingestion
      (F10.7, Ap) (ADR 0029; T-0130, T-0134, T-0136, T-0139, T-0140, T-0145, T-0147, T-0148, T-0157).
      Reference: the model's published cases; Orekit.
- [x] Atmospheric drag force model (ADR 0027; T-0118, T-0119, T-0124 to T-0126, T-0129), with the
      exponential atmosphere.
- [x] Solar radiation pressure with eclipse shadowing (ADR 0028; T-0121 to T-0123, T-0127, T-0128, T-0135,
      T-0137, T-0138, T-0141).
- [x] Ground infrastructure: stations with masks and availability (ADR 0030; T-0131 to T-0133, T-0142,
      T-0143, T-0146).
- [x] Fidelity profiles: named sets of force models and tolerances selectable per scenario and per vehicle
      (ADR 0031; T-0144, T-0151, T-0153).
- [x] Minor bodies configurable from kernels (ADR 0032; T-0149, T-0152, T-0154, T-0155, T-0159).

**Milestone:** high-fidelity Earth-orbit propagation matches GMAT or Orekit over multi-day arcs within stated
tolerance.

Met (T-0109, T-0166): `crates/apsis-io/tests/orekit_arc.rs`, five three-day arcs against Orekit, each within
0.1 m and 1.2e-4 m/s. Phase 3 is complete (2026-12-11).

### Phase 4 - Predictive engine

- [x] Independent branches forked from an immutable snapshot; shared read-only environment; the live simulation
      is never mutated by a prediction.
- [x] Branch modifications: maneuvers, burns, configuration, displacement, end, output, detectors (station
      availability). Component failures come with Phase 6's components: there is none to fail yet.
- [x] Parallel branch execution: bounded threads, cancellation, resource limits (ADR 0038: scoped threads,
      no `rayon`).
- [x] Prediction versioning and invalidation when the live state updates.
- [x] Estimated state type: state, covariance, epoch, frame, provenance.
- [x] State-transition matrix and covariance propagation. Reference: finite-difference check; Orekit.
- [x] Monte Carlo: parameter sampling with a named seeded generator, deterministic per-branch seeds, stable
      ordering of aggregated results. Reference: statistical reference distributions.
- [x] Sensitivity analysis and statistical aggregation; outputs report uncertainty and model assumptions.
- [x] CLI: `apsis predict` and `apsis monte-carlo`.
- [x] Performance: prediction latency, steps per second, memory per branch, Monte Carlo throughput, parallel
      scaling, error against reference; target 100x real time for a representative orbital scenario, then 1000x.
      Start with the per-step cost Phase 3 added: `rk4_10s` went from 771 us to about 1.1 ms per 24 h (40 ns
      a step) between b92c04b and d8a3e54; and measure on a machine with nothing else running.

**Milestone:** hundreds of alternative mission futures run and compare faster than real time, reproducibly.

Met (T-0206, T-0207): `apps/apsis-cli/tests/milestone.rs`, 300 futures of `scenarios/leo-campaign.toml` compared
in 7.6 s, byte-identical on a repeat and on 8 threads; one future runs 2.7e5 times real time on one core.
Phase 4 is complete (2026-12-12).

### Phase 5 - Real-time digital twin

- [x] ADR: service boundary: modular monolith first; what justifies a separate worker or server.
- [x] CCSDS Orbit Data Messages: OPM, OMM, OEM read and write. Reference: CCSDS example messages.
- [x] SGP4 propagation with explicit TEME handling. Reference: Vallado SGP4 verification vectors.
- [x] Public catalogue ingestion from Space-Track or CelesTrak (GP/OMM); never treated as precise ephemerides.
- [x] Telemetry ingestion on `tokio`: timestamped, out-of-order, missing and stale data, provenance, connection
      recovery, historical replay. The physics engine never depends on the network.
- [x] Measurement models and updates; extended and unscented Kalman filters. Reference: Orekit orbit
      determination; filter consistency tests. The extended filter only: ADR 0045 rejected the unscented.
- [x] Orbit determination and state reconciliation into the current best estimate. Sequential only: batch
      orbit determination has no ADR and is not built.
- [x] Continuous predictive execution from the live estimate.
- [x] Remote service API: Protobuf and gRPC (`prost`, `tonic`); `apsis serve`.

**Milestone:** a digital twin stays synchronised with a real orbital object from available observations and
continuously predicts its future state.

Met (T-0264): the twin of Sentinel-1C, ADR 0048. Its limits: the fixes are a smoothed orbit product from the same
tracking as the truth, the bounds are 2x the prototype's values, and the predicted covariance is about tenfold too
wide. Phase 5 is complete (2026-12-16).

### Phase 6 - Vehicle dynamics and launch

- [x] Six-degree-of-freedom dynamics with quaternion attitude. Reference: Basilisk; torque-free motion and
      momentum conservation.
- [ ] Attitude control: reaction wheels and thrusters, actuator limits, sensor noise, control laws.
      (The controller is merged and validated; not yet in the run or the scenario file.)
- [x] Subsystems with configurable fidelity: power generation and battery, thermal, communications, data
      storage, flight-software modes, failures.
- [x] Mode changes and commands as scheduled mission events, with the flight-software modes above (moved
      from Phase 2).
- [x] Constraint evaluation: power, access, thermal and orbital limits (ADR 0054, T1 to T15: the run, files,
      CLI, campaign, session, and the margin as an optimiser quantity).
- [ ] Launch vehicles on the same entity model: stages, engines, propellant, changing mass and inertia.
- [ ] Ascent: thrust curves and throttle, drag, guidance programs, staging, fairing separation, payload
      deployment, all as scheduled events. Reference: a published ascent trajectory.
- [x] Maneuver and mission-plan optimisation.

**Milestone:** a launch-to-orbit-to-operations mission simulates end to end.

### Phase 7 - Native 3D interface

- [x] ADR: viewer architecture: the viewer consumes snapshots and submits commands; it never owns physical
      state, and interpolation never touches integration. (ADRs 0057, 0058, 0059.)
- [ ] Our own `wgpu` renderer under `eframe` (ADR 0058, not Bevy) for Solar System, planet-centred and
      spacecraft views.
- [ ] Camera-relative coordinates over the `f64` state (`view.rs`, merged; no `big_space`); true-scale and
      labelled illustrative modes.
- [ ] Trajectories, ground tracks, maneuver and thrust vectors, access lines, launch trajectories, uncertainty
      envelopes.
- [ ] `egui` controls: simulation speed, scenario branching, event timeline.
- [ ] Telemetry and analysis plots with `egui_plot`.
- [ ] NASA imagery assets recorded in dataset manifests; `apsis viewer`.

**Milestone:** the complete platform is operable from the native desktop application.

### Across all phases

- [ ] Numerical reproducibility within stated tolerances across supported platforms.
- [ ] Optional YAML scenario support.
- [ ] Public Rust API matching the shape in `BRIEF.md` section 12, with a crate-level example per crate.

## Where the rest is

`docs/log.md`: every merged task with its measurements and limits, "Lessons for contracts", "Open tooling
decisions", "Dependency findings". `docs/benchmarks.md`: performance figures. `docs/research/`: the surveys,
spikes, the CPU study and the retrospective.
