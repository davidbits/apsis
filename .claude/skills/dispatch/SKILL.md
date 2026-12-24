---
name: dispatch
description: The lead's build loop - choose the next task, route it to the right agent tier, review, merge. Use at session start and after every merge.
---
# Dispatch loop

Two tiers (`docs/research/retro-2026-12-24.md`). The tier is a field of the contract and `xtask` enforces it.

| | Core | Surface |
|---|---|---|
| What | physics, numerics, determinism, carried state, wire and file formats, the CLI, the engine's API | the viewer (`apps/apsis-viewer/`), documents |
| Task size | one reviewable change in one crate | one visible step, 600 to 1000 Rust lines is normal |
| Worker's gate | every step, without the four slowest tests; mutation testing | `cargo xtask quick` (seconds) |
| Before the merge | `reviewer`; `numerics-validator` for a physical model | the lead looks at the pictures |
| Review | before the merge | in batches, findings fixed forward in the next task |
| At the merge | every step and every test, on the changed crates and their dependents | the same |

1. Read `docs/plan.md`. Pick every unblocked item whose owned paths are disjoint from the others. Up to three
   building workers at once; at most two of them with wide gates (`apsis-core`, `apsis-sim`, `apsis-io`).
2. Prepare `main` so workers need no shared files: place new crates in `layers.toml`, then commit.
   A new dependency needs an ADR (`library-first`). Do not add it on `main`: the gate rejects a workspace
   dependency no crate uses. The first task that uses it owns the root `Cargo.toml` and `Cargo.lock` as well.
3. Write and commit one contract per task (`task-contract`): the result and the decisions, not the code.
4. Spawn the contract's agent with the prompt `Task <id>. Read tasks/<id>.toml and carry it out.` and nothing else.
   Independent tasks go out in one message so they run in parallel.
5. Act only on a worker's final report (`DONE` or `BLOCKED`), never on an interim notice.
   - Surface, `DONE`: Read each picture it names. If a picture shows the `accept` items, merge. If not, send
     what you see back to the same worker with SendMessage, once, in one message.
   - Core, `DONE`: run `reviewer`, plus `numerics-validator` for any physical model, each with the prompt
     `Task <id>. Worktree <absolute path>.` and nothing else, in one message. Send `CHANGES` or `INVALID`
     findings back to the original worker with SendMessage. A fix round is not a new review: when the worker
     reports the listed findings done, merge. Send it back to the reviewer only when the fix went beyond the list.
     A core branch under 60 added Rust lines that changes no physical model and no carried state (tests,
     wiring, docs, a fully specified fix) merges on the gate alone and is read in the next batch.
   - `BLOCKED` on a decision: make it, amend the contract, resume the worker. On difficulty: one tier up.
6. Merge (`merge-train`). Then `docs/plan.md`: move the item from next to done in one line, and anything a
   fresh session must know. `docs/log.md`: one entry, only if something was learned (a limit, a decision, a
   lesson). Commit both together and go to 1.
7. Batch check, after every five merges or before a milestone, whichever comes first: on `main` run
   `cargo xtask check` (the whole workspace, the only time it runs) and give the reviewer the range
   `<last batch>..main` for the surface work and the small branches that skipped review. Its findings go
   into the next task's contract on the same files, or a fix task of their own if none is planned. Record
   the commit in `docs/plan.md`. A gate failure here is fixed before any further dispatch.

## Routing

| Work | Agent | Model |
|---|---|---|
| Find where something is | `scout` | haiku |
| A visible step of the viewer | `builder` | opus |
| Feature in one crate with clear acceptance criteria; scaffolding, manifests, renames, fixtures | `implementer` | sonnet |
| Reference and property tests for a model | `test-author` | sonnet |
| Crate layout, trait boundaries, dependency spikes | `architect` | opus |
| Integrators, frames, harmonics, filters, covariance | `numerics-engineer` | opus |

## Rules

- A physical model gets two tasks: `test-author` writes the reference tests first, then the model is implemented
  against them. Commit both contracts and the stub together, the model's with `tests = "<test task id>"`
  (`task-contract` describes the stub). Dispatch the test task; when it reports `DONE`, have `reviewer` check
  it, then dispatch the model task. Never merge the test task alone: `cargo xtask merge <model id>` lands both.
- If the model worker reports a reference test as wrong, send it to the test worker, never to the model worker.
- Never run two tasks whose `owns` overlap. Never let a worker edit `layers.toml` or tooling.
- Two builders may share the viewer only with disjoint module lists, and then exactly one of them owns the
  files that wire modules together (`gui/mod.rs`, `lib.rs`, `main.rs`, the crate's `Cargo.toml`).
- What the viewer lacks from the engine is a core task of its own, dispatched beside the surface task, never
  an edit to `crates/` by a builder.
- A window opens only through `cargo xtask viewer` (hidden workspace, never focused). Pictures need no window.
- `.claude/ledger.jsonl` has one row per agent stop with its tokens and wall seconds (an agent's last row is
  its total). A task that cost far more than its peers was specified badly: fix the contract, not the agent.
- When an agent makes a mistake a check could have caught, apply `retro` before continuing.
