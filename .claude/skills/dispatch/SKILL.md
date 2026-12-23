---
name: dispatch
description: The lead's build loop - choose the next task, route it to the right agent tier, review, merge. Use at session start and after every merge.
---
# Dispatch loop

1. Read `docs/plan.md`. Pick every unblocked item whose owned paths are disjoint from the others.
2. Prepare `main` so workers need no shared files: place new crates in `layers.toml`, then commit.
   A new dependency needs an ADR (`library-first`). Do not add it on `main`: the gate rejects a workspace
   dependency no crate uses. The first task that uses it owns the root `Cargo.toml` as well, and its contract
   gives the exact `[workspace.dependencies]` lines to add.
3. Write and commit one contract per task (`task-contract`).
4. Spawn the contract's agent with the prompt `Task <id>. Read tasks/<id>.toml and carry it out.` and nothing else.
   Independent tasks go out in one message so they run in parallel.
5. When a worker reports `DONE`, run `simplifier`, then `reviewer`, plus `numerics-validator` for any physical
   model, each with the prompt `Task <id>. Worktree <absolute path>.` and nothing else.
   Run `simplifier` only when the branch adds more than 150 Rust lines or needed its `max_lines` raised: on
   smaller branches written to a tight limit it found one line in six runs.
   Send `CHANGES` or `INVALID` findings back to the original worker with SendMessage.
   A fix round is not a new review: when the worker reports the listed findings done, merge. Send it back to
   the reviewer only when the fix went beyond the list. A branch under 60 added Rust lines that changes no
   physical model (tests, wiring, docs, a fully specified fix) merges on the gate alone; the reviewer reads
   those together in the next batch (step 7). Not when it reads or writes state carried across a fork,
   a resume or a checkpoint (tallies, snapshots, health): that branch is reviewed before it merges,
   whatever its size (T-0337: 3 defects in under 30 lines).
6. Merge (`merge-train`), update `docs/plan.md`, commit it, and go to 1.
7. Batch check, after every five merges or before a milestone, whichever comes first: on `main` run
   `cargo xtask check` (the whole workspace, the only time it runs) and give the reviewer the range
   `<last batch>..main` for the small branches that skipped review. Record the commit in `docs/plan.md`.
   A failure here is fixed before any further dispatch.

## Routing

| Work | Agent | Model |
|---|---|---|
| Find where something is | `scout` | haiku |
| Fully specified, no decisions: scaffolding, manifests, renames, fixtures | `mechanic` | haiku |
| Feature in one crate with clear acceptance criteria | `implementer` | sonnet |
| Reference and property tests for a model | `test-author` | sonnet |
| Crate layout, trait boundaries, dependency spikes | `architect` | opus |
| Integrators, frames, harmonics, filters, covariance | `numerics-engineer` | opus |

Choose the cheapest agent that can finish without making a design decision. If a worker reports `BLOCKED`
on a decision, make the decision, amend the contract and resume it; if it failed on difficulty, re-dispatch one tier up.

## Rules

- A physical model gets two tasks: `test-author` writes the reference tests first, then the model is implemented
  against them. Commit both contracts and the stub together, the model's with `tests = "<test task id>"`
  (`task-contract` describes the stub). Dispatch the test
  task; when it reports `DONE`, have `reviewer` check it, then dispatch the model task. Never merge the test task
  alone: `cargo xtask merge <model id>` lands both.
- If the model worker reports a reference test as wrong, send it to the test worker, never to the model worker.
- Never run two tasks whose `owns` overlap. Never let a worker edit `layers.toml` or tooling.
- The root `Cargo.toml` is yours, with two exceptions, each spelled out line by line in the contract: the first
  task to use a new dependency adds it, and the first crate under a new top-level directory (such as `apps/`)
  adds the `members` glob, because the glob fails until the directory exists. One open task at a time owns it.
- Read `.claude/ledger.jsonl` after each task. A task that cost far more than its peers was specified badly: fix the contract style, not the agent.
- When an agent makes a mistake a check could have caught, apply `retro` before continuing.
