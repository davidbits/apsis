---
name: task-contract
description: Format and rules for tasks/<id>.toml, the contract a worker carries out. Use when creating or amending a task.
---
# Task contract

One file per task at `tasks/<id>.toml`, committed to `main` before dispatch. The worker's branch is `task/<id>`.

```toml
title = "Add Kepler two-body propagator"
agent = "implementer"
owns = ["crates/apsis-astro/src/kepler.rs", "crates/apsis-astro/src/lib.rs"]
max_lines = 150
goal = """
What to build and why, in a few sentences. Name the types and functions that must exist
and the files to read first. State every decision already made, with the ADR number.
"""
accept = [
  "propagate(state, dt) matches the Vallado example 2-4 to 1e-9 relative",
  "property test: energy and angular momentum are conserved over 100 orbits",
]
```

- `id` is `T-` plus four digits, increasing. `owns` are globs relative to the repo root; `*` crosses directories.
- `owns` and `max_lines` are enforced by hooks and by `cargo xtask verify`; the rest is the worker's brief.
- `max_lines` counts Rust lines added by the whole branch. Set it tight: estimate, then do not pad.
- One task is one reviewable change in one crate. If `goal` needs the word "and" twice, split it.
- `accept` items are observable: a test, a command output, a number with a tolerance. Never "works correctly".
- A contract that implements a model never owns the reference tests or fixtures it must pass; those belong to
  the `test-author` task before it. The model contract names that task with `tests = "<id>"`: its branch is
  stacked on `task/<tests>`, and the pair merges together.
- Both contracts of such a pair state the same public signatures in `goal`, exactly: the tests are written
  before the code exists and cannot compile until the model task is done.
- The worker sees only this file and the repo. Anything you know that it needs goes in `goal`.
