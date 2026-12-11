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
- `owns` and `max_lines` are enforced by the write hook, at every commit and by `cargo xtask verify`; the rest is
  the worker's brief.
- `max_lines` counts Rust lines added by the whole branch. Set it tight: estimate, then do not pad.
- One task is one reviewable change in one crate. If `goal` needs the word "and" twice, split it.
- `accept` items are observable: a test, a command output, a number with a tolerance. Never "works correctly".
- A contract that implements a model never owns the reference tests or fixtures it must pass; those belong to
  the `test-author` task before it. The model contract names that task with `tests = "<id>"`: its branch is
  stacked on `task/<tests>`, and the pair merges together.
- Such a pair comes with a stub, committed with the contracts: `tasks/<model id>.stub/<repo path>` holds the
  model's file with every public item and `unimplemented!()` bodies, under a `//!` line and
  `#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]`, plus any other file it needs to compile (a
  `lib.rs` with the module declared). The stub is the exact API: both goals point to it instead of repeating
  signatures. `cargo xtask verify` compiles and lints the test branch against it; the tests still cannot run
  until the model task is done. The merge removes the stub.
- The test task owns no file under `src/`: its branch must build without the model, because `xtask` builds
  the workspace's libraries. When the model changes a signature, the stub also holds each source file that
  calls it, with the call edited, and the model task owns those files.
- A test goes in the crate whose item it exercises: `cargo xtask mutants` runs only the tests of the crate
  a mutant is in, so a test one crate up catches none of them.
- The worker sees only this file and the repo. Anything you know that it needs goes in `goal`.
