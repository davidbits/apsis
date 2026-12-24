---
name: task-contract
description: Format and rules for tasks/<id>.toml, the contract a worker carries out. Use when creating or amending a task.
---
# Task contract

One file per task at `tasks/<id>.toml`, committed to `main` before dispatch. The worker's branch is `task/<id>`.
A contract states the result and the decisions already made. It does not design the code: no function
bodies in prose, no list of fields, no line budget guessed before the work is understood.

```toml
title = "A finished run's trajectory around its body, with play, rate, scrub and camera"
agent = "builder"
tier = "surface"
owns = ["apps/apsis-viewer/**", "Cargo.toml", "Cargo.lock"]
goal = """
The result, as a user or a caller meets it, in a few sentences. Then: the decisions already made, each with
its ADR and item; what exists to build on (paths); what is out of scope. Anything the lead knows that the
worker cannot find in the repo.
"""
accept = [
  "`apsis-viewer scenarios/leo-24h.toml --out <run> --picture p.png` shows the orbit around the Earth",
  "test through the interface: Space pauses, a drag on the timeline moves the epoch shown",
]
```

- `id` is `T-` plus four digits, increasing. `owns` are globs relative to the repo root; `*` crosses
  directories. Own the crate (`apps/apsis-viewer/**`, `crates/apsis-io/**`), or the modules when two open tasks
  share a crate. `owns` is enforced by the write hook, at every commit and by `cargo xtask verify`.
- `tier = "surface"`: the viewer (`apps/apsis-viewer/`), documents and new lines in the root `Cargo.toml`.
  Quick gate, no mutation testing, no review before the merge, one visible step per task (600 to 1000 Rust
  lines is normal), accepted on tests and pictures. `verify` refuses a surface branch that changes anything else.
  Everything else is core, the default: physics, numerics, determinism, state carried across a fork, a
  resume or a checkpoint, wire and file formats, the CLI, the engine's API.
- `max_lines` is optional and rarely worth setting: `verify` prints the Rust lines a branch adds and the worker
  reports them. Set it only to keep a mechanical task from growing; when set it is a hard stop.
- `accept` items are observable: a test, a command output, a picture of a named thing, a number with a
  tolerance. Never "works correctly". For surface work include the paths a reviewer would ask for: the entry
  production uses, each error shown to the user, input that is cut or missing.
- A dependency a task adds: the contract gives the exact `[workspace.dependencies]` line (the ADR's pin) and the
  task owns the root `Cargo.toml` and `Cargo.lock`. One open task at a time owns them.
- Core, a physical model: its contract never owns the reference tests or fixtures it must pass; those belong to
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
