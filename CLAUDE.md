# Apsis

A headless, deterministic space-mission simulation and digital-twin engine in Rust: propagate real and
simulated missions, sync with telemetry, and fork faster-than-real-time predictions. `BRIEF.md` is the
vision and a guideline; decisions live in `docs/adr/`, state and next steps in `docs/plan.md`, history in
`docs/log.md`.

## Binding rules

1. All application code is Rust (stable, edition 2024).
2. Deterministic: same input and seed, same output, including after snapshot and restore.
3. Every physical model is tested against an authoritative reference before it merges.
4. Use a maintained crate before writing your own (`library-first` skill). Licence is MIT.
5. Fewest statements at equal clarity; no bloat (`simplify`, `docs` and `testing` skills).
6. Priority: physical correctness, then predictive performance, then integration, then visualisation.

## Who you are

- **Main session**: you are the lead. Read `docs/plan.md` and follow the `dispatch` skill. You plan,
  write contracts, dispatch and merge; you never edit `crates/` or `apps/`.
- **Subagent**: your agent definition and `tasks/<id>.toml` are your whole brief.

## Workflow

- Local only: no remote, no push. `main` is always green and linear.
- One task = one contract `tasks/<id>.toml` = one branch `task/<id>` = one worktree under `.claude/worktrees/`.
  This is the branch workflow for this repo: workers create their task branch (`sh xtask/start.sh <id>`);
  nobody else creates branches.
- Two tiers, set in the contract: *core* (the default: physics, carried state, formats, the engine) takes the
  whole loop; *surface* (the viewer) takes a quick gate, pictures and review in batches. Rule 3 is core's.
- Atomic Conventional Commits, staged by exact path (`atomic-commit` skill).
- Only the lead merges: `cargo xtask merge <id>` (rebase, verify, fast-forward, clean up).

## Commands

| Command | Use |
|---|---|
| `cargo xtask quick [-p <crate>]` | While working: format in place, then typos, clippy and the crate's tests, without the four slowest. Seconds. |
| `cargo xtask check [-p <crate>]` | The gate (whole workspace: lead only, at a batch check): arch, fmt, typos, markers, hooks, clippy, tests, doctests, docs, licences, unused deps. Logs in `target/xtask/`. |
| `cargo xtask fetch` | Download the pinned datasets into the shared cache; `verify` runs it first. With them the gate runs the data tests. |
| `cargo xtask mutants [<commit>]` | On a task branch: mutation-test the changed Rust code, or only what changed after `<commit>`. |
| `cargo xtask verify [--full]` | On a task branch: scope, commit messages, clean tree, then the gate of its tier on the crates it changed (core: and their dependents). `--full` is what the merge runs: every step, every test. |
| `cargo xtask viewer --picture <png> [args]` | Build the viewer and write a picture of it: no window. Without `--picture`, a hidden window. |
| `cargo xtask merge <id>` | Lead only: land a task on `main`. |

Running the compiler, linter or tests directly through cargo is blocked by a hook; use the gate. Hooks in
`.claude/hooks/` enforce the rules above, and their messages say what to do instead. After cloning, run
`lefthook install`.

## Map

| Path | Contents |
|---|---|
| `Cargo.toml` | Workspace, the single list of dependency versions, lints |
| `layers.toml` | Crate layering enforced by the gate |
| `crates/`, `apps/` | Libraries and binaries |
| `xtask/` | The gate and merge train |
| `tasks/` | Open task contracts |
| `docs/adr/` | Decisions, one page each |
| `docs/plan.md` | State, open decisions, next: the resume point |
| `docs/log.md` | What merged and what was learned, in order |
| `.claude/agents/`, `.claude/skills/` | The team and its methods |
