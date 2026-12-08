# 0012. Headless CLI and benchmarks

Status: accepted
Date: 2026-12-08

## Decision
`apps/apsis-cli` builds the binary `apsis` with two Phase 1 subcommands. Both load the scenario with
`apsis_io::scenario::load` (ADR 0009), so `validate` accepts exactly what `run` accepts.

```text
apsis validate <scenario.toml>
apsis run <scenario.toml> --out <file.csv | file.bin> [--speed <factor>]
```

- `validate` prints one line to stdout, `ok <path>`, and exits 0. It does not propagate.
- `run` builds a `Plan` (ADR 0011) from the scenario (end = start + duration, the maneuvers as the schedule,
  `Scenario::force_models`), pulls every sample from `Run` and writes them with `apsis_io::trajectory` (ADR 0010):
  CSV for an `.csv` path, binary for `.bin`, any other extension is a usage error. The last sample is the state
  at the end epoch when the duration is a multiple of the output step; otherwise `Run::finish` supplies the
  final state, which is appended. `--speed` paces the pulls through `ClockMode::Accelerated { factor }` (1 is
  real time); without it the clock is `Unbounded`. Pacing never changes the file.
- Output: stdout carries only deterministic text (for `run`: the sample count and the final state as UTC label,
  position and velocity, 17 significant digits); wall time and progress go to stderr. The same scenario gives
  the same stdout and the same file bytes on every run.
- Exit codes: 0 success; 1 a scenario, propagation or I/O error, printed to stderr as the error chain; 2 a
  usage error (clap's default).
- The crate is a thin `main.rs` over a library function `apsis_cli::execute(args, stdout) -> anyhow::Result<()>`
  so that tests call it in-process; one end-to-end test spawns the real binary through `CARGO_BIN_EXE_apsis`.
  The first vertical slice (`BRIEF.md` section 20) is that end-to-end test on `scenarios/leo-24h.toml`.
- Benchmarks are Criterion benches in `crates/apsis-core/benches/` (ADR 0001), run by hand with
  `cargo bench -p apsis-core` in the background slice; the gate compiles and lints them (`--all-targets`) but
  does not run them. Each reports simulated seconds per wall second and states hardware, scenario, force
  models and tolerances in its name or in `docs/benchmarks.md`.

| Crate | Exact version | Licence | Use |
|---|---|---|---|
| `clap`, feature `derive` | 4.6.10 | MIT OR Apache-2.0 | argument parsing in `apsis-cli`; already built for `xtask` |
| `anyhow` | 1.0.105 | MIT OR Apache-2.0 | error chain in the binary only (ADR 0005); already built for `xtask` |
| `criterion` | 0.8.2 | Apache-2.0 OR MIT | dev-dependency of `apsis-core` for benches |

## Why
`BRIEF.md` section 12 names `apsis run` and `apsis validate`; rule 2 needs a run to be reproducible from its
command line alone, hence deterministic stdout and file bytes with timing kept on stderr. `clap` and `anyhow`
are already in `Cargo.lock` through `xtask` at these versions, so the CLI adds no new crate to the build.
`cargo deny check licenses` passes with all three added (checked in a scratch clone, 2026-12-08). No numerical
prototype: none of the three computes anything; the vertical-slice test is the proof of the wiring.

## Rejected
- Format chosen by a `--format` flag: a second source of truth beside the file name.
- Writing the trajectory to stdout: binary on a terminal, and no room for the summary.
- `assert_cmd` and `predicates` for CLI tests: `CARGO_BIN_EXE_apsis` and `std::process::Command` cover it.
- `argh`, `pico-args`, `lexopt`: smaller, but `clap` is already compiled for `xtask` and gives usage errors
  and help for free.
- Running benchmarks in the gate: wall-time measurements are not reproducible and would make the gate flaky.
- `divan`, hand-rolled `Instant` loops: the roadmap names Criterion, and its statistics are the point.
