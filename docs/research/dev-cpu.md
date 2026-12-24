# Why development here loads the CPU, and how to make it light

Measurements and proposals for the lead (T-0381); nothing here is applied. Taken 2026-12-24 at 7e95c38 on a Ryzen 9
5900XT (16 cores, 32 threads, 62 GB), rustc 1.100.1. S = `/home/davidyoung/claude-scratch/apsis-T-0381` (scripts,
logs, `bench.txt`; build directories deleted). **CPU s** is user + system time.

**Short answer.** One gate run or one mutation run takes about 20 of the 32 threads, and a merged task pays for several.
The avoidable part: the stop hook repeats a gate that has just passed, full debug information is built for 500
third-party packages, each worktree rebuilds much of what another has built, and four tests are a third of the test
time. About half of the CPU logged on this machine since 22 December was not Apsis.

## 1. How it was measured

- **History**: systemd logs the CPU of every finished scope, and each gate step is one (`XTASK_WRAP`).
  `S/journal.py` sums 21 798 scopes from 22 December 00:00 to 24 December 17:27 by command line.
- **Gate runs per task**: `S/gates2.py` counts `cargo xtask` calls in this project's agent transcripts; the ledger
  gives the stops. A few calls quoted inside other commands are counted too.
- **Experiments**: clones of this branch in S, `/usr/bin/time` around each step, `-j 12` unless said. My builds and test
  runs were in the background slice, one at a time. Outside it: the small `xtask` build that starts a gate, and the
  wake-up probe, which stands in for a desktop program.
- **Load**: never idle. Load average was 47 to 165 throughout, from T-0380's gate and mutants and several Go suites of
  other projects. Contention inflates CPU s (the same 1516 tests cost 724 at load 94 to 47, and at most 1307 at load 70
  to 110, a step that included a 30 s build), so compare rows taken at similar load and read differences under 10 % as
  noise. Each figure is one run, except where two are given.

## 2. Where the CPU goes

All finished scopes, 712 CPU hours. Shares are of that total.

| Cause | CPU h | Share | Note |
|---|---|---|---|
| Not Apsis: other projects, editor, browser | 373 | 52 % | includes scopes I could not name |
| Mutation runs | 145.5 | 20 % | 112 runs, median 1966 CPU s, largest 35 069 |
| Test step of the gate | 109.3 | 15 % | 633 runs; 247 wide ones (workspace or `rdeps`) are 88 h of it |
| Other Rust: spikes, validators, prototypes | 45.9 | 6 % | two of these scopes, 18 h, look like the `sccache` server too |
| `xtask merge` and `verify` scopes | 32.9 | 5 % | a few scopes outlived their command by hours: the `sccache` server, by inference |
| clippy; doctest; everything else in the gate | 2.7; 1.2; under 2 | 1 % | not worth changing |

**The `sccache` server hides compile cost.** It runs `rustc` itself, so cached compiles are charged to whichever scope
started the server, not to the step. Today that was T-0380's mutation scope: 4909 CPU s when the mutants ended, 14 346
later in the same afternoon with only the server left in it. The server also takes that scope's *slice*: started from a
call outside `background.slice`, every cached compile would run at the desktop's weight. `stop.py` makes such calls.
I found the mechanism, not a case of it: today's server was in the background slice.

**One gate, whole workspace with the interface** (CPU s; wall s in brackets):

| Step | Cold, no `sccache` | Nothing changed | After an edit in `apsis-core` |
|---|---|---|---|
| fmt, typos, markers | 1 | 1 | 1 |
| clippy | 380 (56) | 7 (3) | 50 (23) |
| test: build, 12 jobs | 2374 (264) | not separated | 1000 (87) |
| test: run, 1516 tests | 724 to 1307 | 724 (188) to 1307 (242) | the same |
| doctest; doc | not measured | 11 (6); 5 (19) | not measured |
| deny; shear | not measured | 2; 1 | the same |

The doctest and doc figures are first runs over built dependencies. The first cold gate was cut off by my
own time limit in its test step, at 3425 CPU s with one test still running.

**What the cold build is** (`--timings`, 648 units, 3077 unit-seconds): third-party crates 65 % (`wgpu-core`, `egui`,
`naga`, `x11rb-protocol` and `vello_cpu` lead), our test binaries 29 %, our libraries and programs 6 %. Code generation
is 75 % of the units that report it. The 117 files under `tests/` are 117 linked programs, rebuilt after any core edit.

**What the test run is**: data tests 88 % of the time (374 tests), property tests 0.3 % (22 tests, no case count
raised), the rest 12 %. 112 tests over 1 s hold 80 %. The slowest twenty, seconds in one run at load 94 to 47, are
propagation runs or refusals that load a data file; none is a property test:

| Test | s | Running share |
|---|---|---|
| apsis-cli::twin_milestone a_twin_of_sentinel_1c... (a filter over 516 fixes, folded more than once) | 182 | 21 % |
| apsis-cli::milestone three_hundred_futures... | 38 | 26 % |
| apsis-cli::scenarios every_scenario_validates... | 37 | 30 % |
| apsis-io::profiles every_other_shipped_scenario... | 32 | 34 % |
| apsis-core::transition the_state_is_bit_identical... | 22 | 37 % |
| apsis-core::transition a_leo_day_with_field_drag...; vallados_table_matches... | 16; 16 | 40 % |
| apsis-io::orekit_transition drag_arc_matrix_matches_differenced_runs | 16 | 42 % |
| apsis-sim run::tests::a_long_step_compares_times... | 16 | 44 % |
| apsis-cli::events replay_reports_the_first_changed... | 15 | 46 % |
| apsis-core::drag_edges steps_end_on_each_edge... | 12 | 47 % |
| apsis-cli::optimise the_shipped_rendezvous_converges... | 11 | 48 % |
| apsis-sim::sight a_pair_changes_no_sample... | 10 | 49 % |
| apsis-cli::replay geo_pair_resumes_mid_burn... | 9 | 51 % |
| apsis-io::nrlmsise00 each_refusal_is_at_its_key... | 9 | 52 % |
| apsis-core::transition restoring_mid_run... | 8 | 53 % |
| apsis-sim::subsystems resume_after_every_sample | 8 | 54 % |
| apsis-io::orekit_transition drag_arc_matrix_matches_orekit... | 7 | 54 % |
| apsis-io::orekit_arc radiation_pressure_and_drag_arc... | 7 | 55 % |
| apsis-io::drag bad_missing_or_unexpected... | 7 | 56 % |

**How often.** For the last twenty merged tasks (T-0352, T-0353, T-0361 to T-0378) agents called `check` 114 times,
`verify` 51 and `mutants` 36; workers stopped 54 times, and each stop on a clean task branch runs `verify` again; then
one merge each. Between 07:00 and 14:11, when 24 tasks closed, the journal has:

| Test steps | Runs | CPU h |
|---|---|---|
| Wide, no `xtask` scope around them: the stop hook, or an unwrapped call | 24 | 8.4 |
| Wide, in a merge | 25 | 7.7 |
| Wide, in a worker's `verify` or `check` | 13 | 4.6 |
| Wide, two scopes overlapped, cannot be told apart | 19 | 6.4 |
| One crate (`check -p`) | 66 | 1.5 |
| Mutation runs | 33 | 10.6 |

That is 3.4 wide test runs a task. Seen live on T-0380: `verify` ran the whole workspace (1934 CPU s in the test step
alone), the worker stopped, and `stop.py` started the same gate again on the same commit.

**Worktrees.** Three existed beside `main`, each with its own `target/`: 48 GB in `main`, 21 and 7 GB in two others.
`sccache` is on (`RUSTC_WRAPPER` in `.claude/settings.local.json`) and hits 85 to 93 %, but its cache is full at the
default 10 GiB. A fresh worktree still cost 2035 CPU s against 2374 without it: 59 misses were expensive ones, and
217 calls (our incremental crates, programs, procedural macros) are never cached.

**Mutants.** T-0380's run: 31 mutants, 4909 CPU s, 20 cores each time I sampled it. Build time was 837 s against 134 s of tests:
`--jobs 4` makes four copies of the tree, each with its own `target`, and their first builds were 60, 148, 156 and 157 s.

**At once.** While any heavy step ran, one ran 57 % of the time, two 34 %, three or more 9 %. Each assumes 32 threads.

**What the user feels.** The weights protect the desktop (`session.slice` 1000, `app.slice` 100, `background.slice` 30):
a probe that sleeps and wakes was 0.1 ms late at the median and 2.5 to 3.0 ms at p99 at load 160, against 0.9 ms at
load 73. But a fixed piece of work took 8.9 ms against 5.5: with every thread busy each one is slower, and no weight
changes that. Two things also escape the slice: kernel threads (mostly btrfs workers, 2 to 4 cores
during builds) and `containers.slice` (other projects' databases), which weighs the same as the whole user session.

## 3. Changes, ranked by CPU saved per unit of risk

M = measured, E = estimated from the figures above.

| # | Change | Saves | Risk, and how to check the gate still means the same |
|---|---|---|---|
| 1 | Do not run the gate twice on one commit | E: about 24 of 81 wide runs, 8.4 of 27 CPU h | None if the stamp holds the commit and whether data tests ran. Check: `verify` twice, the second prints the stamp; commit, it runs again; a failed gate leaves no stamp |
| 2 | Less debug information | M: cold 2374 to 1498 (-37 %), after a core edit 1000 to 681 and 737 (-26 to -32 %), `target` 16 GB to 4 | No variables in a debugger; backtraces keep our file and line. All 1516 tests passed with it |
| 3 | Let worktrees share `sccache` entries | M, with 2: fresh worktree 2035 to 877 (-57 %), 424 hits, 0 misses | A crate that bakes in its build path could carry another worktree's; the second variable keeps manifest paths exact. Check: the hit count in a new worktree |
| 4 | Run the four slowest tests at merge and batch check only | E: about 290 of 850 test seconds in every other wide run and mutant that reaches them | A worker learns of a break at the merge, not before. `main` is still proven: the merge runs all. Check: the merge log says 1516 tests, 0 skipped |
| 5 | Mutants with 2 jobs and 8 compile tasks | E: two of four cold builds a run, and under half the cores | Longer runs. Same mutants, same tests. Check: `mutants tested` is unchanged on one branch |
| 6 | One test program per crate | M: after a core edit 737 to 454 (-38 %) | 6 manifests, 6 new `main.rs`, 117 files become modules; the `mod` list is a file parallel tasks share. Built, not run. Check: the same test count |
| 7 | Cap Apsis at 16 threads | No CPU saved. M: test run 188 to 210 s wall at the same 724 CPU s | Longer gates. Leaves half the threads to the user whatever we run |
| 8 | One wide gate at a time across worktrees | No CPU saved directly; less contention | A waiting stop hook can pass its 900 s limit. Only after 1 |
| 9 | Simplifier: `verify` once, at the end | E: small, 3 simplifier runs in twenty tasks | None: `check -p` between commits |

**The lines.** Proposals: only the profile in 2, the manifests in 6 and the quota in 7 were run; the Rust in 1 was not
compiled, nor the filter in 4 tried.

1. `xtask/src/task.rs`, in `verify`, after the `if no_gate` block (line 142), with the `match` that follows (line 145)
   bound to a result and the stamp written when it is `Ok`:
   ```rust
   let stamp = log_dir(dir).join("verified");
   let state = format!("{} data={}", git(dir, &["rev-parse", "HEAD"])?, check::data_env().1);
   if fs::read_to_string(&stamp).is_ok_and(|s| s == state) {
       println!("ok   gate: already passed at {state}");
       return Ok(());
   }
   // ... the gate as now ...
   fs::write(stamp, state)?;
   ```
   The tree is already known to be clean here. A merge that rebased has a new commit and runs in full.
   `.claude/hooks/stop.py` line 51: put `"systemd-run", "--user", "--scope", "--quiet", "--slice=background.slice",
   "--"` before `"cargo"`, so that neither `xtask`'s own build nor a server it starts lands on the desktop's weight.
2. `Cargo.toml`, under `[profile.dev]` (line 69); keep `opt-level = 2`:
   ```toml
   debug = "line-tables-only"

   [profile.dev.package."*"]
   debug = false
   ```
3. `xtask/src/check.rs`, in `step`, after `.current_dir(root)` (line 129): `.env("SCCACHE_BASEDIRS", root)` and
   `.env("SCCACHE_BASEDIRS_VERBATIM_ENV_DEPS", "CARGO_MANIFEST_DIR,CARGO_MANIFEST_PATH")`. In
   `.claude/settings.local.json` (the user's file, not in git): `"SCCACHE_CACHE_SIZE": "40G"`, read when the server
   next starts. I tested the base directories set on the server for two clones, not per call and not with the second
   variable; the 0.21.0 documentation says the first is read on each compile.
4. `.config/nextest.toml`, new:
   ```toml
   [profile.default]
   default-filter = """not (binary(twin_milestone) | binary(milestone)
     | test(every_scenario_validates_and_runs) | test(every_other_shipped_scenario_equals))"""
   ```
   and `--ignore-default-filter` added to `nextest` in `check.rs` (line 54) for `merge` and the batch `check`, which
   needs a flag on `verify` that `merge` passes, included in the stamp of 1. A task that owns one of the four runs it
   by name.
5. `xtask/src/task.rs` line 200: `"--jobs", "2", "--jobserver-tasks", "8"`.
6. In each crate: `autotests = false`, `[[test]] name = "it"`, `path = "tests/it/main.rs"`, and that file listing
   `#[path = "../<file>.rs"] mod <file>;`. `S/onebin.py` does all six. The filter in 4 then names tests, not binaries.
7. `.claude/settings.local.json`: `XTASK_WRAP` with `--slice=background-apsis.slice`, and once, by the user:
   `systemctl --user set-property background-apsis.slice CPUQuota=1600%`. A server started elsewhere is not capped.
8. `xtask/src/check.rs`: `File::lock` on a file under the main checkout's `.git`, held for the compile steps of a run.
9. `.claude/agents/simplifier.md` line 16.

## 4. Do first

1. The stamp and the wrapped stop hook (change 1; two files, about ten lines).
2. The debug profile (change 2; `Cargo.toml`, three lines). It rebuilds every worktree once.
3. The shared cache entries and the larger cache (change 3; two lines and one setting).
4. Mutants at 2 jobs (change 5; one line).
5. The quota on an Apsis slice (change 7), if the user wants the machine quiet at the cost of longer gates. It is the
   only one that bounds the load whatever we run, and it is the user's setting, so ask.

Then the test tiers (4), which are a policy choice, and one test program per crate (6) in a gap between tasks. In the
`dispatch` skill (line 14), add: at most two workers whose gates are wide (`apsis-core`, `apsis-sim`, `apsis-io`) at once.

## 5. What I would not do

- **Share one `target` or `build-dir` between worktrees.** It gives false passes. Two clones sharing
  `CARGO_BUILD_BUILD_DIR` got the same file name for their own `apsis-core`; I then put `compile_error!` in the second
  clone, dated before the first one's build, and its build succeeded with the first clone's program. Cargo compares
  times, not contents, on stable. The directory also has one lock, so parallel workers would queue.
- **`SCCACHE_CLIENT_SIDE=1`**, which would charge compiles to the right scope: my one trial (read-only cache, 12 jobs)
  stopped making progress with at least eight clients waiting, and I killed it. Worth a retry on a later release.
- **Cache our own incremental crates** (`SCCACHE_ALLOW_INCREMENTAL=cache`): it works across clones (304 to 93 CPU s for
  `apsis-cli`), but our sources read `CARGO_MANIFEST_DIR`, and our test programs, the larger part, link and
  are never cached.
- **Lower `opt-level` for our crates**: at 1, with change 2, the cold build cost 1820 against 1498 and the rebuild 640
  against 681. Nothing gained before the tests even run slower. Raising only dependencies does not help either: generic
  code from `nalgebra` is compiled in our crates, at our level (cargo book).
- **Narrow `rdeps`.** It is right. Of 54 closings since 22 December, 34 changed crate sources, 10 only documents, 2 only
  tests, and 8 a shared file (5 of them `Cargo.lock`), which must run everything.
- **Fewer property cases, fewer doctests, nextest partitions**: 0.3 % and under 1 % of the CPU; edition 2024 already
  merges doctests; partitions divide work between machines.
- **mold or wild**: not installed. `lld` has been the default here since 1.90; change 6 removes links instead.
- **Cranelift, the parallel front end, `feature-unification`, fine-grained locks, checksum freshness**: nightly only.
- **`cargo-hakari`**: building `apsis-cli` alone missed 32 entries in a cache that held the workspace build, some from
  different features. That is at most about 240 CPU s, once with change 3; not worth another crate and its upkeep.
- **Duplicate versions**: 36 of the names among 537 packages; I did not trace which are ours to remove.
- **`AllowedCPUs=`** on the user's slice: the `cpuset` controller is not delegated to the user manager here, so it would
  do nothing. **`CPUWeight=idle`** is possible, but wake-ups are already short and it does not free a thread.

## 6. Not measured

- Compile CPU per step or per task in the past: the server hides it. The table in section 2 cannot split its 32.9 h.
- How many of the 24 unwrapped wide runs were the stop hook: a passing hook leaves no record. Some of the 19
  overlapped ones may be as well.
- The cap's effect on the user: other projects filled the machine during that run (8.9 ms, load 82), so only its
  cost is known.
- Changes 4 and 5 as run; `split-debuginfo` and `codegen-units` alone; the share of linking; the gate cold for doctest,
  doc, deny and shear; the test run at `opt-level` 1 (my command was wrong and I did not repeat it).

## 7. Sources, opened 2026-12-24

Read through a tool that summarises pages; the settings I rely on were tested here except where section 3 says otherwise.

- Cargo book: [build cache](https://doc.rust-lang.org/cargo/reference/build-cache.html),
  [configuration](https://doc.rust-lang.org/cargo/reference/config.html),
  [profiles](https://doc.rust-lang.org/cargo/reference/profiles.html),
  [build performance](https://doc.rust-lang.org/cargo/guide/build-performance.html),
  [targets](https://doc.rust-lang.org/cargo/reference/cargo-targets.html),
  [`cargo build`](https://doc.rust-lang.org/cargo/commands/cargo-build.html),
  [unstable features](https://doc.rust-lang.org/nightly/cargo/reference/unstable.html),
  [changelog](https://doc.rust-lang.org/nightly/cargo/CHANGELOG.html), and
  [issue 4282, locking](https://github.com/rust-lang/cargo/issues/4282)
- Rust: [lld in 1.90](https://blog.rust-lang.org/2025/09/01/rust-lld-on-1.90.0-stable),
  [merged doctests](https://doc.rust-lang.org/edition-guide/rust-2024/rustdoc-doctests.html),
  [Cranelift goal](https://goals.rust-lang.org/2026/improve-cg_clif-performance.html).
  The rustc codegen options page could not be opened.
- nextest: [configuration](https://nexte.st/docs/configuration/reference/), [running](https://nexte.st/docs/running/),
  [filtersets](https://nexte.st/docs/filtersets/reference/),
  [test groups](https://nexte.st/docs/configuration/test-groups/),
  [slow tests](https://nexte.st/docs/features/slow-tests/), [environment](https://nexte.st/docs/configuration/env-vars/)
- cargo-mutants: [parallelism](https://mutants.rs/parallelism.html), [jobserver](https://mutants.rs/jobserver.html),
  [performance](https://mutants.rs/performance.html), [in-diff](https://mutants.rs/in-diff.html)
- sccache 0.21.0: [Rust](https://raw.githubusercontent.com/mozilla/sccache/v0.21.0/docs/Rust.md),
  [configuration](https://raw.githubusercontent.com/mozilla/sccache/v0.21.0/docs/Configuration.md)
- Linux: [systemd.resource-control](https://www.freedesktop.org/software/systemd/man/latest/systemd.resource-control.html),
  [cgroup v2](https://docs.kernel.org/admin-guide/cgroup-v2.html),
  [sched(7)](https://man7.org/linux/man-pages/man7/sched.7.html)
- [proptest `Config`](https://docs.rs/proptest/latest/proptest/test_runner/struct.Config.html),
  [cargo-hakari](https://docs.rs/cargo-hakari/latest/cargo_hakari/about/index.html),
  [one integration-test crate](https://matklad.github.io/2021/02/27/delete-cargo-integration-tests.html)
