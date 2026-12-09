# 0022. Snapshot, resume and replay from the command line

Status: accepted
Date: 2026-12-09

## Decision
A **recorded run** is a scenario plus what `apsis run --out <stem>.<ext>` wrote: a trajectory per spacecraft and
ADR 0019 snapshots. **Replay** propagates again, from the start or a snapshot, and compares the bytes it would
write with the record: from the start only a test of rule 2; from a snapshot (`snapshot::read`, `Run::resume`)
the digital-twin restart that Phase 4 forks from. `--snapshot-every <s>` (ET) acts after the first sample at or
after each start + j s, j >= 1: it rewrites every trajectory with the samples so far, then writes
`<stem>.<k>.snp`, k = `next_sample`. `--from` reads it against the reloaded plan and `Scenario::physics`, keeps
the first k samples of each `<stem>.<name>.<ext>`, resumes and **rewrites each file whole**: the k, then the
resumed samples. The writer is a pure function of the samples and the readers are bit-exact, so the file is the
uninterrupted run's byte for byte, even if the record went past k; stdout is too. `--speed` paces from k.

```text
apsis run <scenario> --out <stem>.csv|.bin [--speed <f>] [--snapshot-every <s>] [--from <stem>.<k>.snp]
    stdout: ADR 0012 and 0020's `N samples` (N counts the k kept) and a `final <name> ...` line each; exit 0
apsis replay <scenario> --record <stem>.csv|.bin [--from <stem>.<k>.snp]    reads only, writes nothing
    stdout: `identical <stem>.<name>.<ext> <N> samples` per spacecraft; exit 0
    stderr: `<stem>.<name>.<ext> differs from sample <i>` (first with a field differing in bits); exit 1
exit 1: scenario, propagation or I/O error; any `SnapshotError`; a record file missing or under k samples
exit 2: usage (clap): extension not .csv or .bin; `--snapshot-every` not finite and positive
runs/geo.bin        --out and --record name the stem; no file of this name is written
runs/geo.geo-a.bin  one trajectory per spacecraft, `<stem>.<name>.<ext>`
runs/geo.218.snp    after sample 217, 218 samples written: RunCheckpoint, ADR 0019
```
```rust
// apsis-io::scenario. Masses, states, events, integrator and output step are in `Plan`, already digested.
#[derive(Clone, Debug, PartialEq, Serialize)] // the snapshot digest's force description (ADR 0019)
pub struct Physics { pub forces: Vec<ForceTerm>, // the file's `forces`, in order, for every spacecraft
    pub datasets: Vec<String> } // manifest SHA-256 of each `ephemeris` kernel, then gm, then pck; empty if none
#[derive(Clone, Copy, Debug, PartialEq, Serialize)] // GM in m^3/s^2, as the built model uses it
pub enum ForceTerm { PointMass { mu: f64 }, ThirdBody { body: i32, gm: f64 } }
pub struct Scenario { /* plan, forces, mu as in ADR 0020, and */ pub physics: Physics }
// apps/apsis-cli/src/lib.rs, private: `Command::Run` gains `snapshot_every: Option<f64>` (value_parser) and
// `from: Option<PathBuf>`; new `Command::Replay { scenario: PathBuf, record: Output, from: Option<PathBuf> }`.
fn propagate(s: &Scenario, out: &Output, from: Option<&Path>, speed: Option<f64>, every: Option<f64>)
    -> anyhow::Result<Vec<Vec<CartesianState>>>; // samples per spacecraft: `run` writes them, `replay` compares
```
Changing `Physics` or `ForceTerm` bumps snapshot `VERSION` (ADR 0019); an `apsis-io` test pins geo-pair's bytes.

## Why
Roadmap reference for replay: bit-identical output on one platform. Prototype (not merged),
`/home/davidyoung/claude-scratch/apsis-T-0076/`, release, `scenarios/geo-pair.toml` (7 days, 600 s, Sun and Moon,
burn 2025-06-03T00:00 to 00:20 UTC on geo-a), 1009 samples each. One process, interval 130200 s, wrote 218
samples and `split.218.snp` after sample 217 (00:10 UTC, mid-burn) and exited; a second resumed. All four files,
CSV and binary, are byte-identical (`cmp`, SHA-256) to the whole run and to today's `apsis run`. Snapshot: 616
bytes. Replay from the start and from it: identical; a byte changed in geo-b record 500: `differs from sample
500`. Resume refused (`PlanMismatch`) after deleting `{ third_body = 301 }` and after dry mass 1500 to 1500.5 kg;
with `&()` as description the deleted Moon resumed silently. All comments stripped: resumed.

## Rejected
- Re-run and compare only (a): tests rule 2 but cannot restart or fork mid-run; it is `replay` without `--from`.
- Playback of recorded samples (c): propagates nothing, so verifies nothing; a viewer reads the files directly.
- A run directory with a scenario copy: two copies of the truth; the digest already refuses an edited scenario.
- A `resume` subcommand: the flags and output of `run`. Appending: duplicates samples past the snapshot.
- A tail file: the user must splice it. `--snapshot-at <utc>`: one more flag that an interval covers.
- The file mirror as description: it names datasets, not their content, and not the GM a model uses.
