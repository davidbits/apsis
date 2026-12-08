# 0019. Snapshot file format and restore

Status: accepted
Date: 2026-12-08

## Decision
`apsis_sim::snapshot` writes a `RunCheckpoint` (ADR 0015) and nothing else. Restore loads the scenario again, which
gives the `Plan` and the force lists, then calls `read` and `Run::resume(plan, &forces, at)`. Forces have no encoding,
so the caller passes beside the plan the serialisable description it built them from (the scenario's force section;
`&()` if none). The header holds the SHA-256 of `postcard((plan, forces))`; `read` recomputes it and returns
`PlanMismatch` on any difference, so a snapshot never resumes under another plan or other physics. `Plan` and `World`
derive `Serialize` (serde `rc` encodes the `Arc<[SpacecraftConfig]>` as its slice), so a new plan field joins the
digest by construction. A SHA-256 of every byte before it ends the file, as postcard checks nothing. `read` checks
magic (`NotSnapshot`), then version, which must equal `VERSION` (else `UnsupportedVersion(v)`, as ADR 0010), trailer
(`Corrupt`), digest, decode, no bytes left (`Corrupt`). **Version rule:** postcard is not self-describing, so any
change to a type in the body or the digest (a field added, removed, reordered or retyped, a new variant, hifitime's
epoch text on an upgrade) bumps `VERSION`; a reader reads one version and nothing migrates. A snapshot is a working
file, not an archive: under a newer build the run restarts from its scenario. A test pins the bytes of a fixed
snapshot, so a changed encoding fails until `VERSION` and the fixture change together. `write` makes one buffer for
`write_all`, `read` uses `read_to_end`. Owner: `apsis-sim` (ADR 0001), beside `Plan`, `RunCheckpoint` and Phase 4
replay and branching; `apsis-io` does not depend on it. `apsis-sim` adds `postcard` and `sha2`.

```rust
// Layout, offset: bytes. 0: 8 magic b"APSISSNP" | 8: 2 version u16 LE = 1 | 10: 32 plan digest, SHA-256 of
// postcard::to_allocvec(&(plan, forces)) | 42: n RunCheckpoint, postcard | 42 + n: 32 SHA-256 of bytes 0..42 + n
pub const VERSION: u16 = 1;
pub fn write(out: impl Write, plan: &Plan, forces: &impl Serialize, at: &RunCheckpoint) -> Result<(), SnapshotError>;
pub fn read(input: impl Read, plan: &Plan, forces: &impl Serialize) -> Result<RunCheckpoint, SnapshotError>;
#[derive(Debug, thiserror::Error)] // Encoding: postcard failed though the trailer matched, a writer bug
pub enum SnapshotError { Io(#[from] io::Error), Encoding(#[from] postcard::Error), NotSnapshot,
    UnsupportedVersion(u16), Corrupt, PlanMismatch }
```
```toml
postcard = { version = "=1.2.0", default-features = false, features = ["use-std"] } # MIT OR Apache-2.0
serde = { version = "=1.0.229", features = ["derive", "rc"] }                       # was ["derive"]
```

## Why
Prototype (not merged), `/home/davidyoung/claude-scratch/apsis-T-0061/`, release: the world of `tests/run.rs`,
DOP853 rtol = atol = 1e-13, 60 s output, 24 h, one finite burn on spacecraft 0 (800 kg dry, 200 kg propellant, 400 N
transverse, Isp 300 s, 1200 s from 7:13:37.123456789). Snapshot to bytes before the first sample and after each of
1441, 20 inside the burn; each read, re-encoded byte-identical and resumed: 1442 of 1442 bit-identical with the
uninterrupted run to its end. Size 705 to 782 bytes (in the burn: thrust and stop); write 4.6 us, read 5.3 us. One bit
flipped in each of the 782 bytes of a mid-burn snapshot: 8 `NotSnapshot`, 2 `UnsupportedVersion`, 772 `Corrupt`, none
accepted (without the trailer 594 of 708 body flips decode to another valid checkpoint); every truncation rejected;
versions 0, 2, 65535 give `UnsupportedVersion`; the burn 1 ns later, or mu 1 ulp larger in the force description,
give `PlanMismatch`. hifitime 4.3.2 encodes `Epoch` and `Duration` as display text (23 bytes for an ET epoch), exact:
600 000 random epochs in TAI, TT, ET, TDB, UTC, GPST, 1700 to 2300, 3.24 M within 3 s of each leap second, 200 000
durations kept (centuries, ns) and scale. Quiet, signalling and negative NaN payloads, +-0.0, +-5e-324, the largest
subnormal, `MIN_POSITIVE`, +-`MAX`, +-inf through `CartesianState`, `Checkpoint` (nalgebra `Vector6`), `Segment`: 165
of 165 bit-identical. `postcard` adds 2 crates (`cobs` 0.3.0, MIT OR Apache-2.0); `cargo deny` licences and bans pass.

## Rejected
- The plan in the file, to restore alone: the forces still need the scenario, and then two plans must agree.
- A digest of the plan alone: a scenario edit that only adds a force would resume silently on other physics.
- A digest of the scenario text in `apsis-io`: tests and Phase 4 branches have no file; reformatting would reject.
- `apsis-io` as owner: a new edge to `apsis-sim` for one module, and replay in `apsis-sim` could not read it.
- Old versions, or CBOR or MessagePack skipping unknown fields: a checkpoint lacking a field cannot resume bit-exactly.
- CRC-32 through postcard `use-crc`: adds `crc` where `sha2` is needed for the digest anyway. `bincode`: banned.
- Epochs as `i64` ET ns (ADR 0010): a `serde(with)` on `apsis-core` types; hifitime's text is exact as measured.
