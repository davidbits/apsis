# 0010. Trajectory export formats

Status: accepted
Date: 2026-12-08

## Decision
`apsis-io::trajectory` writes and reads a trajectory (`CartesianState` samples in one frame) as CSV through `csv`
1.4.0 (`cargo tree -p csv`: 6 crates, 5 new in `apsis-io`: `csv` 1.4.0, `csv-core` 0.1.13, `memchr` 2.8.4, all
Unlicense OR MIT; `itoa` 1.0.19 MIT OR Apache-2.0; `ryu` 1.0.23 Apache-2.0 OR BSL-1.0; the sixth, `serde_core`, is already there) and as fixed little-endian
binary through `std` alone, no encoder crate. Both hold the
version and frame once at the top; the epoch is an `i64`, ET nanoseconds since J2000 (`to_et_duration`), exact,
the same integer in both, valid about 1707 to 2292. CSV floats are `ryu` text, the shortest that parses back to
the same bits (`-0.0`, `5e-324`, `inf`), read by `str::parse`; only NaN payloads are lost. A reader decodes the
versions it knows (today 1) and returns `UnsupportedVersion(v)` for any other before a record; writers write the
newest. Bytes are a pure function of the samples: no timestamps, host data or map order. Writers buffer internally
and borrow from any iterator; readers build the one `Vec`. CSV line 1 is `# apsis-trajectory <version> <NAIF
centre> <NAIF orientation>`. Binary has no record count, so writing streams; a partial record is `Io(UnexpectedEof)`.

```text
# apsis-trajectory 1 399 1
et_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s
850000020000002460,6998373.14541952,150908.30815725605,0.0,-162.679156193522,7544.246250762243,0.0
```
| Binary offset | Bytes | Field, little-endian |
|---|---|---|
| 0 | 18 | header: magic `APSISTRJ` (8), version `u16` = 1, frame centre `i32`, orientation `i32` |
| 18 + 56k | 56 | record k: `et_ns` `i64`; x, y, z (m), vx, vy, vz (m/s) `f64`; numpy `fromfile(offset=18)` |
```rust
pub const VERSION: u16 = 1;
pub fn write_csv<'a>(out: impl Write, frame: FrameId, states: impl IntoIterator<Item = &'a CartesianState>) -> Result<(), TrajectoryError>;
pub fn read_csv(input: impl Read) -> Result<Vec<CartesianState>, TrajectoryError>;
pub fn write_binary<'a>(out: impl Write, frame: FrameId, states: impl IntoIterator<Item = &'a CartesianState>) -> Result<(), TrajectoryError>;
pub fn read_binary(input: impl Read) -> Result<Vec<CartesianState>, TrajectoryError>;
pub enum TrajectoryError { Io(#[from] io::Error), Csv(#[from] csv::Error), NotTrajectory, UnsupportedVersion(u16),
    FrameMismatch { expected: FrameId, found: FrameId }, EpochOutOfRange } // thiserror
```

## Why
BRIEF section 12 asks for versioned CSV and binary exports; rule 2 needs bit-exact round trips. Prototype in
`/home/davidyoung/claude-scratch/apsis-T-0022/` on `apsis-core` types, 86401 samples at 1 s + 123 ns steps, every
1000th in 1900, every 97th random non-NaN bits, rows of +-0, +-5e-324, largest subnormal, `MIN_POSITIVE`, +-`MAX`,
+-inf; release, Ryzen 9 5900XT, btrfs, best of 5:

| Variant | Size, bytes | Write | Read |
|---|---|---|---|
| CSV, `csv` 1.4.0 (chosen) | 8 836 424 | 39.5 ms | 25.5 ms |
| CSV by hand (`{:?}`, `split`) | 8 836 398 | 43.7 ms | 25.7 ms |
| binary, `std` `to_le_bytes` (chosen) | 4 838 474 | 6.7 ms | 1.5 ms |
| binary, `postcard` 1.2.0, MIT OR Apache-2.0, 10 crates, 2 new (`cobs` 0.3.0); `to_slice` (`to_io` 221 ms) | 4 924 875 | 8.4 ms | 6.6 ms |

Every variant restored every epoch, frame and f64 bit; five writes and two processes gave one SHA-256 per format;
version 2 gave `UnsupportedVersion(2)`; `cargo deny` passes. `format_utc` then `parse_utc` restored all 86401
epochs, but the instants 2016-12-31T23:59:59 and :60 UTC format as :58 and :59 and read back 1 s early.

## Rejected
- `postcard` 1.2.0: its varint `et_ns` makes records variable length, so a reader cannot seek by record index.
- CSV by hand: equal speed, but redoes header handling and the line and field error positions `csv` reports.
- UTC time column, alone or beside `et_ns`: lossy at leap seconds, and two time columns are two truths.
- ET seconds as `f64`: 119 ns resolution in 2026, so epochs do not round-trip. Frame columns: file data per row.
- `prost` (BRIEF's interchange row): for Phase 5 gRPC; code generation, variable-length records. `bincode`: banned.
