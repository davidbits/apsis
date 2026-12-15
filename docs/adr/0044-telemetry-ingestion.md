# 0044. Telemetry ingestion

Status: accepted
Date: 2026-12-12

## Decision
**Wire**: JSON Lines, one `\n`-ended object of at most 64 KiB, SI, unknown fields refused; `epoch`, `time_system`,
`ref_frame`, `center_name` pass ADR 0041's readers (`pub(crate)`): refused as in an OPM, EME2000 biased, epoch in ET;
`covariance` is OPM's lower triangle by rows; provenance `Given`. **Transports**: a TCP client dialling `host:port`; a
file read once to its end. **Order**: no reorder buffer; records go on in arrival order and the twin judges epochs
(`Outside`, recorded refused; late `Observe`: ADR 0045). Per source, a window of 128 sequence numbers (one `u128`, as
RFC 4303's anti-replay): above the high mark, the skipped add to `missing`; inside, a new one is delivered `late`
(`missing` - 1), a seen one dropped `duplicate`; 128 or more below, dropped `expired`. No `sequence`: unchecked. `lines
= delivered + duplicate + expired + invalid`. **Gaps**: `missing`. **Stale**: no complete line in the transport's
`stale` counts `stale`; it, a cut, EOF or an over-long line end the connection, a partial line counting `torn`. The twin
is told nothing: absent data leaves the plan, whose predictions widen from the last `Given` (ADR 0036); `Health` goes to
observers on a `watch`. **Reconnect**: dial (timed out at `stale`) after 100 ms, doubling to 30 s, unlimited, back to
100 ms after a complete line. Kept: windows and counts (resends dedup). Lost: the torn line and what reached a dead
socket (`missing`). A source that restarts its numbering takes a new name. **Wall clock**: only `tokio::time::{timeout,
sleep}` in `apsis_net::ingest`. **Rule 2**: replay folds ADR 0040's record of inputs as taken, never the network, so
reordering, repeats, cuts and timeouts change what is recorded, not how it replays. The gate is a pure function of its
lines: a file through `Transport::File` (full speed, paced by the channel) records equal sessions each time: historical
replay makes a record, `apsis replay --session` checks one, `apsis serve --telemetry` (ADR 0046) is the entry.
```rust
// apsis_io::telemetry. {"source":"gnss-a","sequence":42,"time_system":"UTC","epoch":"2026-12-12T00:00:01.5Z","input":
//   {"estimate":{"spacecraft":0,"ref_frame":"GCRF","center_name":"EARTH","r_m":[3],"v_m_s":[3],"covariance":[21]}}}
#[derive(Clone, Debug, PartialEq)] // received: the line's index among its gate's; ADR 0045 adds a wire `observe`
pub struct Record { pub source: String, pub sequence: Option<u64>, pub received: u64, pub input: Input }
pub fn parse(line: &[u8], received: u64) -> Result<Record, TelemetryError>; // Debug, thiserror, #[from]
pub enum TelemetryError { Json(serde_json::Error), Ccsds(CcsdsError), Covariance(CovarianceError) }
pub const WINDOW: u64 = 128; #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)] pub struct Counts { pub lines: u64,
    pub delivered: u64, pub late: u64, pub duplicate: u64, pub expired: u64, pub missing: u64, pub invalid: u64 }
#[derive(Default)] pub struct Gate { windows: BTreeMap<String, (u64, u128)>, pub counts: Counts } // high mark, seen
impl Gate { pub fn admit(&mut self, line: &[u8]) -> Option<Record>; } // parse, window, count; no clock
pub enum Transport { Tcp(String), File(PathBuf) } // apsis_net::ingest
pub const MAX_LINE: u64 = 65_536; pub const BACKOFF_MIN: Duration = Duration::from_millis(100);
pub const BACKOFF_MAX: Duration = Duration::from_secs(30); #[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Health { pub counts: Counts, pub connected: bool, pub connections: u64, pub torn: u64, pub stale: u64 }
pub async fn ingest(from: Transport, stale: Duration, to: mpsc::Sender<Input>, health: watch::Sender<Health>)
    -> io::Result<()>; // Ok: `to` closed (seen on a send or a stale tick) or the file ended; Err: file unreadable
```
`tokio = { version = "=1.54.2", default-features = false, features = ["fs", "io-util", "net", "rt", "sync", "time"] }`:
MIT; adds `bytes`, `libc`, `mio`, `pin-project-lite`, `socket2` (MIT, Apache-2.0); `cargo deny` ok. No other crate.
**Tasks** (Rust lines): T1 `apsis-io` `tests/telemetry.rs` (200) on T2's stub: a line equals `read_opm` of its state
(UTC, TAI, TT, GPS; GCRF, EME2000), refusals by variant, window counts on scripts, the invariant by `proptest`. T2
(after T-0216) `src/telemetry.rs` (150), `lib.rs`, `ccsds.rs` (visibility). T3 ADR 0040's task 4 scaffolds
`crates/apsis-net` (`Cargo.toml`, `src/{lib,session}.rs`, `tests/session.rs`), root `tokio` line (200). T4 `apsis-net`
`tests/ingest.rs` (200) on T5's stub: the prototype's script gives its `Health`; 20 records via `session::spawn` replay
to equal digests; a file twice, equal bytes; silence redials; a closed `to` ends it. T5 `src/ingest.rs` (150), `lib.rs`.

## Why
BRIEF 8, rule 2. Prototype `<scratch>/apsis-T-0221/proto/` (this gate and loop, a std thread on `blocking_recv`): a
loopback source sends 10 000 records but 7000..7009, swaps 100 pairs, doubles every 250th, cuts 5000 mid-line, resends
from 4995 on the redial. 10 033 lines, 1 torn: delivered 9990 (each distinct one sent, none twice), duplicate 43, late
100, lost 10 (`missing`; the cut one came again), expired 0, 2 connections. Wall 163 to 170 ms (3 runs), 100 backoff.

## Rejected
- Reorder buffer (count, timestamp): holds records behind a hole, flushes by a clock. Rate gaps, `Input::Stale`: clock.
- Postcard frames: Rust-only producers. OPM stream: no framing, sequence, `Observe`. `tokio-util`: for `take(MAX_LINE)`.
- File tail: live data comes by TCP. Resume handshake: two-way. `macros`, `rt-multi-thread`: the binary's (ADR 0046).

## Amendment (T-0251): `ingest` sends what the session takes
`to` is `mpsc::Sender<(Input, Option<Reply>)>`, the type of `apsis_net::session::Session::inputs` (ADR 0040's
amendment), and `ingest` sends `(input, None)`: telemetry asks for no reply, and a refused input is in the record.
Open, found by T-0248's validation: `missing` is one counter over all sources, so a source whose first number is 100
and whose 90 comes next takes one from another source's gaps; and a refused wire epoch reports line 0.

## Amendment (T-0259): the wire form of `observe`, and `missing`
`"input":{"observe":{"spacecraft":0,"ref_frame":"GCRF","center_name":"EARTH","sigma_m":5.0,"position":{"r_m":[3]}}}`, or
in place of `position`, `"range":{"station_r_m":[3],"station_v_m_s":[3],"range_m":7.1e5}`: exactly one of the two, the
domain's `Measurement` (ADR 0045) and the fields of ADR 0046's `Observe`. The record's `epoch` is the reception; labels
pass the OPM readers and an EME2000 vector (r, station r and v) is rotated as a state's; `sigma_m` <= 0 is
`TelemetryError::Sigma`. `schedule` and `cancel` stay off the wire: commands come by gRPC.
**`missing`** counts, over all sources, the numbers above a source's first and below its high mark not delivered. A late
number below its source's first is `late` and leaves `missing` as it is, so no source changes another's count: the
window keeps the first number.
