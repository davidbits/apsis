# 0046. Remote service API and `apsis serve`

Status: accepted
Date: 2026-12-12

## Decision
**gRPC**: `tonic` (MIT), `tonic-prost` (MIT), `prost` (Apache-2.0), `tokio-stream` (MIT). **Hermetic**:
`apsis-net/build.rs` runs `protox` (MIT OR Apache-2.0, pure Rust) on `proto/apsis.proto` into `tonic-prost-build` (MIT):
no `protoc`, network or generated file in git. **Bits**: vectors packed `repeated double` (8 IEEE bytes each), scalars
`optional double` (a plain one reads -0.0 as +0.0), epochs `sfixed64` ET ns, frames NAIF ids, covariances 21 values as
ADR 0044 via `Covariance::new`; else `INVALID_ARGUMENT`, not sent. **ADR 0040 amended**: `inputs: mpsc::Sender<(Input,
Option<oneshot::Sender<Result<[u8; 32], RunError>>>)>` (ingestion: `None`), `estimate: watch::Receiver<Arc<(Plan, [u8;
32])>>`. **Submit** awaits room, then the twin's reply. **Deadline**: the client's, no default: expiring awaiting room,
not sent; later, taken (`DEADLINE_EXCEEDED`: the record decides). **Streams**: `WatchStream`, latest wins: a slow reader
skips versions, holding an `Arc`, its HTTP/2 window; long predictions pass tonic's 4 MiB decode cap.
```proto
syntax = "proto3"; package apsis.v1; // SI; epoch: sfixed64 ns past J2000 in ET; duration: sfixed64 ns
service Twin { rpc Submit(Input) returns (Outcome); rpc Health(Empty) returns (Sources); // one Source per --telemetry
  rpc Estimates(Empty) returns (stream Plan); rpc Predictions(Empty) returns (stream Prediction); } // latest, newer
message Empty {} message Frame { sint32 centre = 1; sint32 orientation = 2; }
message State { sfixed64 epoch = 1; Frame frame = 2; repeated double r = 3; repeated double v = 4; } // 3 each, m, m/s
message Estimate { uint32 spacecraft = 1; State state = 2; repeated double covariance = 3; } // 21, or 0: none
message Observe { uint32 spacecraft = 1; sfixed64 epoch = 2; Frame frame = 3; optional double sigma = 4;
  oneof measurement { Position position = 5; Range range = 6; } } message Position { repeated double r = 1; }
message Range { repeated double station = 1; optional double range = 2; } // [s; w] at reception; two-way
enum Axes { INERTIAL = 0; RTN = 1; } message Maneuver { sfixed64 epoch = 1; repeated double delta_v = 2; }
message Burn { sfixed64 start = 1; sfixed64 duration = 2; repeated double force = 3; optional double isp = 4; }
message Event { uint32 spacecraft = 1; Axes axes = 2; oneof event { Maneuver maneuver = 3; Burn burn = 4; } }
message Input { oneof input { Estimate estimate = 1; Observe observe = 2; Event schedule = 3; Event cancel = 4; } }
message Outcome { oneof outcome { bytes plan = 1; string refused = 2; } } // the new plan's digest, or why not
message Plan { bytes digest = 1; repeated Estimate spacecraft = 2; } // each at the plan start
message Prediction { bytes plan = 1; optional sfixed64 fork = 2; optional sfixed64 until = 3; string stop = 4;
  repeated Estimate samples = 5; repeated Crossing events = 6; } // samples by epoch, then id; stop "": ran to its end
message Crossing { uint32 spacecraft = 1; uint32 detector = 2; bool rising = 3; State state = 4;
  optional uint32 other = 5; } message Sources { repeated Source sources = 1; } // one per --telemetry, in order
message Source { string transport = 1; bool connected = 2; uint64 connections = 3; uint64 torn = 4; uint64 stale = 5;
  uint64 lines = 6; uint64 delivered = 7; uint64 late = 8; uint64 duplicate = 9; uint64 expired = 10;
  uint64 missing = 11; uint64 invalid = 12; } // ADR 0044's Health
```
`apsis serve <scenario> --record <file> [--listen <addr>] [--telemetry tcp:<host:port>|file:<path>]... [--stale-s <s>]`:
listen `127.0.0.1:50051`, stale 10 s. No authentication or TLS: loopback keeps the plan's editors local. Start:
scenario, bind, record (`create_new`), `session::spawn`, `ingest`s, print `listening <addr>`, serve (`TCP_NODELAY`) on a
`current_thread` runtime. Stop (SIGINT, SIGTERM, the twin's end, an ingestion `Err`): drop the runtime, tasks,
`Sender`s; the twin records (flushed) what is queued; join. Exit 0 on a signal, 1 an error, 2 usage. **Tasks** (Rust
lines): T1 `crates/apsis-net/{build.rs,proto/,Cargo.toml,src/{lib,session}.rs}`, root `Cargo.toml` (60), after ADR
0040's 4. T2 `tests/service.rs` (200) on T3's stub, loopback: outcomes (a refusal too) equal the record's fold; states
round trip in bits (`proptest` on `u64` bits); `CAPACITY` queued: a submit waits, nothing lost, a 50 ms deadline not
taken. T3 `src/{service,wire}.rs`, `lib.rs` (200). T4 `apps/apsis-cli/{src/lib.rs,Cargo.toml,tests/serve.rs}` (200): 20
submits, `kill -TERM`, exit 0, `apsis replay --session` equal; record exists, port taken: exit 1. Lines: `prost =
"=0.14.6"`, `protox = "=0.10.0"`, `tokio-stream = { version = "=0.1.19", features = ["sync"] }`, `tonic = { version =
"=0.14.10", default-features = false, features = ["codegen", "router", "server"] }` (tests: `channel`), `tonic-prost =
"=0.14.10"`, `tonic-prost-build = { version = "=0.14.10", default-features = false }`; `tokio` adds `macros`, `signal`.

## Why
BRIEF 12. Prototype `<scratch>/apsis-T-0224/proto/` (this schema, no `protoc`): 1000 submits in turn 90 to 324 ms (12
runs), 22 to 30 s without `TCP_NODELAY`; state bits kept; 52 new crates past ADRs 0044, 0047; `cargo deny` ok.

## Rejected
- JSON Lines over TCP (ADR 0044): no reply per input or typed stream. `protoc`: unpinned. Generated code in git: drifts.
- ET label: a parse. Multi-thread runtime: physics has threads. Graceful HTTP/2 stop: endless streams. Server deadline.
