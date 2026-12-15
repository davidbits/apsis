# 0040. Service boundary for the digital twin

Status: accepted
Date: 2026-12-12

## Decision
**One process**, `layers.toml` unchanged, `tokio` in `apsis-net` only. A session is a std *twin thread* owning its
`Scenario` (moved in) and every `Run` over it, and a *predictor* thread scoped on it, so a `Branch<'a>` crosses with the
scenario's slices. Runtime tasks parse with `apsis-io` and send `Input`s on a bounded `tokio::sync::mpsc` channel; the
twin takes them by `blocking_recv`, so `apsis-sim` never sees `tokio`. **When full** a producer awaits room and nothing
is dropped: ingestion stops reading, its source's window or loss (counted, ADR 0044) takes the rest. The twin waits on
no reader: it publishes on `tokio::sync::watch`, latest wins. **An update is a new plan**, not a live `Run` or
`Branch::displace`. `Estimate(id, e)` at t (`Outside` before the start; `Spacecraft`: unknown id, other frame): the
world at t is `Run::new(plan to t, events <= t)?.finish()?` with id's orbit and covariance e's; the plan restarts there
with the later events, end t + horizon (the first plan's span). `Schedule`, `Cancel` edit (start, end] as `Branch`
does. `fork` is `Run::new`, sample 0, `Run::fork`. A new plan has a new `Origin::plan`, so `Provenance::current` fails
for older predictions: posting a fork of another origin, the twin sets the running one's `cancel_on` flag under the
mailbox lock (ADR 0038); the predictor drains one unchanged branch, publishing it unless cancelled. A `RunError` is an
input's outcome; a record error or a panic ends only its session. **Record, rule 2**: before publishing, the twin
appends each input as taken and its plan's digest (`None`: refused) to `apsis_io::session`: `APSISSES`, version, ADR
0019's digest, `u32`-prefixed postcard frames. Replay folds it through a new `Twin`, comparing digests: equal plans give
equal estimates and (ADR 0035) predictions; the record fixes arrival order, and no wall clock enters it.
```rust
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)] // apsis_sim::twin; std only, no thread or clock
pub enum Input { Estimate(SpacecraftId, EstimatedState), Schedule(Event), Cancel(Event) } // ADR 0045: Observe
pub struct Twin<'a> { /* plan, horizon, the run's three slices */ } // refusals: RunError::Branch(..)
impl<'a> Twin<'a> { pub fn new(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>], detectors: &'a [Vec<Detector>],
        pairs: &'a [PairDetector]) -> Self; // horizon: plan end minus start, zero without spacecraft
    pub fn apply(&mut self, input: &Input) -> Result<(), RunError>; // plan unchanged on Err
    pub fn plan(&self) -> &Plan; pub fn fork(&self) -> Result<Branch<'a>, RunError>; }
pub struct Recorder<W: Write>(W); // apsis_io::session; errors are apsis_sim::snapshot's
impl<W: Write> Recorder<W> { pub fn new(out: W, plan: &Plan, physics: &impl Serialize) -> Result<Self, SnapshotError>;
    pub fn append(&mut self, input: &Input, plan: Option<[u8; 32]>) -> Result<(), SnapshotError>; } // flushed
pub fn read(input: impl Read, plan: &Plan, physics: &impl Serialize) // a torn last frame is Corrupt
    -> Result<Vec<(Input, Option<[u8; 32]>)>, SnapshotError>;
pub const CAPACITY: usize = 1024; pub fn spawn(scenario: Scenario, record: File) -> Session; // apsis_net::session
pub struct Prediction { pub provenance: Provenance, pub samples: Vec<WorldState>, pub events: Vec<StateEvent>,
    pub stop: Result<(), RunError> } // never Cancelled
pub struct Session { pub inputs: mpsc::Sender<Input>, pub estimate: watch::Receiver<Arc<Plan>>,
    pub prediction: watch::Receiver<Option<Arc<Prediction>>>, pub thread: JoinHandle<Result<(), SnapshotError>> }
```
**Crates**: filters `apsis-core`; live plan `apsis_sim::twin`; record, CCSDS, telemetry parsing `apsis-io` (offline
replay); sockets, downloads, gRPC, session threads `apsis-net`. **Split** when a session at its real input rate
publishes under half its forks with every core busy: predictors move to processes fed postcard `(Plan, RunCheckpoint)`,
all a `Branch` holds; a full channel is no reason (a twin is serial). **Tasks** (owned, Rust lines): (1) `apsis-sim`
`src/twin.rs`, `lib.rs`, `tests/twin.rs` (220): an estimate equals `Run::new` from the replaced world bit for bit, edits
the plan written so, refusals, two folds equal digests; (2) `apsis-io` `src/session.rs`, `lib.rs`, `tests/session.rs`
(150); (3) `apsis replay <scenario> --session <file>`: `apps/apsis-cli` `src/lib.rs`, `tests/` (80); (4) after 0044,
`crates/apsis-net/**`, root `Cargo.toml` (200): producers make a record (3) replays, a full channel loses nothing, a new
plan cancels the prediction. **ADRs**: 0044 ingestion (`tokio`, transports, framing, gaps, staleness, reconnection,
reorder window, historical replay); 0045 filters (`Observation`, `Input::Observe`, EKF, UKF, process noise, late data);
0046 gRPC, `apsis serve` (`tonic`, `prost`, schema, deadlines when full); 0047 catalogue download (after 0041, 0042).

**Amendment (T-0240): the mailbox is a channel.** The twin posts `(Branch, Arc<AtomicBool>)` on a std `mpsc` channel
and sets the flag of the fork posted before, for every accepted plan and before forking (a failed fork still cancels
the older prediction): no lock, and a fork taken cannot miss its flag. The starting plan is forked too, so a session
without inputs publishes a prediction. `inputs` and `estimate` are as ADR 0046 amends them.

## Why
Rule 2, BRIEF section 18; ADR 0035 foresaw telemetry resuming on a new plan. ADR 0038: 256 forks of 6 h `leo-gravity`,
4.33 s on one thread, 17 ms each: one predictor keeps every fork up to about 50 inputs a second. No prototype.

## Rejected
- Processes: two deployables, no need measured. `displace`: on samples, same digest. Wall-paced `Run`: pacing recorded.
- `sync_channel`: cannot await room. Unbounded: hides lag. Dropping: loss looks unsent. Output logs: digests fix them.
