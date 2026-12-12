# 0038. Running branches in parallel

Status: accepted
Date: 2026-12-12

## Decision
No new crate: `apsis_sim::branch::predict` runs branches 0..n on `std::thread::scope` workers taking k from a shared
`AtomicUsize`; each builds branch k (`Fn(k)`: at most `threads` alive, never n), starts its `!Send` `Run` there and
drains it with the caller's `drain`; slot k holds k's result. **Pool:** none kept, none global: a call spawns
`min(threads, n)` threads, no other cap (excess threads cost speed, not bits), and joins them before returning: a viewer
or server in the process loses only the cores it passes; apps default to `available_parallelism()`. **Same bits for any
thread count:** result k is a function of k, stream (seed, k) (ADR 0037) and shared `&` data (forces, detectors, pairs,
`Arc<Ephemeris>`: `&self`, no `Cell`, lock or atomic in `apsis-core`, `apsis-sim`, `anise` 0.10.6; `rotation`'s
allocations touch the allocator, not values); slot k is written once, from the join; nothing is summed across branches,
so no reduction order exists. **Cancel:** the caller's `AtomicBool`, read before each branch and atop `Run::next_sample`
(`cancel_on`); the longest wait is one `next_sample` per running branch, its steps to the next sample epoch (Why).
Unfinished slots are `Err(RunError::Cancelled)`, finished ones kept. **Staleness:** the live run's owner sets a call's
flag on a replan, when `Provenance::current(&live.origin())` fails for the call's plan; a branch whose `until` alone
passed runs on and is dropped on read by that test. **Limits:** `min(threads, n)` branches alive, each ADR 0035's fork,
its `Run` and a thread stack, about 43 KB on `leo-gravity` (Why); the n `T`s stay until return, so `T` holds only what
the caller keeps and a million-branch campaign calls in chunks (ADR 0039). A **`RunError` or `BranchError`** fills slot
k, the others run on unchanged. A **panic** is a bug, not a result: its worker stops the handout, the others finish
their current branch, and the call re-raises the payload to the caller; a server catches at its boundary.
```rust
pub fn predict<'a, T: Send>(threads: NonZeroUsize, n: usize, cancel: &'a AtomicBool, // in apsis_sim::branch
    branch: impl Fn(usize) -> Result<Branch<'a>, BranchError> + Sync,
    drain: impl Fn(usize, Run<'a>) -> Result<T, RunError> + Sync) -> Vec<Result<T, RunError>> {
    let next = AtomicUsize::new(0);
    let worker = || { let mut done = vec![]; loop { let k = next.fetch_add(1, Relaxed);
        if k >= n || cancel.load(Relaxed) { break done; }
        let work = || -> Result<T, RunError> { let mut r = branch(k)?.start()?; r.cancel_on(cancel); drain(k, r) };
        let r = catch_unwind(AssertUnwindSafe(work)).unwrap_or_else(|p| { next.store(n, Relaxed); resume_unwind(p) });
        done.push((k, r)); } };
    let mut out: Vec<_> = (0..n).map(|_| Err(RunError::Cancelled)).collect();
    thread::scope(|s| { let workers: Vec<_> = (0..threads.get().min(n)).map(|_| s.spawn(worker)).collect();
        for (k, r) in workers.into_iter().flat_map(|w| w.join().unwrap_or_else(|p| resume_unwind(p))) { out[k] = r } });
    out }
pub enum RunError { /* as now */ Cancelled, Branch(#[from] BranchError) } // in apsis_sim::run
impl<'a> Run<'a> { pub fn cancel_on(&mut self, flag: &'a AtomicBool); } // next_sample: Err(Cancelled) once set
```
**Tests** (`apsis-sim/tests/predict.rs`, `tests/run.rs`'s world), bit for bit: 64 branches (unchanged; a maneuver at a
k-dependent epoch) on 1, 2, 8 threads equal each other and a serial `for k`; a flag set in branch 0's `drain` at its
3rd sample: no 4th, later slots `Cancelled` on 1 thread, `Ok` equal serial or `Cancelled` on 8, and its checkpoint
resumes equal to the uninterrupted run; `BranchError::Outside` in branch 5 and a `drain` error in 6 fill those slots,
the rest equal serial; a panic in branch 3 re-raises its payload. **Task** (after ADR 0035's), ~200 Rust
lines: `apsis-sim` `src/branch.rs` (~30), `src/run.rs` (~15), `tests/predict.rs`; no dependency line.

## Why
Rule 2, BRIEF section 9. Prototype (`<scratch>/apsis-T-0179/`, release, `Run::resume` as `start`, the flag read in
`drain`): 256 unchanged forks of `leo-gravity` at sample 30, 6 h, 331 samples, 21 events each; shared desktop (load
44-71), two runs of two rounds. Wall time on 1, 2, 4, 8 threads 4.33-4.78, 2.07-2.39, 1.10-1.30, 0.63-0.71 s, speed-up
vs 1 thread 2.00-2.09, 3.41-4.16, 6.49-6.93; all bit-identical to a serial loop. Cancel at 300 ms: back 0.16, 0.18 ms
after the store (one sample: 0.047, 0.084 ms serial), 106, 112 done, equal serial. An invalid plan in 7: the rest equal.
Peak RSS 97.8, 98.1 MB on 1, 8 threads (same results): 0.3 MB / 7 more live branches. Cancel keeps done slots: no rerun.

## Rejected
- `rayon` 1.12.0 (MIT OR Apache-2.0): the 10-line body becomes ~5 for rayon-core 1.13.0 and three crossbeam crates and
  a pool someone owns; stealing beats the counter on no flat list, and nothing nests: a `Run` is one serial pull loop.
- A kept pool: a call of 8 trivial branches on 8 threads takes 152-222 us, under 1.3 % of one branch.
- Catching a panic into slot k: a bug becomes a result that a campaign would aggregate.
