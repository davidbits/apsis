# 0021. State events in the run

Status: accepted
Date: 2026-12-09

## Decision
Detectors are given like forces: one list per spacecraft, each `EventFunction` with a caller-chosen id. **They
observe and never cut a step**: after each step a track calls `locate`, which now returns every sign change in the
step in time order, so adding a detector changes no step, sample or checkpoint, bit for bit. A crossing that changes
the dynamics still restarts at the root (ADR 0011), decided with the force that needs it (Phase 3 radiation pressure).
A record holds the dense-output state at the f64 root, labelled with the ns at or below it (hifitime truncates).
**Order:** in a step by epoch, then the detector's place in its list; across tracks a stable sort by epoch, so ties
keep id order. A track holds located records until delivery. **Delivery:** each `next_sample` call delivers the
records after the previous call's point and at or before its own: the sample epoch, or `end` for the first call that
returns `None`, which counts in `next_sample`; later calls deliver nothing. `finish` drops undelivered records.
**Same epoch:** a root at a scheduled event's epoch belongs to the segment ending there and holds the state before the
event; the sample is right-continuous (ADR 0011), so the order is state event, scheduled events, sample. A sign jump
of g at a scheduled event is no event: each segment is searched on its own continuous trajectory. **Resume:**
`RunCheckpoint` and snapshot `VERSION` 1 are unchanged. Records are not state: resume retakes the step from
`step_start` (ADR 0011), `locate` finds the same roots bit for bit, and the run drops those at or before the last
delivery point, derived from `next_sample` once and cached (`Epoch` compares are ET conversions). The ADR 0019 digest
covers forces only: detectors fix no state, so a snapshot may resume under other detectors, reporting from there on.

```rust
// apsis_sim::run
pub struct Detector { pub id: u32, pub function: Box<dyn EventFunction> } // id chosen by the caller
#[derive(Clone, Copy, Debug, PartialEq)] pub struct StateEvent { pub spacecraft: SpacecraftId,
    pub detector: u32, pub rising: bool, pub state: CartesianState } // the Detector's id; g from < 0 to >= 0
impl<'a> Run<'a> { // detectors: &[] for none, else one list per spacecraft (else InvalidPlan)
    pub fn new(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>], detectors: &'a [Vec<Detector>])
        -> Result<Self, RunError>;
    pub fn resume(plan: Plan, forces: &'a [Vec<Box<dyn ForceModel>>], detectors: &'a [Vec<Detector>],
        at: RunCheckpoint) -> Result<Self, RunError>;
    pub fn events(&self) -> &[StateEvent]; } // delivered by the last next_sample call, in order
// apsis_core::propagator, amends ADR 0018: each sign change of the last step in time order, (t s, rising); same parts
impl Propagator<'_> { pub fn locate(&mut self, g: &dyn EventFunction) -> Result<Vec<(f64, bool)>, PropagationError>; }
```
Call sites add `&[]`: `Run::new`, `resume` in `apsis-sim` (`run.rs`, `snapshot.rs`, tests `run`, `snapshot`, `burn`),
`apsis-io` (`scenario.rs`, test), `apsis-cli` (`lib.rs`, tests). `locate`: `propagator.rs`, `event.rs`, `eclipse.rs`.

## Why
Prototype (not merged), `/home/davidyoung/claude-scratch/apsis-T-0075/`, release: the LEO and GEO of `eclipse.rs` in one
world, DOP853 rtol = atol = 1e-13, 24 h, 60 s, umbra (id 0) and penumbra (id 1) on each. P1 adds to P0 a 0 m/s LEO
maneuver at 7:13:37.123456789 (a segment restart) and ends off the grid at 83 390 s, one event in the tail.
- Against `eclipse_events.csv` (`gfoclt`): 64 of 64 (P0), 63 of 63 (P1), directions right, largest difference
  3.95e-7 s LEO, 4.44e-6 s GEO, as ADR 0018; the first root equals today's `locate` bit for bit on every step.
- Samples with detectors against today's `Run` without: 1441 of 1441 (P0), 1390 of 1390 (P1) bit-identical.
- Resume after every call of P1: 1392 checkpoints, 38 taken between an event's location and its delivery; 1392
  identical in samples and events (44 145 records); all 1392 checkpoints equal those of the run without detectors.
- Cost, simulated s per wall s, median of 41: today's `Run` 8.06e7 (1.07 ms); empty lists 7.89e7 (1.10 ms); 4
  detectors 3.08e6 (28.1 ms), nearly all 60 s `max_check` sampling and bisection; restarting at roots 2.48e6.
  Re-deriving `Epoch`s on every call cost +37 % with empty lists; cached, +0.3 % instructions.

## Rejected
- Restarting at every root now: the detectors moved samples by up to 5.1e-6 m (LEO) and 7.9e-6 m (GEO), 24 % slower;
  one ns landing stayed on the near side and reported a LEO umbra exit twice; a root past the next sample must sit in
  the checkpoint. Records in the checkpoint: a pure function of the retaken step, and a `VERSION` bump.
- Events returned with the sample: changes every call site. A `next_event` pull: a cursor stepping ahead of samples.
- `locate` kept to the first root and restarted from it: a second entry point for one loop over the parts.
- Detectors in the snapshot digest: they fix no state. String ids: an allocation per record; a schema maps names.
