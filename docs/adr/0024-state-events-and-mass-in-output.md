# 0024. State events and propellant in scenarios and output

Status: accepted
Date: 2026-12-09

## Decision
A top-level `detectors` list observes every spacecraft, as `forces` acts on each; `detectors[i]` has id `i`, its name
labels events. An optional key keeps schema 2: a strict pre-0024 reader stops (``unknown field `detectors` `` at its
line); removing, renaming, retyping or redefining a key bumps `SCHEMA` (amends ADR 0009, 0020). `load` refuses at
`detectors[i].eclipse.<key>`: no `ephemeris`; `body` 10, without PCK `RADII`, or it or the Sun from it uncovered at
start or end; a name repeated or not `[A-Za-z0-9_-]+`; `shadow` not `umbra` or `penumbra` (both: two entries); and a
spacecraft named `events`, the events file's. `apsis run` always writes `<stem>.events.csv`, CSV for either `--out`, in
`Run::events` order, read after every `next_sample` including the `None` one. Trajectory version 2 adds `propellant_kg`
**at the sample epoch**, `(p0 - mdot dt).max(0.0)` from the segment start's p0: ADR 0016's stop expression, equal at a
stop bit for bit. Readers read 2 only (1 has no mass to resume from: `UnsupportedVersion(1)`; older readers:
`UnsupportedVersion(2)`). Detectors and names join the digest via `Physics` (`Run::resume` still takes any, ADR 0021):
a resume never mixes detector sets; snapshot `VERSION` 2. `--snapshot-every` rewrites the events too; `--from` keeps
the record's events at or before sample k - 1's epoch, where ADR 0021's resume cuts, appends the rest and rewrites the
file whole; `replay` compares it as a trajectory (`identical <path> <N> events`, `differs from event <i>`).

```toml
detectors = [{ eclipse = { name = "umbra", body = 399, shadow = "umbra" } },  # top level; id: place in the list
  { eclipse = { name = "penumbra", body = 399, shadow = "penumbra" } }]      # body: NAIF id of the occulting body
```
```text
runs/geo.events.csv   one per run, beside the trajectories runs/geo.<name>.<ext>; their version 2 ends in propellant_kg
# apsis-events 1 399 1                                   <- version, frame centre, orientation, as ADR 0010
et_ns,spacecraft,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s   <- rising: g from < 0 to >= 0, an eclipse exit
```
```rust
// apsis_io::scenario: Scenario gains `pub detectors: Vec<Vec<Detector>>`, [i] observing SpacecraftId(i); Physics
// gains `pub detectors: Vec<DetectorTerm>`, the file's in order; it and apsis-core's Shadow derive Serialize.
pub struct DetectorTerm { pub name: String, pub body: i32, pub shadow: Shadow } // Clone, Debug, PartialEq
// apsis_io::trajectory, VERSION = 2 (binary: 64-byte records, propellant f64 at 56); write_binary and read_* alike
pub fn write_csv<'a>(out: impl Write, frame: FrameId, samples: impl IntoIterator<Item = &'a SpacecraftState>) -> Result<(), TrajectoryError>;
pub const EVENTS_VERSION: u16 = 1; // spacecraft[id], detectors[id] name ids; else new TrajectoryError::UnknownName
pub fn write_events_csv<'a>(out: impl Write, frame: FrameId, spacecraft: &[String], detectors: &[String],
    events: impl IntoIterator<Item = &'a StateEvent>) -> Result<(), TrajectoryError>;
pub fn read_events_csv(input: impl Read, spacecraft: &[String], detectors: &[String]) -> Result<Vec<StateEvent>, TrajectoryError>;
// apsis_sim::run: SpacecraftCheckpoint gains `pub propellant: f64`, kg at the segment start; each sample writes
// (propellant - thrust.map_or(0.0, |t| t.mass_flow() * dt)).max(0.0) to the world, dt s since segment.epoch.
```

## Why
Prototype (not merged), `<scratch>/apsis-T-0086/`, `scenario.rs` and `trajectory.rs` copied with
these keys and formats: `geo-pair.toml` at 2025-03-18T12:00 UTC (eclipse season, maneuver and burn at their offsets),
300 s output, the detectors above: 2017 samples each, **56 events**, 14 per spacecraft and detector. Split at 130 200
s, one process wrote 435 samples and `r.435.snp` after sample 434, mid-burn, and exited; a second resumed. **Every
file** (events, both trajectories; CSV and binary) is byte-identical (`cmp`, SHA-256) to the whole run's, also resumed
against the whole run's record (12 of 56 events kept). Burn samples 433 to 435, t = 299.999988586, 599.999988586,
899.999988586 s: 298.980283825819, 297.960567612841, 296.940851399863 kg (today: 300); dry plus each against m0 - mdot
t (1800 kg, 3.399054043259761e-3 kg/s): 0, -2.3e-13 (1 ulp), 0 kg. Each detector check refused at its key; a renamed or
re-shadowed detector: `PlanMismatch`. Samples equal those without detectors; 0.17 s against 0.07 s.

## Rejected
- Detectors per spacecraft: a list repeated for the common case. A file per spacecraft: splits one time-ordered record.
  Binary events: tens of rows a week, names need a string table. Detectors outside the digest: kept and new rows differ.
- Mass as written now: 300 kg through the burn. A mass file: a second time column. Total mass: dry is constant. A
  `Run::propellant` accessor: a sample world that is not the world at the sample. Schema 3: every file migrates for a
  key whose absence means what it did. Reading version 1 with NaN mass: cannot resume or replay.

## Amendment: trajectory version 3 (ADR 0049, T-0303)
Trajectory `VERSION` 3 adds attitude: the binary header gains a flag byte at offset 18, after the orientation (19
bytes; 0: 64-byte records; 1: 120-byte records with `qx`, `qy`, `qz`, `qw`, `wx_rad_s`, `wy_rad_s`, `wz_rad_s` as f64
after the propellant at byte 56; else `NotTrajectory`), and the CSV gains those seven columns after `propellant_kg`
when the first sample has an attitude. A sample that differs from the first in having one is
`TrajectoryError::AttitudeMismatch` from the writer. The quaternion is written and read as stored, not renormalised,
so a round trip keeps its bits. Version 2 files are `UnsupportedVersion(2)`: no reader for old files. The covariance
CSV's header line carries the same version.
