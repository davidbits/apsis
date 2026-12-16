# 0048. Phase 5 milestone: a twin of Sentinel-1C on its own orbit products

Status: accepted
Date: 2026-12-15

## Decision
**Dataset**: Copernicus Sentinel-1C POD files on the public `s1-orbits` bucket (ASF's mirror of CDSE, no login),
`https://s1-orbits.s3.amazonaws.com/AUX_RESORB/<name>.EOF` (22 files, created 2026-06-27T07:25 to 2026-06-29T08:47,
each 589 to 590 kB, 1186 OSVs) and `.../AUX_POEORB/<name>.EOF` (V20260626, V20260627, V20260628; 4.64 MB, 9361 OSVs),
retrieved 2026-12-15T15:57Z; names and SHA-256 go in the generator, which re-checks them. EOF XML, `Ref_Frame`
EARTH_FIXED = ITRF2020 (CPOD Product Handbook GMV-CPOD3-PH-0001 v1.15, 2026-11-26, table 3-2), `Time_Reference` UTC
(each OSV also gives TAI, UT1), 10 s. Stated accuracy (sentiwiki s1-processing, table 4): RESORB 10 cm 2D RMS, latency
3 h; POEORB 5 cm 3D RMS, 20 days. **Licence**, the EU legal notice (sentinels.copernicus.eu/documents/247904/690755/
Sentinel_Data_Legal_Notice): "users shall have a free, full and open access ... (a) reproduction; (b) distribution;
... (d) adaptation, modification and combination with other data"; "Where the Copernicus Sentinel Data ... have been
adapted or modified, the user shall provide the following notice: 'Contains modified Copernicus Sentinel data
[Year]'": every fixture file and the generator carry "Contains modified Copernicus Sentinel data 2026".
**Committed fixture, not `datasets.toml`**: the bucket keeps "RESORB products from the last 90 days" (README), so the
URLs will die; a converted fixture of 270 kB is committed. **Arc**: RESORB 2026-06-27T03:27:17 to
06-29T08:07:04 UTC with its own gaps (98.7, 98.7 and 395 min: no RESORB was issued), POEORB to 06-30T00:59:42; inside
`earth_bpc`'s measured EOP (to 2026-08-06) and `space_weather` (to 2026-10-26). **Manoeuvre-free**: CPOD flags each
OSV from 300 s before to 5 min after a manoeuvre `DEGRADED-MANOEUVRE` (handbook table 2-1); of 54 175 OSVs in these
files only 61 are, 2026-06-27T00:24:22 to 00:34:22, 3 h before the first fix; the rest are NOMINAL. **Spacecraft**: mass
2300 kg (ESA, "around 2.3 tonnes", Sentinel-1C launch page); drag 6.35 m^2 (orbit-averaged frontal area, "Sentinel-1
properties for GPS POD" GMV-GMESPOD-TN-0025 v1.4 table 5-1), Cd 2.2 (CPOD estimates one per arc, publishes none);
radiation 41.25 m^2 = solar array 34.456 + side 6.79, Cr 1.2 (1 + rho_s + 2/3 rho_d of table 5-3, area-weighted).
Process noise absorbs what this cannonball misses (box-wing, HWM14, tides, relativity, albedo: handbook 3.2).
**Observations**: `tests/data/s1c/s1c.py` (Python, Orekit 13.1.9, orekit-data zip SHA-256 192d2981...1b0ec78 with
finals2000A observed to 2026-11-26) reads RESORB files in creation order, from each the OSVs past the last delivered one
every 300 s (516 fixes), converts ITRF2020 to GCRF (`getITRF(ITRF_2020, IERS_2010, false)`) and writes ADR 0044 lines
(`"observe"` position, `"time_system":"UTC"`, `"ref_frame":"GCRF"`, `sigma_m` 0.1, source `s1c`, sequence from 0);
the first fix's r, v is the scenario's initial state. Apsis converts neither frame nor time scale of the data, so an
Apsis error in either shows against the truth. **Truth**: `truth.csv`, POEORB in GCRF, its TDB seconds by Orekit,
Hermite (8 points, PV) at every fix epoch and every 300 s to the end; written after the observations, read only by the
test's comparisons, never by the scenario or the lines. **Scenario** `scenarios/s1c-twin.toml`: point mass, EGM2008
40 x 40, Sun, Moon, NRLMSISE-00 on the record, radiation; DOP853 1e-12; duration 86 400 s (the prediction span);
P0 1 m, 1 mm/s per axis (above the 1.4 cm the first fix is off, measured); q = 1e-10 m^2/s^3.
**Assertions**, each bound the prototype's value times about 2 (margin in brackets): (1) synchronised: no fix refused;
from fix 4 on every posterior within 0.25 m of truth (max 0.117 m, 2.1x) and e^T P^-1 e under 14.16 (3 dof, 0.9973;
max 2.18, 6.5x). (2) gaps (99.2, 101.2, 395.5 min at this cadence): the first fix after each accepted, NIS under 14.156
(0.92, 0.60, 3.95), its posterior under 0.25 m (0.025, 0.007, 0.024 m). (3) predictions by `Twin::prior` (noise
mapped) from every 24th fix and the last before each gap (42), to the first truth epoch >= h on: position error and e^T
P^-1 e (3 dof) under the table's bounds. (4) the lines through `apsis serve --telemetry file:` give a record that
`apsis replay --session` folds with 516 inputs, 0 refused, and its last digest equals the library fold's.

| h | RMS, max (m) | max \|R\|, \|T\|, \|N\| (m) | median sigma T (m) | e^T P^-1 e mean, max | bounds |
|---|---|---|---|---|---|
| 1 h | 0.683, 1.526 | 0.290, 1.498, 0.764 | 5.05 | 0.62, 3.42 | 3 m (2.0x), 14.16 |
| 3 h | 1.079, 2.193 | 0.528, 2.078, 1.236 | 21.7 | 0.58, 2.92 | 4.5 m (2.1x), 14.16 |
| 6 h | 2.072, 3.756 | 0.565, 3.555, 2.193 | 57.1 | 2.28, 4.99 | 7.5 m (2.0x), 14.16 |
| 12 h | 5.755, 12.300 | 1.035, 12.274, 3.792 | 158 | 1.85, 7.37 | 25 m (2.0x), 14.16 |

## Why
BRIEF's Phase 5 milestone needs a real object and truth the twin never sees. Prototype `<scratch>/apsis-T-0261/`
(`scripts/convert.py`, `proto/`, Apsis at 624ced3; runs `run_300_d40.csv`, `run_b.csv`, `replay_300.txt`). RESORB
minus POEORB at 2568 fixes (60 s, RTN): RMS 0.67, 2.57, 2.10 cm, max 2.84, 9.58, 5.80 cm: sigma 0.1 m covers it. 300 s,
the scenario: 516 fixes, none refused, posterior RMS 4.04 cm; NIS mean 0.114 (the fixes are a smoothed orbit, not
white noise: sigma 0.1 m is conservative, reported as it is). 60 s gives the same picture (2568 fixes, none refused, RMS
3.77 cm, max 11.9 cm; 12 h max 13.1 m) for 5 times the lines. **The twin stays inside its covariance, too widely**:
along-track sigma at 12 h is 158 m against 12.3 m worst error, so q = 1e-10 overstates the model error about tenfold
there, while 0.1 m fixes leave no room below it. EGM2008 20 x 20 fails: 47 of the first 121 fixes refused (NIS to 80,
prior error 0.7 m against sigma 0.23 m) and the filter locks out for 10 fixes at a time; 40 x 40 holds (30 untried). Cost:
one fold, `apply` only, 28.8 s (57.6 s with a second job running), twice to equal digests at all 516 inputs.

## Rejected
- `datasets.toml` pins: RESORB leaves the bucket; CDSE, which keeps it, needs an account. 60 s cadence: 660 kB.
- IGS final SP3 (the BKG mirror, no login): 15 min samples, and GPS radiation pressure needs ECOM, not a cannonball.
- Swarm (swarm-diss.eo.esa.int): its TLS chain fails verification against OS roots. LAGEOS ranges: troposphere and
  station tides, models Apsis lacks. GRACE Follow-On: not checked.

## Open
A 24 h horizon (the plan ends 86 400 s after each fix: a longer `duration_s`, not measured); a q that makes the 12 h
sigma fit (a sweep); the gate cost of three folds (library, serve, replay), about 90 s from one fold's 28.8 s, not run.
**Tasks** (owned, Rust lines): T1 `apps/apsis-cli/tests/data/s1c/{s1c.py,observations.jsonl,truth.csv}`,
`scenarios/s1c-twin.toml`: the generator is `convert.py` with the hashes checked (0 Rust). T2, after T-0258 and T-0260,
`apps/apsis-cli/tests/twin_milestone.rs` (220; milestone.rs is 81, session.rs 113): parses the lines with
`telemetry::parse`, folds them, the four assertions. Existing code lacks nothing; `Twin::apply` hides the NIS, so (2)
takes `prior` and `filter::update` at the three gap fixes only.

## Amendment (T-0264): measured by the committed test
The test reproduces the posterior and gap values exactly. Its prediction maxima are 1.50, 2.18, 3.62, 12.35 m (the
table: 1.53, 2.19, 3.76, 12.30): the prototype's truth grid was 60 s, the fixture's is 300 s, so the epochs compared
differ. Bounds unchanged. Cost: 125 s in the gate (three folds and 168 predictions), as one test, since each nextest
test is a process and would fold again. That the truth reaches only the comparisons is by construction, not asserted.
