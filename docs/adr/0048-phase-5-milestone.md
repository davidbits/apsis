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
URLs will die; a converted fixture under 300 kB (cadence below) is committed. **Arc**: RESORB 2026-06-27T03:27:17 to
06-29T08:07:04 UTC with its own gaps (98.7, 98.7 and 395 min: no RESORB was issued), POEORB to 06-30T00:59:42; inside
`earth_bpc`'s measured EOP (to 2026-08-06) and `space_weather` (to 2026-10-26). **Manoeuvre-free**: CPOD flags each
OSV from 300 s before to 5 min after a manoeuvre `DEGRADED-MANOEUVRE` (handbook table 2-1); of 54 175 OSVs in these
files only 61 are, 2026-06-27T00:24:22 to 00:34:22, 3 h before the first fix; the rest are NOMINAL. **Spacecraft**: mass
2300 kg (ESA, "around 2.3 tonnes", Sentinel-1C launch page); drag 6.35 m^2 (orbit-averaged frontal area, "Sentinel-1
properties for GPS POD" GMV-GMESPOD-TN-0025 v1.4 table 5-1), Cd 2.2 (CPOD estimates one per arc, publishes none);
radiation 41.25 m^2 = solar array 34.456 + side 6.79, Cr 1.2 (1 + rho_s + 2/3 rho_d of table 5-3, area-weighted).
Process noise absorbs what this cannonball misses (box-wing, HWM14, tides, relativity, albedo: handbook 3.2).
**Observations**: `tests/data/s1c/s1c.py` (Python, Orekit 13.1.9, orekit-data zip SHA-256 192d2981...0b1ec78 with
finals2000A observed to 2026-11-26) reads RESORB files in creation order, from each the OSVs past the last delivered one
at the cadence, converts ITRF2020 to GCRF (`getITRF(ITRF_2020, IERS_2010, false)`) and writes ADR 0044 lines
(`"observe"` position, `"time_system":"UTC"`, `"ref_frame":"GCRF"`, `sigma_m` 0.1, source `s1c`, sequence from 0);
the first fix's r, v is the scenario's initial state. Apsis converts neither frame nor time scale of the data, so an
Apsis error in either shows against the truth. **Truth**: `truth.csv`, POEORB in GCRF, its TDB seconds by Orekit,
Hermite (8 points, PV) at every fix epoch and every 300 s to the end; written after the observations, read only by the
test's comparisons, never by the scenario or the lines. **Scenario** `scenarios/s1c-twin.toml`: point mass, EGM2008
40 x 40, Sun, Moon, NRLMSISE-00 on the record, radiation; DOP853 1e-12; duration 86 400 s (the prediction span);
P0 1 m, 1 mm/s per axis (above the 1.4 cm the first fix is off, measured); q = 1e-10 m^2/s^3.
**Assertions** (bounds are the measured value plus the margin stated): (1) synchronised: no fix refused; after the
first 20 fixes every posterior within 0.3 m of truth (measured max 0.119 m) and e^T P^-1 e under 14.16 (3 dof, 0.9973;
measured max 5.51); (2) gaps: the first fix after each gap accepted, its NIS under 14.156, the posterior back under
0.3 m within 3 fixes; (3) predictions by `Twin::prior` from the last fix before each gap and the last fix, to truth
epochs >= 1, 3, 6 h on, within the bounds of the table; (4) the lines through `apsis serve --telemetry file:` give a
record that `apsis replay --session` folds to equal digests, and the final estimate digest equals the library fold's.

## Why
BRIEF's Phase 5 milestone needs a real object and truth the twin never sees. Prototype `<scratch>/apsis-T-0261/`
(`scripts/convert.py`, `proto/`, Apsis at 624ced3). RESORB minus POEORB at the 2568 fixes of a 60 s cadence (RTN):
RMS 0.67, 2.57, 2.10 cm, max 2.84, 9.58, 5.80 cm: sigma 0.1 m covers it. 60 s cadence, first 1086 fixes (to
06-28T03:00, past both short gaps): none refused, posterior RMS 4.17 cm, max 11.9 cm, mean e^T P^-1 e 0.68 (3 dof),
1.29 (6 dof), max 5.51; NIS mean 0.032 (the fixes are a smoothed orbit, not white noise: sigma is conservative).
Cost: 120 fixes at 60 s, with `prior` taken twice, 14.6 s; one `apply` about 60 ms. EGM2008 20 x 20 at 300 s fails:
47 of the first 121 fixes refused (NIS to 80; prior error 0.7 m against sigma 0.23 m), so 40 x 40 is the floor.

## Rejected
- `datasets.toml` pins: RESORB leaves the bucket; CDSE, which keeps it, needs an account.
- IGS final SP3 (the BKG mirror, no login): 15 min samples, and GPS radiation pressure needs ECOM, not a cannonball.
- Swarm (swarm-diss.eo.esa.int): its TLS chain fails verification against OS roots. LAGEOS ranges: troposphere and
  station tides, models Apsis lacks. GRACE Follow-On: not checked.

## Open (to measure before the tasks)
Prediction errors and their e^T P^-1 e at 1, 3, 6, 12, 24 h; the 300 s cadence at 40 x 40 (refusals, fixture size,
time of one fold, which bounds the gate cost); the 395 min gap. Tasks (owned, Rust lines): T1 `apps/apsis-cli/tests/
data/s1c/{s1c.py,observations.jsonl,truth.csv}`, `scenarios/s1c-twin.toml` (0); T2 after T-0258 and T-0260
`apps/apsis-cli/tests/twin_milestone.rs` (220; milestone.rs 81, session.rs 113). No engine change found missing.
