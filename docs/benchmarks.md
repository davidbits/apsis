# Benchmarks

Command (2026-12-11, second of two runs, background slice, datasets set to the cached `de440s.bsp`, `gm_de440.tpc`, `pck00011.tpc`, `earth_bpc`, `egm2008` and `SW-All.txt`):

```text
systemd-run --user --scope --quiet --slice=background.slice -- env APSIS_DATASET_DE440S=<path> APSIS_DATASET_GM_DE440=<path> APSIS_DATASET_PCK00011=<path> APSIS_DATASET_EARTH_BPC=<path> APSIS_DATASET_EGM2008=<path> APSIS_DATASET_SPACE_WEATHER=<path> cargo bench -p apsis-core
```

Hardware: AMD Ryzen 9 5900XT 16-Core Processor, one core. Compiler: `rustc 1.100.1 (20ddd0171 2026-11-25)`.

Scenario for every row: one orbit propagated for 24 h (86400 s), r = 6878 km, speed 1.005 times circular,
i = 51.6 deg, Earth-centred J2000, mu = 3.986004418e14 m^3/s^2 (the `dop853_1e-12_sun_moon`, `_field_*`, `_srp`, `_drag_nrlmsise00` and `_full` rows use Earth's GM from
`gm_de440.tpc`). Tolerances are relative and absolute, applied to every component of `[r; v]` in SI.

| Case | Force models | Method and tolerances | Median wall time | Simulated s per wall s |
|---|---|---|---|---|
| `kepler` | two-body | universal-variable Kepler, one call | 113 ns | 7.63e11 |
| `rk4_10s` | point mass | RK4, fixed step 10 s | 1.06 ms | 8.13e7 |
| `dopri5_1e-12` | point mass | Dormand-Prince 5(4), rtol = atol = 1e-12 | 1.9 ms | 4.54e7 |
| `dop853_1e-12` | point mass | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 465 us | 1.86e8 |
| `dop853_1e-12_sun_moon` | point mass, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 24.7 ms | 3.5e6 |
| `dop853_1e-12_field_8` | point mass, 8 x 8 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 15.4 ms | 5.62e6 |
| `dop853_1e-12_field_20` | point mass, 20 x 20 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 21.9 ms | 3.95e6 |
| `dop853_1e-12_field_70` | point mass, 70 x 70 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 99.2 ms | 8.71e5 |
| `dop853_1e-12_field_20_sun_moon` | point mass, 20 x 20 field, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 43.8 ms | 1.97e6 |
| `dop853_1e-12_access` | point mass, one access event function (45 N, 7.5 E, 300 m, mask 5 deg) located every step | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 3.73 ms | 2.32e7 |
| `dop853_1e-12_srp` | point mass, cannonball radiation pressure with the eclipse factor (Cr 1.3, 10 m^2, 1000 kg) | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 85.7 ms | 1.01e6 |
| `dop853_1e-12_drag_nrlmsise00` | point mass, drag with NRLMSISE-00 fed by the space-weather record, its density edges cut (Cd 2.2, 10 m^2, 1000 kg) | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 118 ms | 7.32e5 |
| `dop853_1e-12_full` | point mass, 20 x 20 field, Sun (10), Moon (301) third bodies, radiation pressure, NRLMSISE-00 drag | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 284 ms | 3.04e5 |

The bench profile is cargo's `bench` (release, opt-level 3), the tests run at the dev profile's opt-level 2. The three force rows start at ET 0, which the space-weather record covers.

Two runs of the same code differed by up to 34 % in a row's median (`dop853_1e-12`: 623 us, then 465 us), and `field_8` and `field_20_sun_moon` by 32 % and 29 %; this table is the second run.

The numbers are from one machine and are not checked by the gate. Median is the Criterion `median` estimate
of `estimates.json`; the times are not accuracy-equivalent across methods.

The dTT/dET rate of ADR 0043 (2026-12-12, T-0220, user-mode instructions per 24 h run, the method of T-0195), main /
the rate as first written / with the epoch converted once and `sin_cos`: `dop853_1e-12` point mass 4.795M / 9.152M /
8.512M (+78 %), `rk4_10s` 5.843M / 17.50M / 15.53M (+166 %). Per evaluation (RK4's 34 560): 169 instructions on main,
280 more for the rate, nearly all `tt_rate`'s sine and two cosines. The two reductions together saved 57 (the epoch
conversion alone cost 59 in a variant with the rate held at 1, so `sin_cos` saved nothing measurable). Accepted. With
Phi (same orbit, the matrix from the identity), main / rate computed twice an evaluation / once: RK4 35.22M / 55.59M /
48.11M, 1019, 1608 and 1392 instructions an evaluation with the step's share (the rate 589, then 373); DOP853 29.59M /
36.19M / 33.75M.

## Prediction

Command (2026-12-12, background slice, the datasets set as above; load average 77.8 at the start, 41.6 at the end):

```text
systemd-run --user --scope --quiet --slice=background.slice -- env APSIS_DATASET_DE440S=<path> APSIS_DATASET_EARTH_BPC=<path> APSIS_DATASET_GM_DE440=<path> APSIS_DATASET_PCK00011=<path> APSIS_DATASET_EGM2008=<path> cargo bench -p apsis-sim --bench prediction
```

Hardware: AMD Ryzen 9 5900XT, 16 cores, 32 threads. Compiler: `rustc 1.100.1 (20ddd0171 2026-11-25)`, release.

Scenario: `scenarios/leo-campaign.toml` (24 h LEO, 8 x 8 field, Sun and Moon, exponential drag, radiation
pressure, a 2 m/s maneuver, a 5 N 300 s burn, an umbra detector, 60 s output, DOP853 at 1e-12). The bench
builds this world by hand (`apsis-io` is a higher layer than `apsis-sim`); a scratch driver that also loads
the file found the plan digest and the campaign equal and the 24 h end state equal bit for bit. Branches carry
no covariance (ADR 0039).

Instructions: a release driver outside the repository on this commit's crates, pinned to one core,
`perf stat -e instructions:u` of n runs minus 1 run, over n - 1 (n = 11; a fork n = 100001), three repeats;
load average 48 to 62. The wall column of the same differences is noisy at that load; the Criterion median
is the other wall figure.

| Quantity | User-mode instructions | Wall, `perf stat` differences | Wall, Criterion median |
|---|---|---|---|
| `fork`: one `Run::fork` at a sample | 807 | below resolution | 111 ns |
| `branch_24h`: one unchanged 24 h future | 2.3719e9 (2.3749e9 in one repeat) | 0.392 to 0.453 s | 324 ms |
| `branch_24h_changed`: `Campaign::apply`, then the future | 2.3764e9 | 0.370 to 0.413 s | 327 ms |
| Nominal run, no covariance | 2.3719e9 | 0.405 to 0.479 s | |
| `covariance_24h`: nominal run with the covariance | 9.2309e9, 3.89x | 1.64 to 1.76 s | 1.08 s, 3.33x |
| `campaign_64`: `predict` of 64 changed branches, 1 thread | | | 22.0 s, 2.91 futures/s |
| `campaign_64`: the same on 32 threads | | | 1.81 s, 35.3 futures/s, 12.1x |

A second Criterion run of the first three rows at load 31 gave 98 ns, 302 ms and 353 ms.

One future: about 835 steps (DOP853 steps of the same day coasting, counted with `Propagator::step`),
2.84M instructions a step, 2575 steps per wall second (Criterion). Real-time factor of one future on one
core: 86400 s / 0.324 s = 2.7e5 (1.9e5 at the slowest `perf stat` wall); **the 100x and 1000x targets are
met**, the second by a factor of 266 (190 at the slowest wall).

Campaign throughput: `apsis monte-carlo scenarios/leo-campaign.toml --runs 300 --threads t` under
`/usr/bin/time -v`; wall includes loading the scenario and writing the files, and the file is identical for
every t. Speed-up over the mean of the two 1-thread runs (97.8 s and 88.6 s):

| Threads | Wall | User | Futures per s | Speed-up | Load average before |
|---|---|---|---|---|---|
| 1 | 97.8 s, 88.6 s | 89.4 s, 85.7 s | 3.07, 3.38 | 1 | 37.3, 43.4 |
| 2 | 42.3 s | 82.1 s | 7.09 | 2.20 | 39.6 |
| 4 | 26.5 s | 98.0 s | 11.3 | 3.52 | 33.2 |
| 8 | 15.1 s | 108 s | 19.9 | 6.19 | 38.6 |
| 16 | 10.3 s | 134 s | 29.0 | 9.02 | 37.4 |
| 32 | 7.37 s | 139 s | 40.7 | 12.6 | 40.1 |

A first pass at load 55 to 77 gave 128 s, 79.4 s, 33.1 s, 23.6 s, 14.9 s and 11.7 s. Above 16 threads the
two threads of a core share it: user time a future goes from 0.29 s to 0.46 s.

Memory per branch: `size_of::<Branch>()` is 312 bytes; an unchanged branch's heap is 1256 bytes (the plan's
and the checkpoint's world state, 264 each; two events, 88 each; one track checkpoint, 552), the forces,
detectors and configuration being shared; a branch that `configure` changed also owns its configuration
(128 bytes and the name). Peak resident set of `apsis monte-carlo --threads 32` (`/usr/bin/time -v`): 99.4 to
102.1 MB at 300 runs (five runs, mean 100.4 MB), 101.3 to 102.3 MB at 3000 (four runs, mean 101.8 MB). The
slope is about 0.54 kB a branch (1.4 MB over 2700 branches; single runs spread 2.7 MB), the outcome and its
output row each branch keeps to the end; the other 99 MB does not grow with the number of runs.

Error against reference, held by tests and not measured here: the 3-day LEO arc against Orekit 13.1.9
within 0.1 m and 1.2e-4 m/s (`apsis-io/tests/orekit_arc.rs`), the transition matrix against Orekit's
`MatricesHarvester` at 6.9e-8 (bound 1e-6, `apsis-io/tests/orekit_transition.rs`), and 10 000 campaign
branches within the 5 sigma Wishart and mean bounds of the propagated covariance
(`apsis-sim/tests/monte_carlo.rs`).

Profile of one 24 h future (`valgrind --tool=callgrind`, collection on `Run::next_sample` only: 2.371e9
instructions, as `perf stat` counts), inclusive shares, which overlap:

- 75.4 % `Ephemeris::state`: anise `Almanac::translate`, 324 007 SPK evaluations; Chebyshev evaluation 42.8 %.
- 30.1 % `hifitime::Epoch::from_et_seconds`, nearly all its own cost; 29.2 % from inside anise's
  `chebyshev_eval`, 13.9M calls, about 43 an SPK evaluation.
- 59.2 % `event::shadow`, the Sun and Earth discs: 33.8 % from the radiation-pressure shadow edges
  (`radiation::Edge::value`: 21.8 % in `Propagator::roots`, 11.9 % in `carry`), 20.3 % from
  `SolarRadiation::accelerate`, 5.3 % from the umbra detector.
- 17.7 % `ThirdBody::accelerate`; 11.6 % `GravityField::accelerate`, 10.0 % of it the Earth rotation from
  the BPC (the 8 x 8 sum about 1 %); 10.5 % `Drag::accelerate`.

One entry dominates: the ephemeris, three quarters of the cost, and within it an `Epoch` built about 43 times
an evaluation, inside the dependency. Not the field, the output step or the tolerance.

## Constraints

Instructions of one 24 h run (2026-12-22, T-0323), measured as under Prediction (n = 11, one core; the median of three
repeats, which spread by at most 0.01 %). The plan is the nominal run above, without covariance, with a Sun-pointing
array (1 m^2, 0.3), a battery (5.4e5 J, efficiencies 0.95) and a 150 W load. Before is `ceb6e3c`.

| Constraint | Before | After | Over none, before | Over none, after |
|---|---|---|---|---|
| none | 3.0287e9 | 3.0292e9 (+0.02 %) | | |
| altitude at least 300 km | 3.0432e9 | 3.0437e9 (+0.01 %) | 0.5 % | 0.5 % |
| energy at least 3.5e5 J | 5.5226e9 | 3.4018e9 | 82.3 % | 12.3 % |

The cost fell because most reads of the margin now use a Sun interpolated between the step's own reads of the
ephemeris, enough to order them, and only the few that decide a value are integrated with the ephemeris Sun.

## Subsystems

Instructions of one 24 h run (2026-12-22, T-0333), measured and with the plan as under Constraints; `R` is that plan with
the array fixed along R instead of at the Sun. Before is `ce91316`; after, substeps end at the kinks of E' (ADR 0050).

| Run | Before | After | Substeps cut |
|---|---|---|---|
| without subsystems | 2.2500e9 | 2.2500e9 (-0.00 %) | |
| with subsystems | 2.8963e9 | 2.9215e9 (+0.87 %) | 40 |
| with subsystems, energy at least 3.5e5 J | 3.2702e9 | 3.2994e9 (+0.89 %) | 40 |
| `R` | 2.8916e9 | 2.9658e9 (+2.57 %) | 71 |
| `R`, energy at least 3.5e5 J | 3.0964e9 | 3.1896e9 (+3.01 %) | 71 |

Margin reads (2026-12-23, T-0335). Before is `297a544`, whose reads searched the step's substeps and Suns, and compared the
reads, one by one: the band's cost grew with the square of the substeps. First 24 000 substeps in steps of three lengths:

| Substeps a step | None, before | None, after | Band, before | Band, after | Band over none, before | after |
|---|---|---|---|---|---|---|
| 1500 | 8.1386e7 | 8.1410e7 (+0.03 %) | 3.5346e9 | 3.1422e8 | 3.4532e9 | 2.3281e8 |
| 6000 | 8.1297e7 | 8.1298e7 (+0.00 %) | 1.3252e10 | 3.2067e8 | 1.3171e10 | 2.3937e8 |
| 24 000 | 8.1605e7 | 8.1600e7 (-0.01 %) | 5.2132e10 | 3.2924e8 | 5.2051e10 | 2.4764e8 |

Then the nominal 24 h run. Its energy stays between 2.0e5 and 5.4e5 J, so the far limits, -1e6 and 3e6 J, are never nearer
than 1.2e6 J, 0.3 of the band; they still cost 9.7 %, as the margin is read as often however far they are.

| Constraint | Before | After | Over none, after |
|---|---|---|---|
| none | 2.9215e9 | 2.9215e9 (-0.00 %) | |
| energy at least 3.5e5 J | 3.2994e9 | 3.3004e9 (+0.03 %) | 13.0 % |
| energy from -1e6 to 3e6 J | 3.2019e9 | 3.2041e9 (+0.07 %) | 9.7 % |

Each row is a release program on `apsis-sim`, not kept here, that loads the kernels and builds the plan once, then n times
makes a run with `Run::with_subsystems`, without detectors, gives it the row's constraint with `Run::constrain` and calls
`next_sample` until `None`. Counted are the user-mode instructions of the process for n runs less those for 1, over n - 1,
so loading drops out; the median of three repeats:

```text
taskset -c 5 perf stat -x, -e instructions:u <program> <case> <n>
```

- Both: one spacecraft, no covariance or attitude; one mode, always at the Sun, without rules, commands or failures; an
  array of 1 m^2 and 0.3, a battery with both efficiencies 0.95; no storage, thermal node or stations.
- Steps (n = 3): `Sunlight` on body 10 and a frame centred there (J2000), GM 1.32712440018e20 m^3/s^2 as the only force; from
  ET 8e8 at [1.5e11, 0, 0] m and [0, 2.97e4, 0] m/s for 1.44e6 s, one output interval. Fixed-step RK4 (it has no tolerance)
  with a step of 60 s times the substeps a step, so 16, 4 or 1 steps: a step is cut into substeps of 60 s, there being no
  shadow, crossing or kink. Load 350 W, energy 5e8 J at the start, capacity 1e9 J; the band is 1e8 to 9e8 J, never left.
- Nominal (n = 11): the orbit, spacecraft, forces, maneuver, burn, DOP853 at 1e-12 and 60 s output of
  `scenarios/leo-campaign.toml` for 86 400 s, with `Sunlight` on body 399. Load 150 W, capacity 5.4e5 J, full at the start.
