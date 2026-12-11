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
| `kepler` | two-body | universal-variable Kepler, one call | 113 ns | 7.63e+11 |
| `rk4_10s` | point mass | RK4, fixed step 10 s | 1.06 ms | 8.13e+07 |
| `dopri5_1e-12` | point mass | Dormand-Prince 5(4), rtol = atol = 1e-12 | 1.9 ms | 4.54e+07 |
| `dop853_1e-12` | point mass | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 465 us | 1.86e+08 |
| `dop853_1e-12_sun_moon` | point mass, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 24.7 ms | 3.5e+06 |
| `dop853_1e-12_field_8` | point mass, 8 x 8 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 15.4 ms | 5.62e+06 |
| `dop853_1e-12_field_20` | point mass, 20 x 20 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 21.9 ms | 3.95e+06 |
| `dop853_1e-12_field_70` | point mass, 70 x 70 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 99.2 ms | 8.71e+05 |
| `dop853_1e-12_field_20_sun_moon` | point mass, 20 x 20 field, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 43.8 ms | 1.97e+06 |
| `dop853_1e-12_access` | point mass, one access event function (45 N, 7.5 E, 300 m, mask 5 deg) located every step | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 3.73 ms | 2.32e+07 |
| `dop853_1e-12_srp` | point mass, cannonball radiation pressure with the eclipse factor (Cr 1.3, 10 m^2, 1000 kg) | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 85.7 ms | 1.01e+06 |
| `dop853_1e-12_drag_nrlmsise00` | point mass, drag with NRLMSISE-00 fed by the space-weather record, its density edges cut (Cd 2.2, 10 m^2, 1000 kg) | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 118 ms | 7.32e+05 |
| `dop853_1e-12_full` | point mass, 20 x 20 field, Sun (10), Moon (301) third bodies, radiation pressure, NRLMSISE-00 drag | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 284 ms | 3.04e+05 |

The bench profile is cargo's `bench` (release, opt-level 3), the tests run at the dev profile's opt-level 2. The three force rows start at ET 0, which the space-weather record covers.

Two runs of the same code differed by up to 34 % in a row's median (`dop853_1e-12`: 623 us, then 465 us), and `field_8` and `field_20_sun_moon` by 32 % and 29 %; this table is the second run.

The numbers are from one machine and are not checked by the gate. Median is the Criterion `median` estimate
of `estimates.json`; the times are not accuracy-equivalent across methods.
