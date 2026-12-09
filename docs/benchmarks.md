# Benchmarks

Command (2026-12-09, background slice, datasets set to the cached `de440s.bsp`, `gm_de440.tpc`, `pck00011.tpc`, `earth_bpc` and `egm2008`):

```text
systemd-run --user --scope --quiet --slice=background.slice -- env APSIS_DATASET_DE440S=<path> APSIS_DATASET_GM_DE440=<path> APSIS_DATASET_PCK00011=<path> APSIS_DATASET_EARTH_BPC=<path> APSIS_DATASET_EGM2008=<path> cargo bench -p apsis-core
```

Hardware: AMD Ryzen 9 5900XT 16-Core Processor, one core. Compiler: `rustc 1.100.1 (20ddd0171 2026-11-25)`.

Scenario for every row: one orbit propagated for 24 h (86400 s), r = 6878 km, speed 1.005 times circular,
i = 51.6 deg, Earth-centred J2000, mu = 3.986004418e14 m^3/s^2 (the `dop853_1e-12_sun_moon`, `_field_*` and `_access` rows use Earth's GM from
`gm_de440.tpc`). Tolerances are relative and absolute, applied to every component of `[r; v]` in SI.

| Case | Force models | Method and tolerances | Median wall time | Simulated s per wall s |
|---|---|---|---|---|
| `kepler` | two-body | universal-variable Kepler, one call | 116 ns | 7.42e11 |
| `rk4_10s` | point mass | RK4, fixed step 10 s | 765 us | 1.13e8 |
| `dopri5_1e-12` | point mass | Dormand-Prince 5(4), rtol = atol = 1e-12 | 1.71 ms | 5.04e7 |
| `dop853_1e-12` | point mass | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 571 us | 1.51e8 |
| `dop853_1e-12_sun_moon` | point mass, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 25.9 ms | 3.34e6 |
| `dop853_1e-12_field_8` | point mass, 8 x 8 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 15.6 ms | 5.53e6 |
| `dop853_1e-12_field_20` | point mass, 20 x 20 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 21.0 ms | 4.11e6 |
| `dop853_1e-12_field_70` | point mass, 70 x 70 EGM2008 field | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 101 ms | 8.55e5 |
| `dop853_1e-12_field_20_sun_moon` | point mass, 20 x 20 field, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 44.7 ms | 1.93e6 |
| `dop853_1e-12_access` | point mass, one access event function (45 N, 7.5 E, 300 m, mask 5 deg) located every step | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 3.76 ms | 2.30e7 |

The numbers are from one machine and are not checked by the gate. Median is the Criterion `median` estimate
of `estimates.json`; the times are not accuracy-equivalent across methods.
