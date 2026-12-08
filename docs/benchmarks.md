# Benchmarks

Command (2026-12-08, background slice, datasets set to the cached `de440s.bsp` and `gm_de440.tpc`):

```text
systemd-run --user --scope --quiet --slice=background.slice -- env APSIS_DATASET_DE440S=<path> APSIS_DATASET_GM_DE440=<path> cargo bench -p apsis-core
```

Hardware: AMD Ryzen 9 5900XT 16-Core Processor, one core. Compiler: `rustc 1.100.1 (20ddd0171 2026-11-25)`.

Scenario for every row: one orbit propagated for 24 h (86400 s), r = 6878 km, speed 1.005 times circular,
i = 51.6 deg, Earth-centred J2000, mu = 3.986004418e14 m^3/s^2 (`dop853_1e-12_sun_moon` uses Earth's GM from
`gm_de440.tpc`). Tolerances are relative and absolute, applied to every component of `[r; v]` in SI.

| Case | Force models | Method and tolerances | Median wall time | Simulated s per wall s |
|---|---|---|---|---|
| `kepler` | two-body | universal-variable Kepler, one call | 121 ns | 7.13e11 |
| `rk4_10s` | point mass | RK4, fixed step 10 s | 559 us | 1.54e8 |
| `dopri5_1e-12` | point mass | Dormand-Prince 5(4), rtol = atol = 1e-12 | 1.56 ms | 5.55e7 |
| `dop853_1e-12` | point mass | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 438 us | 1.97e8 |
| `dop853_1e-12_sun_moon` | point mass, Sun (10), Moon (301) third bodies | Dormand-Prince 8(5,3), rtol = atol = 1e-12 | 23.7 ms | 3.65e6 |

The numbers are from one machine and are not checked by the gate. Median is the Criterion `median` estimate
of `estimates.json`; the times are not accuracy-equivalent across methods.
