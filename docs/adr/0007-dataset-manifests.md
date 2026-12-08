# 0007. Dataset manifests and download

Status: accepted
Date: 2026-12-08

## Decision
One TOML manifest, `crates/apsis-io/datasets.toml`, built into `apsis-io` by `include_str!`, a table per dataset.
The file name is the last segment of `url`; `retrieved` is a TOML datetime in UTC; `valid_from` and `valid_to`
are `TimeScale::ET` epochs (ADR 0003), omitted when unbounded (a leap-second kernel); `sha256` and `size_bytes` pin.

```toml
[de440s]
url = "https://naif.jpl.nasa.gov/pub/naif/generic_kernels/spk/planets/de440s.bsp"
version = "DE440s, NAIF release 2020-12-21"
retrieved = 2026-12-08T14:00:41Z
valid_from = "1849-12-26T00:00:00 ET"
valid_to = "2150-01-22T00:00:00 ET"
sha256 = "c1c7feeab882263fc493a9d5a5b2ddd71b54826cdf65d8d17a76126b260a49f2"
size_bytes = 32726016
licence = "NAIF rules of use: free use, unmodified redistribution (naif.jpl.nasa.gov/naif/rules.html)"
```

Cache, outside the repo and `target/`, shared by all worktrees: `<cache>/<sha256>/<file name>`, with `<cache>` =
`$APSIS_DATA_DIR`, else `$XDG_CACHE_HOME/apsis`, else `$HOME/.cache/apsis`; two pins of one name never collide.
- `apsis-io` (types, lookup, verification; no network): `dataset::locate(name) -> Result<PathBuf, DatasetError>`
  checks size and SHA-256 per call (19 ms for `de440s.bsp`). Errors: `Unknown`, `Missing` (names `cargo xtask
  fetch`), `Mismatch` (expected and actual); no fallback, no download.
- `xtask` (download): `cargo xtask fetch` downloads each dataset absent or failing verification to `<file>.part`,
  verifies it with `apsis-io`, and renames it into place. On a mismatch it deletes the part, prints URL, expected
  and actual hash and size, and fails: re-pinning is a reviewed manifest edit. Offline, only absent files fail.

| Use | Crate and features | Exact version | Licence | Crates added, `cargo tree` |
|---|---|---|---|---|
| SHA-256, `apsis-io` | `sha2` | 0.10.9 | MIT OR Apache-2.0 | 8 (+1 build) |
| HTTPS, `xtask` | `ureq`, no defaults, `rustls-no-provider` | 3.6.0 | MIT OR Apache-2.0 | 23 with the row below (+3 build) |
| TLS for `ureq` | `rustls` (no defaults; `ring`, `std`, `tls12`); `rustls-native-certs` | 0.23.48; 0.8.5 | Apache-2.0 OR ISC OR MIT | in the 23 |

Tests (ADR 0001 unchanged): a reference test stays with its model, and `apsis-core` may not depend on `apsis-io`,
dev-dependencies included. A test that needs data is `#[ignore = "dataset: <name>"]` (nothing else is ignored)
and reads its path from `APSIS_DATASET_<NAME>`, e.g. `APSIS_DATASET_DE440S`, failing when unset, never an early
`Ok`. The gate's test step `locate`s every dataset and sets those variables; when all verify, nextest runs with
`--run-ignored all`, else without, printing `skip data: <names> missing (cargo xtask fetch)`. `cargo xtask
verify` and `merge` run `fetch` first and fail if it fails: no data test merges unrun; a warm cache is offline.

## Why
Rule 2 needs the same bytes everywhere; a name and URL do not pin them. Prototype in `/home/davidyoung/claude-scratch/
apsis-T-0013/`: `ureq` fetched `naif0012.tls` (ADR 0003's hash) and `de440s.bsp`, `sha2` verified both, a wrong hash
left no file; no `tokio`; `cargo deny` passes. ADR 0003's scratch `de440s.bsp` is a truncated 24 940 544-byte prefix
of NAIF's 32 726 016 that CSPICE loads with full coverage; only Earth (399) fails. Hence a hash check per lookup.

## Rejected
- `ureq` defaults and `platform-verifier`: `webpki-roots` and `webpki-root-certs` (wasm32 only; `deny` checks every
  target) are CDLA-Permissive-2.0, outside `deny.toml`. `native-tls` (29 crates): the gate needs OpenSSL headers.
  `reqwest`: blocking still runs `tokio`. `curl` subprocess: outside `Cargo.lock` and `deny`.
- `sha2` 0.11.3: no `io::Write`, so hashing needs a hand-written read loop. Git or LFS: GB once imagery lands.
- Manifest and lookup in `apsis-core`: `toml` is a file-format crate ADR 0001 keeps out of physics. In a new
  lowest crate (a dev-dependency of `apsis-core`): a seventh crate and an ADR 0001 change to replace a variable.
- Upward dev-dependencies (`apsis-core` on `apsis-io`): a cycle in which unit tests link two `apsis-core`
  copies with distinct types, and `arch.rs` loses its one rule.
- Core data tests in `apsis-io/tests`: `cargo xtask check -p apsis-core` skips them; core tasks own `apsis-io`.
