# 0007. Dataset manifests and download

Status: accepted
Date: 2026-12-08

## Decision
One TOML manifest, `crates/apsis-io/datasets.toml`, compiled into `apsis-io` with `include_str!`, one table per
dataset keyed by name. The file name is the last segment of `url`; `version` is the publisher's label and date;
`retrieved` is a TOML datetime in UTC; `valid_from` and `valid_to` are epochs in `TimeScale::ET` (ADR 0003),
omitted when unbounded (a leap-second kernel); `sha256` and `size_bytes` are the pin.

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
  checks size and SHA-256 on every call (19 ms for `de440s.bsp`). Errors: `Unknown`, `Missing` (names `cargo
  xtask fetch`), `Mismatch` (expected and actual); no fallback, no download. Physics never sees a URL.
- `xtask` (download): `cargo xtask fetch` downloads each dataset absent or failing verification to `<file>.part`,
  verifies it with `apsis-io`, and renames it into place. On a mismatch it deletes the part, prints URL, expected
  and actual hash and size, and fails: re-pinning is a reviewed manifest edit. Offline, only absent files fail.

| Use | Crate and features | Exact version | Licence | Crates added, `cargo tree` |
|---|---|---|---|---|
| SHA-256, `apsis-io` | `sha2` | 0.10.9 | MIT OR Apache-2.0 | 8 (+1 build) |
| HTTPS, `xtask` | `ureq`, no defaults, `rustls-no-provider` | 3.6.0 | MIT OR Apache-2.0 | 23 with the two below (+3 build) |
| TLS provider | `rustls`, no defaults, `ring`, `std`, `tls12` | 0.23.48 | Apache-2.0 OR ISC OR MIT | in the 23 |
| OS trust store | `rustls-native-certs` | 0.8.5 | Apache-2.0 OR ISC OR MIT | in the 23 |

Gate: a test that needs data calls `locate(..)?` and is `#[ignore = "dataset: <name>"]`; nothing else uses
`#[ignore]`. `cargo xtask check` runs nextest with `--run-ignored all` when every dataset verifies, otherwise the
rest plus a printed `skip data: <names> missing (cargo xtask fetch)` line. `cargo xtask verify` and `merge` run
`fetch` first and fail if it fails, so no data test merges unrun; a warm cache works offline.

## Why
Rule 2 needs the same bytes everywhere; a name and URL do not pin them. Prototype, not merged, in
`/home/davidyoung/claude-scratch/apsis-T-0013/`: `ureq` downloaded `naif0012.tls` (5257 bytes, the ADR 0003 hash)
and `de440s.bsp`, `sha2` verified both, a wrong hash left no file; no `tokio` in the tree; `cargo deny` passes.
The ADR 0003 scratch `de440s.bsp` is a truncated 24 940 544-byte prefix of NAIF's 32 726 016: CSPICE loads it,
`spkcov` reports full 1849-2150 coverage, and only Earth (399) fails. So size and hash are checked on every
lookup, not only at download. Validity is `spkcov` on the pinned file.

## Rejected
- `ureq` default features: `webpki-roots` is CDLA-Permissive-2.0, not in `deny.toml`; `platform-verifier` pulls
  `webpki-root-certs` (CDLA; wasm32 only, but `deny` checks every target).
- `ureq` with `native-tls` (29 crates): the gate would need system OpenSSL headers to build. `reqwest`: its
  blocking client runs `tokio`. A `curl` subprocess: pinned by neither `Cargo.lock` nor `deny`.
- `sha2` 0.11.3: drops `io::Write`, so hashing a file needs a hand-written read loop.
- Kernels in git or git LFS: tens of MB per pin, growing to GB with gravity fields and imagery.
- `#[ignore]` without gate support: data tests would never run, a silent pass.
