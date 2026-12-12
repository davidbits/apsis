# 0047. Public catalogue download

Status: accepted
Date: 2026-12-12

## Decision
**Source**: CelesTrak, no account, JSON: `https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=JSON` and
`...gp.php?GROUP=stations&FORMAT=JSON` (`GROUP` must match `[a-z0-9-]+`). `sgp4` 2.4.0's serde reads OMM keys
(`EPOCH`, UTC, to `datetime`; `BSTAR` to `drag_term`; `MEAN_MOTION`, `RA_OF_ASC_NODE`, ... to their fields), so the
mapping is `serde_json::from_slice::<Vec<sgp4::Elements>>(&body)?`, then ADR 0042's `Sgp4::new(&e, max_age)`.
**Terms**: usage policy (celestrak.org/usage-policy.php, updated 2026-11-16), GP FAQ (celestrak.org/NORAD/documentation/
gp-data-formats.php, 2026-03-26): GP updates every 2 h, download once per update, request gzip, stop on any non-200;
a repeat before an update is a 403 ("GP data has not updated since your last successful download"); 50 errors (301,
403, 404) in 2 h or over 100 MB a day firewall the IP; no redistribution terms. **Client**: `apsis-net`, blocking (on
`tokio`, `spawn_blocking`), `ureq` =3.6.0, MIT OR Apache-2.0, `rustls` with `ring` and OS roots, as `xtask` (ADR 0007).
**Cache, rule 2**: `<cache>/catalogue/<sha256>.json` (ADR 0007's `<cache>`), the reply's bytes, written (`.part`,
rename) only if it parses to at least one object, and `<sha256>.toml`: `url`, `retrieved` (UTC TOML datetime; the wall
clock is read here only), `size_bytes`, `objects`. A use names the full hash; `load` re-hashes (ADR 0032): no "latest";
only `fetch` uses the network. **Twin**: refused. GP has no covariance (Vallado and Cefola, IAC-12-A6.6.11), so no
catalogue state becomes an `Input::Estimate` (ADR 0042). **`max_age`**: required, no default (GP states no validity).
```rust
pub struct Stored { pub sha256: String, pub objects: usize, pub size_bytes: u64 } // apsis_io::catalogue; Clone, Debug
pub fn dir() -> PathBuf; // dataset::cache_dir().join("catalogue")
pub fn store(dir: &Path, body: &[u8], url: &str, retrieved: Epoch) -> Result<Stored, CatalogueFileError>;
pub fn load(dir: &Path, sha256: &str) -> Result<Vec<sgp4::Elements>, CatalogueFileError>;
pub enum CatalogueFileError { Io(#[from] io::Error), Json(#[from] serde_json::Error), Empty, // thiserror
    Missing(String), Mismatch { expected: String, actual: String } } // Missing: "...: run `apsis catalogue fetch`"
pub const CELESTRAK: &str = "https://celestrak.org/NORAD/elements/gp.php"; // apsis_net::catalogue
pub const MAX_BYTES: u64 = 100_000_000; // the policy's daily ceiling; body limit; global timeout 60 s
pub enum Query { Catnr(u32), Group(String) } // url: "{base}?CATNR={n}&FORMAT=JSON", "{base}?GROUP={g}&FORMAT=JSON"
impl Query { pub fn url(&self, base: &str) -> String; }
pub fn fetch(base: &str, query: &Query, dir: &Path) -> Result<Stored, FetchError>; // one GET, then store
pub enum FetchError { Transport(#[from] ureq::Error), // no network, DNS, TLS, timeout, over MAX_BYTES
    Status { status: u16, body: String }, // any non-200, throttle included; first 200 bytes: CelesTrak's reason
    Store(#[from] CatalogueFileError) } // `[]`: Empty; non-JSON ("No GP data found"), a bad record: Json
```
`apsis catalogue fetch (--catnr <n> | --group <g>)` prints `<sha256> <size_bytes> <objects> <url>`; offline it fails
(`Transport`), writing nothing; hidden `--base` (default `CELESTRAK`) for tests. `apsis catalogue state <sha256> --catnr
<n> --at <UTC> --max-age-days <d>`, offline, prints `<n> TEME <at> r_m <x> <y> <z> v_m_s <vx> <vy> <vz> elements <UTC>`.
`[workspace.dependencies]`: `ureq = { version = "=3.6.0", default-features = false, features = ["rustls-no-provider",
"gzip"] }`, `rustls = { version = "=0.23.48", default-features = false, features = ["ring", "std", "tls12"] }`,
`rustls-native-certs = "=0.8.5"`. **Tasks** (Rust lines): T1 `apsis-io` `tests/catalogue.rs` (150), `tests/data/
catalogue/25544.json` (the reply below), on T2's stub: state at epoch within 1 mm, 1e-6 m/s of python-sgp4 2.27
`omm.initialize` (below); `Mismatch` after a byte edit, `Missing`, `Empty`, `Json` (truncated, "No GP data found"). T2
`src/catalogue.rs` (90), `lib.rs`, `Cargo.toml`. T3 `apsis-net` `tests/catalogue.rs` (170) on T4's stub: a loopback
`TcpListener` thread serves recorded replies: 200 stores T1's hash; 403 with CelesTrak's text is `Status`; `[]`,
non-JSON store nothing; a closed port is `Transport`. T4 (after ADR 0044's T3) `src/catalogue.rs` (80), `lib.rs`,
crate and root `Cargo.toml`. T5 `apps/apsis-cli` `src/lib.rs`, `Cargo.toml`, `tests/catalogue.rs` (150): both commands.

## Why
BRIEF 8, rule 2. Prototype `<scratch>/apsis-T-0223/`, one request at 2026-12-12T16:08:58Z: 200, 423 bytes, SHA-256
`4df42411af6ff83d3674b139bedf3d71403d38508a31a39b807ab30c3a99c55e`, ISS (ZARYA), EPOCH 2026-12-12T05:26:46.910976.
`teme` at its epoch (05:27:56.094333060 ET): r = (-5126623.801550, 4465184.583323, 0.140022) m, v = (-3112.466478153,
-3590.784384305, 6006.434900582) m/s; python-sgp4 2.27 on the file agrees to every printed digit. `cargo deny`: ok;
`gzip` adds five crates, MIT or Zlib: the deflate front end 1.1.11, `miniz_oxide`, `adler2`, `simd-adler32`, `zlib-rs`.

## Rejected
- Space-Track: an account and a credential store. OMM KVN (ADR 0041): `read_omm` reads one message; a group is many.
- TLE: catalogue numbers past 99999 do not fit. CSV: a parser to write. Retries: the policy firewalls repeated errors.
- `reqwest` on `tokio`: a hyper stack for one GET per update; its blocking mode runs `tokio` anyway (ADR 0007).
