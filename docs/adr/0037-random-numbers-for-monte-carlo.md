# 0037. Random numbers for Monte Carlo

Status: accepted
Date: 2026-12-12

## Decision
Monte Carlo draws from ChaCha20, `rand_chacha` 0.10.0 `ChaCha20Rng` (MIT OR Apache-2.0) over `rand_core` 0.10.1 (its
`BlockRng` joins two LE `u32` words per `u64`). **Promise:** branch k of a campaign with seed s reads as `u64`s the
RFC 8439 ChaCha20 keystream under key s (LE bytes 0..8, 24 zero bytes after) and 64-bit nonce k (words 14, 15; words
12, 13 count blocks from 0): a pure function of (s, k) whatever the threads, run order or other branches' draws, and
distinct k are disjoint 2^68-word streams by construction. **Distributions**, our code in a new `apsis_sim::random`
(ADR 0001): uniform from the top 53 bits; normal by Box-Muller's cosine half, two `u64`s a draw, through `libm::log`,
`libm::cos` (pure Rust, no host C library), `f64::sqrt` and arithmetic (IEEE 754 correctly rounded; Rust never
contracts to FMA): the same bits on every IEEE-double target. Multivariate: nalgebra's `Cholesky` (the type proves a
factor) on static `Matrix6`; never `DMatrix`, whose products above 5 x 5 go to `matrixmultiply`'s run-time FMA kernels.
A campaign records `GENERATOR`, seed and branch count, and repeats only under an equal `GENERATOR`; any edit that can
move a drawn bit (a version, the key or stream map, the sampling code or order) changes it with the pinned fixture.
```rust
pub const GENERATOR: &str = "ChaCha20 rand_chacha 0.10.0 rand_core 0.10.1, Box-Muller libm 0.2.16";
#[derive(Clone, Debug)] pub struct Draws(ChaCha20Rng); // branch `k` of the campaign seeded `seed`
impl Draws {
    pub fn branch(seed: u64, k: u64) -> Self { let mut key = [0; 32]; key[..8].copy_from_slice(&seed.to_le_bytes());
        let mut rng = ChaCha20Rng::from_seed(key); rng.set_stream(k); Self(rng) }
    pub fn uniform(&mut self) -> f64 { (self.0.next_u64() >> 11) as f64 * f64::EPSILON / 2.0 } // [0, 1), 2^-53 grid
    pub fn normal(&mut self) -> f64 { (-2.0 * libm::log(1.0 - self.uniform())).sqrt()
        * libm::cos(TAU * self.uniform()) }                                              // u1 in (0, 1], then u2
    pub fn multivariate(&mut self, mean: &Vector6<f64>, cov: &Cholesky<f64, U6>) -> Vector6<f64> {
        mean + cov.l() * Vector6::from_fn(|_, _| self.normal()) }                        // z_0 to z_5 in order
}
```
```toml
libm = "=0.2.16"        # MIT; already in the tree through num-traits
rand_chacha = "=0.10.0" # MIT OR Apache-2.0; adds ppv-lite86 0.2.21 (zerocopy 0.8.66 already present)
rand_core = "=0.10.1"   # MIT OR Apache-2.0; already in the tree through proptest
```
**Task**, one commit of about 130 Rust lines, owns `Cargo.toml` (3 lines), `Cargo.lock`, `crates/apsis-sim/Cargo.toml`
(3 crates; `nalgebra` dev to normal), `src/lib.rs` (`pub mod random;`), `src/random.rs` (~30), `tests/random.rs` (~100).
(1) RFC 8439 2.3.2: key 00..1f, `set_stream(0x4a000000)`, `set_word_pos(16 * 0x0900000000000001)`; `branch(0, 0)`'s
first 8 `uniform`s are (`u64` LE of A.1 vector 1 >> 11) * 2^-53. (2) First 8 normals' bits at seed 2026, equal from 8
`std::thread::scope` threads over branches 0..1000 and for 999 after 0 drew 12345. Branch 0: 0x3fe9bd5d8e8481f7
0xbfd98cd3ac5a5839 0x3ff6ccaf724171c5 0xc002aa35cacc6e79 0x3fdd05506bc2e6c0 0xc00643adddd09da4 0x3fd001c5df9be56c
0xbff6d42ba07a60b2; 999: 0xbfeb014f172328b2 0x3fcc9891b97ed439 0xbfb9fe89c62117b9 0x3fb6ddf57155f6ce 0x3fd81d3652f9d838
0x3fd8aa84f1b78786 0x3fe0bf1c6a163aa7 0x3fffa9eb117b87c7. (3) Kolmogorov-Smirnov, 1e5 normals of `branch(2026, 0)`
against Phi = `libm::erfc(-x / sqrt 2) / 2`: sqrt(n) D < 1.949 (alpha 0.001), measured 0.645. (4) 1e5 `multivariate`
of `branch(2026, 1)`, sigma (100, 200, 50 m, 0.1, 0.05, 0.2 m/s), correlation 0.3 (-1)^(i+j) / (1 + |i - j|): |S_ij -
C_ij| / (sigma_i sigma_j), |mean_i - m_i| / sigma_i < 5 / sqrt(n) = 0.0158; measured 0.0064, 0.0045.

## Why
Rule 2 and `BRIEF.md` section 10 need per-branch seeds free of scheduling; `rand` promises no stream across versions,
key and nonce give one by the cipher's definition, its bits set by the RFC. Prototype (`<scratch>/apsis-T-0173/`, not
merged, release): RFC 8439 2.3.2 and A.1 vector 1 byte for byte; the first 8 normals of branches 0 and 999 the same bits
in two runs, on 1 and 8 threads (all 1000 branches), after other draws and in three builds (runtime AVX2 dispatch,
static SSE2, `-C target-cpu=native`). 1e7 normals 246 ms, mostly `log`, `cos`: a 6-vector 0.15 us, a branch-day 0.77 ms.

## Rejected
- `chacha20` 0.10.2 (`rand`'s `StdRng`): 0.10.0, 0.10.1 yanked; 0.10.2 fixed an SSE4.1 intrinsic in its SSE2 RNG path.
- `rand_pcg` 0.10.3 `Pcg64`: streams by increment are correlated for equal states; no external test vector.
- `rand_xoshiro` 0.8.2: branch k needs k `jump`s, or a hash of (s, k) that separates streams only by chance.
- ChaCha8 or ChaCha12 (same crate): no RFC vector, for a saving the timing shows is negligible.
- `rand_distr` 0.6.0 `StandardNormal`: its f64 Ziggurat calls std `f64::exp`, `f64::ln` (`normal.rs` 64, 81), host libm.
