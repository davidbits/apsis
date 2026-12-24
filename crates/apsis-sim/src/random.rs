//! Reproducible random draws for Monte Carlo branches (ADR 0037) and sensor noise (ADR 0053).

use crate::world::SpacecraftId;
use nalgebra::{Cholesky, U6, Vector6};
use rand_chacha::ChaCha20Rng;
use rand_core::{Rng, SeedableRng};
use std::f64::consts::TAU;

/// Names the generator and samplers; a campaign repeats only under an equal value.
pub const GENERATOR: &str = "ChaCha20 rand_chacha 0.10.0 rand_core 0.10.1, Box-Muller libm 0.2.16";

/// Random stream of one branch, a pure function of the campaign seed and branch index.
#[derive(Clone, Debug)]
pub struct Draws(ChaCha20Rng);

impl Draws {
    /// Branch `k` of the campaign seeded `seed`: RFC 8439 keystream, key `seed`, nonce `k`.
    #[must_use]
    pub fn branch(seed: u64, k: u64) -> Self {
        let mut key = [0; 32];
        key[..8].copy_from_slice(&seed.to_le_bytes());
        let mut rng = ChaCha20Rng::from_seed(key);
        rng.set_stream(k);
        Self(rng)
    }

    /// Six standard normals of sample `k` of craft `id`, from word 2^56 (`id` + 1) + 32 `k` of
    /// `branch(seed, stream)`. No two samples share a word while `id` < 4095 and `k` < 2^51; past
    /// those limits, which the caller enforces, it reads words of another sample or of the branch's
    /// own draws.
    #[must_use]
    pub fn sensor(seed: u64, stream: u64, id: SpacecraftId, k: u64) -> [f64; 6] {
        let mut d = Self::branch(seed, stream);
        // The generator takes the position modulo its 2^68-word period.
        d.0.set_word_pos(((u128::from(id.0) + 1) << 56) + 32 * u128::from(k));
        std::array::from_fn(|_| d.normal())
    }

    /// Uniform draw in [0, 1) on the 2^-53 grid.
    pub fn uniform(&mut self) -> f64 {
        (self.0.next_u64() >> 11) as f64 * f64::EPSILON / 2.0
    }

    /// Standard normal draw (Box-Muller cosine half, two uniforms).
    pub fn normal(&mut self) -> f64 {
        // u1 in (0, 1] keeps the logarithm finite; u2 is drawn second.
        (-2.0 * libm::log(1.0 - self.uniform())).sqrt() * libm::cos(TAU * self.uniform())
    }

    /// Draw from N(`mean`, L L^T) with `cov` the Cholesky factor of the covariance.
    pub fn multivariate(&mut self, mean: &Vector6<f64>, cov: &Cholesky<f64, U6>) -> Vector6<f64> {
        mean + cov.l() * Vector6::from_fn(|_, _| self.normal())
    }
}
