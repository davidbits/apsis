//! ADR 0037 tests.

use apsis_sim::random::Draws;
use nalgebra::{Cholesky, Matrix6, Vector6};
use rand_chacha::ChaCha20Rng;
use rand_core::{Rng, SeedableRng};

/// Parses hex into `u64`s of 16 digits each.
fn words(hex: &str) -> Vec<u64> {
    let hex = hex.replace([' ', '_'], "");
    let word = |i| u64::from_str_radix(&hex[i..i + 16], 16).expect("hex");
    (0..hex.len()).step_by(16).map(word).collect()
}

fn branch_bits(first: u64, step: usize) -> Vec<(u64, Vec<u64>)> {
    let bits = |k| {
        let mut d = Draws::branch(2026, k);
        (k, (0..8).map(|_| d.normal().to_bits()).collect())
    };
    (first..1000).step_by(step).map(bits).collect()
}

#[test]
fn keystream_and_branch_zero_uniforms_match_rfc_8439() {
    // RFC 8439 section 2.3.2: key 00..1f, counter 1, nonce 00 00 00 09 00 00 00 4a 00 00 00 00.
    let key = std::array::from_fn(|i| u8::try_from(i).expect("below 32"));
    let mut rng = ChaCha20Rng::from_seed(key);
    rng.set_stream(0x4a00_0000);
    rng.set_word_pos(16 * 0x0900_0000_0000_0001);
    let block = "10f1e7e4d13b5915500fdd1fa32071c4c7d1f4c733c068030422aa9ac3d46c4e\
                 d2826446079faa0914c2d705d98b02a2b5129cd1de164eb9cbd083e8a2503c4e";
    assert_eq!(
        words(block).into_iter().map(u64::swap_bytes).collect::<Vec<_>>(),
        (0..8).map(|_| rng.next_u64()).collect::<Vec<_>>()
    );
    // RFC 8439 appendix A.1 test vector 1: zero key, zero nonce, counter 0.
    let a1 = "76b8e0ada0f13d90405d6ae55386bd28bdd219b8a08ded1aa836efcc8b770dc7\
              da41597c5157488d7724e03fb8d84a376a43b8f41518a11cc387b669b2ee6586";
    let mut d = Draws::branch(0, 0);
    for w in words(a1).into_iter().map(u64::swap_bytes) {
        assert_eq!(d.uniform(), (w >> 11) as f64 * (f64::EPSILON / 2.0));
    }
}

// A failure here means `GENERATOR` must change together with this fixture (ADR 0037).
#[test]
fn first_normals_are_pinned_and_independent_of_threads_and_other_draws() {
    let b0 = words(
        "3fe9bd5d_8e8481f7 bfd98cd3_ac5a5839 3ff6ccaf_724171c5 c002aa35_cacc6e79 \
         3fdd0550_6bc2e6c0 c00643ad_ddd09da4 3fd001c5_df9be56c bff6d42b_a07a60b2",
    );
    let b999 = words(
        "bfeb014f_172328b2 3fcc9891_b97ed439 bfb9fe89_c62117b9 3fb6ddf5_7155f6ce \
         3fd81d36_52f9d838 3fd8aa84_f1b78786 3fe0bf1c_6a163aa7 3fffa9eb_117b87c7",
    );
    let threaded: Vec<_> = std::thread::scope(|s| {
        let spawned: Vec<_> = (0..8).map(|t| s.spawn(move || branch_bits(t, 8))).collect();
        spawned.into_iter().flat_map(|h| h.join().expect("thread")).collect()
    });
    assert_eq!(threaded.len(), 1000);
    assert!(threaded.contains(&(0, b0.clone())));
    assert!(threaded.contains(&(999, b999.clone())));
    let mut a = Draws::branch(2026, 0);
    (0..12345).for_each(|_| _ = a.uniform());
    assert_eq!(branch_bits(999, 1000), [(999, b999.clone())]);
    let (mut a, mut c) = (Draws::branch(2026, 0), Draws::branch(2026, 999));
    let (ia, ic): (Vec<_>, Vec<_>) =
        (0..8).map(|_| (a.normal().to_bits(), c.normal().to_bits())).unzip();
    assert_eq!((ia, ic), (b0, b999));
}

#[test]
fn normals_pass_kolmogorov_smirnov() {
    let n = 100_000.0;
    let mut d = Draws::branch(2026, 0);
    let mut x: Vec<f64> = (0..100_000).map(|_| d.normal()).collect();
    x.sort_by(f64::total_cmp);
    let dmax = x.iter().enumerate().fold(0.0, |m, (i, v)| {
        let phi = libm::erfc(-v / 2f64.sqrt()) / 2.0;
        f64::max(m, f64::max(phi - i as f64 / n, (i + 1) as f64 / n - phi))
    });
    // Kolmogorov critical value at alpha 0.001.
    assert!(f64::sqrt(n) * dmax < 1.949);
}

#[test]
fn multivariate_matches_mean_and_covariance() {
    let sigma = Vector6::new(100.0, 200.0, 50.0, 0.1, 0.05, 0.2);
    let mean = Vector6::new(1.0, -2.0, 3.0, 0.01, -0.02, 0.03).component_mul(&sigma);
    let corr = Matrix6::from_fn(|i, j| {
        if i == j { 1.0 } else { 0.3 * [1.0, -1.0][(i + j) % 2] / (1 + i.abs_diff(j)) as f64 }
    });
    let cov = corr.component_mul(&(sigma * sigma.transpose()));
    let chol = Cholesky::new(cov).expect("positive definite");
    let n = 100_000.0;
    let mut d = Draws::branch(2026, 1);
    let xs: Vec<_> = (0..100_000).map(|_| d.multivariate(&mean, &chol)).collect();
    let m = xs.iter().sum::<Vector6<f64>>() / n;
    let s = xs.iter().map(|x| (x - m) * (x - m).transpose()).sum::<Matrix6<f64>>() / (n - 1.0);
    let tol = 5.0 / f64::sqrt(n);
    assert!((m - mean).component_div(&sigma).amax() < tol);
    assert!((s - cov).component_div(&(sigma * sigma.transpose())).amax() < tol);
}

// A failure here means `GENERATOR` must change together with this fixture (ADR 0037).
#[test]
fn multivariate_draw_is_pinned() {
    let chol = Cholesky::new(Matrix6::from_fn(|i, j| if i == j { 4.0 } else { 1.0 })).expect("spd");
    let x = Draws::branch(2026, 1).multivariate(&Vector6::repeat(10.0), &chol);
    assert_eq!(
        x.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
        words(
            "402a6d6e_acff3112 4025be63_e4b3a317 4027d6c2_ebf4370c 40244378_e74644bf \
             4021778c_80948a73 4026bb9e_289f3d55",
        )
    );
}
