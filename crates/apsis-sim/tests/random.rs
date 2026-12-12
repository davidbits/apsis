//! ADR 0037 tests: RFC 8439 keystream, pinned bits, normality, multivariate moments.

use apsis_sim::random::Draws;
use nalgebra::{Cholesky, Matrix6, Vector6};
use rand_chacha::ChaCha20Rng;
use rand_core::{Rng, SeedableRng};

/// Asserts the next `u64`s of `rng` are the little-endian words of the hex `keystream`.
fn assert_keystream(rng: &mut impl Rng, keystream: &str) {
    for w in keystream.as_bytes().chunks(16) {
        let hex = std::str::from_utf8(w).expect("ascii");
        let bytes = u64::from_str_radix(hex, 16).expect("hex").to_be_bytes();
        assert_eq!(rng.next_u64(), u64::from_le_bytes(bytes));
    }
}

fn first_bits(mut d: Draws) -> [u64; 8] {
    std::array::from_fn(|_| d.normal().to_bits())
}

fn hex_words(h: &str) -> [u64; 8] {
    let w: Vec<u64> =
        h.split(' ').map(|x| u64::from_str_radix(&x.replace('_', ""), 16).expect("hex")).collect();
    w.try_into().expect("8 words")
}

#[test]
fn keystream_matches_rfc_8439() {
    // RFC 8439 section 2.3.2: key 00..1f, counter 1, nonce 00 00 00 09 00 00 00 4a 00 00 00 00.
    let key: [u8; 32] = std::array::from_fn(|i| u8::try_from(i).expect("below 32"));
    let mut rng = ChaCha20Rng::from_seed(key);
    rng.set_stream(0x4a00_0000);
    rng.set_word_pos(16 * 0x0900_0000_0000_0001);
    assert_keystream(
        &mut rng,
        "10f1e7e4d13b5915500fdd1fa32071c4c7d1f4c733c068030422aa9ac3d46c4e\
         d2826446079faa0914c2d705d98b02a2b5129cd1de164eb9cbd083e8a2503c4e",
    );
}

#[test]
fn branch_zero_uniforms_are_rfc_8439_a1_vector_1_keystream() {
    // RFC 8439 appendix A.1 test vector 1: zero key, zero nonce, counter 0.
    let a1 = "76b8e0ada0f13d90405d6ae55386bd28bdd219b8a08ded1aa836efcc8b770dc7\
              da41597c5157488d7724e03fb8d84a376a43b8f41518a11cc387b669b2ee6586";
    let mut d = Draws::branch(0, 0);
    for w in a1.as_bytes().chunks(16) {
        let hex = std::str::from_utf8(w).expect("ascii");
        let le = u64::from_str_radix(hex, 16).expect("hex").swap_bytes();
        assert_eq!(d.uniform(), (le >> 11) as f64 * (f64::EPSILON / 2.0));
    }
}

// A failure here means `GENERATOR` must change together with this fixture (ADR 0037).
#[test]
fn first_normals_are_pinned_and_independent_of_threads_and_other_draws() {
    let b0 = hex_words(
        "3fe9bd5d_8e8481f7 bfd98cd3_ac5a5839 3ff6ccaf_724171c5 c002aa35_cacc6e79 \
         3fdd0550_6bc2e6c0 c00643ad_ddd09da4 3fd001c5_df9be56c bff6d42b_a07a60b2",
    );
    let b999 = hex_words(
        "bfeb014f_172328b2 3fcc9891_b97ed439 bfb9fe89_c62117b9 3fb6ddf5_7155f6ce \
         3fd81d36_52f9d838 3fd8aa84_f1b78786 3fe0bf1c_6a163aa7 3fffa9eb_117b87c7",
    );
    assert_eq!(first_bits(Draws::branch(2026, 0)), b0);
    assert_eq!(first_bits(Draws::branch(2026, 999)), b999);
    let threaded: Vec<(u64, [u64; 8])> = std::thread::scope(|s| {
        let handles: Vec<_> = (0..8u64)
            .map(|t| {
                s.spawn(move || {
                    (t..1000)
                        .step_by(8)
                        .map(|k| (k, first_bits(Draws::branch(2026, k))))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    assert_eq!(threaded.len(), 1000);
    for (k, bits) in threaded {
        match k {
            0 => assert_eq!(bits, b0),
            999 => assert_eq!(bits, b999),
            _ => {}
        }
    }
    let mut other = Draws::branch(2026, 0);
    for _ in 0..12345 {
        other.uniform();
    }
    assert_eq!(first_bits(Draws::branch(2026, 999)), b999);
}

#[test]
fn normals_pass_kolmogorov_smirnov() {
    let n = 100_000_usize;
    let mut d = Draws::branch(2026, 0);
    let mut x: Vec<f64> = (0..n).map(|_| d.normal()).collect();
    x.sort_by(f64::total_cmp);
    let dmax = x
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let phi = libm::erfc(-v / 2f64.sqrt()) / 2.0;
            (phi - i as f64 / n as f64).abs().max(((i + 1) as f64 / n as f64 - phi).abs())
        })
        .fold(0.0, f64::max);
    // Kolmogorov critical value at alpha 0.001.
    assert!((n as f64).sqrt() * dmax < 1.949);
}

#[test]
fn multivariate_matches_mean_and_covariance() {
    let sigma = Vector6::new(100.0, 200.0, 50.0, 0.1, 0.05, 0.2);
    let mean = Vector6::new(1.0, -2.0, 3.0, 0.01, -0.02, 0.03).component_mul(&sigma);
    let cov = Matrix6::from_fn(|i, j| {
        let r = if i == j {
            1.0
        } else {
            0.3 * if (i + j) % 2 == 0 { 1.0 } else { -1.0 } / (1 + i.abs_diff(j)) as f64
        };
        r * sigma[i] * sigma[j]
    });
    let chol = Cholesky::new(cov).unwrap();
    let n = 100_000_usize;
    let mut d = Draws::branch(2026, 1);
    let xs: Vec<Vector6<f64>> = (0..n).map(|_| d.multivariate(&mean, &chol)).collect();
    let m = xs.iter().sum::<Vector6<f64>>() / n as f64;
    let s =
        xs.iter().map(|x| (x - m) * (x - m).transpose()).sum::<Matrix6<f64>>() / (n as f64 - 1.0);
    let tol = 5.0 / (n as f64).sqrt();
    for i in 0..6 {
        assert!((m[i] - mean[i]).abs() / sigma[i] < tol);
        for j in 0..6 {
            assert!((s[(i, j)] - cov[(i, j)]).abs() / (sigma[i] * sigma[j]) < tol);
        }
    }
}

#[test]
fn multivariate_with_unit_covariance_adds_normals_in_order_to_the_mean() {
    let chol = Cholesky::new(Matrix6::identity()).expect("identity is positive definite");
    let mean = Vector6::repeat(10.0);
    let mut normals = Draws::branch(7, 3);
    let z = Vector6::from_fn(|_, _| normals.normal());
    assert_eq!(Draws::branch(7, 3).multivariate(&mean, &chol), mean + z);
}
