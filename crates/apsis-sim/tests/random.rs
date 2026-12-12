//! ADR 0037 tests: RFC 8439 keystream, pinned bits, normality, multivariate moments.

use apsis_sim::random::Draws;
use nalgebra::{Cholesky, Matrix6, Vector6};
use rand_chacha::ChaCha20Rng;
use rand_core::{Rng, SeedableRng};

const TWO_NEG_53: f64 = f64::EPSILON / 2.0;

fn assert_keystream(rng: &mut impl Rng, bytes: &[u8]) {
    for c in bytes.chunks(8) {
        assert_eq!(rng.next_u64(), u64::from_le_bytes(c.try_into().expect("8 bytes")));
    }
}

fn first_bits(mut d: Draws) -> [u64; 8] {
    std::array::from_fn(|_| d.normal().to_bits())
}

#[test]
fn keystream_matches_rfc_8439() {
    // RFC 8439 section 2.3.2: key 00..1f, counter 1, nonce 00 00 00 09 00 00 00 4a 00 00 00 00.
    let key: [u8; 32] = std::array::from_fn(|i| u8::try_from(i).expect("below 32"));
    let mut rng = ChaCha20Rng::from_seed(key);
    rng.set_stream(0x4a00_0000);
    rng.set_word_pos(16 * 0x0900_0000_0000_0001);
    let block = [
        0x10, 0xf1, 0xe7, 0xe4, 0xd1, 0x3b, 0x59, 0x15, 0x50, 0x0f, 0xdd, 0x1f, 0xa3, 0x20, 0x71,
        0xc4, 0xc7, 0xd1, 0xf4, 0xc7, 0x33, 0xc0, 0x68, 0x03, 0x04, 0x22, 0xaa, 0x9a, 0xc3, 0xd4,
        0x6c, 0x4e, 0xd2, 0x82, 0x64, 0x46, 0x07, 0x9f, 0xaa, 0x09, 0x14, 0xc2, 0xd7, 0x05, 0xd9,
        0x8b, 0x02, 0xa2, 0xb5, 0x12, 0x9c, 0xd1, 0xde, 0x16, 0x4e, 0xb9, 0xcb, 0xd0, 0x83, 0xe8,
        0xa2, 0x50, 0x3c, 0x4e,
    ];
    assert_keystream(&mut rng, &block);

    // RFC 8439 appendix A.1 test vector 1: zero key, zero nonce, counter 0.
    let a1 = [
        0x76, 0xb8, 0xe0, 0xad, 0xa0, 0xf1, 0x3d, 0x90, 0x40, 0x5d, 0x6a, 0xe5, 0x53, 0x86, 0xbd,
        0x28, 0xbd, 0xd2, 0x19, 0xb8, 0xa0, 0x8d, 0xed, 0x1a, 0xa8, 0x36, 0xef, 0xcc, 0x8b, 0x77,
        0x0d, 0xc7, 0xda, 0x41, 0x59, 0x7c, 0x51, 0x57, 0x48, 0x8d, 0x77, 0x24, 0xe0, 0x3f, 0xb8,
        0xd8, 0x4a, 0x37, 0x6a, 0x43, 0xb8, 0xf4, 0x15, 0x18, 0xa1, 0x1c, 0xc3, 0x87, 0xb6, 0x69,
        0xb2, 0xee, 0x65, 0x86,
    ];
    let mut d = Draws::branch(0, 0);
    for c in a1.chunks(8) {
        let expected =
            (u64::from_le_bytes(c.try_into().expect("8 bytes")) >> 11) as f64 * TWO_NEG_53;
        assert_eq!(d.uniform().to_bits(), expected.to_bits());
    }
}

// A failure here means `GENERATOR` must change together with this fixture (ADR 0037).
#[test]
fn first_normals_are_pinned_and_independent_of_threads_and_other_draws() {
    let b0 = [
        0x3fe9_bd5d_8e84_81f7,
        0xbfd9_8cd3_ac5a_5839,
        0x3ff6_ccaf_7241_71c5,
        0xc002_aa35_cacc_6e79,
        0x3fdd_0550_6bc2_e6c0,
        0xc006_43ad_ddd0_9da4,
        0x3fd0_01c5_df9b_e56c,
        0xbff6_d42b_a07a_60b2,
    ];
    let b999 = [
        0xbfeb_014f_1723_28b2,
        0x3fcc_9891_b97e_d439,
        0xbfb9_fe89_c621_17b9,
        0x3fb6_ddf5_7155_f6ce,
        0x3fd8_1d36_52f9_d838,
        0x3fd8_aa84_f1b7_8786,
        0x3fe0_bf1c_6a16_3aa7,
        0x3fff_a9eb_117b_87c7,
    ];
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
