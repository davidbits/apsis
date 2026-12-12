//! ADR 0036: no external reference for linear algebra, so expected values are worked by hand, exact in f64.

use approx::assert_relative_eq;
use apsis_core::estimate::{Covariance, CovarianceError, EstimatedState, Provenance};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, ImpulsiveManeuver, ManeuverError};
use apsis_core::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Matrix6, SMatrix, Vector3, Vector6};

/// Edits to the identity.
type Edits<'a> = &'a [(usize, usize, f64)];

fn epoch(s: f64) -> Epoch {
    Epoch::from_et_seconds(s)
}

fn state(t: f64, r: [f64; 3], v: [f64; 3]) -> CartesianState {
    CartesianState {
        epoch: epoch(t),
        frame: FrameId::EARTH_J2000,
        position: r.into(),
        velocity: v.into(),
    }
}

fn tridiagonal() -> Matrix6<f64> {
    Matrix6::from_fn(|i, j| [4.0, 1.0, 0.0][i.abs_diff(j).min(2)])
}

fn integer_phi() -> Matrix6<f64> {
    Matrix6::from_row_slice(&[
        1., 2., 0., 1., 0., 0., 0., 1., 1., 0., 1., 0., 1., 0., 1., 0., 0., 1., 0., 1., 0., 1., 1.,
        0., 1., 0., 0., 0., 1., 1., 0., 0., 1., 1., 0., 1.,
    ])
}

fn assert_bitwise_symmetric(p: &Matrix6<f64>) {
    assert!(p.iter().zip(p.transpose().iter()).all(|(a, b)| a.to_bits() == b.to_bits()));
}

#[test]
fn new_refuses_what_is_not_a_covariance() {
    let ulp = f64::from_bits(1.0_f64.to_bits() + 1);
    let cases: [(&str, Edits<'_>, CovarianceError); 5] = [
        ("one ulp", &[(0, 1, ulp)], CovarianceError::NotSymmetric),
        ("nan", &[(2, 2, f64::NAN)], CovarianceError::NotSymmetric),
        ("infinity", &[(3, 3, f64::INFINITY)], CovarianceError::NotSymmetric),
        ("zero", &[(5, 5, 0.0)], CovarianceError::NotPositiveDefinite),
        ("negative", &[(0, 1, 2.0), (1, 0, 2.0)], CovarianceError::NotPositiveDefinite),
    ];
    for (name, edits, error) in cases {
        let mut p = Matrix6::identity();
        for &(i, j, x) in edits {
            p[(i, j)] = x;
        }
        assert_eq!(Covariance::new(&p), Err(error), "{name}");
    }
}

#[test]
fn propagate_equals_phi_p_phi_transpose_worked_by_hand() {
    // Phi P Phi^T worked by hand, e.g. (0, 0) = 4 (1 + 4 + 1) + 2 (1 * 2 + 2 * 1) = 28.
    let expected = Matrix6::from_row_slice(&[
        28., 13., 9., 14., 7., 7., 13., 14., 7., 11., 6., 8., 9., 7., 12., 4., 9., 9., 14., 11.,
        4., 14., 7., 8., 7., 6., 9., 7., 14., 6., 7., 8., 9., 8., 6., 14.,
    ]);
    let p = Covariance::new(&tridiagonal()).unwrap();
    let propagated = p.propagate(&integer_phi()).matrix();
    assert_eq!(propagated, expected);
    assert_bitwise_symmetric(&propagated);
    assert_eq!(p.propagate(&Matrix6::identity()), p);
}

#[test]
fn propagate_with_irrational_phi_is_symmetric_and_matches_nalgebra() {
    // Positive entries, so no cancellation: the summation order of six-term products differs by a few ulp, under 1e-14.
    let phi = Matrix6::from_fn(|i, j| 1.0 + (2.0_f64).sqrt() * (i + 2 * j + 1) as f64 / 7.0);
    let p = tridiagonal() * std::f64::consts::PI;
    let covariance = Covariance::new(&p).unwrap();
    assert_eq!(covariance.matrix(), p, "new then matrix");
    let propagated = covariance.propagate(&phi).matrix();
    assert_bitwise_symmetric(&propagated);
    assert_relative_eq!(propagated, phi * p * phi.transpose(), max_relative = 1e-14);
}

#[test]
fn free_drift_grows_position_variance_by_t_squared_velocity_variance() {
    // Phi = [[I, t I], [0, I]] on diag(2^2, 2^2, 2^2, 0.5^2, ...): 4 + 100^2 / 4, and 100 / 4.
    let mut phi = Matrix6::identity();
    phi.fixed_view_mut::<3, 3>(0, 3).fill_diagonal(100.0);
    let p = Matrix6::from_diagonal(&Vector6::new(4., 4., 4., 0.25, 0.25, 0.25));
    let expected = Matrix6::from_row_slice(&[
        2504., 0., 0., 25., 0., 0., 0., 2504., 0., 0., 25., 0., 0., 0., 2504., 0., 0., 25., 25.,
        0., 0., 0.25, 0., 0., 0., 25., 0., 0., 0.25, 0., 0., 0., 25., 0., 0., 0.25,
    ]);
    assert_eq!(Covariance::new(&p).unwrap().propagate(&phi).matrix(), expected);
}

#[test]
fn predict_replaces_state_propagates_covariance_and_keeps_the_given_epoch() {
    let covariance = Covariance::new(&tridiagonal()).unwrap();
    let given = EstimatedState {
        state: state(10.0, [7e6, 0., 0.], [0., 7.5e3, 0.]),
        covariance,
        provenance: Provenance::Given,
    };
    let to = state(70.0, [7e6, 4.5e5, 0.], [-300., 7.5e3, 0.]);
    let first = given.predict(to, &integer_phi());
    assert_eq!(first.state, to);
    assert_eq!(first.covariance, covariance.propagate(&integer_phi()));
    assert_eq!(first.provenance, Provenance::Predicted { from: epoch(10.0) });
    let later = state(130.0, [7e6, 9e5, 0.], [-600., 7.5e3, 0.]);
    let second = first.predict(later, &Matrix6::identity());
    assert_eq!(second.state, later);
    assert_eq!(second.covariance, first.covariance);
    assert_eq!(second.provenance, Provenance::Predicted { from: epoch(10.0) });
}

/// Central differences of `apply` at steps `h` and `h / 2`, combined (4 D(h / 2) - D(h)) / 3 to cancel h^2.
fn numerical_jacobian(m: &ImpulsiveManeuver, s: &CartesianState) -> Matrix6<f64> {
    let central = |k: usize, h: f64| {
        let shifted = |sign: f64| {
            let mut moved = *s;
            match k {
                0..3 => moved.position[k] += sign * h,
                _ => moved.velocity[k - 3] += sign * h,
            }
            m.apply(&moved).expect("applies").to_vector()
        };
        (shifted(1.0) - shifted(-1.0)) / (2.0 * h)
    };
    // 10 m and 0.01 m/s: roundoff of ~1e-12 over the step stays far below the 1e-7 tolerance.
    Matrix6::from_fn(|i, k| {
        let h = if k < 3 { 10.0 } else { 0.01 };
        (4.0 * central(k, h / 2.0)[i] - central(k, h)[i]) / 3.0
    })
}

fn rtn_burn() -> ImpulsiveManeuver {
    ImpulsiveManeuver {
        epoch: epoch(0.0),
        delta_v: Vector3::new(10.0, 20.0, 30.0),
        axes: Axes::Rtn,
    }
}

#[test]
fn jacobian_matches_richardson_central_differences_of_apply() {
    let leo = state(0.0, [6.0e6, 3.0e6, 2.0e6], [-2.5e3, 6.0e3, 3.0e3]);
    let geo = state(0.0, [4.2e7, 5.0e6, -1.0e6], [-400., 3.0e3, 200.]);
    for (name, s) in [("leo", leo), ("geo", geo)] {
        let jacobian = rtn_burn().jacobian(&s).unwrap();
        let numerical = numerical_jacobian(&rtn_burn(), &s);
        for col in [0, 3] {
            let block = |m: &Matrix6<f64>| m.fixed_view::<3, 3>(3, col).into_owned();
            assert!(
                (block(&jacobian) - block(&numerical)).amax() < 1e-7 * block(&numerical).amax(),
                "{name} {col}"
            );
        }
        let inertial = ImpulsiveManeuver { axes: Axes::Inertial, ..rtn_burn() };
        assert_eq!(inertial.jacobian(&s).unwrap(), Matrix6::identity(), "{name} inertial");
        let position_rows = SMatrix::<f64, 3, 6>::from_fn(|i, j| f64::from(u8::from(i == j)));
        assert_eq!(jacobian.fixed_rows::<3>(0), position_rows, "{name} position block");
    }
}

#[test]
fn jacobian_returns_the_error_apply_returns() {
    let zero = state(0.0, [0.; 3], [0., 7e3, 0.]);
    let parallel = state(0.0, [7e6, 0., 0.], [-3e3, 0., 0.]);
    for (name, s) in [("zero position", zero), ("r parallel v", parallel)] {
        assert_eq!(rtn_burn().jacobian(&s), Err(ManeuverError::DegenerateOrbit), "{name}");
    }
}
