//! Rigid-body attitude and mass properties (ADR 0049).

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

/// Slack on eigenvalue tests, as a fraction of the tensor's trace: semidefiniteness and the triangle inequality.
const SLACK: f64 = 1e-12;

/// Orientation and angular velocity of a body against its segment frame's inertial axes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Attitude {
    /// Rotates body axes into frame axes, `v_frame = q * v_body`. Serialised as `nalgebra` coords, scalar last.
    pub orientation: UnitQuaternion<f64>,
    /// Angular velocity of the body against the frame's inertial axes, in body axes, rad/s.
    pub rate: Vector3<f64>,
}

/// Why a [`MassProperties`] tensor is not physical.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum InertiaError {
    /// A tensor has a non-finite entry or is not equal to its transpose bit for bit.
    #[error("tensor is not finite and symmetric")]
    NotSymmetric,
    /// The dry tensor is not positive definite, or the per-kg tensor is not positive semidefinite.
    #[error("tensor is not positive definite")]
    NotPositiveDefinite,
    /// A principal moment exceeds the sum of the other two.
    #[error("principal moments break the triangle inequality")]
    Triangle,
}

/// Dry inertia tensor and its growth per kg of propellant, about the centre of mass in body axes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawMassProperties")]
pub struct MassProperties {
    /// Dry inertia tensor, kg m^2.
    dry: Matrix3<f64>,
    /// Inertia tensor added per kg of propellant, m^2.
    per_kg: Matrix3<f64>,
}

#[derive(Deserialize)]
struct RawMassProperties {
    dry: Matrix3<f64>,
    per_kg: Matrix3<f64>,
}

impl TryFrom<RawMassProperties> for MassProperties {
    type Error = InertiaError;

    fn try_from(raw: RawMassProperties) -> Result<Self, InertiaError> {
        Self::new(raw.dry, raw.per_kg)
    }
}

impl MassProperties {
    /// Checks both tensors, body axes: `dry` in kg m^2 (positive definite), `per_kg` in m^2 (positive semidefinite).
    pub fn new(dry: Matrix3<f64>, per_kg: Matrix3<f64>) -> Result<Self, InertiaError> {
        let tensors = [dry, per_kg];
        let symmetric = |m: &Matrix3<f64>| {
            m.iter().all(|x| x.is_finite())
                && m.iter().zip(m.transpose().iter()).all(|(a, b)| a.to_bits() == b.to_bits())
        };
        if !tensors.iter().all(symmetric) {
            return Err(InertiaError::NotSymmetric);
        }
        let eigenvalues = tensors.map(|m| m.symmetric_eigenvalues());
        let slack = |m: &Matrix3<f64>| SLACK * m.trace();
        if eigenvalues[0].min() <= 0.0 || eigenvalues[1].min() < -slack(&per_kg) {
            return Err(InertiaError::NotPositiveDefinite);
        }
        let triangle =
            |(m, e): (&Matrix3<f64>, &Vector3<f64>)| e.max() <= m.trace() / 2.0 + slack(m);
        if !tensors.iter().zip(&eigenvalues).all(triangle) {
            return Err(InertiaError::Triangle);
        }
        Ok(Self { dry, per_kg })
    }

    /// The inertia with `propellant_mass` kg aboard: `start` is `dry + propellant_mass * per_kg`.
    #[must_use]
    pub fn at(&self, propellant_mass: f64) -> Inertia {
        Inertia { start: self.dry + propellant_mass * self.per_kg, per_kg: self.per_kg }
    }
}

/// Inertia tensor of a segment's start and its change per kg of propellant burned off.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Inertia {
    /// Inertia tensor at segment start, body axes, kg m^2.
    pub start: Matrix3<f64>,
    /// Inertia tensor per kg of propellant, body axes, m^2.
    pub per_kg: Matrix3<f64>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;

    fn diag(a: f64, b: f64, c: f64) -> Matrix3<f64> {
        Matrix3::from_diagonal(&Vector3::new(a, b, c))
    }

    #[test]
    fn quarter_turn_about_z_maps_x_to_y() {
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let q = UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(h, 0.0, 0.0, h));
        assert_abs_diff_eq!(q * Vector3::x(), Vector3::y(), epsilon = 1e-15);
    }

    #[test]
    fn refusals_on_each_tensor() {
        let ok = diag(2.0, 3.0, 4.0);
        let mut asymmetric = ok;
        asymmetric[(0, 1)] = 0.1;
        let mut nan = ok;
        nan[(2, 2)] = f64::NAN;
        let mut inf = ok;
        inf[(2, 2)] = f64::INFINITY;
        let cases = [
            (asymmetric, ok, InertiaError::NotSymmetric),
            (ok, asymmetric, InertiaError::NotSymmetric),
            (nan, ok, InertiaError::NotSymmetric),
            (ok, inf, InertiaError::NotSymmetric),
            (diag(1.0, 1.0, 0.0), ok, InertiaError::NotPositiveDefinite),
            (Matrix3::zeros(), ok, InertiaError::NotPositiveDefinite),
            (diag(1.0, 1.0, -1.0), ok, InertiaError::NotPositiveDefinite),
            (ok, diag(1.0, 1.0, -1e-6), InertiaError::NotPositiveDefinite),
            (diag(1.0, 1.0, 2.001), ok, InertiaError::Triangle),
            (ok, diag(1.0, 1.0, 2.001), InertiaError::Triangle),
        ];
        for (dry, per_kg, error) in cases {
            assert_eq!(MassProperties::new(dry, per_kg).unwrap_err(), error);
        }
    }

    #[test]
    fn symmetry_is_judged_to_the_bit() {
        let mut m = diag(2.0, 3.0, 4.0);
        m[(0, 1)] = 0.5;
        m[(1, 0)] = 0.5 + f64::EPSILON;
        assert_eq!(
            MassProperties::new(m, Matrix3::zeros()).unwrap_err(),
            InertiaError::NotSymmetric
        );
    }

    #[test]
    fn lamina_and_zero_per_kg_are_accepted() {
        assert!(MassProperties::new(diag(1.0, 1.0, 2.0), diag(1.0, 1.0, 2.0)).is_ok());
        assert!(MassProperties::new(diag(2.0, 3.0, 4.0), Matrix3::zeros()).is_ok());
    }

    #[test]
    fn products_of_inertia_are_judged_by_principal_moments() {
        // Principal moments 3.5, 2, 0.5: the diagonal (2, 2, 2) would pass the triangle test, the 3.5 fails it.
        let triangle = Matrix3::new(2.0, 1.5, 0.0, 1.5, 2.0, 0.0, 0.0, 0.0, 2.0);
        assert_eq!(
            MassProperties::new(triangle, diag(1.0, 1.0, 1.0)).unwrap_err(),
            InertiaError::Triangle
        );
        // Principal moments 3, 1, -1: positive diagonal, yet not positive definite.
        let indefinite = Matrix3::new(1.0, 2.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0);
        assert_eq!(
            MassProperties::new(indefinite, diag(1.0, 1.0, 1.0)).unwrap_err(),
            InertiaError::NotPositiveDefinite
        );
        // Principal moments 2, 1, 1: a lamina rotated 45 degrees about z.
        let rotated = Matrix3::new(1.5, 0.5, 0.0, 0.5, 1.5, 0.0, 0.0, 0.0, 1.0);
        assert!(MassProperties::new(rotated, rotated).is_ok());
    }

    #[test]
    fn at_adds_propellant_inertia_to_dry() {
        let inertia =
            MassProperties::new(diag(2.0, 3.0, 4.0), diag(0.5, 0.5, 1.0)).unwrap().at(10.0);
        assert_eq!(inertia.start, diag(7.0, 8.0, 14.0));
        assert_eq!(inertia.per_kg, diag(0.5, 0.5, 1.0));
    }

    // apsis-core has no serde format among its dev-dependencies: deserialisation is tested through `TryFrom`.
    #[test]
    fn raw_mass_properties_are_checked_on_reading() {
        let raw = |dry, per_kg| RawMassProperties { dry, per_kg };
        let good = MassProperties::try_from(raw(diag(2.0, 3.0, 4.0), diag(0.5, 0.5, 1.0))).unwrap();
        assert_eq!(good, MassProperties::new(diag(2.0, 3.0, 4.0), diag(0.5, 0.5, 1.0)).unwrap());
        assert_eq!(
            MassProperties::try_from(raw(diag(1.0, 1.0, 2.001), Matrix3::zeros())).unwrap_err(),
            InertiaError::Triangle
        );
    }
}
