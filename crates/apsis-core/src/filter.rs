//! The extended Kalman filter update of one orbit by one measurement (ADR 0045).
//!
//! A position fix has h = r, H = [I 0], R = sigma^2 I3. A two-way range received at the epoch has light
//! time, three fixed-point steps each from 0 for each leg (contraction |rho'| / c < 3e-5), g the mean of
//! the two unit lines of sight and d tau / dx neglected:
//!
//! ```text
//! downleg  c tau_d = |r - v tau_d - s|,  bounce r_b = r - v tau_d
//! upleg    c tau_u = |r_b - s + w (tau_d + tau_u)|
//! h = c (tau_d + tau_u) / 2,  H = [g^T, -tau_d g^T]
//! ```
//!
//! The update: S = H P H^T + R, nu = z - h, NIS = nu^T S^-1 nu by the Cholesky factor of S, refused above
//! the 99.73% chi-square gate; else K = P H^T S^-1, x+ = x + K nu and the Joseph form P+ = (I - K H) P
//! (I - K H)^T + K R K^T, averaged with its transpose so that it is symmetric in its bits. Checked against
//! an information-form update in mpmath.

use crate::estimate::{Covariance, CovarianceError};
use crate::event::C;
use crate::frame::FrameId;
use crate::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Cholesky, Matrix2, Matrix3, Matrix6, RowVector6, SMatrix, SVector, Vector1};
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};

/// A measurement in its observation's frame; sigma is its standard deviation, m, > 0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Measurement {
    /// A position fix, m, with sigma per axis.
    Position {
        /// The measured position, m.
        r: Vector3<f64>,
        /// Standard deviation per axis, m.
        sigma: f64,
    },
    /// A two-way range received at the epoch.
    Range {
        /// The station's [s; w] at reception, m and m/s.
        station: Vector6<f64>,
        /// The measured two-way range, half the round-trip light path, m.
        range: f64,
        /// Standard deviation, m.
        sigma: f64,
    },
}

/// A measurement and where and when it was taken.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Observation {
    /// Reception.
    pub epoch: Epoch,
    /// The frame of the measurement's vectors.
    pub frame: FrameId,
    /// What was measured.
    pub measurement: Measurement,
}

/// A posterior of [`update`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Update {
    /// x+, at the prior's epoch and in its frame.
    pub state: CartesianState,
    /// P+.
    pub covariance: Covariance,
    /// The normalised innovation squared, nu^T S^-1 nu.
    pub nis: f64,
}

/// Why [`update`] refused a measurement.
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum UpdateError {
    /// The normalised innovation squared is above the gate.
    #[error("outlier: normalised innovation squared {nis}")]
    Outlier {
        /// nu^T S^-1 nu.
        nis: f64,
    },
    /// S or P+ is not a covariance.
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
}

/// (h m, H): the two-way range with light time of orbit `y` [r; v] from `station` [s; w], m and m/s, both
/// at reception in the same inertial frame, and its partials by y.
#[must_use]
pub fn range(y: &Vector6<f64>, station: &Vector6<f64>) -> (f64, RowVector6<f64>) {
    let (r, v) = (y.fixed_rows::<3>(0), y.fixed_rows::<3>(3));
    let (s, w) = (station.fixed_rows::<3>(0), station.fixed_rows::<3>(3));
    let down = (0..3).fold(0.0, |t, _| (r - v * t - s).norm() / C);
    // r_b - s.
    let leg = r - v * down - s;
    let up = (0..3).fold(0.0, |t, _| (leg + w * (down + t)).norm() / C);
    let g = leg.normalize() / 2.0 + (leg + w * (down + up)).normalize() / 2.0;
    (C * (down + up) / 2.0, RowVector6::from_iterator(g.iter().chain(&(-down * g)).copied()))
}

/// Q(h), SI: white acceleration of density `q` m^2/s^3 over `h` s of free motion (Bar-Shalom, Li,
/// Kirubarajan 2001, 6.2.2).
#[must_use]
pub fn process_noise(q: f64, h: f64) -> Matrix6<f64> {
    Matrix2::new(q * h * h * h / 3.0, q * h * h / 2.0, q * h * h / 2.0, q * h)
        .kronecker(&Matrix3::identity())
}

/// The EKF update of `prior` with covariance `p` by `m`, in the prior's frame and at its epoch. A sigma
/// that is not positive and a `p` that is not symmetric are the caller's to rule out: unchecked.
pub fn update(
    prior: &CartesianState,
    p: &Matrix6<f64>,
    m: &Measurement,
) -> Result<Update, UpdateError> {
    match *m {
        // 14.156: chi-square, 3 dof, at 0.9973.
        Measurement::Position { r, sigma } => {
            gain(prior, p, r - prior.position, SMatrix::identity(), sigma * sigma, 14.156)
        }
        // 9.0: chi-square, 1 dof, at 0.9973.
        Measurement::Range { station, range: z, sigma } => {
            let (h, hh) = range(&prior.to_vector(), &station);
            gain(prior, p, Vector1::new(z - h), hh, sigma * sigma, 9.0)
        }
    }
}

/// The update by innovation `nu` with partials `h`, noise `r` I m^2 and `gate` on the NIS.
fn gain<const M: usize>(
    prior: &CartesianState,
    p: &Matrix6<f64>,
    nu: SVector<f64, M>,
    h: SMatrix<f64, M, 6>,
    r: f64,
    gate: f64,
) -> Result<Update, UpdateError> {
    let noise = SMatrix::<f64, M, M>::identity() * r;
    let ph = p * h.transpose();
    let s = h * ph + noise;
    // nalgebra's Cholesky takes an infinite S.
    let chol = Cholesky::new(s)
        .filter(|_| s.iter().all(|v| v.is_finite()))
        .ok_or(CovarianceError::NotPositiveDefinite)?;
    let a = chol.l_dirty().solve_lower_triangular_unchecked(&nu);
    let nis = a.dot(&a);
    // A measurement that is not finite gives a NaN NIS, refused with it.
    if nis.is_nan() || nis > gate {
        return Err(UpdateError::Outlier { nis });
    }
    let k = chol.solve(&ph.transpose()).transpose();
    let x = prior.to_vector() + k * nu;
    let i = Matrix6::identity() - k * h;
    let pp = i * p * i.transpose() + k * noise * k.transpose();
    Ok(Update {
        state: CartesianState {
            position: x.fixed_rows::<3>(0).into_owned(),
            velocity: x.fixed_rows::<3>(3).into_owned(),
            ..*prior
        },
        covariance: Covariance::new(&((pp + pp.transpose()) * 0.5))?,
        nis,
    })
}
