//! Analytical two-body propagation by universal variables: Vallado 4e, algorithm 8 (KEPLER).
//!
//! One code path serves ellipses and hyperbolas through the Stumpff functions. Parabolas and rectilinear
//! orbits are not supported.

use crate::state::CartesianState;
use hifitime::Unit;
use std::f64::consts::TAU;

/// Newton iteration cap; convergence takes a handful of steps from the initial guess.
const MAX_ITERATIONS: usize = 100;

/// Stumpff functions `(c2, c3)`; below `|z|` of 1e-2 a series avoids the cancellation in the closed forms.
fn stumpff(z: f64) -> (f64, f64) {
    if z.abs() < 1e-2 {
        return (
            0.5 - z / 24.0 + z * z / 720.0 - z.powi(3) / 40320.0,
            1.0 / 6.0 - z / 120.0 + z * z / 5040.0 - z.powi(3) / 362_880.0,
        );
    }
    let s = z.abs().sqrt();
    if z > 0.0 {
        ((1.0 - s.cos()) / z, (s - s.sin()) / (s * z))
    } else {
        ((s.cosh() - 1.0) / -z, (s.sinh() - s) / (s * -z))
    }
}

/// State after `dt` seconds (negative propagates backwards) on the two-body orbit about a point mass of
/// gravitational parameter `mu`, m^3/s^2, at the frame origin. Keeps the frame; the epoch advances by `dt`.
#[must_use]
pub fn propagate(state: &CartesianState, mu: f64, dt: f64) -> CartesianState {
    let (r0, v0) = (state.position, state.velocity);
    let (rn0, sqrt_mu) = (r0.norm(), mu.sqrt());
    let rv = r0.dot(&v0) / sqrt_mu;
    let alpha = 2.0 / rn0 - v0.norm_squared() / mu;
    let epoch = state.epoch + dt * Unit::Second;
    // On an ellipse whole periods change nothing; dropping them keeps chi small and the sums accurate.
    let dt = if alpha > 0.0 { dt % (TAU / (sqrt_mu * alpha.powf(1.5))) } else { dt };
    let mut chi = if alpha > 0.0 {
        sqrt_mu * dt * alpha
    } else {
        let a = alpha.recip();
        dt.signum()
            * (-a).sqrt()
            * (-2.0 * mu * alpha * dt
                / (r0.dot(&v0) + dt.signum() * (-mu * a).sqrt() * (1.0 - rn0 * alpha)))
                .ln()
    };
    let (mut z, mut c2, mut c3, mut r) = (0.0, 0.0, 0.0, 0.0);
    for _ in 0..MAX_ITERATIONS {
        z = alpha * chi * chi;
        (c2, c3) = stumpff(z);
        r = chi * chi * c2 + rv * chi * (1.0 - z * c3) + rn0 * (1.0 - z * c2);
        let time = rv * chi * chi * c2 + (1.0 - alpha * rn0) * chi.powi(3) * c3 + rn0 * chi;
        let step = (time - sqrt_mu * dt) / r;
        if step.abs() <= f64::EPSILON * chi.abs() {
            break;
        }
        chi -= step;
    }
    let f = 1.0 - chi * chi * c2 / rn0;
    let g = dt - chi.powi(3) * c3 / sqrt_mu;
    let f_dot = sqrt_mu * chi * (z * c3 - 1.0) / (r * rn0);
    let g_dot = 1.0 - chi * chi * c2 / r;
    CartesianState { epoch, position: f * r0 + g * v0, velocity: f_dot * r0 + g_dot * v0, ..*state }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn stumpff_series_matches_closed_forms_near_zero() {
        // Closed forms of Vallado 4e eq. 2-37 evaluated at z = +-0.005 (error ~1e-14 from cancellation).
        for (z, c2, c3) in [
            (0.0, 0.5, 1.0 / 6.0),
            (0.005, 0.499_791_701_385_8, 0.166_625_004_959_98),
            (-0.005, 0.500_208_368_058_66, 0.166_708_338_293_98),
        ] {
            let (got2, got3) = stumpff(z);
            assert_relative_eq!(got2, c2, max_relative = 1e-11);
            assert_relative_eq!(got3, c3, max_relative = 1e-11);
        }
    }
}
