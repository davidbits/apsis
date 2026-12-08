//! Analytical two-body propagation by universal variables: Vallado 4e, algorithm 8 (KEPLER).
//!
//! One code path serves ellipses and hyperbolas through the Stumpff functions. Parabolas and rectilinear
//! orbits are not supported.

use crate::state::CartesianState;
use hifitime::Unit;
use std::f64::consts::TAU;

/// Newton iteration cap; convergence takes a handful of steps from the initial guess.
const MAX_ITERATIONS: usize = 100;

/// Newton stopping tolerance in units of `EPSILON * |chi|`: rounding in the residual leaves final steps
/// of up to about 4 of these, so a tighter bound is never met and the loop runs to the cap.
const STEP_TOLERANCE: f64 = 8.0;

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
    solve(state, mu, dt).0
}

/// [`propagate`] and the number of Newton iterations used.
fn solve(state: &CartesianState, mu: f64, dt: f64) -> (CartesianState, usize) {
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
        let log = dt.signum()
            * (-a).sqrt()
            * (-2.0 * mu * alpha * dt
                / (r0.dot(&v0) + dt.signum() * (-mu * a).sqrt() * (1.0 - rn0 * alpha)))
                .ln();
        // The log guess is -inf or NaN as dt vanishes; the first-order guess is then the smaller one.
        let linear = sqrt_mu * dt / rn0;
        if log.abs() < linear.abs() { log } else { linear }
    };
    let (mut z, mut c2, mut c3, mut r) = (0.0, 0.0, 0.0, 0.0);
    let mut iterations = 0;
    while iterations < MAX_ITERATIONS {
        iterations += 1;
        z = alpha * chi * chi;
        (c2, c3) = stumpff(z);
        r = chi * chi * c2 + rv * chi * (1.0 - z * c3) + rn0 * (1.0 - z * c2);
        let time = rv * chi * chi * c2 + (1.0 - alpha * rn0) * chi.powi(3) * c3 + rn0 * chi;
        let step = (time - sqrt_mu * dt) / r;
        if step.abs() <= STEP_TOLERANCE * f64::EPSILON * chi.abs() {
            break;
        }
        chi -= step;
    }
    let f = 1.0 - chi * chi * c2 / rn0;
    let g = dt - chi.powi(3) * c3 / sqrt_mu;
    let f_dot = sqrt_mu * chi * (z * c3 - 1.0) / (r * rn0);
    let g_dot = 1.0 - chi * chi * c2 / r;
    let after = CartesianState {
        epoch,
        position: f * r0 + g * v0,
        velocity: f_dot * r0 + g_dot * v0,
        ..*state
    };
    (after, iterations)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        elements::{KeplerianElements, to_cartesian},
        frame::FrameId,
    };
    use approx::assert_relative_eq;
    use hifitime::Epoch;

    const MU: f64 = 3.986e14;

    fn orbit(semi_major_axis: f64, eccentricity: f64, true_anomaly: f64) -> CartesianState {
        let k = KeplerianElements {
            semi_major_axis,
            eccentricity,
            inclination: 0.5,
            raan: 0.5,
            arg_periapsis: 0.5,
            true_anomaly,
        };
        to_cartesian(&k, MU, Epoch::from_et_seconds(0.0), FrameId::EARTH_J2000)
    }

    #[test]
    fn stumpff_series_matches_exact_series() {
        // Exact rational sum of c2 = sum (-z)^k/(2k+2)!, c3 = sum (-z)^k/(2k+3)!, rounded to f64.
        for (z, c2, c3) in [
            (0.0, 0.5, 1.0 / 6.0),
            (0.005, 0.499_791_701_385_788_9, 0.166_625_004_959_973),
            (-0.005, 0.500_208_368_058_655_9, 0.166_708_338_293_995_28),
        ] {
            let (got2, got3) = stumpff(z);
            assert_relative_eq!(got2, c2, max_relative = 1e-15);
            assert_relative_eq!(got3, c3, max_relative = 1e-15);
        }
    }

    #[test]
    fn hyperbola_zero_and_vanishing_dt_return_the_start() {
        let s = orbit(-7e6, 1.5, 0.3);
        for dt in [0.0, -0.0, 1e-300] {
            let after = propagate(&s, MU, dt);
            assert_eq!(after.position, s.position);
            assert_eq!(after.velocity, s.velocity);
        }
    }

    #[test]
    fn newton_converges_before_the_cap() {
        let orbits = [
            orbit(7e6, 0.1, 0.3),
            orbit(7e6, 0.9, 4.0),
            orbit(-7e6, 1.5, 0.3),
            orbit(-2e7, 3.0, -1.0),
        ];
        for s in orbits {
            for dt in [1.0, 60.0, 3000.0, -5000.0, 12_000.0, 1e5, -1e5] {
                assert!(solve(&s, MU, dt).1 < 20, "{s:?} {dt}");
            }
        }
    }
}
