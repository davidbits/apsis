//! Lambert targeting by Izzo's method: Izzo, "Revisiting Lambert's problem", CMDA 121, 2015 (ADR 0014).
//!
//! Householder iteration solves the non-dimensional time of flight `T(x) = t` for `x`, `x^2 = 1 - s / 2a`
//! with `s` the semi-perimeter of r1, r2 and the origin. Departures from the paper, all in ADR 0014: `lambda`
//! and `sigma` come from the transfer angle, not the chord, keeping every digit near 0 and 180 degrees; the
//! guess at zero revolutions is raised to a bound on the root; steps out of the domain halve towards its edge.

use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{LN_2, PI};
use std::num::NonZeroU32;

/// Sense of the transfer's angular momentum about the frame's +z axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Motion {
    /// Angular momentum with a non-negative z component.
    Prograde,
    /// Angular momentum with a negative z component.
    Retrograde,
}

/// Complete revolutions before arrival, and the branch when there are any.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Revolutions {
    /// Less than one revolution; the only choice for parabolic and hyperbolic transfers.
    Zero,
    /// That many revolutions on the higher-energy branch (larger departure speed).
    LongPeriod(NonZeroU32),
    /// That many revolutions on the lower-energy branch.
    ShortPeriod(NonZeroU32),
}

/// Velocities of the transfer orbit, m/s in the frame of the positions.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Transfer {
    /// Velocity at `r1`.
    pub v1: Vector3<f64>,
    /// Velocity at `r2`.
    pub v2: Vector3<f64>,
}

/// Why no transfer was found.
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum LambertError {
    /// The time of flight, s, is not positive, or is NaN.
    #[error("time of flight {0} s is not positive")]
    NonPositiveTime(f64),
    /// The positions are parallel, antiparallel, zero or NaN, so the plane is undefined.
    #[error("positions are collinear")]
    Collinear,
    /// The time of flight is below the least for the requested revolutions.
    #[error("time of flight below the minimum {minimum} s for the requested revolutions")]
    BelowMinimumTime {
        /// Least time of flight for that revolution count, s.
        minimum: f64,
    },
    /// The iteration did not converge.
    #[error("no convergence")]
    NoConvergence,
}

/// Velocities at `r1` and `r2`, m, of the orbit about a point mass `mu`, m^3/s^2, at the origin that joins
/// them in `tof` seconds.
pub fn solve(
    r1: Vector3<f64>,
    r2: Vector3<f64>,
    tof: f64,
    mu: f64,
    motion: Motion,
    revolutions: Revolutions,
) -> Result<Transfer, LambertError> {
    if tof.is_nan() || tof <= 0.0 {
        return Err(LambertError::NonPositiveTime(tof));
    }
    let (r1n, r2n, h) = (r1.norm(), r2.norm(), r1.cross(&r2));
    // ADR 0014: below 1e-15 |r1| |r2| the normal is rounding noise. A NaN position makes h NaN.
    if h.norm().is_nan() || h.norm() <= 1e-15 * r1n * r2n {
        return Err(LambertError::Collinear);
    }
    let half = h.norm().atan2(r1.dot(&r2)) / 2.0;
    // The long way, theta -> 2 pi - theta, flips cos(theta / 2), so lambda, and the transfer's normal.
    let sign = if (h.z < 0.0) == (motion == Motion::Prograde) { -1.0 } else { 1.0 };
    let c = (r2 - r1).norm();
    let s = (r1n + r2n + c) / 2.0;
    let lambda = sign * (r1n * r2n).sqrt() * half.cos() / s;
    let sigma = 2.0 * (r1n * r2n).sqrt() * half.sin() / c;
    let ih = sign * h.normalize();
    // Non-dimensional time T = sqrt(2 mu / s^3) tof; ADR 0014 caps the iterations at 15.
    let scale = (2.0 * mu / s.powi(3)).sqrt();
    let x = find_x(lambda, scale * tof, revolutions, 15).map_err(|e| match e {
        Some(t_min) => LambertError::BelowMinimumTime { minimum: t_min / scale },
        None => LambertError::NoConvergence,
    })?;
    // Izzo 2015, Algorithm 1, velocity reconstruction.
    let y = (1.0 - lambda * lambda * (1.0 - x * x)).sqrt();
    let gamma = (mu * s / 2.0).sqrt();
    let rho = (r1n - r2n) / c;
    let (ly_x, lyx) = (lambda * y - x, lambda * y + x);
    let vt = gamma * sigma * (y + lambda * x);
    let (ir1, ir2) = (r1 / r1n, r2 / r2n);
    Ok(Transfer {
        v1: gamma * (ly_x - rho * lyx) / r1n * ir1 + vt / r1n * ih.cross(&ir1).normalize(),
        v2: -gamma * (ly_x + rho * lyx) / r2n * ir2 + vt / r2n * ih.cross(&ir2).normalize(),
    })
}

/// Root of `T(x) = t` in `cap` iterations, Izzo section 3. Errs with `Some(least T)` below it, else `None`.
fn find_x(lambda: f64, t: f64, revolutions: Revolutions, cap: u32) -> Result<f64, Option<f64>> {
    let m = match revolutions {
        Revolutions::Zero => 0,
        Revolutions::LongPeriod(m) | Revolutions::ShortPeriod(m) => m.get(),
    };
    let t00 = lambda.acos() + lambda * (1.0 - lambda * lambda).sqrt();
    let t1 = 2.0 / 3.0 * (1.0 - lambda.powi(3));
    let t_min = if m == 0 { 0.0 } else { minimum_time(lambda, m) };
    if t < t_min {
        return Err(Some(t_min));
    }
    // Initial guesses, Izzo 2015 eqs. 30 and 31; eq. 31's (k^(2/3) - 1) / (k^(2/3) + 1) is tanh(ln(k) / 3).
    let multi = |k: f64| (k.ln() / 3.0).tanh();
    let mut x = match revolutions {
        Revolutions::Zero if t >= t00 => {
            let izzo = (t00 / t).powf(2.0 / 3.0) - 1.0;
            // T(x) <= pi (1 - x^2)^-1.5 for lambda >= 0 puts the root left of x_a.
            let x_a = -(1.0 - (PI / t).powf(2.0 / 3.0)).max(0.0).sqrt();
            if lambda >= 0.0 { izzo.max(x_a) } else { izzo }
        }
        Revolutions::Zero if t < t1 => 2.5 * t1 * (t1 - t) / (t * (1.0 - lambda.powi(5))) + 1.0,
        Revolutions::Zero => (t / t00).powf(LN_2 / (t1 / t00).ln()) - 1.0,
        Revolutions::LongPeriod(_) => multi(8.0 * t / (f64::from(m) * PI)),
        Revolutions::ShortPeriod(_) => multi((f64::from(m) + 1.0) * PI / (8.0 * t)),
    };
    // Izzo 2015 section 5: 1e-5 suffices at zero revolutions, 1e-8 above.
    let tol = if m == 0 { 1e-5 } else { 1e-8 };
    for _ in 0..cap {
        let [tx, d1, d2, d3] = time_and_derivatives(x, lambda, m);
        let delta = tx - t;
        let step = delta * (d1 * d1 - delta * d2 / 2.0)
            / (d1 * (d1 * d1 - delta * d2) + d3 * delta * delta / 6.0);
        // At x = 1 the derivatives are 0/0. T falls as x grows; the move off is no Householder step, so it
        // does not count towards the stopping rule.
        if !step.is_finite() {
            x += 1e-9 * delta.signum();
            continue;
        }
        let next = match x - step {
            n if n <= -1.0 => x.midpoint(-1.0),
            n if m > 0 && n >= 1.0 => x.midpoint(1.0),
            n => n,
        };
        // Relative to 1 + x: near x = -1 (a >> s) a small absolute step can still be far from the root.
        if (next - x).abs() < tol * (1.0 + x).min(1.0) {
            return Ok(next);
        }
        x = next;
    }
    Err(None)
}

/// Least `T` at `m >= 1` revolutions: Halley iteration on `dT/dx = 0` from `x = 0`, Izzo 2015 section 3.
fn minimum_time(lambda: f64, m: u32) -> f64 {
    let mut x = 0.0_f64;
    for _ in 0..12 {
        let [_, d1, d2, d3] = time_and_derivatives(x, lambda, m);
        let step = d1 * d2 / (d2 * d2 - d1 * d3 / 2.0);
        x -= step;
        if step.abs() < 1e-13 {
            break;
        }
    }
    tof(x, lambda, m)
}

/// Non-dimensional time of flight at `x` after `m` revolutions: Battin's series within 0.01 of the parabola
/// at `m = 0` (Izzo 2015 eq. 20), Lancaster's form otherwise (eq. 18).
fn tof(x: f64, lambda: f64, m: u32) -> f64 {
    let e = x * x - 1.0;
    let z = (1.0 + lambda * lambda * e).sqrt();
    if m == 0 && (x - 1.0).abs() < 0.01 {
        let eta = z - lambda * x;
        let q = 4.0 / 3.0 * hypergeometric(0.5 * (1.0 - lambda - x * eta));
        return (eta.powi(3) * q).midpoint(4.0 * lambda * eta);
    }
    let y = e.abs().sqrt();
    let g = x * z - lambda * e;
    let d = if e < 0.0 { f64::from(m) * PI + g.acos() } else { (y * (z - lambda * x) + g).ln() };
    (x - lambda * z - d / y) / e
}

/// Gauss hypergeometric `2F1(3, 1; 5/2; z)` by its series in Horner form. Within 0.01 of the parabola
/// `|z| <= (1 - lambda)^2 / 200 <= 0.02`, so 12 terms leave under 1e-21.
fn hypergeometric(z: f64) -> f64 {
    (0..12).rev().map(f64::from).fold(1.0, |sum, j| 1.0 + (3.0 + j) / (2.5 + j) * z * sum)
}

/// `T` at `x` after `m` revolutions and its first three derivatives, Izzo 2015 eq. 22.
fn time_and_derivatives(x: f64, lambda: f64, m: u32) -> [f64; 4] {
    let t = tof(x, lambda, m);
    let (l2, umx2) = (lambda * lambda, 1.0 - x * x);
    let l3 = l2 * lambda;
    let y = (1.0 - l2 * umx2).sqrt();
    let d1 = (3.0 * t * x - 2.0 + 2.0 * l3 * x / y) / umx2;
    let d2 = (3.0 * t + 5.0 * x * d1 + 2.0 * (1.0 - l2) * l3 / y.powi(3)) / umx2;
    let d3 = (7.0 * x * d2 + 8.0 * d1 - 6.0 * (1.0 - l2) * l2 * l3 * x / y.powi(5)) / umx2;
    [t, d1, d2, d3]
}

#[cfg(test)]
mod tests {
    use super::*;
    use Revolutions::{LongPeriod, ShortPeriod, Zero};
    use approx::assert_relative_eq;

    const LAMBDAS: [f64; 5] = [-0.9, -0.3, 0.0, 0.345, 0.9];

    /// ADR 0014: at (r1 x r2).z = 0 prograde is the short way, r1 x v1 along r1 x r2, retrograde the long.
    #[test]
    fn zero_normal_z_takes_prograde_the_short_way() {
        let (r1, r2) = (Vector3::new(7e6, 0.0, 0.0), Vector3::new(0.0, 0.0, 1e7));
        for (motion, sign) in [(Motion::Prograde, 1.0), (Motion::Retrograde, -1.0)] {
            let v1 = solve(r1, r2, 3000.0, 3.986e14, motion, Zero).map(|t| t.v1);
            assert!(v1.is_ok_and(|v| sign * r1.cross(&v).dot(&r1.cross(&r2)) > 0.0), "{motion:?}");
        }
    }

    /// Minimum-energy time at x = 0, Euler's parabolic time at x = 1, and the `m pi (1 - x^2)^-1.5` that m
    /// revolutions add (Izzo 2015 section 2), here past Battin's switch; exact, so 1e-14 is rounding.
    #[test]
    fn time_of_flight_matches_the_minimum_energy_and_parabolic_times() {
        for lambda in LAMBDAS {
            let t00 = lambda.acos() + lambda * (1.0 - lambda * lambda).sqrt();
            let t1 = 2.0 / 3.0 * (1.0 - lambda.powi(3));
            let rev = tof(0.995, lambda, 0) + PI / (1.0 - 0.995_f64 * 0.995).powf(1.5);
            for (x, m, want) in [(0.0, 0, t00), (1.0, 0, t1), (0.995, 1, rev)] {
                assert_relative_eq!(tof(x, lambda, m), want, max_relative = 1e-14);
            }
        }
    }

    /// ADR 0014 measured 1 to 3 iterations at M = 0 and 3 to 7 at M >= 1 from these guesses.
    #[test]
    fn guesses_converge_within_the_measured_iterations() {
        let n = NonZeroU32::MIN;
        for lambda in LAMBDAS {
            let t_min = minimum_time(lambda, 1);
            let zero = [1e-3, 0.05, 0.6, tof(1.0, lambda, 0), 1.5, 3.0, 1e3].map(|t| (Zero, t, 3));
            let multi = [1.0001, 1.5, 10.0].map(|f| f * t_min);
            let [long, short] = [LongPeriod(n), ShortPeriod(n)].map(|r| multi.map(|t| (r, t, 7)));
            for (r, t, cap) in zero.into_iter().chain(long).chain(short) {
                assert!(find_x(lambda, t, r, cap).is_ok(), "{lambda} {t} {r:?}");
            }
        }
    }

    /// Against central differences of the derivative below: truncation h^2 / 6 and rounding eps / h, < 1e-6.
    #[test]
    fn derivatives_match_central_differences() {
        let h = 1e-5;
        for lambda in LAMBDAS {
            for (x, m) in [(-0.5, 0), (0.3, 0), (1.5, 0), (-0.4, 1), (0.6, 2)] {
                let [lo, mid, hi] = [x - h, x, x + h].map(|x| time_and_derivatives(x, lambda, m));
                for k in 0..3 {
                    let central = (hi[k] - lo[k]) / (2.0 * h);
                    assert_relative_eq!(mid[k + 1], central, max_relative = 1e-6);
                }
            }
        }
    }
}
