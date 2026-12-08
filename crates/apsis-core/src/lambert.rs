//! Lambert targeting by Izzo's method: Izzo, "Revisiting Lambert's problem", CMDA 121, 2015 (ADR 0014).
//!
//! Householder iteration solves the non-dimensional time of flight `T(x) = t` for `x`, `x^2 = 1 - s / 2a`, with
//! `s` the semi-perimeter of r1, r2 and the origin. Departures from the paper (ADRs 0014 and 0017): `lambda` and
//! `sigma` come from the transfer angle, not the chord; the zero-revolution guess is raised to a bound on the
//! root; root and minimum time are bracketed, and a step leaving the bracket bisects it (doubles 1 + x unbounded).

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
    // Non-dimensional time T = sqrt(2 mu / s^3) tof.
    let scale = (2.0 * mu / s.powi(3)).sqrt();
    let x = find_x(lambda, scale * tof, revolutions, revolutions.cap()).map_err(|e| match e {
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

impl Revolutions {
    fn count(self) -> u32 {
        match self {
            Self::Zero => 0,
            Self::LongPeriod(m) | Self::ShortPeriod(m) => m.get(),
        }
    }

    /// Iteration cap: ADR 0014's at M = 0; at M = 1 to 5, lambda in (-1, 1), the iteration took at most 18.
    fn cap(self) -> u32 {
        if self == Self::Zero { 15 } else { 30 }
    }
}

/// Root of `T(x) = t` on its branch's side of `x_min` (ADR 0017); errs `Some(T_min)` below it, else `None`.
fn find_x(lambda: f64, t: f64, revolutions: Revolutions, cap: u32) -> Result<f64, Option<f64>> {
    let m = revolutions.count();
    let (x_min, t_min) = if m == 0 { (0.0, 0.0) } else { minimum_time(lambda, m, 100) };
    // 2 eps: tof equal to the reported minimum comes back through two roundings by the time scale.
    if t < t_min * (1.0 - 2.0 * f64::EPSILON) {
        return Err(Some(t_min));
    }
    // A bracket on the root, narrowed by the sign of T(x) - t: T rises with x on the long branch only.
    let rising = matches!(revolutions, Revolutions::LongPeriod(_));
    let (mut lo, mut hi) = match revolutions {
        Revolutions::Zero => (-1.0, f64::INFINITY),
        Revolutions::LongPeriod(_) => (x_min, 1.0),
        Revolutions::ShortPeriod(_) => (-1.0, x_min),
    };
    let x0 = guess(lambda, t, revolutions);
    let mut x = if lo < x0 && x0 < hi { x0 } else { lo.midpoint(hi) };
    // Izzo 2015 section 5: 1e-5 suffices at zero revolutions, 1e-8 above.
    let tol = if m == 0 { 1e-5 } else { 1e-8 };
    for _ in 0..cap {
        let [tx, d1, d2, d3] = time_and_derivatives(x, lambda, m);
        let delta = tx - t;
        let step = delta * (d1 * d1 - delta * d2 / 2.0)
            / (d1 * (d1 * d1 - delta * d2) + d3 * delta * delta / 6.0);
        // At x = 1 the derivatives are 0/0; T falls as x grows. The move off is not a converged step.
        if !step.is_finite() {
            x += 1e-9 * delta.signum();
            continue;
        }
        (lo, hi) = if (delta > 0.0) == rising { (lo, x) } else { (x, hi) };
        // Relative to 1 + x: near x = -1 (a >> s) a small absolute step can still be far from the root.
        let small = tol * (1.0 + x).min(1.0);
        // A step out of the bracket bisects it, or doubles 1 + x while unbounded (ADR 0017). A tiny one ends at x
        // only if T(x) - t is rounding, 64 eps (rule 5; measured under 1e-15 where reached, bar lambda > 0.9999).
        let next = match x - step {
            n if lo <= n && n <= hi => n,
            _ if step.abs() < small && delta.abs() <= 64.0 * f64::EPSILON * t => {
                return Ok(x);
            }
            _ if hi.is_finite() => lo.midpoint(hi),
            _ => 2.0 * x + 1.0,
        };
        if (next - x).abs() < small {
            return Ok(next);
        }
        x = next;
    }
    Err(None)
}

/// Izzo 2015 initial guesses, eqs. 30 and 31; eq. 31's (k^(2/3) - 1) / (k^(2/3) + 1) is tanh(ln(k) / 3).
fn guess(lambda: f64, t: f64, revolutions: Revolutions) -> f64 {
    let m = f64::from(revolutions.count());
    let t00 = lambda.acos() + lambda * (1.0 - lambda * lambda).sqrt();
    let t1 = 2.0 / 3.0 * (1.0 - lambda.powi(3));
    let multi = |k: f64| (k.ln() / 3.0).tanh();
    match revolutions {
        Revolutions::Zero if t >= t00 => {
            let izzo = (t00 / t).powf(2.0 / 3.0) - 1.0;
            // T(x) <= pi (1 - x^2)^-1.5 for lambda >= 0 puts the root left of x_a.
            let x_a = -(1.0 - (PI / t).powf(2.0 / 3.0)).max(0.0).sqrt();
            if lambda >= 0.0 { izzo.max(x_a) } else { izzo }
        }
        Revolutions::Zero if t < t1 => 2.5 * t1 * (t1 - t) / (t * (1.0 - lambda.powi(5))) + 1.0,
        Revolutions::Zero => (t / t00).powf(LN_2 / (t1 / t00).ln()) - 1.0,
        Revolutions::LongPeriod(_) => multi(8.0 * t / (m * PI)),
        Revolutions::ShortPeriod(_) => multi((m + 1.0) * PI / (8.0 * t)),
    }
}

/// `(x_min, T_min)` at `m >= 1`, where `dT/dx = 0`: Halley from `x = 0` (Izzo 2015 section 3) in a bracket on
/// the sign of `dT/dx`, bisecting when a step leaves it (ADR 0017), in at most `cap` steps (44 bisections reach
/// 1e-13).
fn minimum_time(lambda: f64, m: u32, cap: u32) -> (f64, f64) {
    let (mut lo, mut hi, mut x) = (-1.0_f64, 1.0_f64, 0.0_f64);
    for _ in 0..cap {
        let [_, d1, d2, d3] = time_and_derivatives(x, lambda, m);
        (lo, hi) = if d1 < 0.0 { (x, hi) } else { (lo, x) };
        let previous = x;
        x = match x - d1 * d2 / (d2 * d2 - d1 * d3 / 2.0) {
            n if lo < n && n < hi => n,
            _ => lo.midpoint(hi),
        };
        if (x - previous).abs() < 1e-13 {
            break;
        }
    }
    (x, tof(x, lambda, m))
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
/// `|z| <= 0.0201` (reached at lambda = -1), so 12 terms leave a tail under 1e-21.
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
            let t_min = minimum_time(lambda, 1, 100).1;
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

    /// `T_min` against a golden-section search on T alone, 200 steps: T is flat at `x_min`, so 1e-12 is rounding.
    /// At |lambda| <= 0.9 and M <= 3 the Halley step must get there in 3 iterations (measured at most 3, median 2,
    /// over lambda in steps of 0.01); bisection alone would still be 1/8 of (0, 1) away.
    #[test]
    fn minimum_time_matches_a_golden_section_search() {
        let g = (5.0_f64.sqrt() - 1.0) / 2.0;
        let lambdas =
            [-0.9999, -0.9992, -0.9981, -0.9962, -0.9886, -0.945, -0.9, 0.0, 0.5, 0.9, 0.9999];
        for lambda in lambdas {
            for m in 1..=5 {
                let (mut a, mut b) = (-1.0 + 1e-12, 1.0 - 1e-12_f64);
                for _ in 0..200 {
                    let (c, d) = (b - g * (b - a), a + g * (b - a));
                    (a, b) = if tof(c, lambda, m) < tof(d, lambda, m) { (a, d) } else { (c, b) };
                }
                let golden = tof(a.midpoint(b), lambda, m);
                let cap = if lambda.abs() <= 0.9 && m <= 3 { 3 } else { 100 };
                assert_relative_eq!(minimum_time(lambda, m, cap).1, golden, max_relative = 1e-12);
            }
        }
    }

    /// The guess, stopping, bracket and minimum-time regions of ADR 0017 rules 1, 2 and 5: each root solves
    /// T(x) = t to 1e-12 relative, rounding in T, and at M >= 1 lies on its branch's side of `x_min`.
    #[test]
    fn hard_roots_solve_t_on_their_branch() {
        let (long, short) = (LongPeriod(NonZeroU32::MIN), ShortPeriod(NonZeroU32::MIN));
        let t_min = |lambda| minimum_time(lambda, 1, 100).1;
        let rows = [
            (0.55, 10f64.powf(-0.25), Zero),
            (-0.95, 1.53993, Zero),
            (0.99, 0.42170, Zero),
            (0.0, t_min(0.0), long),
            (0.5, t_min(0.5), short),
            (0.85, 1000.0, Zero),
            (0.99944, 10.0, Zero),
            (0.96838, 4.8697e-4, Zero),
            (0.99684, 1e-4, Zero),
            (0.99982, 1.0001 * t_min(0.99982), short),
            (-0.99438, 1.0001 * t_min(-0.99438), short),
            (-0.95, 2.0 / 3.0 * (1.0 + 0.95_f64.powi(3)), Zero),
            (0.99, 10f64.sqrt(), Zero),
            (0.0, 1e4, Zero),
            (0.9996837722339832, 4.869675251658631e-4, Zero),
        ];
        for (lambda, t, r) in rows {
            let x = find_x(lambda, t, r, r.cap()).unwrap_or_else(|e| panic!("{t} {r:?}: {e:?}"));
            assert_relative_eq!(tof(x, lambda, r.count()), t, max_relative = 1e-12);
            assert!(
                r == Zero || (x >= minimum_time(lambda, 1, 100).0) == (r == long),
                "{t} {r:?}: {x}"
            );
        }
        // Pins the reachable unbounded fallback, not a property: near-coincident points at M = 0, ADR 0014's one
        // NoConvergence. Change this row if the solver ever converges there.
        assert_eq!(find_x(0.9999999437658674, 1.3335214334363725e-7, Zero, 15), Err(None));
    }
}
