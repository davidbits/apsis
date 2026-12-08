//! Analytical two-body propagation by universal variables: Vallado 4e, algorithm 8 (KEPLER).
//!
//! One code path serves ellipses and hyperbolas through the Stumpff functions. Parabolas and rectilinear
//! orbits are not supported. Kepler's equation `F(chi) = sqrt(mu) dt` is solved by a safeguarded Newton
//! iteration: `F(0) = 0` and `dF/dchi = r >= r_p`, so the root lies between 0 and `sqrt(mu) dt / r_p`, and
//! every evaluation narrows that bracket. A step that leaves the bracket, or that fails to halve once the
//! last two iterates straddle the root, bisects instead, so the steps shrink until `chi` stops changing.

use crate::state::CartesianState;
use hifitime::Unit;
use nalgebra::Vector3;
use std::f64::consts::TAU;

/// Iteration cap; over 4e5 random orbits per class in the reference-test ranges the solve took at most 25
/// iterations, and at most 36 from a guess with its arithmetic corrupted.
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
    let arc = Arc::new(state, mu, dt);
    let chi = arc.solve(arc.guess()).0;
    let (c2, c3, r, _) = arc.at(chi);
    let (r0, v0, rn0, sqrt_mu) = (arc.r0, arc.v0, arc.r0.norm(), mu.sqrt());
    let f = 1.0 - chi * chi * c2 / rn0;
    let g = arc.t - chi.powi(3) * c3 / sqrt_mu;
    let f_dot = sqrt_mu * chi * (arc.alpha * chi * chi * c3 - 1.0) / (r * rn0);
    let g_dot = 1.0 - chi * chi * c2 / r;
    CartesianState {
        epoch: state.epoch + dt * Unit::Second,
        position: f * r0 + g * v0,
        velocity: f_dot * r0 + g_dot * v0,
        ..*state
    }
}

/// Arc of `t` seconds from `r0`, m, and `v0`, m/s, about `mu`, m^3/s^2; `alpha` is 1 / a, 1/m.
struct Arc {
    r0: Vector3<f64>,
    v0: Vector3<f64>,
    mu: f64,
    alpha: f64,
    t: f64,
}

impl Arc {
    fn new(state: &CartesianState, mu: f64, dt: f64) -> Self {
        let (r0, v0) = (state.position, state.velocity);
        let alpha = 2.0 / r0.norm() - v0.norm_squared() / mu;
        // Whole periods leave an ellipse unchanged; dropping the nearest whole number keeps chi within half
        // an orbit. Over 4e5 orbits with e to 0.9 near whole periods, energy error fell from 3.6e-12 to 8.7e-14.
        let t = if alpha > 0.0 {
            let period = TAU / (mu.sqrt() * alpha.powf(1.5));
            dt - period * (dt / period).round()
        } else {
            dt
        };
        Self { r0, v0, mu, alpha, t }
    }

    /// Starting chi, sqrt(m): Vallado's guess, or on a hyperbola the first-order `sqrt(mu) t / r0` where
    /// that is smaller than the logarithmic guess, which is infinite or NaN as `t` vanishes.
    fn guess(&self) -> f64 {
        let (mu, alpha, t, rn0) = (self.mu, self.alpha, self.t, self.r0.norm());
        if alpha > 0.0 {
            return mu.sqrt() * t * alpha;
        }
        let a = alpha.recip();
        let log = t.signum()
            * (-a).sqrt()
            * (-2.0 * mu * alpha * t
                / (self.r0.dot(&self.v0) + t.signum() * (-mu * a).sqrt() * (1.0 - rn0 * alpha)))
                .ln();
        let linear = mu.sqrt() * t / rn0;
        if log.abs() < linear.abs() { log } else { linear }
    }

    /// Stumpff `c2`, `c3`, radius `r`, m, and Kepler residual `F(chi) - sqrt(mu) t`, m, at `chi`, sqrt(m).
    fn at(&self, chi: f64) -> (f64, f64, f64, f64) {
        let (alpha, rn0, sqrt_mu) = (self.alpha, self.r0.norm(), self.mu.sqrt());
        let rv = self.r0.dot(&self.v0) / sqrt_mu;
        let z = alpha * chi * chi;
        let (c2, c3) = stumpff(z);
        let r = chi * chi * c2 + rv * chi * (1.0 - z * c3) + rn0 * (1.0 - z * c2);
        let time = rv * chi * chi * c2 + (1.0 - alpha * rn0) * chi.powi(3) * c3 + rn0 * chi;
        (c2, c3, r, time - sqrt_mu * self.t)
    }

    /// Root chi, sqrt(m), of Kepler's equation from `start`, and the iterations used.
    fn solve(&self, start: f64) -> (f64, usize) {
        let p = self.r0.cross(&self.v0).norm_squared() / self.mu;
        let periapsis = p / (1.0 + (1.0 - p * self.alpha).max(0.0).sqrt());
        let (mut near, mut far) = (0.0, self.mu.sqrt() * self.t / periapsis);
        let mut chi = start.max(far.min(near)).min(far.max(near));
        let (mut previous, mut last, mut boost) = (f64::NAN, f64::INFINITY, 1.0);
        for iterations in 1..=MAX_ITERATIONS {
            let (_, _, r, residual) = self.at(chi);
            let straddled = residual * previous <= 0.0;
            previous = residual;
            // Overflow far from the root gives NaN, which lands on the far side.
            if residual * self.t < 0.0 {
                near = chi;
            } else {
                far = chi;
            }
            let newton = residual / r;
            // Monotone Newton steps that fail to halve, as far out on a hyperbola, double until they cross.
            let slow = 2.0 * boost * newton.abs() > last;
            boost = if straddled || !slow { 1.0 } else { 2.0 * boost };
            let next = chi - boost * newton;
            let next = if (next - near) * (next - far) <= 0.0 && !(straddled && slow) {
                next
            } else {
                f64::midpoint(near, far)
            };
            last = (next - chi).abs();
            if last == 0.0 {
                return (chi, iterations);
            }
            chi = next;
        }
        (chi, MAX_ITERATIONS)
    }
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

    /// Arc from true anomaly `nu0` to `nu1` and its exact chi: sqrt(|a|) times the change in eccentric or
    /// hyperbolic anomaly, with dt from Kepler's equation (Vallado 4e, sections 2.2 and 2.3).
    fn arc(a: f64, e: f64, nu0: f64, nu1: f64) -> (Arc, f64) {
        let anomaly = |nu: f64| {
            let x = ((e - 1.0).abs() / (e + 1.0)).sqrt() * (nu / 2.0).tan();
            let (big_e, h) = (2.0 * x.atan(), 2.0 * x.atanh());
            if e < 1.0 { (big_e, big_e - e * big_e.sin()) } else { (h, e * h.sinh() - h) }
        };
        let ((x0, m0), (x1, m1)) = (anomaly(nu0), anomaly(nu1));
        let dt = (m1 - m0) * (a.abs().powi(3) / MU).sqrt();
        (Arc::new(&orbit(a, e, nu0), MU, dt), a.abs().sqrt() * (x1 - x0))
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
    fn guess_is_near_the_anomaly_solution() {
        for (a, e, nu0, nu1, tolerance) in [
            // Ellipse from periapsis: sqrt(a) dM misses chi = sqrt(a) dE by sqrt(a) e sin E, 3.4% here.
            (7e6, 0.3, 0.0, 2.9, 5e-2),
            // Hyperbola, short arc: first order, relative error r0.v0 dt / (2 r0^2), about 1e-7 here.
            (-7e6, 1.5, 0.3, 0.300_001, 1e-6),
            // Hyperbola, dt about +-2e6 s: the logarithmic asymptote, error 1e-3 or less here.
            (-7e6, 1.5, 0.3, 2.3, 1e-2),
            (-7.290053720083912e6, 1.744, 0.633, -2.17, 1e-2),
        ] {
            let (arc, chi) = arc(a, e, nu0, nu1);
            assert_relative_eq!(arc.guess(), chi, max_relative = tolerance);
        }
    }

    #[test]
    fn whole_periods_are_dropped_on_an_ellipse_only() {
        let period = TAU * (7e6_f64.powi(3) / MU).sqrt();
        for (a, e, k, reduced) in [
            (7e6, 0.9, 2.01, 0.01),
            (7e6, 0.9, -1.99, 0.01),
            (7e6, 0.9, 1.4, 0.4),
            (-7e6, 1.5, 2.01, 2.01),
        ] {
            // Cancellation of whole periods leaves about 1e-13 relative error.
            assert_relative_eq!(
                Arc::new(&orbit(a, e, 2.0), MU, k * period).t,
                reduced * period,
                max_relative = 1e-10
            );
        }
    }

    #[test]
    fn newton_converges_within_20_iterations_from_any_start() {
        let period = TAU * (2e7_f64.powi(3) / MU).sqrt();
        let near_periods = [-2.0, -1.0, 1.0, 2.0]
            .into_iter()
            .flat_map(|k| [-0.02, -0.005, 0.005, 0.02].map(|d| (2e7, 0.9, 2.0, (k + d) * period)));
        let cases = [
            (-3.376279895489961e7, 1.234, 2.216, -1.2965410340300508e4),
            (-7.290053720083912e6, 1.744, 0.633, -9.275605693595848e4),
            (4.8177101446271114e7, 0.5035745189541002, 6.055987750102675, -1.6069996716857702e5),
            (-2e7, 3.0, -1.0, 1e5),
            (-39710856.97302532, 1.624342226774342, -2.0744574712559514, 63248.64053746009),
        ];
        for (a, e, nu, dt) in cases.into_iter().chain(near_periods) {
            let arc = Arc::new(&orbit(a, e, nu), MU, dt);
            let chi = arc.solve(arc.guess()).0;
            for start in [arc.guess(), 0.0, -chi, 0.01 * chi, 100.0 * chi] {
                let (got, iterations) = arc.solve(start);
                // Newton does the work: bisection alone needs about 50 halvings to reach f64 precision.
                assert!(iterations <= 20, "{a} {e} {nu} {dt} {start}");
                // F carries rounding of about 100 eps of its largest term.
                assert_relative_eq!(got, chi, max_relative = 1e-12);
            }
        }
    }
}
