//! Force models summed into one acceleration accumulator.

use crate::atmosphere::DragArea;
use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::frame::FrameId;
use crate::maneuver::Thrust;
use crate::propagator::EventFunction;
use crate::radiation::RadiationArea;
use crate::state::CartesianState;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Matrix3x6, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Integration segment: the epoch of integrator time 0, the frame of the state, and the spacecraft.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Segment {
    /// Epoch of integrator time 0.
    pub epoch: Epoch,
    /// Frame of the state vector.
    pub frame: FrameId,
    /// Mass at integrator time 0, kg, dry plus propellant.
    pub mass: f64,
    /// Thrust firing over the whole segment.
    pub thrust: Option<Thrust>,
    /// Drag area; `None` makes [`crate::atmosphere::Drag`] add NaN.
    pub drag: Option<DragArea>,
    /// Radiation area; `None` makes [`crate::radiation::SolarRadiation`] add NaN.
    pub radiation: Option<RadiationArea>,
}

impl Segment {
    /// Mass, kg, at integrator time `t` s: `mass` less the thrust's mass flow times `t`; `mass` when coasting.
    #[must_use]
    pub fn mass_at(&self, t: f64) -> f64 {
        self.mass - self.thrust.map_or(0.0, |th| th.mass_flow() * t)
    }
}

/// An acceleration source.
pub trait ForceModel: Send + Sync {
    /// Adds the acceleration, m/s^2 in `s.frame`, at `s.epoch + t` s for y = [r; v] into `a`.
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>);

    /// The force's discontinuities: where one of these changes sign the acceleration or one of its
    /// derivatives jumps, so the propagator ends a step there (ADR 0028). None by default.
    fn edges(&self) -> &[Box<dyn EventFunction>] {
        &[]
    }

    /// Adds [da/dr | da/dv], 1/s^2 and 1/s, into `jac` (ADR 0036). Central differences by default.
    fn partials(&self, s: &Segment, t: f64, y: &Vector6<f64>, jac: &mut Matrix3x6<f64>) {
        difference(self, s, t, y, true, jac);
    }
}

/// Adds central differences of `f.accelerate` into `jac`; the da/dv columns only if `velocity`.
pub fn difference<F: ForceModel + ?Sized>(
    f: &F,
    s: &Segment,
    t: f64,
    y: &Vector6<f64>,
    velocity: bool,
    jac: &mut Matrix3x6<f64>,
) {
    for k in (0..if velocity { 6 } else { 3 }).step_by(3) {
        let h = f64::EPSILON.cbrt() * y.fixed_rows::<3>(k).norm().max(1.0);
        for j in k..k + 3 {
            let at = |sign: f64| {
                let (mut y, mut a) = (*y, Vector3::zeros());
                y[j] += sign * h;
                f.accelerate(s, t, &y, &mut a);
                a
            };
            jac.column_mut(j).zip_apply(&((at(1.0) - at(-1.0)) / (2.0 * h)), |j, c| *j += c);
        }
    }
}

/// Adds (mu / d^3)(3 u u^T - I) to the da/dr block, d the vector from the attracting body to the spacecraft.
fn add_tidal(mu: f64, d: &Vector3<f64>, jac: &mut Matrix3x6<f64>) {
    let n = d.norm();
    let u = d / n;
    let mut block = jac.fixed_view_mut::<3, 3>(0, 0);
    block += (3.0 * u * u.transpose() - Matrix3::identity()) * (mu / n.powi(3));
}

/// Point-mass gravity at the frame origin.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PointMass {
    /// Gravitational parameter, m^3/s^2.
    pub mu: f64,
}

impl ForceModel for PointMass {
    fn accelerate(&self, _: &Segment, _: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let r = y.fixed_rows::<3>(0);
        *a -= r * (self.mu / r.norm().powi(3));
    }

    fn partials(&self, _: &Segment, _: f64, y: &Vector6<f64>, jac: &mut Matrix3x6<f64>) {
        add_tidal(self.mu, &y.fixed_rows::<3>(0).into_owned(), jac);
    }
}

/// Gravity of a body other than the frame centre, from the ephemeris (ADR 0008).
pub struct ThirdBody {
    ephemeris: Arc<Ephemeris>,
    body: i32,
    mu: f64,
}

impl ThirdBody {
    /// A third body by NAIF id, with its gravitational parameter taken from `ephemeris`.
    pub fn new(ephemeris: Arc<Ephemeris>, body: i32) -> Result<Self, EphemerisError> {
        let mu = ephemeris.gm(body)?;
        Ok(Self { ephemeris, body, mu })
    }

    /// The body's state in `s.frame`; `None` if the lookup fails or `t` is not finite, which an adaptive step
    /// reaches after a NaN and `Duration::from_seconds` panics on.
    fn state(&self, s: &Segment, t: f64) -> Option<CartesianState> {
        let epoch = t.is_finite().then(|| s.epoch + Duration::from_seconds(t))?;
        self.ephemeris.state(self.body, s.frame, epoch).ok()
    }
}

impl ForceModel for ThirdBody {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        let Some(state) = self.state(s, t) else {
            *a += Vector3::repeat(f64::NAN);
            return;
        };
        let d = state.position - y.fixed_rows::<3>(0);
        *a += d * (self.mu / d.norm().powi(3));
        // The indirect term is the frame centre's own acceleration; the barycentre is inertial.
        if s.frame.centre != 0 {
            *a -= state.position * (self.mu / state.position.norm().powi(3));
        }
    }

    fn partials(&self, s: &Segment, t: f64, y: &Vector6<f64>, jac: &mut Matrix3x6<f64>) {
        match self.state(s, t) {
            Some(b) => add_tidal(self.mu, &(y.fixed_rows::<3>(0) - b.position), jac),
            None => jac.fixed_view_mut::<3, 3>(0, 0).add_scalar_mut(f64::NAN),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    const MU: f64 = 3.986004418e14;
    const G: f64 = 8.134_702_893_877_55; // MU / (7.0e6)^2
    fn add(n: usize, y: [f64; 6], mut a: Vector3<f64>) -> Vector3<f64> {
        let s = Segment {
            epoch: Epoch::from_et_seconds(0.0),
            frame: FrameId::EARTH_J2000,
            mass: 1.0,
            thrust: None,
            drag: None,
            radiation: None,
        };
        let f: Vec<Box<dyn ForceModel>> =
            (0..n).map(|_| Box::new(PointMass { mu: MU }) as _).collect();
        for m in &f {
            m.accelerate(&s, 0.0, &y.into(), &mut a);
        }
        a
    }

    #[test]
    fn point_mass_matches_hand_values_and_adds_to_the_accumulator() {
        let r13 = [3.0e6, -4.0e6, 12.0e6].map(|r| -MU * r / 13.0e6_f64.powi(3));
        let y7 = [7.0e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let y13 = [3.0e6, -4.0e6, 12.0e6, 1.0e3, -2.0e3, 3.0e3];
        for (n, y, a0, want) in [
            (1, y7, [0.0; 3], [-G, 0.0, 0.0]),
            (1, y13, [0.0; 3], r13),
            (2, y7, [1.0, 2.0, 3.0], [1.0 - 2.0 * G, 2.0, 3.0]),
        ] {
            let a = add(n, y, Vector3::from(a0));
            assert_relative_eq!(a.as_slice(), &want[..], max_relative = 1e-15);
        }
    }
}
