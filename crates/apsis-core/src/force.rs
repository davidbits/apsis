//! Force models summed into one acceleration accumulator.

use crate::ascent::Flight;
use crate::atmosphere::DragArea;
use crate::attitude::Inertia;
use crate::ephemeris::{Ephemeris, EphemerisError};
use crate::frame::FrameId;
use crate::maneuver::Thrust;
use crate::propagator::EventFunction;
use crate::radiation::RadiationArea;
use crate::state::CartesianState;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Matrix3x6, UnitQuaternion, Vector3, Vector6};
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
    /// Inertia tensor, kg m^2, and its change per kg of propellant, m^2, body axes about the centre of mass; `None` means no attitude.
    pub inertia: Option<Inertia>,
    /// Launch-vehicle state; `None` means not a launch vehicle.
    pub flight: Option<Flight>,
}

impl Segment {
    /// Mass, kg, at integrator time `t` s: `mass` less the thrust's mass flow times `t` and the firing's
    /// propellant consumed; `mass` when coasting.
    #[must_use]
    pub fn mass_at(&self, t: f64) -> f64 {
        let m = self.mass - self.thrust.map_or(0.0, |th| th.mass_flow() * t);
        self.flight.and_then(|f| f.firing).map_or(m, |f| m - f.consumed(t))
    }

    /// Inertia tensor, kg m^2, body axes about the centre of mass, at integrator time `t` s; `None` without
    /// [`Segment::inertia`].
    #[must_use]
    pub fn inertia_at(&self, t: f64) -> Option<Matrix3<f64>> {
        self.inertia.map(|i| i.start + i.per_kg * (self.mass_at(t) - self.mass))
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

    /// Adds the torque, N m in body axes about the centre of mass, at `s.epoch + t` s with attitude `q` into
    /// `l`. None by default.
    fn torque(
        &self,
        _s: &Segment,
        _t: f64,
        _y: &Vector6<f64>,
        _q: &UnitQuaternion<f64>,
        _l: &mut Vector3<f64>,
    ) {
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

    /// The gravity gradient 3 mu / r^5 (r x I r), r the position in body axes (ADR 0049); none without inertia.
    fn torque(
        &self,
        s: &Segment,
        t: f64,
        y: &Vector6<f64>,
        q: &UnitQuaternion<f64>,
        l: &mut Vector3<f64>,
    ) {
        if let Some(i) = s.inertia_at(t) {
            let r = q.inverse_transform_vector(&y.fixed_rows::<3>(0).into_owned());
            *l += r.cross(&(i * r)) * (3.0 * self.mu / r.norm().powi(5));
        }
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
    use crate::ascent::Firing;
    use crate::maneuver::{Axes, G0};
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
            inertia: None,
            flight: None,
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

    // Thrust 200 G0 N at isp 200 s burns 1 kg/s; the firing, thrust 100 G0 N, slope 20 G0 N/s, isp 10 s,
    // consumes (100 G0 t + 10 G0 t^2) / (10 G0) = 10 t + t^2 kg.
    fn craft(thrust: bool, firing: bool) -> Segment {
        let firing = firing.then_some(Firing {
            thrust: 100.0 * G0,
            slope: 20.0 * G0,
            isp: 10.0,
            exit_area: 1.0,
        });
        Segment {
            thrust: thrust.then_some(Thrust {
                force: Vector3::new(200.0 * G0, 0.0, 0.0),
                isp: 200.0,
                axes: Axes::Inertial,
            }),
            flight: firing.map(|firing| Flight { firing: Some(firing), steering: 0, aero: 0 }),
            ..base()
        }
    }
    fn base() -> Segment {
        Segment {
            epoch: Epoch::from_et_seconds(0.0),
            frame: FrameId::EARTH_J2000,
            mass: 1000.0,
            thrust: None,
            drag: None,
            radiation: None,
            inertia: None,
            flight: None,
        }
    }

    #[test]
    fn mass_at_subtracts_the_thrust_and_the_firing() {
        // t = 3 s: thrust 1 kg/s * 3 = 3 kg; firing 10 * 3 + 3^2 = 39 kg.
        for (thrust, firing, want) in
            [(false, true, 961.0), (true, false, 997.0), (true, true, 958.0)]
        {
            assert_relative_eq!(craft(thrust, firing).mass_at(3.0), want, max_relative = 1e-14);
        }
    }

    #[test]
    fn mass_at_without_a_firing_keeps_the_bits_of_the_thrust_only_expression() {
        let (mass, t) = (1000.3, 7.7);
        let coasting = Segment { mass, ..craft(false, false) };
        let thrusting = Segment { mass, ..craft(true, false) };
        assert_eq!(coasting.mass_at(t).to_bits(), (mass - 0.0).to_bits());
        let flow = thrusting.thrust.expect("thrust").mass_flow();
        assert_eq!(thrusting.mass_at(t).to_bits(), (mass - flow * t).to_bits());
        let idle =
            Segment { flight: Some(Flight { firing: None, steering: 1, aero: 2 }), ..thrusting };
        assert_eq!(idle.mass_at(t).to_bits(), thrusting.mass_at(t).to_bits());
    }

    #[test]
    fn inertia_at_follows_the_mass_with_each_term() {
        // 3 kg burned at t = 3 s: start - 3 per_kg = diag(10, 20, 30) - 0.3 diag(1, 2, 3) with the xy term 1 - 3 * 0.05.
        let tensor =
            |d: [f64; 3], xy: f64| Matrix3::new(d[0], xy, 0.0, xy, d[1], 0.0, 0.0, 0.0, d[2]);
        let inertia = Inertia {
            start: tensor([10.0, 20.0, 30.0], 1.0),
            per_kg: tensor([0.1, 0.2, 0.3], 0.05),
        };
        let s = Segment { inertia: Some(inertia), ..craft(true, false) };
        let want = tensor([9.7, 19.4, 29.1], 0.85);
        assert_relative_eq!(s.inertia_at(3.0).expect("inertia"), want, max_relative = 1e-14);
    }

    #[test]
    fn inertia_at_is_none_without_an_inertia() {
        assert_eq!(craft(true, true).inertia_at(3.0), None);
    }

    #[test]
    fn default_torque_leaves_the_accumulator() {
        let mut l = Vector3::new(1.0, -2.0, 3.0);
        PointMass { mu: MU }.torque(
            &base(),
            1.0,
            &Vector6::zeros(),
            &UnitQuaternion::identity(),
            &mut l,
        );
        assert_eq!(l, Vector3::new(1.0, -2.0, 3.0));
    }
}
