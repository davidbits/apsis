//! Impulsive maneuver: an instantaneous velocity change, in inertial or RTN axes.

use crate::state::CartesianState;
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3, Vector6};
use serde::{Deserialize, Serialize};

/// The axes a delta-v is expressed in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axes {
    /// The axes of the state's frame.
    Inertial,
    /// Radial (along r), transverse (N x R, along-track on a circular orbit), normal (along r x v).
    Rtn,
    /// The spacecraft's body axes; needs an attitude, so [`ImpulsiveManeuver::apply`] refuses it.
    Body,
}

/// A constant thrust over a whole segment.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thrust {
    /// Thrust force, N, in `axes`.
    pub force: Vector3<f64>,
    /// Specific impulse, s.
    pub isp: f64,
    /// The axes of `force`.
    pub axes: Axes,
}

/// Standard gravity, m/s^2, exact: converts specific impulse in seconds to exhaust velocity.
pub const G0: f64 = 9.80665;

impl Thrust {
    /// Propellant mass flow, kg/s: `|force| / (isp * G0)`.
    #[must_use]
    pub fn mass_flow(&self) -> f64 {
        self.force.norm() / (self.isp * G0)
    }
}

/// A burn at constant thrust from `start` for `duration`, or until the propellant runs out.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FiniteBurn {
    /// When the thrust starts.
    pub start: Epoch,
    /// The longest the thrust lasts.
    pub duration: Duration,
    /// The thrust while it lasts.
    pub thrust: Thrust,
}

impl FiniteBurn {
    /// When the thrust stops for a spacecraft holding `propellant_mass` kg at `start`: after `duration`, or
    /// at depletion if that is sooner, truncated to the nanosecond below.
    #[must_use]
    pub fn stop(&self, propellant_mass: f64) -> Epoch {
        let depletion = propellant_mass / self.thrust.mass_flow();
        // A zero flow gives infinity or NaN, which never undercuts the duration.
        if depletion < self.duration.to_seconds() {
            self.start + (depletion * 1e9).floor() * Unit::Nanosecond
        } else {
            self.start + self.duration
        }
    }
}

/// An instantaneous change of velocity at one epoch. It uses no propellant.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ImpulsiveManeuver {
    /// When the burn happens; `apply` accepts only a state at exactly this epoch.
    pub epoch: Epoch,
    /// Velocity change, m/s, in `axes`.
    pub delta_v: Vector3<f64>,
    /// The axes of `delta_v`.
    pub axes: Axes,
}

/// Why a maneuver cannot be applied.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum ManeuverError {
    /// The state is not at the maneuver epoch.
    #[error("the state is not at the maneuver epoch")]
    EpochMismatch,
    /// r x v is zero, so the RTN axes are undefined.
    #[error("the RTN axes are undefined on a rectilinear orbit")]
    DegenerateOrbit,
    /// The delta-v is in body axes, and an apply has no attitude.
    #[error("body axes need an attitude")]
    NoAttitude,
}

/// The rotation whose columns are the R, T and N unit vectors of `state`, in the state's frame.
pub fn rtn_to_inertial(state: &CartesianState) -> Result<Matrix3<f64>, ManeuverError> {
    rtn_columns(&state.position, &state.velocity)
}

pub(crate) fn rtn_columns(
    position: &Vector3<f64>,
    velocity: &Vector3<f64>,
) -> Result<Matrix3<f64>, ManeuverError> {
    let h = position.cross(velocity);
    if h == Vector3::zeros() {
        return Err(ManeuverError::DegenerateOrbit);
    }
    let r = position.normalize();
    let n = h.normalize();
    Ok(Matrix3::from_columns(&[r, n.cross(&r), n]))
}

impl ImpulsiveManeuver {
    /// The state just after the burn: same epoch, frame and position, velocity plus the delta-v.
    pub fn apply(&self, state: &CartesianState) -> Result<CartesianState, ManeuverError> {
        if state.epoch != self.epoch {
            return Err(ManeuverError::EpochMismatch);
        }
        let delta_v = match self.axes {
            Axes::Inertial => self.delta_v,
            Axes::Rtn => rtn_to_inertial(state)? * self.delta_v,
            Axes::Body => return Err(ManeuverError::NoAttitude),
        };
        Ok(CartesianState { velocity: state.velocity + delta_v, ..*state })
    }

    /// This maneuver in inertial axes: a body one rotated by the attitude `q`, body to frame, `q * delta_v`;
    /// any other unchanged.
    #[must_use]
    pub fn to_inertial(&self, q: &UnitQuaternion<f64>) -> Self {
        match self.axes {
            Axes::Body => Self { delta_v: q * self.delta_v, axes: Axes::Inertial, ..*self },
            Axes::Inertial | Axes::Rtn => *self,
        }
    }

    /// d(state after) / d(state before), [r; v] order (ADR 0036): the identity for inertial and body axes.
    pub fn jacobian(&self, state: &CartesianState) -> Result<Matrix6<f64>, ManeuverError> {
        if state.epoch != self.epoch {
            return Err(ManeuverError::EpochMismatch);
        }
        if self.axes != Axes::Body {
            self.apply(state)?;
        }
        let mut m = Matrix6::identity();
        if self.axes != Axes::Rtn {
            return Ok(m);
        }
        let y = state.to_vector();
        let at = |y: Vector6<f64>| {
            let (position, velocity) = (y.fixed_rows::<3>(0).into(), y.fixed_rows::<3>(3).into());
            self.apply(&CartesianState { position, velocity, ..*state }).map(|a| a.velocity)
        };
        let scale = [state.position.norm(), state.velocity.norm()];
        for j in 0..6 {
            let h = f64::EPSILON.cbrt() * scale[j / 3].max(1.0);
            let e = Vector6::ith(j, h);
            m.fixed_view_mut::<3, 1>(3, j).copy_from(&((at(y + e)? - at(y - e)?) / (2.0 * h)));
        }
        Ok(m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_abs_diff_eq;
    use nalgebra::Quaternion;

    fn maneuver(axes: Axes) -> ImpulsiveManeuver {
        ImpulsiveManeuver { epoch: Epoch::from_et_seconds(0.0), delta_v: Vector3::x(), axes }
    }

    fn state() -> CartesianState {
        CartesianState {
            epoch: Epoch::from_et_seconds(0.0),
            frame: crate::frame::FrameId::EARTH_J2000,
            position: Vector3::new(7.0e6, 0.0, 0.0),
            velocity: Vector3::new(0.0, 7.5e3, 0.0),
        }
    }

    // ADR 0049: q = (x, y, z, w) = (0, 0, sin 45, cos 45), +90 deg about z, takes body (1, 0, 0) to (0, 1, 0).
    fn quarter_turn() -> UnitQuaternion<f64> {
        let h = std::f64::consts::FRAC_1_SQRT_2;
        UnitQuaternion::new_unchecked(Quaternion::new(h, 0.0, 0.0, h))
    }

    #[test]
    fn body_delta_v_rotates_body_to_frame() {
        let m = maneuver(Axes::Body).to_inertial(&quarter_turn());
        assert_eq!(m.axes, Axes::Inertial);
        assert_abs_diff_eq!(m.delta_v, Vector3::y(), epsilon = 1e-15);
    }

    #[test]
    fn inertial_and_rtn_are_unchanged_by_to_inertial() {
        for axes in [Axes::Inertial, Axes::Rtn] {
            assert_eq!(maneuver(axes).to_inertial(&quarter_turn()), maneuver(axes));
        }
    }

    #[test]
    fn apply_refuses_body_axes() {
        assert_eq!(maneuver(Axes::Body).apply(&state()), Err(ManeuverError::NoAttitude));
    }

    #[test]
    fn body_jacobian_at_another_epoch_is_epoch_mismatch() {
        let later = CartesianState { epoch: state().epoch + Unit::Second, ..state() };
        assert_eq!(maneuver(Axes::Body).jacobian(&later), Err(ManeuverError::EpochMismatch));
    }

    #[test]
    fn body_jacobian_is_the_identity() {
        assert_eq!(maneuver(Axes::Body).jacobian(&state()), Ok(Matrix6::identity()));
    }
    #[test]
    fn stop_at_exact_depletion_is_start_plus_duration() {
        // Some of these durations times 1e9 fall just under an integer, so truncating them would stop early.
        let thrust = Thrust { force: Vector3::x() * G0, isp: 1.0, axes: Axes::Inertial };
        let start = Epoch::from_et_seconds(0.0);
        for ms in 1..2000 {
            let duration = f64::from(ms) * Unit::Millisecond;
            let stop = FiniteBurn { start, duration, thrust }.stop(duration.to_seconds());
            assert_eq!(stop, start + duration, "{ms} ms");
        }
    }
}
