//! Sampled attitude control (ADR 0053, its amendment "the controller"): a PD regulator with gyroscopic and
//! feed-forward terms on the measured attitude, non-negative thruster-couple pulses, wheels for the rest.

use crate::attitude::{Attitude, MassProperties};
use crate::{access::Station, ephemeris::Ephemeris, force::Segment, subsystem::Mode};
use crate::{event::SUN, event::apparent_sun, maneuver::G0, maneuver::rtn_columns};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Matrix3x6, Quaternion, Rotation3, SMatrix, SVector, Unit, UnitQuaternion};
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::{f64::consts::TAU, sync::Arc};

/// A reaction wheel.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Wheel {
    /// Spin axis, unit vector in body axes.
    pub axis: Vector3<f64>,
    /// Inertia about the spin axis, kg m^2.
    pub inertia: f64,
    /// Motor torque limit, N m.
    pub torque: f64,
    /// Speed limit, rad/s.
    pub speed: f64,
}

/// One thruster of a twin pair; its twin sits at `-position` with force `-force`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Couple {
    /// Position from the centre of mass, body axes, m.
    pub position: Vector3<f64>,
    /// Thrust, body axes, N.
    pub force: Vector3<f64>,
    /// Specific impulse, s.
    pub isp: f64,
    /// Shortest pulse, s; a shorter one is not fired.
    pub min_on: f64,
}

/// Attitude and rate sensors.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Sensors {
    /// Attitude noise, rad, 1 sigma per axis.
    pub attitude: f64,
    /// Rate noise, rad/s, 1 sigma per axis.
    pub rate: f64,
    /// Constant rate bias, body axes, rad/s.
    pub bias: Vector3<f64>,
    /// Seed of `Draws::branch(seed, stream)`, the source of the noise (ADR 0037).
    pub seed: u64,
    /// Stream of `Draws::branch(seed, stream)`: a campaign sets it to its branch number k (ADR 0039), else 0.
    pub stream: u64,
}

/// The control law.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Law {
    /// Attitude regulator with gains from a bandwidth and a damping ratio.
    Regulator {
        /// Natural frequency, rad/s.
        bandwidth: f64,
        /// Damping ratio, dimensionless.
        damping: f64,
    },
    /// Rate damper, torque `-gain * J' * rate`, J' the body inertia less the wheels' spin inertia.
    Damper {
        /// Gain, 1/s.
        gain: f64,
    },
}

/// Wheel momentum dumping by the couples.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Dump {
    /// Start when the largest |speed| / speed limit over the wheels exceeds this, in (0, 1].
    pub above: f64,
    /// Stop when that ratio falls below this.
    pub below: f64,
    /// Dumping gain, 1/s.
    pub gain: f64,
}

/// What an [`Axis`] points at.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Direction {
    /// A fixed direction in the segment frame, unit vector.
    Frame(Vector3<f64>),
    /// A fixed direction in the radial, transverse, normal axes of the orbit, unit vector.
    Rtn(Vector3<f64>),
    /// The Sun.
    Sun,
    /// A ground station.
    Station(Station),
}

/// A body axis to point at a [`Direction`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Axis {
    /// Unit vector in body axes.
    pub body: Vector3<f64>,
    /// Where it points.
    pub to: Direction,
}

/// The attitude to hold; every orientation rotates body axes into the named frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Target {
    /// Fixed in the segment frame.
    Inertial(UnitQuaternion<f64>),
    /// Fixed against the radial, transverse, normal axes of the orbit.
    Rtn(UnitQuaternion<f64>),
    /// Primary axis exact, secondary as near as possible.
    Align(Axis, Axis),
    /// The body vector (the array normal) toward the mode's pointing, the axis as near as possible.
    Mode(Vector3<f64>, Axis),
    /// Slew about the fixed axis between two orientations, starting at the epoch, over the duration.
    Slew([UnitQuaternion<f64>; 2], Epoch, Duration),
}

/// What the controller carries between samples.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ControlState {
    /// Angular momentum of each wheel about its axis, N m s; the unused entries stay zero.
    pub momentum: [f64; 6],
    /// Thruster propellant left, kg.
    pub propellant: f64,
    /// Whether momentum dumping is under way.
    pub dumping: bool,
}

/// An attitude controller's configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Control {
    /// Sample period.
    pub period: Duration,
    /// Control law.
    pub law: Law,
    /// Attitude to hold.
    pub target: Target,
    /// Sensors.
    pub sensors: Sensors,
    /// Reaction wheels, at most 6.
    pub wheels: Vec<Wheel>,
    /// Thruster couples, at most 12.
    pub couples: Vec<Couple>,
    /// Momentum dumping, with couples only.
    pub dump: Option<Dump>,
}

/// The actuator commands held over one sample.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Command {
    /// Motor torque of each wheel, N m.
    pub torque: [f64; 6],
    /// Pulse length of each couple, s.
    pub on: [f64; 12],
}

/// Why a [`Control`] is refused.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum ControlError {
    /// A number is not finite, of the wrong sign or over its limit, or a count is out of range.
    #[error("a number is not finite, has the wrong sign or is over its limit")]
    Value,
    /// An axis is off unit length, a quaternion is off unit norm, or two align axes are parallel.
    #[error("an axis or quaternion is not unit, or align axes are parallel")]
    Axis,
    /// The actuators do not span three axes, or the wheels' spin inertia leaves no positive definite inertia.
    #[error("the actuators do not span three axes, or leave no positive inertia")]
    Span,
    /// The bandwidth times the sample period is over 0.5, or the dump thresholds are not 0 < below < above <= 1.
    #[error("bandwidth times period is over 0.5, or dump thresholds are unordered")]
    Gains,
}

/// The wheel and couple loads over a span of one segment, for the propagator; times are segment seconds.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Drive {
    /// Start of the span, s.
    pub start: f64,
    /// End of the span, s.
    pub until: f64,
    /// Wheel angular momentum `H_w` at `start`, body axes, N m s.
    pub momentum: Vector3<f64>,
    /// Wheel motor torque `U`, body axes, N m.
    pub torque: Vector3<f64>,
    /// Couple torque `L_c`, body axes, N m.
    pub couples: Vector3<f64>,
    /// Wheel spin inertia `S`, body axes, kg m^2.
    pub spin: Matrix3<f64>,
}

/// What [`Controller::command`] reads at one sample.
pub struct Sample<'a> {
    /// The spacecraft's segment: epoch, frame and inertia.
    pub segment: &'a Segment,
    /// The sample's time `t_k`, ET s since the segment epoch.
    pub t: f64,
    /// [r; v] in the segment's frame, m and m/s.
    pub y: &'a Vector6<f64>,
    /// The true attitude, body to the segment frame's axes.
    pub truth: &'a Attitude,
    /// The mode in force, if the spacecraft has subsystems.
    pub mode: Option<&'a Mode>,
    /// Six standard normals of this sample: attitude noise on body x, y, z, then rate noise.
    pub z: &'a [f64; 6],
    /// Failed actuators: bit i wheel i, bit 8 + j couple j.
    pub out: u32,
    /// The command held over the sample before this one; zero at the first.
    pub held: Command,
}

/// The flight software of one spacecraft: checked configuration, law and allocation.
pub struct Controller {
    ephemeris: Arc<Ephemeris>,
    control: Control,
    /// S, body axes, kg m^2.
    spin: Matrix3<f64>,
}

/// `q_r` body to frame, `w_r` rad/s and `a_r` rad/s^2 in frame axes.
type Reference = (UnitQuaternion<f64>, Vector3<f64>, Vector3<f64>);

/// d = 2 r x F, body axes, N m.
fn moment(k: &Couple) -> Vector3<f64> {
    2.0 * k.position.cross(&k.force)
}

/// `None` if an entry is not finite: nalgebra's iteration would not end.
fn least(m: &Matrix3<f64>) -> Option<f64> {
    m.iter().all(|x| x.is_finite()).then(|| m.symmetric_eigenvalues().min())
}

/// X^+ of a Gram matrix by its own eigenvalues (ADR 0056), those up to 1e-9 of the trace dropped; zero if not
/// finite, as in [`least`].
fn pinv(x: Matrix3<f64>) -> Matrix3<f64> {
    if !x.iter().all(|v| v.is_finite()) {
        return Matrix3::zeros();
    }
    let (e, cutoff) = (x.symmetric_eigen(), 1e-9 * x.trace());
    let inverse = e.eigenvalues.map(|l| if l > cutoff { 1.0 / l } else { 0.0 });
    e.eigenvectors * Matrix3::from_diagonal(&inverse) * e.eigenvectors.transpose()
}

fn quat(m: Matrix3<f64>) -> UnitQuaternion<f64> {
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(m))
}

fn short(q: UnitQuaternion<f64>) -> Quaternion<f64> {
    if q.w < 0.0 { -q.into_inner() } else { q.into_inner() }
}

/// The RTN columns of y = [r; v], `w_o = r x v / r^2`, rad/s, and its rate, rad/s^2, in frame axes.
fn rtn(y: &Vector6<f64>) -> Option<(Matrix3<f64>, Vector3<f64>, Vector3<f64>)> {
    let (r, v) = (y.xyz(), y.fixed_rows::<3>(3).into_owned());
    let w_o = r.cross(&v) / r.norm_squared();
    Some((rtn_columns(&r, &v).ok()?, w_o, -2.0 * r.dot(&v) * w_o / r.norm_squared()))
}

/// Step 1's `Value` and `Axis` checks.
fn values_and_axes(c: &Control) -> (bool, bool) {
    let (quaternions, pair, ends, length) = match &c.target {
        Target::Inertial(q) | Target::Rtn(q) => (vec![**q], None, vec![], 1.0),
        Target::Slew(q, _, d) => (q.map(Unit::into_inner).to_vec(), None, vec![], d.to_seconds()),
        Target::Align(a, b) => (vec![], Some((a.body, b.body)), vec![&a.to, &b.to], 1.0),
        Target::Mode(n, b) => (vec![], Some((*n, b.body)), vec![&b.to], 1.0),
    };
    let (mut units, mut places) = (pair.map_or(vec![], |(a, b)| vec![a, b]), vec![]);
    for to in ends {
        match to {
            Direction::Frame(u) | Direction::Rtn(u) => units.push(*u),
            Direction::Station(s) => places.push(s.location),
            Direction::Sun => {}
        }
    }
    units.extend(c.wheels.iter().map(|k| k.axis));
    let law = match c.law {
        Law::Regulator { bandwidth, damping } => [bandwidth, damping],
        Law::Damper { gain } => [gain; 2],
    };
    let actuators = c.wheels.iter().flat_map(|k| [k.inertia, k.torque, k.speed]);
    let actuators = actuators.chain(c.couples.iter().map(|k| k.isp)).chain(c.dump.map(|d| d.gain));
    let mut positive = law.into_iter().chain([c.period.to_seconds(), length]).chain(actuators);
    let min_on = c.couples.iter().map(|k| k.min_on);
    let mut nonnegative = [c.sensors.attitude, c.sensors.rate].into_iter().chain(min_on);
    let vectors = c.couples.iter().flat_map(|k| [k.position, k.force]).chain([c.sensors.bias]);
    let places = places.iter().map(|g| Vector3::new(g.latitude, g.longitude, g.height));
    let coords = quaternions.iter().flat_map(|q| <[f64; 4]>::from(q.coords));
    let dump = c.dump.iter().flat_map(|d| [d.above, d.below]);
    let free = vectors.chain(places).chain(units.iter().copied()).flat_map(<[f64; 3]>::from);
    let value = c.wheels.len() > 6
        || c.couples.len() > 12
        || (c.wheels.is_empty() && c.couples.is_empty())
        || (c.dump.is_some() && (c.wheels.is_empty() || c.couples.is_empty()))
        || !positive.all(|x| x.is_finite() && x > 0.0)
        || !nonnegative.all(|x| x.is_finite() && x >= 0.0)
        || !free.chain(coords).chain(dump).all(f64::is_finite);
    let axis = units.iter().any(|v| (v.norm() - 1.0).abs() > 1e-9)
        || quaternions.iter().any(|q| (q.norm() - 1.0).abs() > 1e-6)
        || pair.is_some_and(|(a, b)| a.cross(&b).norm() < 1e-6);
    (value, axis)
}

impl Controller {
    /// Checks `c` against `m` (the amendment's step 1): `Value`, then `Axis`, `Span` and `Gains`.
    pub fn new(e: Arc<Ephemeris>, c: Control, m: &MassProperties) -> Result<Self, ControlError> {
        let outer = |v: Vector3<f64>| v * v.transpose();
        let spin: Matrix3<f64> = c.wheels.iter().map(|k| k.inertia * outer(k.axis)).sum();
        let couples = c.couples.iter().map(|k| outer(moment(k).normalize()));
        let reach: Matrix3<f64> = c.wheels.iter().map(|k| outer(k.axis)).chain(couples).sum();
        let span = least(&reach).is_none_or(|l| l < 1e-9 * reach.trace())
            || least(&(m.at(0.0).start - spin)).is_none_or(|l| l <= 0.0);
        let period = c.period.to_seconds();
        let gains = matches!(c.law, Law::Regulator { bandwidth, .. } if bandwidth * period > 0.5)
            || c.dump.is_some_and(|d| d.below <= 0.0 || d.above <= d.below || d.above > 1.0);
        let (value, axis) = values_and_axes(&c);
        let errors =
            [ControlError::Value, ControlError::Axis, ControlError::Span, ControlError::Gains];
        match errors.into_iter().zip([value, axis, span, gains]).find(|(_, bad)| *bad) {
            Some((error, _)) => Err(error),
            None => Ok(Self { ephemeris: e, control: c, spin }),
        }
    }

    /// The command at `at.t` and the pointing error, rad, NaN without a target; advances `state` to `at.t`.
    pub fn command(&self, at: &Sample, state: &mut ControlState) -> (Command, f64) {
        let (c, w, period) = (&self.control, at.truth.rate, self.control.period.to_seconds());
        let live = |bit: usize| at.out & (1 << bit) == 0;
        let h = Vector6::from(state.momentum) + Vector6::from(at.held.torque) * period;
        state.momentum = h.into();
        let all = Matrix3x6::from_fn(|r, i| c.wheels.get(i).map_or(0.0, |k| k.axis[r]));
        let g = Matrix3x6::from_fn(|r, i| if live(i) { all[(r, i)] } else { 0.0 });
        let (error, tau) = self.law(at, &(all * h));
        let omega = |i: usize| h[i] / c.wheels[i].inertia - c.wheels[i].axis.dot(&w);
        let live_wheels = c.wheels.iter().enumerate().filter(|(i, _)| live(*i));
        let rho = live_wheels.map(|(i, k)| omega(i).abs() / k.speed).fold(0.0, f64::max);
        state.dumping =
            c.dump.is_some_and(|d| if state.dumping { rho >= d.below } else { rho > d.above });
        let tau_c = match c.dump {
            Some(d) if state.dumping => -d.gain * (g * h),
            _ if g == Matrix3x6::zeros() => tau,
            _ => Vector3::zeros(),
        };
        let d = SMatrix::from_fn(|r, j| {
            c.couples.get(j).filter(|_| live(8 + j)).map_or(0.0, |k| moment(k)[r])
        });
        let on = self.pulses(d, tau_c, &mut state.propellant);
        // (e) The wheels take the rest, within their torque and speed limits.
        let couples: Vector3<f64> = c.couples.iter().zip(&on).map(|(k, t)| moment(k) * *t).sum();
        let u = g.transpose() * pinv(g * g.transpose()) * (couples / period - tau);
        let mut torque = [0.0; 6];
        for (i, k) in c.wheels.iter().enumerate() {
            let (o, rate) = (omega(i), k.inertia / period);
            let (low, high) = ((-k.speed - o).min(0.0) * rate, (k.speed - o).max(0.0) * rate);
            torque[i] = u[i].max(-k.torque).min(k.torque).max(low).min(high);
        }
        (Command { torque, on }, error)
    }

    /// Steps (a)'s measurement, (b) and (c): the error, rad, and the law torque, body axes, N m.
    fn law(&self, at: &Sample, stored: &Vector3<f64>) -> (f64, Vector3<f64>) {
        let s = &self.control.sensors;
        let noise = |i: usize| Vector3::from_column_slice(&at.z[i..i + 3]);
        let tilt = Quaternion::from_parts(1.0, s.attitude * noise(0) / 2.0);
        let q_m = at.truth.orientation * UnitQuaternion::new_normalize(tilt);
        let w_m = at.truth.rate + s.bias + s.rate * noise(3);
        let j = at.segment.inertia_at(at.t).unwrap_or(Matrix3::repeat(f64::NAN)) - self.spin;
        let found = self.target(at).map(|(q_r, w_r, a_r)| (short(q_r.inverse() * q_m), w_r, a_r));
        let error = found.map_or(f64::NAN, |(d, ..)| 2.0 * d.imag().norm().atan2(d.w));
        let tau = match self.control.law {
            Law::Damper { gain } => -gain * (j * w_m),
            Law::Regulator { bandwidth: wn, damping } => {
                found.map_or(Vector3::zeros(), |(dq, w_r, a_r)| {
                    let w_rb = q_m.inverse() * w_r;
                    let pd = 2.0 * wn * (wn * dq.imag() + damping * (w_m - w_rb));
                    w_m.cross(&(j * w_m + stored))
                        + j * (q_m.inverse() * a_r - w_m.cross(&w_rb) - pd)
                })
            }
        };
        (error, tau)
    }

    /// Step (d): the pulses, s, of the couples in `d`'s columns for `tau`, N m, cut to the `left` kg.
    fn pulses(&self, mut d: SMatrix<f64, 3, 12>, tau: Vector3<f64>, left: &mut f64) -> [f64; 12] {
        let c = &self.control;
        let f = loop {
            let f: SVector<f64, 12> = d.transpose() * pinv(d * d.transpose()) * tau;
            if !f.iter().any(|x| *x < 0.0) {
                break f / f.max().max(1.0);
            }
            for (j, _) in f.iter().enumerate().filter(|(_, x)| **x < 0.0) {
                d.column_mut(j).fill(0.0);
            }
        };
        let fire = |t: f64, k: &Couple| if t < k.min_on { 0.0 } else { t };
        let ns = c.period.total_nanoseconds() as f64;
        let mut on: [f64; 12] = std::array::from_fn(|j| {
            c.couples.get(j).map_or(0.0, |k| fire((f[j] * ns).floor() / 1e9, k))
        });
        let burn = |on: &[f64; 12]| -> f64 {
            c.couples.iter().zip(on).map(|(k, t)| 2.0 * k.force.norm() / (k.isp * G0) * t).sum()
        };
        let used = burn(&on);
        if used > *left {
            for (t, k) in on.iter_mut().zip(&c.couples) {
                *t = fire((*t * *left / used * 1e9).floor() / 1e9, k);
            }
        }
        *left = (*left - burn(&on)).max(0.0);
        on
    }

    /// Step (b): `None` on a failed lookup, or on r x v = 0 for a target that needs the RTN axes.
    fn target(&self, at: &Sample) -> Option<Reference> {
        let zero = Vector3::zeros();
        match &self.control.target {
            Target::Inertial(q) => Some((*q, zero, zero)),
            Target::Rtn(q) => rtn(at.y).map(|(c, w_o, a_o)| (quat(c) * q, w_o, a_o)),
            Target::Align(a, b) => self.align(at, [a.body, b.body], [&a.to, &b.to]),
            Target::Mode(n, b) => {
                let to = at.mode.and_then(|m| m.pointing).map_or(Direction::Sun, Direction::Rtn);
                self.align(at, [*n, b.body], [&to, &b.to])
            }
            Target::Slew([q0, q1], t0, d) => {
                let dq = short(q0.inverse() * q1);
                let (p, d) = (2.0 * dq.imag().norm().atan2(dq.w), d.to_seconds());
                let since = at.segment.epoch.to_et_duration() - t0.to_et_duration();
                let x = (since.to_seconds() + at.t) / d;
                Some(match Unit::try_new(dq.imag(), 0.0) {
                    Some(_) if x >= 1.0 => (*q1, zero, zero),
                    Some(ax) if x > 0.0 => {
                        let ((sin, cos), e) = ((TAU * x).sin_cos(), q0 * ax.into_inner());
                        let turn = UnitQuaternion::from_axis_angle(&ax, p * (x - sin / TAU));
                        (q0 * turn, e * p * (1.0 - cos) / d, e * TAU * p * sin / (d * d))
                    }
                    _ => (*q0, zero, zero),
                })
            }
        }
    }

    /// TRIAD: the first body axis exactly on its direction, the second as near as it goes.
    fn align(&self, at: &Sample, b: [Vector3<f64>; 2], to: [&Direction; 2]) -> Option<Reference> {
        let ((d1, rate), (d2, _)) = (self.point(at, to[0])?, self.point(at, to[1])?);
        let d2 = if d1.cross(&d2).norm() < 1e-6 { Vector3::ith(d1.iamin(), 1.0) } else { d2 };
        let basis = |p: Vector3<f64>, q: Vector3<f64>| {
            let n = p.cross(&q).normalize();
            Matrix3::from_columns(&[p, n, p.cross(&n)])
        };
        let q_r = quat(basis(d1, d2) * basis(b[0], b[1]).transpose());
        Some((q_r, d1.cross(&rate), Vector3::zeros()))
    }

    /// A unit direction and its rate, 1/s, in the segment frame's axes.
    fn point(&self, at: &Sample, to: &Direction) -> Option<(Vector3<f64>, Vector3<f64>)> {
        let (s, e, r, zero) = (at.segment, &*self.ephemeris, at.y.xyz(), Vector3::zeros());
        let epoch = s.epoch + Duration::from_seconds(at.t);
        match to {
            Direction::Frame(u) => Some((*u, zero)),
            Direction::Rtn(u) => rtn(at.y).map(|(c, w_o, _)| (c * u, w_o.cross(&(c * u)))),
            Direction::Sun if s.frame.centre == SUN => Some((-r.normalize(), zero)),
            Direction::Sun => Some(((apparent_sun(e, s.frame, epoch)? - r).normalize(), zero)),
            Direction::Station(station) => {
                let p = station.inertial(e, s.frame, epoch).ok()?;
                let (rho, dv) = (p.xyz() - r, p.fixed_rows::<3>(3) - at.y.fixed_rows::<3>(3));
                let d = rho.normalize();
                Some((d, (dv - d * d.dot(&dv)) / rho.norm()))
            }
        }
    }

    /// The loads of `c` over the piece from `from`, s since the segment epoch, to `until` or the first pulse
    /// end before it; `t_k` is the command's sample time, s, and `s` the state there (the amendment's step 3).
    #[must_use]
    pub fn drive(&self, t_k: f64, c: &Command, s: &ControlState, from: f64, until: f64) -> Drive {
        let (k, dt) = (&self.control, from - t_k);
        // A pulse of the whole period ends at t_k + T >= until, so `end < until` drops it.
        let ends = c.on.iter().map(|on| t_k + on).filter(|&end| from < end && end < until);
        let until = ends.fold(until, f64::min);
        let wheels = k.wheels.iter().zip(s.momentum.iter().zip(&c.torque));
        let momentum = wheels.clone().map(|(w, (h, u))| w.axis * (h + u * dt)).sum();
        let torque = wheels.map(|(w, (_, u))| w.axis * *u).sum();
        // The sum that cuts: `from - t_k` can round below `on` at the cut.
        let lit = k.couples.iter().zip(&c.on).filter(|(_, on)| t_k + **on > from);
        let couples = lit.map(|(j, _)| moment(j)).sum();
        Drive { start: from, until, momentum, torque, couples, spin: self.spin }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    // a.b = 0, both unit: X = a a^T + 1e-8 b b^T has the inverse a a^T + 1e8 b b^T on their plane, 0 across it. A
    // backward stable solver errs by eps * 1e8 = 2e-8 relative; X^T X, whose 1e-16 is lost beside 1, by all of it.
    #[test]
    fn a_badly_scaled_rank_2_gram_matrix_is_inverted_on_its_plane() {
        let (a, b) = (Vector3::new(1.0, 2.0, 2.0) / 3.0, Vector3::new(2.0, 1.0, -2.0) / 3.0);
        let sum = |l: f64| a * a.transpose() + l * b * b.transpose();
        let inverse = pinv(sum(1e-8));
        assert_relative_eq!(inverse, sum(1e8), max_relative = 1e-6);
        // The entries above do not see a a^T, 1e-8 of them.
        assert_relative_eq!(inverse * a, a, max_relative = 1e-6);
    }

    // Zero is the Gram matrix of no live actuator: its eigenvalues equal the cutoff.
    #[test]
    fn a_matrix_that_is_zero_or_not_finite_gives_zero() {
        let mut x = Matrix3::identity();
        x[(2, 0)] = f64::NAN;
        assert_eq!([Matrix3::zeros(), x].map(pinv), [Matrix3::zeros(); 2]);
    }

    // The trace is 2, twice the greatest eigenvalue: the cutoff is 2e-9. An eigenvalue is good to a few
    // eps, 1e-7 of l.
    #[test]
    fn an_eigenvalue_is_dropped_up_to_1e_9_of_the_trace() {
        for (l, inverse) in [(1.9e-9, 0.0), (2.1e-9, 1.0 / 2.1e-9)] {
            let x = Matrix3::from_diagonal(&Vector3::new(1.0, l, 1.0));
            assert_relative_eq!(pinv(x)[(1, 1)], inverse, max_relative = 1e-6);
        }
    }
}
