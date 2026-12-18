//! Sampled attitude control with reaction wheels and thruster couples: data types (ADR 0053).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::access::Station;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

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

/// What `Controller::command` reads at one sample (ADR 0053, "Amendment: the controller").
pub struct Sample<'a> {
    /// The spacecraft's segment.
    pub segment: &'a crate::force::Segment,
    /// The sample's time t_k, s since the segment epoch.
    pub t: f64,
    /// [r; v] in the segment's frame, m and m/s.
    pub y: &'a nalgebra::Vector6<f64>,
    /// The true attitude.
    pub truth: &'a crate::attitude::Attitude,
    /// The mode in force, if the spacecraft has subsystems.
    pub mode: Option<&'a crate::subsystem::Mode>,
    /// Six standard normals of this sample: attitude noise on body x, y, z, then rate noise.
    pub z: &'a [f64; 6],
    /// Failed actuators: bit i wheel i, bit 8 + j couple j.
    pub out: u32,
    /// The command held over the sample before this one; zero at the first.
    pub held: Command,
}

/// The flight software of one spacecraft: checked configuration, laws and allocation.
pub struct Controller {
    ephemeris: std::sync::Arc<crate::ephemeris::Ephemeris>,
    control: Control,
    spin: Matrix3<f64>,
}

impl Controller {
    /// Checks `c` against `m` (the amendment's step 1).
    pub fn new(
        ephemeris: std::sync::Arc<crate::ephemeris::Ephemeris>,
        c: Control,
        m: &crate::attitude::MassProperties,
    ) -> Result<Self, ControlError> {
        unimplemented!()
    }

    /// The command of the sample at `at.t` and the pointing error, rad; advances `state` to that sample.
    pub fn command(&self, at: &Sample, state: &mut ControlState) -> (Command, f64) {
        unimplemented!()
    }

    /// The loads of `c` over the piece from `from`, s since the segment epoch, to `until` or the first pulse
    /// end before it; `sample` is the command's t_k and `s` the state there.
    pub fn drive(&self, sample: f64, c: &Command, s: &ControlState, from: f64, until: f64) -> Drive {
        unimplemented!()
    }
}
