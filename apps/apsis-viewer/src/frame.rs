//! The frames a viewport shows a run in (ADR 0059 item 3). The turns and the places are the engine's; what it publishes
//! no axes for has no frame here.

use apsis_core::maneuver::rtn_to_inertial;
use apsis_core::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

use crate::body::Pose;
use crate::interpolate::Drawn;
use crate::recording::Recording;

/// What a viewport's axes are fixed to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Frame {
    /// The run's own axes, about the central body's centre.
    Inertial,
    /// The central body's axes, about its centre.
    Fixed,
    /// Radial, along-track and normal of the spacecraft of this id, about it.
    Rtn(usize),
}

/// A frame at one epoch, seen from the run's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axes {
    /// Its origin, m, and how that moves, m/s.
    origin: Vector3<f64>,
    velocity: Vector3<f64>,
    /// From the run's axes to its own.
    turn: Rotation3<f64>,
    /// Of its axes against the run's, in the run's, rad/s.
    rate: Vector3<f64>,
}

impl Axes {
    /// The place in the frame, m, of the point `p` of the run's.
    #[must_use]
    pub fn point(&self, p: &Vector3<f64>) -> Vector3<f64> {
        self.turn * (p - self.origin)
    }

    /// The direction `d` of the run's axes in the frame's.
    #[must_use]
    pub fn direction(&self, d: &Vector3<f64>) -> Vector3<f64> {
        self.turn * d
    }

    /// The inverse of [`Axes::direction`].
    #[must_use]
    pub fn undirection(&self, d: &Vector3<f64>) -> Vector3<f64> {
        self.turn.inverse() * d
    }

    /// The velocity against the frame, m/s, of what is at `p` with `v` in the run's.
    #[must_use]
    pub fn velocity(&self, p: &Vector3<f64>, v: &Vector3<f64>) -> Vector3<f64> {
        self.turn * (v - self.velocity - self.rate.cross(&(p - self.origin)))
    }

    /// How far the axes turn from here to `other`, rad.
    #[must_use]
    pub fn turned(&self, other: &Self) -> f64 {
        self.turn.angle_to(&other.turn)
    }

    /// The central body, as `pose` has it in the run's frame.
    #[must_use]
    pub fn pose(&self, pose: &Pose) -> Pose {
        let turn = UnitQuaternion::from_rotation_matrix(&self.turn);
        Pose {
            centre: self.point(&pose.centre),
            attitude: pose.attitude.map(|attitude| turn * attitude),
            sun: pose.sun.map(|sun| self.direction(&sun)),
        }
    }

    /// Every spacecraft of `world`, which is in the run's frame.
    #[must_use]
    pub fn drawn(&self, world: &[Drawn]) -> Vec<Drawn> {
        let turn = UnitQuaternion::from_rotation_matrix(&self.turn);
        let craft = world.iter().map(|d| Drawn {
            position: self.point(&d.position),
            velocity: self.velocity(&d.position, &d.velocity),
            attitude: d.attitude.map(|attitude| turn * attitude),
            ..d.clone()
        });
        craft.collect()
    }
}

/// The columns R, T and N of `own` in the run's axes; `None` where they are not defined.
#[must_use]
pub fn rtn(run: &Recording, own: &Drawn) -> Option<Matrix3<f64>> {
    let (position, velocity) = (own.position, own.velocity);
    // The conversion reads neither the epoch nor the frame.
    let state = CartesianState { epoch: run.span().0, frame: run.frame, position, velocity };
    rtn_to_inertial(&state).ok()
}

impl Frame {
    /// Why `run` cannot be seen in it; `None` when it can.
    #[must_use]
    pub fn absent(self, run: &Recording) -> Option<String> {
        let (start, end) = run.span();
        match self {
            Self::Fixed if [start, end].iter().any(|at| run.body.fixed(*at).is_none()) => {
                Some(format!("not computed: {}", run.body.unfixed()))
            }
            Self::Rtn(id) if id >= run.names.len() => {
                Some("not computed: no such spacecraft in this run".to_owned())
            }
            _ => None,
        }
    }

    /// The frames of `run`, those it can be seen in.
    pub fn offered(run: &Recording) -> impl Iterator<Item = Self> + use<> {
        let fixed = Self::Fixed.absent(run).is_none().then_some(Self::Fixed);
        [Self::Inertial].into_iter().chain(fixed).chain((0..run.names.len()).map(Self::Rtn))
    }

    /// Its name.
    #[must_use]
    pub fn name(self, run: &Recording) -> String {
        match self {
            Self::Inertial => format!("{} inertial, {}", run.body.name, run.axes()),
            Self::Fixed => format!("{}-fixed, ITRF93 axes", run.body.name),
            Self::Rtn(id) => format!("RTN of {}", run.names[id]),
        }
    }

    /// The names of its axes.
    #[must_use]
    pub fn axes_names(self) -> [&'static str; 3] {
        if let Self::Rtn(_) = self { ["R", "T", "N"] } else { ["x", "y", "z"] }
    }

    /// Every spacecraft of `run` at `at` in the frame, by id.
    #[must_use]
    pub fn drawn(self, run: &Recording, at: Epoch) -> Vec<Drawn> {
        let world = run.at(at);
        self.axes(run, at, &world).drawn(&world)
    }

    /// The frame at `at`, when the spacecraft are as in `world`, in the run's frame; not a number, so that nothing is
    /// drawn, where it is not defined.
    #[must_use]
    pub fn axes(self, run: &Recording, at: Epoch, world: &[Drawn]) -> Axes {
        let zero = Vector3::zeros();
        let still = Axes { origin: zero, velocity: zero, turn: Rotation3::identity(), rate: zero };
        let nowhere = Axes { origin: Vector3::repeat(f64::NAN), ..still };
        match self {
            Self::Inertial => still,
            Self::Fixed => run.body.fixed(at).map_or(nowhere, |(to_run, rate)| Axes {
                turn: to_run.inverse(),
                rate,
                ..still
            }),
            Self::Rtn(id) => rtn(run, &world[id]).map_or(nowhere, |columns| {
                let Drawn { position, velocity, .. } = world[id];
                Axes {
                    origin: position,
                    velocity,
                    turn: Rotation3::from_matrix_unchecked(columns.transpose()),
                    // Of the orbit about its normal: what turns the orbit's plane is left out, so a velocity against
                    // these axes is for the smoothness of a line and no value to show.
                    rate: position.cross(&velocity) / position.norm_squared(),
                }
            }),
        }
    }
}
