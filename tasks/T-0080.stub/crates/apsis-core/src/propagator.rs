//! Numerical propagation behind one interface (ADR 0006) with state-event location (ADR 0011).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::force::{ForceModel, Segment};
use crate::maneuver::Thrust;
use crate::state::CartesianState;
use nalgebra::Vector6;
use serde::{Deserialize, Serialize};
use std::marker::PhantomData;

/// Integration method; tolerances apply to every component of `[r; v]` in SI.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Method {
    /// Classical fixed-step Runge-Kutta 4.
    Rk4 {
        /// Step magnitude, s, whatever the direction.
        step: f64,
    },
    /// Dormand-Prince 5(4).
    Dopri5 {
        /// Relative tolerance.
        rtol: f64,
        /// Absolute tolerance, m and m/s.
        atol: f64,
    },
    /// Dormand-Prince 8(5,3).
    Dop853 {
        /// Relative tolerance.
        rtol: f64,
        /// Absolute tolerance, m and m/s.
        atol: f64,
    },
}

/// Integrator configuration.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Integrator {
    /// Method and its step control.
    pub method: Method,
    /// Most accepted steps a propagation may take.
    pub max_steps: usize,
}

/// Resumable integrator state.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Checkpoint {
    /// Seconds since the segment epoch.
    pub t: f64,
    /// `[r; v]` in the segment frame, m and m/s.
    pub y: Vector6<f64>,
    /// Next step size, s.
    pub h: f64,
}

/// Why a propagation failed.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum PropagationError {
    /// A step or tolerance not finite and positive, `max_steps == 0`, a non-finite `dt`, a mass not finite and
    /// positive, or a thrust whose mass flow or final mass is not finite and positive.
    #[error("invalid integrator configuration")]
    InvalidConfig,
    /// More than `max_steps` accepted steps would be needed.
    #[error("step budget exhausted")]
    MaxSteps,
    /// The step shrank below what f64 can advance, or the state became non-finite.
    #[error("step size underflow")]
    StepSizeUnderflow,
    /// Dense output or an event asked outside the last accepted step, or before any.
    #[error("time outside the last accepted step")]
    OutsideStep,
}

type Res<T> = Result<T, PropagationError>;

/// A scalar function of time and state whose sign change is an event.
pub trait EventFunction: Send + Sync {
    /// Value at `s.epoch + t` s for y = [r; v] in `s.frame`.
    fn value(&self, s: &Segment, t: f64, y: &Vector6<f64>) -> f64;

    /// Longest interval, s, over which one sign change of the value can be trusted; [`Propagator::locate`]
    /// samples the dense output at most this far apart. Infinite by default: the step ends only.
    fn max_check(&self) -> f64 {
        f64::INFINITY
    }
}

/// State `dt` seconds after `state` (negative goes backwards), in its frame, under the summed `forces`.
pub fn propagate(
    state: &CartesianState,
    mass: f64,
    thrust: Option<Thrust>,
    forces: &[Box<dyn ForceModel>],
    integrator: &Integrator,
    dt: f64,
) -> Res<CartesianState> {
    unimplemented!()
}

/// Step-by-step propagation of one segment, with dense output over the last accepted step.
pub struct Propagator<'a>(PhantomData<&'a ()>);

impl<'a> Propagator<'a> {
    /// Starts a segment at `state` that ends `dt` seconds later (negative goes backwards).
    pub fn new(
        state: &CartesianState,
        mass: f64,
        thrust: Option<Thrust>,
        forces: &'a [Box<dyn ForceModel>],
        integrator: &Integrator,
        dt: f64,
    ) -> Res<Self> {
        unimplemented!()
    }

    /// Resumes, from a [`Propagator::checkpoint`], the segment from `segment` to `dt` seconds after it.
    /// The step budget counts afresh.
    pub fn restore(
        segment: Segment,
        forces: &'a [Box<dyn ForceModel>],
        integrator: &Integrator,
        dt: f64,
        at: Checkpoint,
    ) -> Res<Self> {
        unimplemented!()
    }

    /// Takes one accepted step; `true` once the segment has reached `dt`, exactly.
    pub fn step(&mut self) -> Res<bool> {
        unimplemented!()
    }

    /// `[r; v]` at `t` seconds since the segment epoch, within the last accepted step.
    pub fn interpolate(&mut self, t: f64) -> Res<Vector6<f64>> {
        unimplemented!()
    }

    /// Every sign change of `g` within the last accepted step, in the direction of propagation: the time, s
    /// since the segment epoch, and whether `g` rises (from negative; `false` from positive). The step is
    /// cut into equal parts no longer than `g.max_check()`, `g` is read at their ends (the step ends as
    /// accepted, the others from the dense output), and each part with a sign change is bisected to f64
    /// resolution: its time is the first at which `g` is zero or has the sign it has at that part's end.
    /// A part has none when `g` is zero at its start, crosses an even number of times inside it, or is NaN
    /// at either end. Empty without a sign change. Observing does not disturb the integrator; a crossing
    /// that changes the dynamics restarts the segment at the root (ADR 0011, 0021).
    pub fn locate(&mut self, g: &dyn EventFunction) -> Res<Vec<(f64, bool)>> {
        unimplemented!()
    }

    /// The (t, y, h) to [`Propagator::restore`] from.
    #[must_use]
    pub fn checkpoint(&self) -> Checkpoint {
        unimplemented!()
    }

    /// State at the segment epoch plus the time reached, in the segment frame.
    #[must_use]
    pub fn state(&self) -> CartesianState {
        unimplemented!()
    }
}
