//! Numerical propagation behind one interface (ADR 0006) on `differential-equations` (ADR 0002), with
//! state-event location (ADR 0011, 0021) and steps that end on a force's edges (ADR 0028).
//!
//! The crate's `step` never stops at the end time, so [`Propagator::step`] cuts the last step as Hairer's DOP853
//! does: a step that would end within 1 % of `dt` goes to `dt` instead. The crate then sets its time to
//! `t + (dt - t)`, which can miss `dt` by an ulp, so the propagator keeps its own time.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::force::{ForceModel, Segment};
use crate::maneuver::{Axes, Thrust, rtn_columns};
use crate::state::CartesianState;
use PropagationError as E;
use differential_equations::interpolate::Interpolation;
use differential_equations::methods::{ExplicitRungeKutta as Erk, Ordinary};
use differential_equations::ode::{ODE, OrdinaryNumericalMethod as Ode};
use hifitime::Unit;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::cell::OnceCell;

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
    /// positive, or a thrust whose mass flow is not finite and positive or that drains the mass within `dt`.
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

/// The sign changes of `g` on [`t0`, `t1`], found as [`Propagator::locate`] finds them (parts of at most
/// `max_check`, then bisection to adjacent `f64`): each root with whether `g` rises there (ADR 0033).
pub fn roots(
    t0: f64,
    t1: f64,
    max_check: f64,
    g: impl FnMut(f64) -> Result<f64, PropagationError>,
) -> Result<Vec<(f64, bool)>, PropagationError> {
    unimplemented!()
}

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
    let mut p = Propagator::new(state, mass, thrust, forces, integrator, dt)?;
    while !p.step()? {}
    Ok(p.state())
}

struct Rhs<'a> {
    forces: &'a [Box<dyn ForceModel>],
    segment: Segment,
}

impl ODE<f64, Vector6<f64>> for Rhs<'_> {
    fn diff(&self, t: f64, y: &Vector6<f64>, dydt: &mut Vector6<f64>) {
        let mut a = Vector3::zeros();
        for f in self.forces {
            f.accelerate(&self.segment, t, y, &mut a);
        }
        if let Some(th) = self.segment.thrust {
            let force = match th.axes {
                Axes::Inertial => th.force,
                Axes::Rtn => {
                    rtn_columns(&y.fixed_rows::<3>(0).into(), &y.fixed_rows::<3>(3).into())
                        .map_or(Vector3::repeat(f64::NAN), |m| m * th.force)
                }
            };
            a += force / self.segment.mass_at(t);
        }
        dydt.fixed_rows_mut::<3>(0).copy_from(&y.fixed_rows::<3>(3));
        dydt.fixed_rows_mut::<3>(3).copy_from(&a);
    }
}

/// The crate's step API with the ODE fixed, so the three methods share one `dyn` type. Configuration is
/// validated before `init`, so every crate error is numerical.
trait Stepper {
    /// Starts at (t0, y0) towards `tf` with a first step `|h|`, cut to `|tf - t0|`, or one the crate
    /// chooses for 0; the first step size.
    fn init(&mut self, rhs: &Rhs, t0: f64, tf: f64, y0: &Vector6<f64>, h: f64) -> Res<f64>;
    /// One attempt with step `h`; (t, y, next h) after it, `t` unchanged if rejected.
    fn step(&mut self, rhs: &Rhs, h: f64) -> Res<Checkpoint>;
    /// Dense output over the last step, which the caller says spans `[t0, t1]`.
    fn interpolate(&mut self, t: f64, span: [f64; 2]) -> Res<Vector6<f64>>;
}

impl<F, const O: usize, const S: usize, const I: usize> Stepper
    for Erk<Ordinary, F, f64, Vector6<f64>, O, S, I>
where
    Self: Ode<f64, Vector6<f64>> + Interpolation<f64, Vector6<f64>>,
{
    fn init(&mut self, rhs: &Rhs, t0: f64, tf: f64, y0: &Vector6<f64>, h: f64) -> Res<f64> {
        // The crate starts with its stored `h0` and rejects one longer than the interval, so a restart
        // late in a segment sets it from the checkpoint, never from an earlier start.
        self.h0 = h.abs().min((tf - t0).abs()).copysign(tf - t0);
        Ode::init(self, rhs, t0, tf, y0).map_err(|_| E::StepSizeUnderflow)?;
        Ok(self.h())
    }
    fn step(&mut self, rhs: &Rhs, h: f64) -> Res<Checkpoint> {
        self.set_h(h);
        Ode::step(self, rhs).map_err(|_| E::StepSizeUnderflow)?;
        Ok(Checkpoint { t: self.t(), y: *self.y(), h: self.h() })
    }
    fn interpolate(&mut self, t: f64, [t0, t1]: [f64; 2]) -> Res<Vector6<f64>> {
        // The crate's step spans [lo, hi], empty before the first; it may end an ulp off `t1` (module doc) and
        // start after `t0`, where a step carried across an edge restarts.
        let (start, end) = (self.t_prev(), self.t());
        let (lo, hi) = (start.min(end), start.max(end));
        if lo >= hi || !(t0.min(t1)..=t0.max(t1)).contains(&t) {
            return Err(E::OutsideStep);
        }
        Interpolation::interpolate(self, t.clamp(lo, hi)).map_err(|_| E::OutsideStep)
    }
}

/// Step-by-step propagation of one segment, with dense output over the last accepted step.
pub struct Propagator<'a> {
    rhs: Rhs<'a>,
    method: Box<dyn Stepper>,
    end: f64,
    /// The crate's state, except that `t` is exactly `end` after the last step and `h` after an edge is
    /// the discarded step's proposal.
    at: Checkpoint,
    /// `at` before the last accepted step; `None` before the first.
    start: Option<Checkpoint>,
    steps_left: usize,
    /// Where `at` carried across an edge is: the next step starts the method afresh there (`carry`).
    restart: Option<Checkpoint>,
}

/// An edge this close after a step's start, s, is not cut, nor one this close before the segment's end, whose
/// last step would fall under the crate's `1e-14` of the step before it (ADR 0028).
const EDGE_MARGIN: f64 = 1e-3;

/// A step whose start is this close, s, before an edge starts on its far side instead (`carry`): wide enough for
/// a step retaken to an edge, which ends within ulps of it, and narrow enough that the gap costs nothing.
const CARRY: f64 = 1e-6;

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
        let segment = Segment { epoch: state.epoch, frame: state.frame, mass, thrust };
        let at = Checkpoint { t: 0.0, y: state.to_vector(), h: 0.0 };
        Self::restore(segment, forces, integrator, dt, at)
    }

    /// Resumes, from a [`Propagator::checkpoint`], the segment from `segment` to `dt` seconds after it.
    /// The step budget counts afresh.
    pub fn restore(
        segment: Segment,
        forces: &'a [Box<dyn ForceModel>],
        integrator: &Integrator,
        dt: f64,
        mut at: Checkpoint,
    ) -> Res<Self> {
        let n = usize::MAX;
        let (control, h, mut method): ([f64; 2], f64, Box<dyn Stepper>) = match integrator.method {
            Method::Rk4 { step } => ([step; 2], step, Box::new(Erk::rk4(step).max_steps(n))),
            Method::Dopri5 { rtol, atol } => {
                ([rtol, atol], at.h, Box::new(Erk::dopri5().rtol(rtol).atol(atol).max_steps(n)))
