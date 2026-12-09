//! Numerical propagation behind one interface (ADR 0006) on `differential-equations` (ADR 0002), with
//! state-event location (ADR 0011, 0021).
//!
//! The crate's `step` never stops at the end time, so [`Propagator::step`] cuts the last step as Hairer's DOP853
//! does: a step that would end within 1 % of `dt` goes to `dt` instead. The crate then sets its time to
//! `t + (dt - t)`, which can miss `dt` by an ulp, so the propagator keeps its own time.

use crate::force::{ForceModel, Segment};
use crate::maneuver::{Axes, Thrust, rtn_columns};
use crate::state::CartesianState;
use PropagationError as E;
use differential_equations::interpolate::Interpolation;
use differential_equations::methods::ExplicitRungeKutta as Erk;
use differential_equations::ode::{ODE, OrdinaryNumericalMethod as Ode};
use hifitime::Unit;
use nalgebra::{Vector3, Vector6};
use serde::{Deserialize, Serialize};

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
    /// Starts at (t0, y0) towards `tf`; the first step size.
    fn init(&mut self, rhs: &Rhs, t0: f64, tf: f64, y0: &Vector6<f64>) -> Res<f64>;
    /// One attempt with step `h`; (t, y, next h) after it, `t` unchanged if rejected.
    fn step(&mut self, rhs: &Rhs, h: f64) -> Res<Checkpoint>;
    /// Dense output over the last step, which the caller says ends at `t1`.
    fn interpolate(&mut self, t: f64, t1: f64) -> Res<Vector6<f64>>;
}

impl<M: Ode<f64, Vector6<f64>> + Interpolation<f64, Vector6<f64>>> Stepper for M {
    fn init(&mut self, rhs: &Rhs, t0: f64, tf: f64, y0: &Vector6<f64>) -> Res<f64> {
        Ode::init(self, rhs, t0, tf, y0).map_err(|_| E::StepSizeUnderflow)?;
        Ok(self.h())
    }
    fn step(&mut self, rhs: &Rhs, h: f64) -> Res<Checkpoint> {
        self.set_h(h);
        Ode::step(self, rhs).map_err(|_| E::StepSizeUnderflow)?;
        Ok(Checkpoint { t: self.t(), y: *self.y(), h: self.h() })
    }
    fn interpolate(&mut self, t: f64, t1: f64) -> Res<Vector6<f64>> {
        // The crate's step spans [lo, hi], empty before the first; it may end an ulp off `t1` (module doc).
        let (t0, end) = (self.t_prev(), self.t());
        let (lo, hi) = (t0.min(end), t0.max(end));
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
    /// The crate's state, except that `t` is exactly `end` after the last step.
    at: Checkpoint,
    /// `at` before the last accepted step; `None` before the first.
    start: Option<Checkpoint>,
    steps_left: usize,
}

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
        let rem = dt - at.t;
        // The crate rejects a first step longer than the interval; `step` cuts a longer one anyway.
        // An adaptive `h` of 0 lets the crate choose the first step.
        let h0 = |h: f64| h.abs().min(rem.abs()).copysign(rem);
        let (h, n) = (h0(at.h), usize::MAX);
        let (control, mut method): ([f64; 2], Box<dyn Stepper>) = match integrator.method {
            Method::Rk4 { step } => ([step; 2], Box::new(Erk::rk4(h0(step)).max_steps(n))),
            Method::Dopri5 { rtol, atol } => {
                ([rtol, atol], Box::new(Erk::dopri5().rtol(rtol).atol(atol).h0(h).max_steps(n)))
            }
            Method::Dop853 { rtol, atol } => {
                ([rtol, atol], Box::new(Erk::dop853().rtol(rtol).atol(atol).h0(h).max_steps(n)))
            }
        };
        let valid = control.iter().all(|x| x.is_finite() && *x > 0.0)
            && dt.is_finite()
            && segment.mass.is_finite()
            && segment.mass > 0.0
            && segment.thrust.is_none_or(|th| {
                let (flow, end) = (th.mass_flow(), segment.mass_at(dt));
                flow.is_finite() && flow > 0.0 && end.is_finite() && end > 0.0
            });
        if !valid || integrator.max_steps == 0 {
            return Err(E::InvalidConfig);
        }
        let rhs = Rhs { forces, segment };
        if rem != 0.0 {
            at.h = method.init(&rhs, at.t, dt, &at.y)?;
        }
        Ok(Self { rhs, method, end: dt, at, start: None, steps_left: integrator.max_steps })
    }

    /// Takes one accepted step; `true` once the segment has reached `dt`, exactly.
    #[expect(clippy::float_cmp, reason = "landing on dt and advancing t are bit-exact conditions")]
    pub fn step(&mut self) -> Res<bool> {
        let (t, mut h) = (self.at.t, self.at.h);
        if t == self.end {
            return Ok(true);
        }
        if self.steps_left == 0 {
            return Err(E::MaxSteps);
        }
        loop {
            let last = (t + 1.01 * h - self.end) * h.signum() > 0.0;
            let try_h = if last { self.end - t } else { h };
            if t + try_h == t {
                return Err(E::StepSizeUnderflow);
            }
            let at = self.method.step(&self.rhs, try_h)?;
            if at.t != t {
                if !at.y.iter().all(|x| x.is_finite()) {
                    return Err(E::StepSizeUnderflow);
                }
                self.steps_left -= 1;
                self.start = Some(self.at);
                self.at = Checkpoint { t: if last { self.end } else { at.t }, ..at };
                return Ok(last);
            }
            h = at.h;
        }
    }

    /// `[r; v]` at `t` seconds since the segment epoch, within the last accepted step.
    pub fn interpolate(&mut self, t: f64) -> Res<Vector6<f64>> {
        self.method.interpolate(t, self.at.t)
    }

    /// Every sign change of `g` within the last accepted step, in the direction of propagation: the time, s
    /// since the segment epoch, and whether `g` rises (from negative; `false` from positive). The step is
    /// cut into equal parts no longer than `g.max_check()`, `g` is read at their ends (the step ends as
    /// accepted, the others from the dense output), and each part with a sign change is bisected to f64
    /// resolution: its time is the first at which `g` is zero or has the sign it has at that part's end.
    /// A part has none when `g` is zero at its start, crosses an even number of times inside it, or is NaN
    /// at either end. Empty without a sign change. Observing does not disturb the integrator; a crossing
    /// that changes the dynamics restarts the segment at the root (ADR 0011, 0021).
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "saturates")]
    pub fn locate(&mut self, g: &dyn EventFunction) -> Res<Vec<(f64, bool)>> {
        let (start, s, c) = (self.start.ok_or(E::OutsideStep)?, self.rhs.segment, g.max_check());
        let (t0, t1) = (start.t, self.at.t);
        let n = if c > 0.0 { ((t1 - t0).abs() / c).ceil() as usize } else { 1 }.max(1);
        let (mut near, mut roots) = ((t0, g.value(&s, t0, &start.y)), Vec::new());
        for k in 1..=n {
            let t = if k == n { t1 } else { t0 + k as f64 * (t1 - t0) / n as f64 };
            let y = if k == n { self.at.y } else { self.interpolate(t)? };
            let far = (t, g.value(&s, t, &y));
            if let Some(root) = self.bisect(g, [near, far])? {
                roots.push((root, near.1 < 0.0));
            }
            near = far;
        }
        Ok(roots)
    }

    /// [`Propagator::locate`] on one part from (t, g) at its start to (t, g) at its end.
    #[expect(clippy::float_cmp, reason = "zero values and adjacent f64 are bit-exact conditions")]
    fn bisect(&mut self, g: &dyn EventFunction, ends: [(f64, f64); 2]) -> Res<Option<f64>> {
        let ([(mut near_t, g0), (mut far_t, g1)], s) = (ends, self.rhs.segment);
        // NaN is never on the far side, so a NaN inside the bracket counts as the near side.
        let far = |v: f64| v == 0.0 || v.signum() == -g0.signum();
        if g0 == 0.0 || g0.is_nan() || !far(g1) {
            return Ok(None);
        }
        if g1 == 0.0 {
            return Ok(Some(far_t));
        }
        loop {
            let mid = f64::midpoint(near_t, far_t);
            if mid == near_t || mid == far_t {
                return Ok(Some(far_t));
            }
            if far(g.value(&s, mid, &self.interpolate(mid)?)) {
                far_t = mid;
            } else {
                near_t = mid;
            }
        }
    }

    /// The (t, y, h) to [`Propagator::restore`] from.
    #[must_use]
    pub fn checkpoint(&self) -> Checkpoint {
        self.at
    }

    /// State at the segment epoch plus the time reached, in the segment frame.
    #[must_use]
    pub fn state(&self) -> CartesianState {
        CartesianState {
            epoch: self.rhs.segment.epoch + self.at.t * Unit::Second,
            frame: self.rhs.segment.frame,
            position: self.at.y.fixed_rows::<3>(0).into(),
            velocity: self.at.y.fixed_rows::<3>(3).into(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::FrameId;
    use approx::assert_relative_eq;
    use hifitime::Epoch;

    /// Adds `k |r|^2 r`: non-finite for a non-finite `k`, blowing up in finite time for `k > 0`.
    struct Wild(f64);
    impl ForceModel for Wild {
        fn accelerate(&self, _: &Segment, _: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
            let r = y.fixed_rows::<3>(0);
            *a += r * (self.0 * r.norm_squared());
        }
    }

    /// `g(t)` from a plain function of time.
    struct OfT(fn(f64) -> f64);
    impl EventFunction for OfT {
        fn value(&self, _: &Segment, t: f64, _: &Vector6<f64>) -> f64 {
            self.0(t)
        }
    }

    fn leo() -> CartesianState {
        let (position, velocity) = (Vector3::new(7e6, 0.0, 0.0), Vector3::new(0.0, 7.5e3, 0.0));
        CartesianState {
            epoch: Epoch::from_et_seconds(0.0),
            frame: FrameId::EARTH_J2000,
            position,
            velocity,
        }
    }

    #[test]
    fn last_step_lands_on_dt_where_the_crate_misses_by_an_ulp() {
        let (s, i) = (leo(), Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 });
        for sign in [1.0, -1.0] {
            let (t0, dt) = (sign * 1.356820360829086, sign * 7.078345356144619);
            assert_ne!(t0 + (dt - t0), dt);
            let at = Checkpoint { t: t0, y: s.to_vector(), h: 0.0 };
            let segment = Segment { epoch: s.epoch, frame: s.frame, mass: 1.0, thrust: None };
            let mut p = Propagator::restore(segment, &[], &i, dt, at).unwrap();
            assert!(p.step().unwrap());
            assert_eq!(p.checkpoint().t, dt);
            // Free motion is linear, so RK4 is exact up to rounding.
            let want = at.y + Vector6::new(0.0, 7.5e3, 0.0, 0.0, 0.0, 0.0) * (dt - t0);
            assert_relative_eq!(p.interpolate(dt).unwrap(), want, max_relative = 1e-15);
            assert_relative_eq!(p.checkpoint().y, want, max_relative = 1e-15);
        }
    }

    #[test]
    fn only_a_step_ending_strictly_within_one_percent_of_dt_goes_to_dt() {
        let i = Integrator { method: Method::Rk4 { step: 100.0 }, max_steps: 1 };
        // A budget of one step succeeds only if the first step goes to dt. At 1.01 h exactly it does not.
        for (dt, want) in
            [(100.5, Ok(())), (1.01 * 100.0, Err(E::MaxSteps)), (-1.01 * 100.0, Err(E::MaxSteps))]
        {
            assert_eq!(propagate(&leo(), 1.0, None, &[], &i, dt).map(drop), want, "dt = {dt}");
        }
    }

    #[test]
    fn zero_at_the_step_end_is_the_step_end_unless_g0_is_nan() {
        let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 };
        // On the one step [0, 10]: a crossing at 5 before the zero at 10 must not be returned.
        let cases = [
            (OfT(|t| (t - 5.0) * (t - 10.0)), vec![(10.0, false)]),
            (OfT(|t| if t < 5.0 { f64::NAN } else { t - 10.0 }), vec![]),
        ];
        for (g, want) in cases {
            let mut p = Propagator::new(&leo(), 1.0, None, &[], &i, 10.0).unwrap();
            assert!(p.step().unwrap());
            assert_eq!(p.locate(&g), Ok(want));
        }
    }

    #[test]
    fn invalid_mass_is_invalid_config() {
        let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 10 };
        let s = leo();
        let cases = [(0.0, None), (-1.0, None), (f64::NAN, None), (f64::INFINITY, None)];
        for (mass, thrust) in cases {
            let segment = Segment { epoch: s.epoch, frame: s.frame, mass, thrust };
            let at = Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0 };
            let new = Propagator::new(&s, mass, thrust, &[], &i, 10.0);
            assert_eq!(new.map(drop), Err(E::InvalidConfig), "new, mass = {mass}");
            let restored = Propagator::restore(segment, &[], &i, 10.0, at);
            assert_eq!(restored.map(drop), Err(E::InvalidConfig), "restore, mass = {mass}");
        }
    }

    #[test]
    fn mass_does_not_change_a_point_mass_orbit() {
        let f: Vec<Box<dyn ForceModel>> =
            vec![Box::new(crate::force::PointMass { mu: 3.986004418e14 })];
        let i =
            Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 100_000 };
        let period = 2.0 * std::f64::consts::PI * (7e6_f64.powi(3) / 3.986004418e14).sqrt();
        let run = |m| propagate(&leo(), m, None, &f, &i, period).unwrap();
        assert_eq!(run(1.0), run(1000.0));
    }

    #[test]
    fn collapsing_step_is_an_underflow_error() {
        let (rtol, atol) = (1e-9, 1e-9);
        let methods = [
            Method::Rk4 { step: 1.0 },
            Method::Dopri5 { rtol, atol },
            Method::Dop853 { rtol, atol },
        ];
        // k = 1e-12 m^-2 s^-2 gives r'' = 49 r at r0 = 7e6 m: the solution blows up within 10 s.
        for k in [f64::NAN, f64::INFINITY, 1e-12] {
            let f: Vec<Box<dyn ForceModel>> = vec![Box::new(Wild(k))];
            for method in methods {
                let got = propagate(
                    &leo(),
                    1.0,
                    None,
                    &f,
                    &Integrator { method, max_steps: 1_000_000 },
                    10.0,
                );
                assert_eq!(got, Err(E::StepSizeUnderflow), "{method:?}, k = {k}");
            }
        }
    }
}
