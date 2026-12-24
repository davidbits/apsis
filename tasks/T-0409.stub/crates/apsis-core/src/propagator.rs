//! Numerical propagation behind one interface (ADR 0006) on `differential-equations` (ADR 0002), with
//! state-event location (ADR 0011, 0021) and steps that end on a force's edges (ADR 0028).
//!
//! The crate's `step` never stops at the end time, so [`Propagator::step`] cuts the last step as Hairer's DOP853
//! does: a step that would end within 1 % of `dt` goes to `dt` instead. The crate then sets its time to
//! `t + (dt - t)`, which can miss `dt` by an ulp, so the propagator keeps its own time.
//!
//! A checkpoint with a matrix integrates the state-transition matrix Phi = dy(t)/dy(origin) beside the state
//! (ADR 0036): dPhi/dt = [[0, I], [da/dr, da/dv]] Phi, the partials summed from [`ForceModel::partials`] and,
//! for thrust in RTN axes, central differences of its acceleration as [`difference`] takes them. The crate
//! sees a state of `len()` 6, so its error norm, first step and stiffness test read y alone, while its
//! element-wise arithmetic covers Phi: the steps, and every bit of t, y and h, are those of the run without.
//!
//! A checkpoint with an attitude integrates [q; w] after each orbit step (ADR 0049): a second stepper of the
//! same method, its own steps and its error norm over those 7 components, crosses the step on the orbit's
//! dense output, its ends the accepted states, and lands on the step's end as the orbit lands on `dt`. Its
//! right-hand side is q' = q (0, w) / 2 and Euler's I w' = L - w x I w in body axes, I = I(t) without a
//! rate-of-inertia term and L from [`ForceModel::torque`], in TT as the orbit. q stays unnormalised within a
//! segment; the torque and the readers take q / |q|. The orbit never reads the attitude, so its bits stay.
//!
//! A thrust in body axes is the exception: its segment is one system [r; v; q; w] (ADR 0049), one step size
//! and all 13 components in the error norm, the force q / |q| times [`Thrust::force`] at each evaluation and
//! the rotation as above; the thrust exerts no torque. Its dense output carries the orbit and the attitude.
//!
//! [`Propagator::drive`] advances a segment under the wheels and couples of a [`Drive`] (ADR 0053). Their loads
//! enter Euler's equation, J' w' = L + C - U - w x (J' w + H), J' = I(t) - S, H(t) in closed form (S `spin`, H
//! `momentum`, U `torque`, C `couples`), and cut the attitude's steps, or a joint segment's, never the orbit's.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::attitude::Attitude;
use crate::control::Drive;
use crate::force::{ForceModel, Segment, difference};
use crate::frame::FrameId;
use crate::maneuver::{Axes, Thrust, rtn_columns};
use crate::state::CartesianState;
use crate::time::tt_rate;
use PropagationError as E;
use differential_equations::interpolate::Interpolation;
use differential_equations::methods::{ExplicitRungeKutta as Erk, Ordinary};
use differential_equations::ode::{ODE, OrdinaryNumericalMethod as Ode};
use differential_equations::traits::State;
use hifitime::Unit;
use nalgebra::{
    Matrix3, Matrix3x6, Matrix6, Quaternion, SVector, UnitQuaternion, Vector3, Vector6,
};
use serde::{Deserialize, Serialize};
use std::cell::{OnceCell, RefCell};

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

impl Method {
    /// The step after one cut to a drive's end or an edge, `before` proposed ahead of the cut and `after` by the cut
    /// step: the configured one if fixed, as `restore` sets it, else the longer, so a short piece does not shorten
    /// the next.
    fn kept(self, before: f64, after: f64) -> f64 {
        match self {
            Self::Rk4 { step } => step,
            Self::Dopri5 { .. } | Self::Dop853 { .. } => before.abs().max(after.abs()),
        }
    }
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
    /// dy(t)/dy(segment origin), integrated beside the state iff `Some` (ADR 0036).
    pub phi: Option<Matrix6<f64>>,
    /// The attitude integrated beside the state iff `Some` (ADR 0049).
    pub attitude: Option<RawAttitude>,
}

/// Attitude state at a [`Checkpoint`]'s `t`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RawAttitude {
    /// Body to frame, not normalised: readers use q / |q|.
    pub q: Quaternion<f64>,
    /// Angular velocity of the body in body axes, rad/s.
    pub rate: Vector3<f64>,
    /// The attitude stepper's next step, s.
    pub h: f64,
}

impl RawAttitude {
    fn normalised(self) -> Attitude {
        Attitude { orientation: UnitQuaternion::from_quaternion(self.q), rate: self.rate }
    }
}

/// Why a propagation failed.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum PropagationError {
    /// A step or tolerance not finite and positive, `max_steps == 0`, a non-finite `dt`, a mass not finite and
    /// positive, a thrust whose mass flow is not finite and positive or that drains the mass within `dt`, or
    /// an attitude without an inertia or an inertia without an attitude, or a thrust in body axes without an
    /// attitude or with Phi, or a drive without an attitude, backward or not of positive length.
    #[error("invalid integrator configuration")]
    InvalidConfig,
    /// More than `max_steps` accepted steps would be needed.
    #[error("step budget exhausted")]
    MaxSteps,
    /// The step shrank below what f64 can advance, or the state became non-finite.
    #[error("step size underflow")]
    StepSizeUnderflow,
    /// Dense output or an event asked outside the last accepted step, or before any; a drive that does not start at
    /// the attitude's time, or a step while the attitude is behind the orbit.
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
    let found = Propagator::brackets(t0, t1, max_check, g)?;
    Ok(found.into_iter().map(|(_, far, rises)| (far, rises)).collect())
}

/// One stretch of [t0, t1] between consecutive cuts of [`pieces`], on which a margin keeps its sign.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    /// Start, s: `t0` or a time [`roots`] returns.
    pub from: f64,
    /// End, s: the next piece's `from`, or `t1`.
    pub to: f64,
    /// Where `value` was taken, s: `from` without `least`; with it, where `g` is least on the piece.
    pub at: f64,
    /// g(`at`) in the margin's unit: of the piece's sign without `least`; with it, the piece's least.
    pub value: f64,
}

/// [`t0`, `t1`] cut at the sign changes of `g` that [`roots`] finds, in order. With `least`, each piece's least
/// sample (its ends and the part ends [`roots`] reads inside), or if lower the middle of a golden-section bracket
/// under 1e-3 s between that sample's neighbours: |g''| 1.25e-7 s^2 above a least unimodal there (ADR 0054).
pub fn pieces(
    t0: f64,
    t1: f64,
    max_check: f64,
    least: bool,
    mut g: impl FnMut(f64) -> Result<f64, PropagationError>,
) -> Result<Vec<Piece>, PropagationError> {
    let cuts = Propagator::brackets(t0, t1, max_check, &mut g)?;
    let at = cuts.iter().map(|c| c.1);
    std::iter::once(t0)
        .chain(at.clone())
        .zip(at.chain([t1]))
        .map(|(from, to)| {
            let inside = parts(t0, t1, max_check).filter(|&t| (t - from) * (to - t) > 0.0);
            let (at, value) =
                if least { lowest(&mut g, from, inside.chain([to]))? } else { (from, g(from)?) };
            Ok(Piece { from, to, at, value })
        })
        .collect()
}

/// The ends of [`roots`]' equal parts of [`t0`, `t1`], in order: fewest no longer than a positive `c`, last `t1`.
#[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "saturates")]
fn parts(t0: f64, t1: f64, c: f64) -> impl Iterator<Item = f64> {
    let n = if c > 0.0 { ((t1 - t0).abs() / c).ceil() as usize } else { 1 }.max(1);
    (1..=n).map(move |k| if k == n { t1 } else { t0 + k as f64 * (t1 - t0) / n as f64 })
}

/// [`pieces`]' least of `g` over `from`, then `ts` in order.
fn lowest(
    g: &mut impl FnMut(f64) -> Res<f64>,
    from: f64,
    ts: impl Iterator<Item = f64>,
) -> Res<(f64, f64)> {
    let mut read = |t: f64| g(t).map(|v| (t, v));
    let (mut near, mut a, mut best, mut b) = (from, from, read(from)?, None);
    for t in ts {
        let s = read(t)?;
        (a, best, b) = if s.1 < best.1 { (near, s, None) } else { (a, best, b.or(Some(t))) };
        near = t;
    }
    let mut b = b.unwrap_or(best.0);
    // Golden section on the bracket's width alone, so a flat g stops; `x` the inner point kept.
    let mut x = read(a + (b - a) * (5f64.sqrt() - 1.0) / 2.0)?;
    while (b - a).abs() >= 1e-3 {
        let y = read(a + b - x.0)?;
        let (u, v) = if (y.0 - x.0) * (b - a) > 0.0 { (x, y) } else { (y, x) };
        (a, b, x) = if u.1 < v.1 { (a, v.0, u) } else { (u.0, b, v) };
    }
    let m = read(f64::midpoint(a, b))?;
    Ok(if m.1 < best.1 { m } else { best })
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
    /// The segment epoch, s past J2000 ET, iff the segment is Earth-centred and so advances in TT; any other
    /// centre advances in ET (ADR 0043). Converted once, not at every evaluation.
    tt_epoch: Option<f64>,
    /// The orbit's y at a time of its last step, for the attitude; `None` outside an attitude's step.
    orbit: Option<&'a dyn Fn(f64) -> Vector6<f64>>,
    /// The loads of the wheels and couples; `None` on an undriven step.
    drive: Option<Drive>,
}

impl Rhs<'_> {
    /// dTT/dET at `t` s past the segment epoch; 1 for a segment advancing in ET.
    fn rate(&self, t: f64) -> f64 {
        self.tt_epoch.map_or(1.0, |et| tt_rate(et + t))
    }
}

/// Whether `s` is integrated as one system [r; v; q; w]: its thrust is in body axes.
fn joint(s: &Segment) -> bool {
    s.thrust.is_some_and(|th| th.axes == Axes::Body)
}

/// The segment's thrust as a force, so [`difference`] takes its partials; one in body axes turns by the
/// orientation, body to frame, which only the joint system has.
struct Engine(Option<UnitQuaternion<f64>>);

impl ForceModel for Engine {
    fn accelerate(&self, s: &Segment, t: f64, y: &Vector6<f64>, a: &mut Vector3<f64>) {
        if let Some(th) = s.thrust {
            let force = match th.axes {
                Axes::Inertial => th.force,
                Axes::Rtn => {
                    rtn_columns(&y.fixed_rows::<3>(0).into(), &y.fixed_rows::<3>(3).into())
                        .map_or(Vector3::repeat(f64::NAN), |m| m * th.force)
                }
                Axes::Body => match self.0 {
                    Some(q) => q * th.force,
                    None => unreachable!("Propagator::restore gives body axes the joint system"),
                },
            };
            *a += force / s.mass_at(t);
        }
    }
}

impl ODE<f64, Vector6<f64>> for Rhs<'_> {
    fn diff(&self, t: f64, y: &Vector6<f64>, dydt: &mut Vector6<f64>) {
        let mut a = Vector3::zeros();
        for f in self.forces {
            f.accelerate(&self.segment, t, y, &mut a);
        }
        // Tested here as well, so a coast makes no call at every stage.
        if self.segment.thrust.is_some() {
            Engine(None).accelerate(&self.segment, t, y, &mut a);
        }
        dydt.fixed_rows_mut::<3>(0).copy_from(&y.fixed_rows::<3>(3));
        dydt.fixed_rows_mut::<3>(3).copy_from(&a);
        *dydt *= self.rate(t);
    }
}

impl ODE<f64, Joint> for Rhs<'_> {
    fn diff(&self, t: f64, x: &Joint, dxdt: &mut Joint) {
        let (y, spin): (Vector6<f64>, Spin) =
            (x.fixed_rows::<6>(0).into(), x.fixed_rows::<7>(6).into());
        let body =
            UnitQuaternion::from_quaternion(Quaternion::from(spin.fixed_rows::<4>(0).into_owned()));
        let (orbit, mut a, mut ds) = (|_: f64| y, Vector3::zeros(), Spin::zeros());
        for f in self.forces {
            f.accelerate(&self.segment, t, &y, &mut a);
        }
        Engine(Some(body)).accelerate(&self.segment, t, &y, &mut a);
        // Unscaled: the rate multiplies all 13 once.
        Rhs { tt_epoch: None, orbit: Some(&orbit), ..*self }.diff(t, &spin, &mut ds);
        dxdt.fixed_rows_mut::<3>(0).copy_from(&y.fixed_rows::<3>(3));
        dxdt.fixed_rows_mut::<3>(3).copy_from(&a);
        dxdt.fixed_rows_mut::<7>(6).copy_from(&ds);
        *dxdt *= self.rate(t);
    }
}

impl ODE<f64, Variational> for Rhs<'_> {
    fn diff(&self, t: f64, x: &Variational, dxdt: &mut Variational) {
        // y' without the rate, which is computed once for y' and Phi'.
        Rhs { tt_epoch: None, ..*self }.diff(t, &x.y, &mut dxdt.y);
        let (s, mut jac, rate) = (&self.segment, Matrix3x6::zeros(), self.rate(t));
        for f in self.forces {
            f.partials(s, t, &x.y, &mut jac);
        }
        // Inertial thrust does not depend on the state; mass is closed form in t.
        if s.thrust.is_some_and(|th| th.axes == Axes::Rtn) {
            difference(&Engine(None), s, t, &x.y, true, &mut jac);
        }
        dxdt.phi.fixed_rows_mut::<3>(0).copy_from(&x.phi.fixed_rows::<3>(3));
        dxdt.phi.fixed_rows_mut::<3>(3).copy_from(&(jac * x.phi));
        dxdt.y *= rate;
        dxdt.phi *= rate;
    }
}

impl ODE<f64, Spin> for Rhs<'_> {
    fn diff(&self, t: f64, x: &Spin, dxdt: &mut Spin) {
        let (s, y) = (&self.segment, self.orbit.map_or(Vector6::repeat(f64::NAN), |f| f(t)));
        let q = Quaternion::from(x.fixed_rows::<4>(0).into_owned());
        let w = x.fixed_rows::<3>(4).into_owned();
        let (unit, mut l) = (UnitQuaternion::from_quaternion(q), Vector3::zeros());
        for f in self.forces {
            f.torque(s, t, &y, &unit, &mut l);
        }
        let euler = |i: Matrix3<f64>| match &self.drive {
            None => Some(i.try_inverse()? * (l - w.cross(&(i * w)))),
            Some(d) => {
                let (j, stored) = (i - d.spin, d.momentum + d.torque * (t - d.start));
                Some(j.try_inverse()? * (l + d.couples - d.torque - w.cross(&(j * w + stored))))
            }
        };
        let dw = s.inertia_at(t).and_then(euler).unwrap_or(Vector3::repeat(f64::NAN));
        dxdt.fixed_rows_mut::<4>(0).copy_from(&((q * Quaternion::from_imag(w)).coords * 0.5));
        dxdt.fixed_rows_mut::<3>(4).copy_from(&dw);
        *dxdt *= self.rate(t);
    }
}

/// [r; v] with Phi beside it. `len()` is 6 and the crate's norms loop to it, so they read y alone; its
/// arithmetic covers all 42 components, y first.
#[derive(Clone, Debug)]
struct Variational {
    y: Vector6<f64>,
    phi: Matrix6<f64>,
}

impl State<f64> for Variational {
    fn len(&self) -> usize {
        6
    }
    fn get_component(&self, i: usize) -> f64 {
        if i < 6 { self.y[i] } else { self.phi[i - 6] }
    }
    fn set_component(&mut self, i: usize, value: f64) {
        *(if i < 6 { &mut self.y[i] } else { &mut self.phi[i - 6] }) = value;
    }
    fn map_components_mut<F: FnMut(usize, &mut f64)>(&mut self, mut f: F) {
        self.y.iter_mut().chain(self.phi.iter_mut()).enumerate().for_each(|(i, x)| f(i, x));
    }
    fn zeros_like(&self) -> Self {
        Self::zeros()
    }
    fn zeros() -> Self {
        Self { y: Vector6::zeros(), phi: Matrix6::zeros() }
    }
    fn mul_add_assign(&mut self, alpha: f64, other: &Self) {
        self.add_scaled(alpha, other);
    }
    fn scale_mut(&mut self, alpha: f64) {
        self.scale_by(alpha);
    }
    // The crate's defaults, through `map_components_mut` and `get_component`, cost 84 % of a run with Phi;
    // these do the same operation per component, so give the same bits, on fixed-size arrays.
    fn add_scaled(&mut self, alpha: f64, other: &Self) -> &mut Self {
        self.y += other.y * alpha;
        self.phi += other.phi * alpha;
        self
    }
    fn scale_by(&mut self, alpha: f64) -> &mut Self {
        self.y *= alpha;
        self.phi *= alpha;
        self
    }
}

/// What the crate integrates: [r; v] alone, with Phi, or the attitude.
trait Point: State<f64> + 'static {
    fn of(c: &Checkpoint) -> Self;
    /// Writes into `c` what `of` reads.
    fn put(&self, c: &mut Checkpoint);
}

impl Point for Vector6<f64> {
    fn of(c: &Checkpoint) -> Self {
        c.y
    }
    fn put(&self, c: &mut Checkpoint) {
        c.y = *self;
    }
}

impl Point for Variational {
    /// `restore` integrates a [`Variational`] only for a checkpoint with a matrix.
    fn of(c: &Checkpoint) -> Self {
        Self { y: c.y, phi: c.phi.unwrap_or_default() }
    }
    fn put(&self, c: &mut Checkpoint) {
        (c.y, c.phi) = (self.y, Some(self.phi));
    }
}

/// [q coords; w], scalar last, w rad/s in body axes.
type Spin = SVector<f64, 7>;

impl Point for Spin {
    /// The stepper of a [`Spin`] starts only from a checkpoint with an attitude.
    fn of(c: &Checkpoint) -> Self {
        c.attitude.map_or_else(Self::zeros, |a| {
            Self::from_iterator(a.q.coords.iter().chain(&a.rate).copied())
        })
    }
    /// The attitude's `h` is NaN: the caller sets it.
    fn put(&self, c: &mut Checkpoint) {
        let (q, rate) =
            (self.fixed_rows::<4>(0).into_owned().into(), self.fixed_rows::<3>(4).into());
        c.attitude = Some(RawAttitude { q, rate, h: f64::NAN });
    }
}

/// [r; v; q coords; w], all 13 in the crate's norms: a segment with a thrust in body axes.
type Joint = SVector<f64, 13>;

impl Point for Joint {
    /// The stepper of a [`Joint`] starts only from a checkpoint with an attitude.
    fn of(c: &Checkpoint) -> Self {
        Self::from_iterator(c.y.iter().chain(&Spin::of(c)).copied())
    }
    /// The attitude's `h` is NaN: the caller sets it.
    fn put(&self, c: &mut Checkpoint) {
        c.y = self.fixed_rows::<6>(0).into();
        Spin::put(&self.fixed_rows::<7>(6).into(), c);
    }
}

/// The crate's step API with the ODE fixed, so the three methods share one `dyn` type. Configuration is
/// validated before `init`, so every crate error is numerical.
trait Stepper {
    /// Starts at (`at.t`, `at.y`, `at.phi`) towards `tf` with a first step `|h|`, cut to `|tf - at.t|`, or one
    /// the crate chooses for 0; the first step size.
    fn init(&mut self, rhs: &Rhs, at: &Checkpoint, tf: f64, h: f64) -> Res<f64>;
    /// One attempt with step `h`; (t, next h) after it, `t` unchanged if rejected. An accepted step writes
    /// its [`Point`] into `to`; a rejected one leaves `to` untouched. `StepSizeUnderflow` when the crate
    /// fails or an accepted point is not finite (y alone with Phi), `to` untouched then too. Writing in
    /// place spares copying a checkpoint, which has room for Phi.
    fn step(&mut self, rhs: &Rhs, h: f64, to: &mut Checkpoint) -> Res<[f64; 2]>;
    /// Dense output of the [`Point`], with h NaN, over the last step, which the caller says spans `[t0, t1]`.
    fn interpolate(&mut self, t: f64, span: [f64; 2]) -> Res<Checkpoint>;
}

impl<F, Y: Point, const O: usize, const S: usize, const I: usize> Stepper
    for Erk<Ordinary, F, f64, Y, O, S, I>
where
    Self: Ode<f64, Y> + Interpolation<f64, Y>,
    for<'r> Rhs<'r>: ODE<f64, Y>,
{
    fn init(&mut self, rhs: &Rhs, at: &Checkpoint, tf: f64, h: f64) -> Res<f64> {
        // The crate starts with its stored `h0` and rejects one longer than the interval, so a restart
        // late in a segment sets it from the checkpoint, never from an earlier start.
        self.h0 = h.abs().min((tf - at.t).abs()).copysign(tf - at.t);
        Ode::init(self, rhs, at.t, tf, &Y::of(at)).map_err(|_| E::StepSizeUnderflow)?;
        Ok(self.h())
    }
    #[expect(clippy::float_cmp, reason = "an accepted step moves t")]
    fn step(&mut self, rhs: &Rhs, h: f64, to: &mut Checkpoint) -> Res<[f64; 2]> {
        let t = self.t();
        self.set_h(h);
        Ode::step(self, rhs).map_err(|_| E::StepSizeUnderflow)?;
        if self.t() != t {
            let y = self.y();
            if !(0..y.len()).all(|i| y.get_component(i).is_finite()) {
                return Err(E::StepSizeUnderflow);
            }
            y.put(to);
        }
        Ok([self.t(), self.h()])
    }
    fn interpolate(&mut self, t: f64, [t0, t1]: [f64; 2]) -> Res<Checkpoint> {
        // The crate's step spans [lo, hi], empty before the first; it may end an ulp off `t1` (module doc) and
        // start after `t0`, where a step carried across an edge restarts.
        let (start, end) = (self.t_prev(), self.t());
        let (lo, hi) = (start.min(end), start.max(end));
        if lo >= hi || !(t0.min(t1)..=t0.max(t1)).contains(&t) {
            return Err(E::OutsideStep);
        }
        let x = Interpolation::interpolate(self, t.clamp(lo, hi)).map_err(|_| E::OutsideStep)?;
        let mut c = Checkpoint { t, y: Vector6::zeros(), h: f64::NAN, phi: None, attitude: None };
        x.put(&mut c);
        Ok(c)
    }
}

/// The crate's `method` on [`Point`] `Y`, without its own step budget.
fn stepper<Y: Point>(method: Method) -> Box<dyn Stepper>
where
    for<'r> Rhs<'r>: ODE<f64, Y>,
{
    let n = usize::MAX;
    match method {
        Method::Rk4 { step } => {
            Box::new(Erk::<Ordinary, _, f64, Y, _, _, _>::rk4(step).max_steps(n))
        }
        Method::Dopri5 { rtol, atol } => Box::new(
            Erk::<Ordinary, _, f64, Y, _, _, _>::dopri5().rtol(rtol).atol(atol).max_steps(n),
        ),
        Method::Dop853 { rtol, atol } => Box::new(
            Erk::<Ordinary, _, f64, Y, _, _, _>::dop853().rtol(rtol).atol(atol).max_steps(n),
        ),
    }
}

/// Step-by-step propagation of one segment, with dense output over the last accepted step.
pub struct Propagator<'a> {
    rhs: Rhs<'a>,
    method: Box<dyn Stepper>,
    /// What `stepper` builds `method` and `spin`'s from.
    config: Method,
    end: f64,
    /// The crate's state, except that `t` is exactly `end` after the last step and `h` after an edge is
    /// the discarded step's proposal. Boxed, as is `start`, so a step swaps the two rather than copy Phi's room.
    at: Box<Checkpoint>,
    /// `at` before the last accepted step, iff `started`, which only the swap that fills it sets: an
    /// `Option<Box<_>>` in its place takes 6 more instructions a step.
    start: Box<Checkpoint>,
    started: bool,
    steps_left: usize,
    /// Where `at` carried across an edge is: the next step starts the method afresh there (`carry`);
    /// boxed, as every step takes it.
    restart: Option<Box<Checkpoint>>,
    /// Whether a force has edges; without, a step searches for none.
    edged: bool,
    /// Iff the segment has an attitude, its stepper and its state at the start of each of its sub-steps
    /// across the last step, `h` the sub-step taken: cleared, not reallocated, at each step.
    spin: Option<(Box<dyn Stepper>, Vec<Checkpoint>)>,
    /// The drives that made those sub-steps, in order; none on an undriven step or in a joint segment.
    drives: Vec<Drive>,
    /// The attitude's t while a drive has left it before `at.t`; `at.attitude` is then the one there.
    behind: Option<f64>,
}

/// An edge this close after a step's start, s, is not cut, nor one this close before the segment's end, whose
/// last step would fall under the crate's `1e-14` of the step before it (ADR 0028).
const EDGE_MARGIN: f64 = 1e-3;

/// A step whose start is this close, s, before an edge starts on its far side instead (`carry`): wide enough for
/// a step retaken to an edge, which ends within ulps of it, and narrow enough that the gap costs nothing.
const CARRY: f64 = 1e-6;

/// A driven piece shorter than this, s, takes a new stepper: the crate's keeps its last step through `init` and
/// refuses one under 1e-14 of it, as from an edge an ulp before a sample to the sample. For steps up to 1e5 s, so
/// a joint piece may also be cut this close after its start.
const TINY: f64 = 1e-9;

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
        let segment = Segment {
            epoch: state.epoch,
            frame: state.frame,
            mass,
            thrust,
            drag: None,
            radiation: None,
            inertia: None,
            flight: None,
        };
        let at = Checkpoint { t: 0.0, y: state.to_vector(), h: 0.0, phi: None, attitude: None };
        Self::restore(segment, forces, integrator, dt, at)
    }

    /// Resumes, from a [`Propagator::checkpoint`], the segment from `segment` to `dt` seconds after it,
    /// integrating Phi iff `at.phi` is `Some` and the attitude iff `at.attitude` is, which needs
    /// `segment.inertia` and the other way round; a thrust in body axes needs the attitude and no Phi. The step
    /// budget counts afresh.
    pub fn restore(
        segment: Segment,
        forces: &'a [Box<dyn ForceModel>],
        integrator: &Integrator,
        dt: f64,
        mut at: Checkpoint,
    ) -> Res<Self> {
        let (control, h) = match integrator.method {
            Method::Rk4 { step } => ([step; 2], step),
            Method::Dopri5 { rtol, atol } | Method::Dop853 { rtol, atol } => ([rtol, atol], at.h),
        };
        let valid = control.iter().all(|x| x.is_finite() && *x > 0.0)
            && dt.is_finite()
            && segment.mass.is_finite()
            && segment.mass > 0.0
            && segment.thrust.is_none_or(|th| {
                let (flow, end) = (th.mass_flow(), segment.mass_at(dt));
                flow.is_finite() && flow > 0.0 && end.is_finite() && end > 0.0
            });
        let joint = joint(&segment);
        if !valid
            || integrator.max_steps == 0
            || at.attitude.is_some() != segment.inertia.is_some()
            || joint && (at.attitude.is_none() || at.phi.is_some())
        {
            return Err(E::InvalidConfig);
        }
        // Else the crate's RK4 would start the attitude at a hundredth of the step it crosses.
        if let (Method::Rk4 { step }, Some(a)) = (integrator.method, &mut at.attitude) {
            a.h = step;
        }
        let spin = (at.attitude.is_some() && !joint)
            .then(|| (stepper::<Spin>(integrator.method), Vec::new()));
        let earth = segment.frame.centre == FrameId::EARTH_J2000.centre;
        let tt_epoch = earth.then(|| segment.epoch.to_et_seconds());
        let rhs = Rhs { forces, segment, tt_epoch, orbit: None, drive: None };
        let mut method = match (at.phi, joint) {
            (None, false) => stepper::<Vector6<f64>>(integrator.method),
            (None, true) => stepper::<Joint>(integrator.method),
            (Some(_), _) => stepper::<Variational>(integrator.method),
        };
        if dt - at.t != 0.0 {
            at.h = method.init(&rhs, &at, dt, h)?;
        }
        if let Some(a) = at.attitude.as_mut().filter(|_| joint) {
            a.h = at.h;
        }
        let (steps_left, edged) =
            (integrator.max_steps, forces.iter().any(|f| !f.edges().is_empty()));
        let (at, start) = (Box::new(at), Box::new(at));
        let mut p = Self {
            rhs,
            method,
            config: integrator.method,
            end: dt,
            at,
            start,
            started: false,
            steps_left,
            restart: None,
            edged,
            spin,
            drives: Vec::new(),
            behind: None,
        };
        p.restart = p.carry(CARRY).map(|(_, c)| Box::new(c));
        Ok(p)
    }

    /// Takes one accepted step; `true` once the segment has reached `dt`, exactly. A step in which an edge
    /// of a force ([`ForceModel::edges`]) has a sign change, as [`Propagator::locate`] finds it, 1 ms or
    /// more after the step's start, by its end and 1 ms or more before `dt` is retaken from its start to end
    /// on the near side of the first such edge, at or before the last time [`Propagator::locate`] bisects to
    /// there, and counts once against `max_steps`; the next step takes the size the discarded one proposed.
    /// A step ending 1 us to 1 ms before an edge is retaken once to it, and a step whose start has one within
    /// 1 us ahead starts the method afresh on its far side, so no stage samples the far side of a time edge
    /// beyond 1 ms of the segment's start and end, or after the end of a joint segment's [`Propagator::drive`]. A
    /// state edge is cut in time only: a stage's predicted state can still cross it. What remains costs one
    /// step's b12 h |da|, up to 2e-8 m/s at 300 km: a state edge in any step, an edge within 1 ms of those three
    /// times, and an edge after an aimed step the method rejected (ADR 0028, 0034). A driven segment steps
    /// unloaded, and not while its attitude is behind the orbit.
    #[expect(clippy::float_cmp, reason = "landing on dt is a bit-exact condition")]
    pub fn step(&mut self) -> Res<bool> {
        if self.behind.is_some() {
            return Err(E::OutsideStep);
        }
        if self.at.t == self.end {
            return Ok(true);
        }
        if self.rhs.drive.take().is_some() {
            self.afresh(self.end);
        }
        self.advance(self.end)?;
        if self.spin.is_some() {
            self.turn(None)?;
        }
        Ok(self.at.t == self.end)
    }

    /// Advances the segment under the loads of `d`, which must start at the attitude's time ([`Propagator::heading`]),
    /// and returns the times the attitude and the orbit have reached (ADR 0053, "Amendment: the loop"). Level, a
    /// split segment first takes the orbit's whole step, as `step`; its attitude then goes to `d.until` or the
    /// step's end, whichever is first, and the next call goes on from there. A joint segment takes one step of
    /// both, cut at `d.until` and, as `step`'s, at an edge, there however soon after `d.start`. At the segment's end
    /// nothing is done.
    pub fn drive(&mut self, d: Drive) -> Res<[f64; 2]> {
        let Some((t, _)) = self.heading() else { return Err(E::InvalidConfig) };
        // `start` is the last step's, or where the segment was restored: past `end` only on the way back.
        let forward = self.start.t <= self.end && d.start < d.until;
        if !forward {
            return Err(E::InvalidConfig);
        }
        if d.start.to_bits() != t.to_bits() {
            return Err(E::OutsideStep);
        }
        if t >= self.end {
            return Ok([t; 2]);
        }
        if joint(&self.rhs.segment) {
            self.rhs.drive = Some(d);
            let limit = d.until.min(self.end);
            self.afresh(limit);
            self.advance(limit)?;
        } else {
            if self.behind.is_none() {
                self.advance(self.end)?;
            }
            self.turn(Some(d))?;
        }
        Ok([self.behind.unwrap_or(self.at.t), self.at.t])
    }

    /// The attitude's own time, s since the segment epoch, and its value there: the orbit's time unless a
    /// [`Propagator::drive`] has left it behind. `None` without an attitude.
    #[must_use]
    pub fn heading(&self) -> Option<(f64, Attitude)> {
        Some((self.behind.unwrap_or(self.at.t), self.at.attitude?.normalised()))
    }

    /// Has the next step start the method anew at `at`, where a joint segment's loads jump, or on the far side of
    /// an edge that `carry` finds before `limit`, under the loads now set.
    fn afresh(&mut self, limit: f64) {
        let far = self.carry(CARRY).filter(|(_, c)| c.t < limit);
        let from = far.map_or_else(|| self.at.clone(), |(_, c)| Box::new(c));
        if limit - from.t < TINY {
            self.method = stepper::<Joint>(self.config);
        }
        self.restart = Some(from);
    }

    /// One accepted step of the orbit, or of a joint segment, ending by `limit`: the segment's end or a drive's.
    #[expect(clippy::float_cmp, reason = "advancing t is a bit-exact condition")]
    #[expect(
        clippy::inline_always,
        reason = "without, a point-mass step takes 0.3 % more instructions"
    )]
    #[inline(always)]
    fn advance(&mut self, limit: f64) -> Res<()> {
        let (mut stop, mut next, mut aimed) = (limit, None, false);
        if self.steps_left == 0 {
            return Err(E::MaxSteps);
        }
        let restart = self.restart.take();
        let (t, mut h) = match &restart {
            Some(c) => (c.t, self.method.init(&self.rhs, c, self.end, c.h)?),
            None => (self.at.t, self.at.h),
        };
        // Ends: a retaken step ends before the root it was cut to, so one found again is strictly earlier (a zero
        // over an interval is cut at its start, `bisect`); `short` once (`aimed`); rejections end in underflow.
        loop {
            let last = (t + 1.01 * h - stop) * h.signum() > 0.0;
            let mut try_h = if last { stop - t } else { h };
            // The crate ends at t + h, which may round past the near side it is cut to: a few ulps of `stop`
            // (none when |t| >= |stop| / 2, where stop - t is exact).
            while next.is_some() && last && (t + try_h - stop) * try_h > 0.0 {
                try_h = if try_h > 0.0 { try_h.next_down() } else { try_h.next_up() };
            }
            if t + try_h == t {
                return Err(E::StepSizeUnderflow);
            }
            // The first accepted attempt goes to `start`'s room, then swapped with `at`; one after a retake
            // replaces `at`, `start` staying the step's.
            let to = if next.is_none() { &mut self.start } else { &mut self.at };
            let [t1, h1] = self.method.step(&self.rhs, try_h, to)?;
            if t1 != t {
                if next.is_none() {
                    std::mem::swap(&mut self.start, &mut self.at);
                    self.started = true;
                }
                (self.at.t, self.at.h) = match (last, next) {
                    (false, _) => (t1, h1),
                    (true, None) if limit < self.end => (limit, self.config.kept(h, h1)),
                    (true, None) => (limit, h1),
                    (true, Some(h)) => (t1, h),
                };
                if self.edged {
                    let carried = self.carry(CARRY);
                    // A step that ends within the margin before an edge, which the next would then step through
                    // (a retaken step whose own path meets its edge later, or the crate's own), is retaken once
                    // to it.
                    let aim = !aimed && carried.is_none();
                    let short = aim
                        .then(|| self.carry(EDGE_MARGIN))
                        .flatten()
                        .map(|(near, _)| near)
                        .filter(|near| (limit - near) * h > 0.0);
                    if let Some(near) = self.edge(t)?.or(short) {
                        let start = restart.as_deref().unwrap_or(&self.start);
                        self.method.init(&self.rhs, start, self.end, near - t)?;
                        next.get_or_insert(self.at.h);
                        (stop, h, aimed) = (near, near - t, aimed || short.is_some());
                        continue;
                    }
                    self.restart = carried.map(|(_, c)| Box::new(c));
                }
                if self.spin.is_none()
                    && let Some(a) = &mut self.at.attitude
                {
                    // A joint segment's attitude takes the orbit's steps.
                    a.h = self.at.h;
                }
                self.steps_left -= 1;
                return Ok(());
            }
            h = h1;
        }
    }

    /// The last near-side time of the first sign change of a force's edge in the last step from `t0`,
    /// `EDGE_MARGIN` or more on, by the step's end and `EDGE_MARGIN` or more before the segment's end. A joint
    /// piece starts where its drive does, not where a step was aimed clear of the edge, so it cuts from `TINY` on.
    fn edge(&mut self, t0: f64) -> Res<Option<f64>> {
        let (forces, end, mut roots) = (self.rhs.forces, self.end, Vec::new());
        let margin = if self.rhs.drive.is_some() { TINY } else { EDGE_MARGIN };
        // A step carried past a state edge can meet it again before `t0`, where the dense output is clamped to `t0`.
        let sign = (self.at.t - t0).signum();
        for g in forces.iter().flat_map(|f| f.edges()) {
            let cuts = |r: &(f64, f64, bool)| {
                (r.1 - t0) * sign >= margin && (end - r.1).abs() >= EDGE_MARGIN
            };
            roots.extend(self.roots(g.as_ref())?.into_iter().find(cuts));
        }
        let first = roots.into_iter().min_by(|a, b| (a.1 - t0).abs().total_cmp(&(b.1 - t0).abs()));
        Ok(first.map(|(near, ..)| near))
    }

    /// The last near-side time and the first far-side time and state of the first edge that changes sign
    /// within `window` s after `at`, short of the segment's end, along y + v d (found) and then
    /// y + d dy/dt + [a; 0] d^2 / 2 (bisected to f64 resolution): the near side's a, so a gap d errs by about
    /// |da/dt| d^2 / 2 in velocity, 4.4e-15 m/s in LEO at `CARRY` (|da/dt| = mu v / r^3 = 8.7e-3 m/s^3).
    /// A function of `at` alone, so a restore carries as the run did.
    #[expect(clippy::float_cmp, reason = "adjacent f64 end the bisection")]
    fn carry(&self, window: f64) -> Option<(f64, Checkpoint)> {
        let (s, at, dydt, slope) = (&self.rhs.segment, &*self.at, OnceCell::new(), OnceCell::new());
        let w = window.copysign(self.end - at.t);
        if (self.end - at.t).abs() <= window {
            return None;
        }
        let mut probe = at.y;
        probe.fixed_rows_mut::<3>(0).axpy(w, &at.y.fixed_rows::<3>(3), 1.0);
        let taylor = |t: f64| {
            let dydt: &Vector6<f64> = dydt.get_or_init(|| {
                let mut dydt = Vector6::zeros();
                if joint(s) {
                    dydt = slope.get_or_init(|| self.slope()).fixed_rows::<6>(0).into();
                } else {
                    self.rhs.diff(at.t, &at.y, &mut dydt);
                }
                dydt
            });
            let (d, mut y) = (t - at.t, at.y + dydt * (t - at.t));
            y.fixed_rows_mut::<3>(0).axpy(0.5 * d * d, &dydt.fixed_rows::<3>(3), 1.0);
            y
        };
        let first_far = |g: &dyn EventFunction| {
            let near = g.value(s, at.t, &at.y);
            let far = |t, y: &Vector6<f64>| {
                let v = g.value(s, t, y);
                v == 0.0 || v.signum() == -near.signum()
            };
            let (mut lo, mut hi) = (at.t, at.t + w);
            // Found along y + v d first, so the derivative is taken only when an edge crosses.
            if near == 0.0 || near.is_nan() || !far(hi, &probe) || !far(hi, &taylor(hi)) {
                return None;
            }
            // Ends on adjacent f64.
            loop {
                let mid = f64::midpoint(lo, hi);
                if mid == lo || mid == hi {
                    return Some((lo, hi));
                }
                if far(mid, &taylor(mid)) { hi = mid } else { lo = mid }
            }
        };
        let (near, t) = (self.rhs.forces.iter().flat_map(|f| f.edges()))
            .filter_map(|g| first_far(g.as_ref()))
            .min_by(|a, b| (a.1 - at.t).abs().total_cmp(&(b.1 - at.t).abs()))?;
        // Phi + d Phi'(at): continuous, with an error of order d^2 like y's.
        let phi = at.phi.map(|phi| {
            let (x, mut dxdt) = (Variational { y: at.y, phi }, Variational::zeros());
            self.rhs.diff(at.t, &x, &mut dxdt);
            phi + dxdt.phi * (t - at.t)
        });
        let mut c = Checkpoint { t, y: taylor(t), h: at.h, phi, attitude: None };
        // A joint segment's [q; w] + d [q; w]'(at): off by about |w|^2 d^2 / 2, 5e-15 rad at 0.1 rad/s and `CARRY`.
        if joint(s) {
            let x = Joint::of(at) + slope.get_or_init(|| self.slope()) * (t - at.t);
            Spin::put(&x.fixed_rows::<7>(6).into(), &mut c);
        }
        Some((near, c))
    }

    /// [y; q; w]' at `at` in a joint segment.
    fn slope(&self) -> Joint {
        let mut dxdt = Joint::zeros();
        self.rhs.diff(self.at.t, &Joint::of(&self.at), &mut dxdt);
        dxdt
    }

    /// `f` on the attitude's stepper, its right-hand side over the last step (the orbit's dense output, its
    /// ends the accepted states) under `drive`, `subs` and `at`; `None` without an attitude.
    #[expect(clippy::float_cmp, reason = "the step's ends take their states as accepted")]
    fn spin<R>(
        &mut self,
        drive: Option<Drive>,
        f: impl FnOnce(&mut dyn Stepper, &Rhs, &mut Vec<Checkpoint>, &mut Checkpoint) -> Res<R>,
    ) -> Res<Option<R>> {
        let Some((spin, subs)) = &mut self.spin else { return Ok(None) };
        if drive.is_some_and(|d| d.until.min(self.at.t) - d.start < TINY) {
            *spin = stepper::<Spin>(self.config);
        }
        let (ends, method) =
            ([&self.start, &self.at].map(|c| (c.t, c.y)), RefCell::new(&mut self.method));
        let orbit = |t| match ends.into_iter().find(|c| c.0 == t) {
            Some((_, y)) => y,
            // Unbounded: a stage at t + h can round an ulp past the step, where the method clamps to it.
            None => (method.borrow_mut().interpolate(t, [f64::NEG_INFINITY, f64::INFINITY]))
                .map_or(Vector6::repeat(f64::NAN), |c| c.y),
        };
        let Rhs { forces, segment, tt_epoch, .. } = self.rhs;
        let rhs = Rhs { forces, segment, tt_epoch, orbit: Some(&orbit), drive };
        f(spin.as_mut(), &rhs, subs, &mut self.at).map(Some)
    }

    /// Steps the attitude across the last step from where it is to the end of `drive` or of the step, whichever is
    /// first, its last sub-step cut onto that; the next step starts with [`Method::kept`]'s in a drive or where a
    /// force has edges, else with the larger of the step proposed before the cut and after it.
    #[expect(clippy::float_cmp, reason = "an accepted step moves t")]
    fn turn(&mut self, drive: Option<Drive>) -> Res<()> {
        let (behind, end, config) = (self.behind, self.at.t, self.config);
        let cut = drive.is_some() || self.edged;
        let mut x = behind.map_or(*self.start, |t| Checkpoint { t, ..*self.at });
        let to = drive.map_or(end, |d| d.until.min(end));
        if behind.is_none() {
            self.drives.clear();
        }
        self.drives.extend(drive);
        self.spin(drive, |spin, rhs, subs, at| {
            let asked = x.attitude.map_or(0.0, |a| a.h);
            let mut h = spin.init(rhs, &x, to, asked)?;
            // `init` cuts the step to the piece: passed on, a pulse's last nanosecond would set every later step.
            if drive.is_some() {
                h = config.kept(asked, h);
            }
            if behind.is_none() {
                subs.clear();
            }
            loop {
                let last = (x.t + 1.01 * h - to) * h.signum() > 0.0;
                let try_h = if last { to - x.t } else { h };
                if x.t + try_h == x.t {
                    return Err(E::StepSizeUnderflow);
                }
                let from = Checkpoint { h: try_h, ..x };
                let [t, h1] = spin.step(rhs, try_h, &mut x)?;
                if t != x.t {
                    subs.push(from);
                    x.t = t;
                    if last {
                        let kept = if cut { config.kept(h, h1) } else { h1.abs().max(h.abs()) };
                        let h = kept.copysign(h);
                        at.attitude = x.attitude.map(|a| RawAttitude { h, ..a });
                        return Ok(());
                    }
                }
                h = h1;
            }
        })?;
        self.behind = (to != end).then_some(to);
        Ok(())
    }

    /// The attitude at `t` within the last accepted step, up to the attitude's own time, as `interpolate`, with
    /// q / |q|; `None` when the propagator was restored without an attitude (ADR 0049). The sub-step holding `t`
    /// is retaken from its start under the drive that made it, except in a joint segment, whose dense output
    /// holds the attitude.
    pub fn attitude(&mut self, t: f64) -> Res<Option<Attitude>> {
        let (t0, _) = self.step_start()?;
        let reached = self.behind.unwrap_or(self.at.t);
        let x = if joint(&self.rhs.segment) {
            Some(self.method.interpolate(t, [t0, reached])?)
        } else if let Some((_, subs)) = &self.spin {
            let k = subs.partition_point(|c| (t - c.t) * c.h >= 0.0);
            let mut from = *subs[..k].last().ok_or(E::OutsideStep)?;
            let drive = self.drives.iter().rfind(|d| d.start <= from.t).copied();
            self.spin(drive, |spin, rhs, _, at| {
                spin.init(rhs, &from, at.t, from.h)?;
                spin.step(rhs, from.h, &mut from)?;
                spin.interpolate(t, [t0, reached])
            })?
        } else {
            None
        };
        Ok(x.and_then(|c| c.attitude).map(RawAttitude::normalised))
    }

    /// (t, y) at the last accepted step's start; `OutsideStep` before the first.
    fn step_start(&self) -> Res<(f64, Vector6<f64>)> {
        self.started.then_some((self.start.t, self.start.y)).ok_or(E::OutsideStep)
    }

    /// `[r; v]` at `t` seconds since the segment epoch, within the last accepted step.
    pub fn interpolate(&mut self, t: f64) -> Res<Vector6<f64>> {
        let (t0, _) = self.step_start()?;
        Ok(self.method.interpolate(t, [t0, self.at.t])?.y)
    }

    /// dy(t)/dy(segment origin) at `t` within the last accepted step, as `interpolate`, and the checkpoint's
    /// at its end; `None` when the propagator was restored without a matrix (ADR 0036).
    #[expect(clippy::float_cmp, reason = "the step's end takes its matrix as accepted")]
    pub fn transition(&mut self, t: f64) -> Res<Option<Matrix6<f64>>> {
        let (t0, _) = self.step_start()?;
        if t == self.at.t {
            return Ok(self.at.phi);
        }
        Ok(self.method.interpolate(t, [t0, self.at.t])?.phi)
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
        Ok(self.roots(g)?.into_iter().map(|(_, far, rises)| (far, rises)).collect())
    }

    /// [`Propagator::locate`], each root with the last time before it on the near side.
    #[expect(clippy::float_cmp, reason = "the step's ends take their states as accepted")]
    fn roots(&mut self, g: &dyn EventFunction) -> Res<Vec<(f64, f64, bool)>> {
        let start = self.step_start()?;
        let (at, s) = ((self.at.t, self.at.y), self.rhs.segment);
        Self::brackets(start.0, at.0, g.max_check(), |t| {
            let end = [start, at].into_iter().find(|c| c.0 == t);
            Ok(g.value(&s, t, &end.map_or_else(|| self.interpolate(t), |c| Ok(c.1))?))
        })
    }

    /// [`roots`], each root with the last time before it on the near side.
    fn brackets(
        t0: f64,
        t1: f64,
        c: f64,
        mut g: impl FnMut(f64) -> Res<f64>,
    ) -> Res<Vec<(f64, f64, bool)>> {
        let ends = parts(t0, t1, c);
        let (mut near, mut roots) = ((t0, g(t0)?), Vec::new());
        for t in ends {
            let far = (t, g(t)?);
            if let Some((before, root)) = Self::bisect(&mut g, [near, far])? {
                roots.push((before, root, near.1 < 0.0));
            }
            near = far;
        }
        Ok(roots)
    }

    /// [`Propagator::brackets`] on one part from (t, g) at its start to (t, g) at its end: the adjacent times
    /// either side of the root.
    #[expect(clippy::float_cmp, reason = "zero values and adjacent f64 are bit-exact conditions")]
    fn bisect(
        g: &mut impl FnMut(f64) -> Res<f64>,
        ends: [(f64, f64); 2],
    ) -> Res<Option<(f64, f64)>> {
        let [(mut near_t, g0), (mut far_t, g1)] = ends;
        // NaN is never on the far side, so a NaN inside the bracket counts as the near side.
        let far = |v: f64| v == 0.0 || v.signum() == -g0.signum();
        if g0 == 0.0 || g0.is_nan() || !far(g1) {
            return Ok(None);
        }
        // A zero at the end is the root unless the zero began earlier: then its first zero is, so a step cut to
        // it does not end on a zero again.
        let before = if far_t > near_t { far_t.next_down() } else { far_t.next_up() };
        if g1 == 0.0 && g(before)? != 0.0 {
            return Ok(Some((before, far_t)));
        }
        // Ends on adjacent f64.
        loop {
            let mid = f64::midpoint(near_t, far_t);
            if mid == near_t || mid == far_t {
                return Ok(Some((near_t, far_t)));
            }
            if far(g(mid)?) {
                far_t = mid;
            } else {
                near_t = mid;
            }
        }
    }

    /// The (t, y, h, Phi, attitude) to [`Propagator::restore`] from: the last accepted step's start while the
    /// attitude is behind, the last time the two shared.
    #[must_use]
    pub fn checkpoint(&self) -> Checkpoint {
        if self.behind.is_some() { *self.start } else { *self.at }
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

    /// Adds `sin(1e15 t)` m/s^2 along x, which an ulp of `t` changes by order one; its edges are the field.
    struct Jitter(Vec<Box<dyn EventFunction>>);
    impl ForceModel for Jitter {
        fn accelerate(&self, _: &Segment, t: f64, _: &Vector6<f64>, a: &mut Vector3<f64>) {
            a[0] += (1e15 * t).sin();
        }
        fn edges(&self) -> &[Box<dyn EventFunction>] {
            &self.0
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
            let at = Checkpoint { t: t0, y: s.to_vector(), h: 0.0, phi: None, attitude: None };
            let segment = Segment {
                epoch: s.epoch,
                frame: s.frame,
                mass: 1.0,
                thrust: None,
                drag: None,
                radiation: None,
                inertia: None,
                flight: None,
            };
            let mut p = Propagator::restore(segment, &[], &i, dt, at).unwrap();
            assert!(p.step().unwrap());
            assert_eq!(p.checkpoint().t, dt);
            // Free motion is linear in TT elapsed, so RK4 is exact up to rounding. dTT/dET moves by under 2e-17 over
            // the step, so TT elapsed is (dt - t0) times it; hifitime's TT, rounded to 1 ns, is good to 2e-10 here.
            let tt = (dt - t0) * tt_rate(t0);
            let want = at.y + Vector6::new(0.0, 7.5e3, 0.0, 0.0, 0.0, 0.0) * tt;
            assert_relative_eq!(p.interpolate(dt).unwrap(), want, max_relative = 1e-15);
            assert_relative_eq!(p.checkpoint().y, want, max_relative = 1e-15);
        }
    }

    #[test]
    fn a_cut_step_ends_on_the_near_side_restarts_on_the_far_side_and_restores_bit_for_bit() {
        type Edge = fn(f64) -> f64;
        let (s, i) = (leo(), Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 2 });
        let segment = Segment {
            epoch: s.epoch,
            frame: s.frame,
            mass: 1.0,
            thrust: None,
            drag: None,
            radiation: None,
            inertia: None,
            flight: None,
        };
        // (edge, its far side, where the cut step ends) from t0 = 1.356820360829086: the times of the test above,
        // whose t0 + (edge - t0) is an ulp past the edge; an edge an ulp later, whose t0 + (near - t0) rounds onto
        // it; one on the uncut step's end, t0 + 10, where the edge is zero.
        let edges: [(Edge, f64, f64); 3] = [
            (|t| t.abs() - 7.078345356144619, 7.078345356144619, 7.078345356144618),
            (|t| t.abs() - 7.07834535614462, 7.07834535614462, 7.078345356144618),
            (|t| t.abs() - 11.356820360829087, 11.356820360829087, 11.356820360829085),
        ];
        for ((edge, far, end), sign) in edges.into_iter().flat_map(|e| [(e, 1.0), (e, -1.0)]) {
            let f: Vec<Box<dyn ForceModel>> = vec![Box::new(Jitter(vec![Box::new(OfT(edge))]))];
            let at = Checkpoint {
                t: sign * 1.356820360829086,
                y: s.to_vector(),
                h: 0.0,
                phi: None,
                attitude: None,
            };
            let mut p = Propagator::restore(segment, &f, &i, sign * 20.0, at).unwrap();
            assert!(!p.step().unwrap());
            let c = p.checkpoint();
            assert_eq!(c.t, sign * end, "sign {sign}");
            let mut q = Propagator::restore(segment, &f, &i, sign * 20.0, c).unwrap();
            assert_eq!((p.step(), p.checkpoint()), (q.step(), q.checkpoint()), "sign {sign}");
            // Started by hand on the far side: an ulp of t moves the jitter by order one m/s^2, the state by
            // v dt, 1e-11 m.
            let split = Checkpoint { t: sign * far, ..c };
            let mut r = Propagator::restore(segment, &f, &i, sign * 20.0, split).unwrap();
            r.step().unwrap();
            assert!((r.checkpoint().y - p.checkpoint().y).norm() < 1e-9, "sign {sign}");
        }
    }

    #[test]
    fn a_step_ending_half_a_millisecond_before_an_edge_is_retaken_to_its_near_side() {
        let f: Vec<Box<dyn ForceModel>> =
            vec![Box::new(Jitter(vec![Box::new(OfT(|t| t.abs() - 10.0005))]))];
        let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 };
        for sign in [1.0, -1.0] {
            // RK4's first step ends at 10 s; the next would start inside the margin and step through the edge.
            let mut p = Propagator::new(&leo(), 1.0, None, &f, &i, sign * 30.0).unwrap();
            assert!(!p.step().unwrap());
            assert_eq!(p.checkpoint().t, sign * 10.0005_f64.next_down(), "sign {sign}");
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
            let segment = Segment {
                epoch: s.epoch,
                frame: s.frame,
                mass,
                thrust,
                drag: None,
                radiation: None,
                inertia: None,
                flight: None,
            };
            let at = Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0, phi: None, attitude: None };
            let new = Propagator::new(&s, mass, thrust, &[], &i, 10.0);
            assert_eq!(new.map(drop), Err(E::InvalidConfig), "new, mass = {mass}");
            let restored = Propagator::restore(segment, &[], &i, 10.0, at);
            assert_eq!(restored.map(drop), Err(E::InvalidConfig), "restore, mass = {mass}");
        }
    }

    #[test]
    fn body_thrust_without_an_attitude_or_with_phi_is_invalid_config() {
        let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 10 };
        let thrust = Some(Thrust { force: Vector3::x(), isp: 300.0, axes: Axes::Body });
        let new = Propagator::new(&leo(), 100.0, thrust, &[], &i, 10.0);
        assert_eq!(new.map(drop), Err(E::InvalidConfig), "no attitude");
        let p = burning(&[], i.method, 10.0, Axes::Body);
        let at = Checkpoint { phi: Some(Matrix6::identity()), ..p.checkpoint() };
        let restored = Propagator::restore(p.rhs.segment, &[], &i, 10.0, at);
        assert_eq!(restored.map(drop), Err(E::InvalidConfig), "phi");
    }

    #[test]
    fn variational_components_are_y_then_phi_by_columns_and_its_norms_read_y_only() {
        let y = Vector6::from_iterator((0..6_u8).map(f64::from));
        let x = Variational { y, phi: Matrix6::from_iterator((6..42_u8).map(f64::from)) };
        let mut z = Variational::zeros();
        (0..42).for_each(|i| z.set_component(i, x.get_component(i) + 1.0));
        z.mul_add_assign(1.0, &x);
        z.scale_mut(0.5);
        assert_eq!((z.y, z.phi), (x.y.add_scalar(0.5), x.phi.add_scalar(0.5)));
        assert_eq!(x.max_norm(), 5.0);
    }

    #[test]
    fn only_an_earth_centred_derivative_moves_off_the_unscaled_one() {
        let f: Vec<Box<dyn ForceModel>> = vec![Box::new(crate::force::PointMass { mu: 4e14 })];
        let (i, x) = (Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 }, leo());
        let derivatives = |centre, unscaled: bool| {
            let s = CartesianState { frame: FrameId { centre, orientation: 1 }, ..x };
            let mut rhs = Propagator::new(&s, 1.0, None, &f, &i, 10.0).unwrap().rhs;
            rhs.tt_epoch = rhs.tt_epoch.filter(|_| !unscaled);
            let (mut y, mut v) = (Vector6::zeros(), Variational::zeros());
            rhs.diff(3.0, &s.to_vector(), &mut y);
            rhs.diff(3.0, &Variational { y: s.to_vector(), phi: Matrix6::identity() }, &mut v);
            (y, v.y, v.phi)
        };
        assert_eq!(derivatives(10, false), derivatives(10, true));
        let earth = FrameId::EARTH_J2000.centre;
        let (scaled, unscaled) = (derivatives(earth, false), derivatives(earth, true));
        assert!(scaled.0 != unscaled.0 && scaled.1 != unscaled.1 && scaled.2 != unscaled.2);
    }

    #[test]
    fn a_restore_past_dt_steps_back_to_it_and_a_carry_moves_phi_by_its_derivative() {
        let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 };
        let (mu, s) = (3.986004418e14, leo());
        let f: Vec<Box<dyn ForceModel>> = vec![
            Box::new(crate::force::PointMass { mu }),
            Box::new(Jitter(vec![Box::new(OfT(|t| t - 1.5))])),
        ];
        let segment = Propagator::new(&s, 1.0, None, &f, &i, 1.0).unwrap().rhs.segment;
        let at = Checkpoint {
            t: 1.0,
            y: s.to_vector(),
            h: 0.0,
            phi: Some(Matrix6::identity()),
            attitude: None,
        };
        let mut p = Propagator::restore(segment, &f, &i, 0.5, at).unwrap();
        assert!(p.step().unwrap());
        let (_, c) = Propagator::restore(segment, &f, &i, 10.0, at).unwrap().carry(1.0).unwrap();
        // Phi' at Phi = I is dTT/dET [[0, I], [G, 0]], G = mu / r^3 diag(2, -1, -1) for r along x; ET is t.
        let (d, mut want) = ((c.t - at.t) * tt_rate(at.t), Matrix6::identity());
        want.fixed_view_mut::<3, 3>(0, 3).fill_diagonal(d);
        let g = Vector3::new(2.0, -1.0, -1.0) * (mu / 7e6_f64.powi(3) * d);
        want.fixed_view_mut::<3, 3>(3, 0).set_diagonal(&g);
        assert_relative_eq!(c.phi.unwrap(), want, max_relative = 1e-12);
    }

    /// A propagator from `leo` over `dt` s under point-mass gravity, tumbling at 0.1 rad/s in body axes.
    fn tumbling(f: &[Box<dyn ForceModel>], method: Method, dt: f64) -> Propagator<'_> {
        let (s, i) = (leo(), Integrator { method, max_steps: 100 });
        let tensor = Matrix3::from_diagonal(&Vector3::new(100.0, 150.0, 200.0));
        let inertia = crate::attitude::MassProperties::new(tensor, Matrix3::zeros()).unwrap();
        let segment = Propagator::new(&s, 1.0, None, f, &i, dt).unwrap().rhs.segment;
        let segment = Segment { inertia: Some(inertia.at(0.0)), ..segment };
        let rate = Vector3::new(0.08, 0.0, 0.06);
        let spin = RawAttitude { q: Quaternion::identity(), rate, h: 0.0 };
        let at = Checkpoint { t: 0.0, y: s.to_vector(), h: 0.0, phi: None, attitude: Some(spin) };
        Propagator::restore(segment, f, &i, dt, at).unwrap()
    }

    /// [`tumbling`] under (1, 2, 3) mN in `axes`, its budget 10 000 steps.
    fn burning(f: &[Box<dyn ForceModel>], method: Method, dt: f64, axes: Axes) -> Propagator<'_> {
        let (p, force) = (tumbling(f, method, dt), Vector3::new(1e-3, 2e-3, 3e-3));
        let segment = Segment { thrust: Some(Thrust { force, isp: 300.0, axes }), ..p.rhs.segment };
        let i = Integrator { method, max_steps: 10_000 };
        Propagator::restore(segment, f, &i, dt, p.checkpoint()).unwrap()
    }

    /// An edge and no force.
    struct Mark(Vec<Box<dyn EventFunction>>);
    impl ForceModel for Mark {
        fn accelerate(&self, _: &Segment, _: f64, _: &Vector6<f64>, _: &mut Vector3<f64>) {}
        fn edges(&self) -> &[Box<dyn EventFunction>] {
            &self.0
        }
    }

    /// A wheel's loads over [`start`, `until`].
    fn wheel(start: f64, until: f64) -> Drive {
        let (momentum, torque) = (Vector3::new(1.0, 2.0, 3.0), Vector3::new(0.1, 0.0, -0.1));
        let spin = Matrix3::identity() * 0.05;
        Drive { start, until, momentum, torque, couples: Vector3::zeros(), spin }
    }

    #[test]
    fn a_drive_from_an_edge_just_before_a_sample_reaches_the_sample() {
        // That last piece, under 1e-15 s, follows a step of 0.8 s, of which the crate refuses under 1e-14.
        let f: Vec<Box<dyn ForceModel>> = vec![Box::new(Mark(vec![Box::new(OfT(|t| t - 1.0))]))];
        let method = Method::Dop853 { rtol: 1e-9, atol: 1e-9 };
        for mut p in [tumbling(&f, method, 10.0), burning(&f, method, 10.0, Axes::Body)] {
            let mut ends = vec![0.0];
            while ends.last() != Some(&3.0) {
                let t = *ends.last().unwrap();
                ends.push(p.drive(wheel(t, t.floor() + 1.0)).unwrap()[0]);
            }
            assert!(ends.iter().any(|t| (1.0 - 1e-15..1.0).contains(t)), "{ends:?}");
        }
    }

    #[test]
    fn a_sub_step_of_an_ulp_is_retaken_after_a_long_one() {
        let mut p = tumbling(&[], Method::Dop853 { rtol: 1e-9, atol: 1e-9 }, 10.0);
        // Free motion: the orbit's steps grow tenfold, so one soon holds both pieces.
        let mut t = 0.0;
        while t < 1.0 {
            [t, _] = p.drive(wheel(t, 1e9)).unwrap();
        }
        let near = t.next_up();
        assert_eq!(p.drive(wheel(t, near)).unwrap()[0], near);
        let there = p.heading().unwrap().1;
        assert_eq!(p.drive(wheel(near, t + 0.5)).unwrap()[0], t + 0.5);
        p.attitude(t + 0.25).unwrap();
        let first = p.attitude(t).unwrap().unwrap();
        // An ulp of 2 s turns the body by 5e-17 rad.
        assert_relative_eq!(first.rate, there.rate, max_relative = 1e-15);
    }

    #[test]
    fn an_edge_inside_a_joint_drive_leaves_rk4_its_step() {
        let f: Vec<Box<dyn ForceModel>> = vec![Box::new(Mark(vec![Box::new(OfT(|t| t - 1.5))]))];
        let mut p = burning(&f, Method::Rk4 { step: 10.0 }, 60.0, Axes::Body);
        let near = 1.5f64.next_down();
        assert_eq!(p.drive(wheel(0.0, 2.0)), Ok([near; 2]));
        let c = p.checkpoint();
        assert_eq!((c.h, c.attitude.map(|a| a.h)), (10.0, Some(10.0)));
    }

    #[test]
    fn an_edge_just_past_a_joint_drives_end_does_not_retake_the_step_before_it() {
        // Twenty steps of 0.05 s end at 1 s, 0.8 ms before the drive's end and an ulp more before the edge.
        let (until, method) = (1.0008_f64, Method::Rk4 { step: 0.05 });
        let f: Vec<Box<dyn ForceModel>> =
            vec![Box::new(Mark(vec![Box::new(OfT(|t| t - 1.0008_f64.next_up()))]))];
        let mut p = burning(&f, method, 10.0, Axes::Body);
        let mut ends = vec![0.0];
        while ends.last() != Some(&until) {
            ends.push(p.drive(wheel(*ends.last().unwrap(), until)).unwrap()[0]);
        }
        assert_eq!(ends.len(), 22, "{ends:?}");
        assert_relative_eq!(ends[20], 1.0, max_relative = 1e-14);
    }

    #[test]
    fn a_step_back_at_positive_times_is_cut_at_an_edge() {
        let f: Vec<Box<dyn ForceModel>> = vec![Box::new(Mark(vec![Box::new(OfT(|t| t - 15.5))]))];
        let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 };
        let p = Propagator::new(&leo(), 1.0, None, &f, &i, 5.0).unwrap();
        let at = Checkpoint { t: 20.0, ..p.checkpoint() };
        let mut p = Propagator::restore(p.rhs.segment, &f, &i, 5.0, at).unwrap();
        assert_eq!((p.step(), p.checkpoint().t), (Ok(false), 15.5f64.next_up()));
    }

    #[test]
    fn a_segment_integrated_backward_refuses_a_drive_at_its_end_too() {
        let mut p = tumbling(&[], Method::Rk4 { step: 10.0 }, -10.0);
        assert!(p.step().unwrap());
        assert_eq!(p.drive(wheel(-10.0, 0.0)), Err(E::InvalidConfig));
    }

    #[test]
    fn a_step_after_a_joint_drive_is_unloaded() {
        let dop853 = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
        let mut p = burning(&[], dop853, 60.0, Axes::Body);
        p.drive(wheel(0.0, 1.0)).unwrap();
        let i = Integrator { method: dop853, max_steps: 1 };
        let mut q = Propagator::restore(p.rhs.segment, &[], &i, 60.0, p.checkpoint()).unwrap();
        assert_eq!((p.step(), p.checkpoint()), (q.step(), q.checkpoint()));
    }

    #[test]
    fn a_joint_carry_moves_the_orbit_as_an_inertial_burn_and_the_attitude_by_its_derivative() {
        let f: Vec<Box<dyn ForceModel>> = vec![Box::new(Jitter(vec![Box::new(OfT(|t| t - 1.5))]))];
        let carry = |axes| {
            let p = burning(&f, Method::Rk4 { step: 10.0 }, 10.0, axes);
            let at = Checkpoint { t: 1.0, ..p.checkpoint() };
            let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1 };
            Propagator::restore(p.rhs.segment, &f, &i, 10.0, at).unwrap().carry(1.0).unwrap().1
        };
        let (body, inertial) = (carry(Axes::Body), carry(Axes::Inertial));
        // At q = 1 the body axes are the frame's, and the rotation by q = 1 is exact.
        assert_eq!(body.y, inertial.y);
        // Torque free from q = 1, w = (0.08, 0, 0.06) rad/s, I = diag(100, 150, 200): q' = (w / 2, 0) and
        // w' = -I^-1 (w x I w) = (0, 0.48 / 150, 0), each times dTT/dET; ET is t.
        let (d, a) = ((body.t - 1.0) * tt_rate(1.0), body.attitude.unwrap());
        let q = nalgebra::Vector4::new(0.04 * d, 0.0, 0.03 * d, 1.0);
        assert_relative_eq!(a.q.coords, q, max_relative = 1e-14);
        assert_relative_eq!(a.rate, Vector3::new(0.08, 0.0032 * d, 0.06), max_relative = 1e-14);
    }

    #[test]
    fn a_restored_joint_checkpoint_has_the_orbit_step_in_its_attitude() {
        let c = burning(&[], Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, 10.0, Axes::Body)
            .checkpoint();
        assert_eq!(c.attitude.map(|a| a.h), Some(c.h));
    }

    #[test]
    fn a_joint_attitude_inside_a_step_matches_a_run_that_ends_there() {
        let f: Vec<Box<dyn ForceModel>> =
            vec![Box::new(crate::force::PointMass { mu: 3.986004418e14 })];
        let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
        for dt in [600.0, -600.0] {
            let mut p = burning(&f, method, dt, Axes::Body);
            while !p.step().unwrap() {}
            let t = f64::midpoint(p.start.t, p.at.t);
            let got = p.attitude(t).unwrap().unwrap();
            let mut q = burning(&f, method, t, Axes::Body);
            while !q.step().unwrap() {}
            let want = q.checkpoint().attitude.unwrap();
            let angle = got.orientation.angle_to(&UnitQuaternion::from_quaternion(want.q));
            // Both are DOP853 at 1e-12 from the last step's start: its dense output against a step cut to t,
            // at most 1.4e-13 rad and 2.6e-15 rad/s measured (over the 2.1 s last step backwards); bounds about
            // 14 and 19 times that, far under the 0.1 rad the body turns from either end of that step.
            assert!(angle < 2e-12, "{dt}: {angle}");
            assert!((got.rate - want.rate).norm() < 5e-14, "{dt}: {}", got.rate - want.rate);
        }
    }

    #[test]
    #[expect(clippy::float_cmp, reason = "the sub-steps tile the step bit for bit")]
    fn attitude_sub_steps_tile_each_step_from_its_start_and_land_on_its_end() {
        let f: Vec<Box<dyn ForceModel>> =
            vec![Box::new(crate::force::PointMass { mu: 3.986004418e14 })];
        let dop853 = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
        for (method, dt) in [(Method::Rk4 { step: 10.0 }, 600.0), (dop853, 600.0), (dop853, -600.0)]
        {
            let (mut p, mut most, mut done) = (tumbling(&f, method, dt), 0, false);
            while !done {
                done = p.step().unwrap();
                let (start, end, subs) = (p.start.t, p.at.t, &p.spin.as_ref().unwrap().1);
                assert_eq!(subs[0].t, start, "{method:?}, {dt}");
                assert!(subs.windows(2).all(|w| w[0].t + w[0].h == w[1].t), "{method:?}, {dt}");
                let last = subs.last().unwrap();
                assert_eq!(last.h, end - last.t, "{method:?}, {dt}");
                most = most.max(subs.len());
            }
            // RK4 keeps its step, the orbit's: one sub-step a step. DOP853 turns faster than it orbits.
            assert_eq!(most == 1, matches!(method, Method::Rk4 { .. }), "{method:?}, {dt}: {most}");
        }
    }

    #[test]
    fn attitude_inside_a_step_matches_a_run_that_ends_there() {
        let f: Vec<Box<dyn ForceModel>> =
            vec![Box::new(crate::force::PointMass { mu: 3.986004418e14 })];
        let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
        for dt in [600.0, -600.0] {
            let mut p = tumbling(&f, method, dt);
            while !p.step().unwrap() {}
            let t = f64::midpoint(p.start.t, p.at.t);
            let got = p.attitude(t).unwrap().unwrap();
            let mut q = tumbling(&f, method, t);
            while !q.step().unwrap() {}
            let want = q.checkpoint().attitude.unwrap();
            // Both are DOP853 at 1e-12 from the last step's start, so differ by its error over 24 sub-steps
            // and the dense output's: 1.2e-12 rad and 2.2e-14 rad/s measured; bounds ten and 50 times that,
            // far under the 0.3 rad and 1e-2 rad/s a neighbouring sub-step's end is off by.
            let angle = got.orientation.angle_to(&UnitQuaternion::from_quaternion(want.q));
            assert!(angle < 1e-11, "{dt}: {angle}");
            assert!((got.rate - want.rate).norm() < 1e-12, "{dt}: {}", got.rate - want.rate);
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

    #[test]
    fn least_reads_each_part_end_once_a_piece_then_only_between_the_least_samples_neighbours() {
        // (t - 24)(t - 28)(t + 8) on [20, 32], parts of 2: `brackets` reads 20, 22.. 32, 24 and 28 less an ulp; each
        // piece then its ends and part ends, and golden section between the least's neighbours, 22 to 24, 24 to 28...
        let (mut reads, g) = (Vec::new(), |t: f64| (t - 24.0) * (t - 28.0) * (t + 8.0));
        pieces(20.0, 32.0, 2.0, true, |t| Ok(g(t)).inspect(|_| reads.push(t))).expect("finite");
        let mut rest = reads[9..].iter().peekable();
        for (e, lo, hi) in [(20.0, 22.0, 24.0), (24.0, 24.0, 28.0), (28.0, 28.0, 30.0)] {
            assert!(rest.by_ref().take(3).eq(&[e, e + 2.0, e + 4.0]), "from {e}");
            let golden: Vec<_> = std::iter::from_fn(|| rest.next_if(|t| *t % 2.0 != 0.0)).collect();
            assert!(golden.len() > 2 && golden.iter().all(|t| lo < **t && **t < hi), "{golden:?}");
        }
        assert_eq!(rest.next(), None);
    }

    #[test]
    fn golden_section_stops_once_its_bracket_is_under_1e_3_s() {
        // (t - 0.3)^2 on [0, 1] in one part: 2 reads in `brackets`, 2 ends, 1 + ceil(log_phi(1 / 1e-3) = 14.36) to
        // shrink (0, 1) by 1 / phi under 1e-3 s, the middle: 21 (a 4e-3 s stop 18, 1e-4 s 26); within 5e-4 s.
        let mut reads = 0;
        let p = pieces(0.0, 1.0, 0.0, true, |t| Ok((t - 0.3).powi(2)).inspect(|_| reads += 1));
        assert_eq!(reads, 21);
        assert!((p.expect("finite")[0].at - 0.3).abs() < 5e-4);
    }

    #[test]
    fn a_backward_span_is_cut_from_t0_down_with_each_least() {
        // (t - a)^2 - 1 on [10, 0]: roots a + 1 then a - 1 going down, three pieces from 10 to 0; the middle one's
        // least is -1 at a, within 1e-3 s and |g''| 1.25e-7 = 2.5e-7 (ADR 0054).
        let a = 5.3456789;
        let p = pieces(10.0, 0.0, 1.0, true, |t| Ok((t - a).powi(2) - 1.0)).expect("finite");
        assert_eq!((p.len(), p[0].from, p[2].to), (3, 10.0, 0.0));
        assert!((p[0].to - a - 1.0).abs() < 1e-12 && (p[1].to - a + 1.0).abs() < 1e-12, "{p:?}");
        assert!((p[1].at - a).abs() < 1e-3 && p[1].value + 1.0 <= 2.5e-7, "{p:?}");
    }

    #[test]
    fn a_flat_margin_stops_on_width_and_keeps_its_first_sample() {
        // g = 1: the samples tie, so the first, t0; golden section on (0, 1) stops on width, its middle no lower.
        let want = Piece { from: 0.0, to: 3.0, at: 0.0, value: 1.0 };
        assert_eq!(pieces(0.0, 3.0, 1.0, true, |_| Ok(1.0)), Ok(vec![want]));
    }
}
