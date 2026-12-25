//! Maneuvers that meet conditions, at the least delta-v when asked (ADR 0052).

use crate::branch::{Branch, BranchError, predict};
use crate::campaign::{shifted, stage, tangents, with_vector};
use crate::constraint::{Constraint, Limit};
use crate::run::{Run, RunError};
use crate::schedule::{Event, Schedule, et};
use crate::world::{SpacecraftId, World, WorldState};
use apsis_core::elements::to_keplerian;
use apsis_core::maneuver::{FiniteBurn, G0, ImpulsiveManeuver};
use hifitime::{Epoch, Unit};
use nalgebra::{DMatrix, DVector, Vector3};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::num::NonZeroUsize;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};

/// What a variable changes; the first index is the event's in the nominal `Schedule::events()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Control {
    /// Component 0..3 of a maneuver's delta-v in its own axes, m/s.
    DeltaV(usize, usize),
    /// Shift of a maneuver's epoch, s, to the nanosecond.
    Epoch(usize),
    /// Shift of a burn's start, s, to the nanosecond.
    Start(usize),
    /// A burn's duration, s.
    Duration(usize),
    /// Tangent a (0) or b (1) of a burn's or maneuver's direction: F becomes |F| unit(F^ + a u1 + b u2), with
    /// u1 and u2 as ADR 0039 defines them for the nominal direction.
    Pointing(usize, usize),
}

/// A free value and its box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Variable {
    /// What it changes.
    pub control: Control,
    /// Least value, in the control's unit.
    pub min: f64,
    /// Greatest value; the plan as written lies between the two.
    pub max: f64,
}

/// A Keplerian element, m or rad.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
pub enum Element {
    /// Semi-major axis, m.
    SemiMajorAxis,
    /// Eccentricity.
    Eccentricity,
    /// Inclination, rad.
    Inclination,
    /// Right ascension of the ascending node, rad.
    Raan,
    /// Argument of periapsis, rad.
    ArgPeriapsis,
    /// True anomaly, rad.
    TrueAnomaly,
}

/// What a condition reads of its spacecraft at [`Problem::epoch`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// Component 0..6 of [r; v] in the plan's frame, m and m/s.
    State(usize),
    /// Component 0..6 of [r; v] less the other spacecraft's, m and m/s.
    Relative(SpacecraftId, usize),
    /// An osculating element; the residual of an angle is taken in (-pi, pi].
    Element(Element),
    /// Distance to the other spacecraft, m.
    Range(SpacecraftId),
    /// The least margin over (fork, [`Problem::epoch`]] of the band at this place in the fork's constraints,
    /// in the band's unit, negative if violated (ADR 0054, "Amendment: the margin as a quantity").
    Margin(usize),
}

/// What a quantity must be, in its unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Bound {
    /// This value.
    Equal(f64),
    /// This or more.
    AtLeast(f64),
    /// This or less.
    AtMost(f64),
}

/// One condition on the plan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Condition {
    /// Whose quantity.
    pub spacecraft: SpacecraftId,
    /// What is read.
    pub quantity: Quantity,
    /// What it must be.
    pub bound: Bound,
    /// By how much it may miss, in the quantity's unit.
    pub tolerance: f64,
}

/// The search: conditions at one epoch, over the plan's own maneuvers and burns.
#[derive(Clone, Debug, PartialEq)]
pub struct Problem {
    /// When the conditions are read, after the events at that epoch.
    pub epoch: Epoch,
    /// The free values.
    pub variables: Vec<Variable>,
    /// What must hold.
    pub conditions: Vec<Condition>,
    /// Whether to minimise the total delta-v, or only to meet the conditions.
    pub delta_v: bool,
    /// Most branches to run.
    pub max_evaluations: u64,
}

/// How a search ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Every condition holds, and the delta-v is at a minimum if asked.
    Converged,
    /// No step improved the plan, or a margin's slopes to either side differ, as at a tie: no minimum is shown.
    Stalled,
    /// [`Problem::max_evaluations`] reached.
    Budget,
    /// The cancel flag was set.
    Cancelled,
}

/// The last plan accepted.
#[derive(Clone, Debug, PartialEq)]
pub struct Solution {
    /// How the search ended.
    pub status: Status,
    /// One value per variable.
    pub x: Vec<f64>,
    /// One value per condition; empty when nothing was evaluated.
    pub values: Vec<f64>,
    /// Indices of the conditions out of tolerance.
    pub violated: Vec<usize>,
    /// Total delta-v of the plan's events, m/s.
    pub delta_v: f64,
    /// Branches run.
    pub evaluations: u64,
    /// The solved schedule.
    pub events: Vec<Event>,
}

/// Why a search failed: the first guess or a derivative could not be evaluated.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum OptimiseError {
    /// A change was refused.
    #[error(transparent)]
    Branch(#[from] BranchError),
    /// A run failed.
    #[error(transparent)]
    Run(#[from] RunError),
    /// The value of the condition of this index is not finite, as an element's is without `mu`.
    #[error("condition {0}: the value is not finite")]
    NotFinite(usize),
    /// The condition of this index names a place that holds no band of its spacecraft.
    #[error("condition {0}: no band of its spacecraft there")]
    NoMargin(usize),
}

/// Solves `p` by changing the events of `s`, the nominal schedule of the run `fork` was forked from, with
/// up to `threads` branches at once; `mu`, m^3/s^2, is needed by [`Quantity::Element`]. `cancel` ends it early.
/// A variable on an event after [`Problem::epoch`] could change nothing there: it is refused with
/// [`BranchError::Outside`].
pub fn optimise(
    p: &Problem,
    mu: Option<f64>,
    s: &Schedule,
    fork: &Branch<'_>,
    threads: NonZeroUsize,
    cancel: &AtomicBool,
) -> Result<Solution, OptimiseError> {
    // The plan as written; a control its event lacks is refused here, before any run.
    let guess = |v: &Variable| {
        let (Control::DeltaV(i, _)
        | Control::Epoch(i)
        | Control::Start(i)
        | Control::Duration(i)
        | Control::Pointing(i, _)) = v.control;
        match (v.control, s.events().get(i)) {
            (Control::DeltaV(_, a), Some(Event::Maneuver(_, m))) => m.delta_v.get(a).copied(),
            (Control::Duration(_), Some(Event::Burn(_, u))) => Some(u.duration.to_seconds()),
            (Control::Epoch(_), Some(Event::Maneuver(..)))
            | (Control::Start(_), Some(Event::Burn(..)))
            | (Control::Pointing(_, 0 | 1), Some(_)) => Some(0.0),
            _ => None,
        }
        .ok_or(BranchError::NoSuchEvent)
    };
    let mut x = p.variables.iter().map(guess).collect::<Result<Vec<_>, _>>()?;
    let band = |(i, c): (usize, &Condition)| {
        let Quantity::Margin(k) = c.quantity else { return None };
        let own = fork.constraints.get(k).filter(|b| b.spacecraft == c.spacecraft);
        let Some(&Limit::Band(level, min, max)) = own.map(|b| &b.limit) else {
            return Some(Err(OptimiseError::NoMargin(i)));
        };
        Some(Ok(Constraint { spacecraft: c.spacecraft, limit: Limit::Band(level, min, max) }))
    };
    let bands = p.conditions.iter().enumerate().filter_map(band).collect::<Result<Vec<_>, _>>()?;
    let mut search = Search { p, mu, s, fork, bands: &bands, threads, cancel, evaluations: 0 };
    let mut values = vec![];
    let mut status = search.newton(&mut x, &mut values)?;
    if p.delta_v && !x.is_empty() && status == Status::Converged {
        status = search.sqp(&mut x, &mut values)?;
    }
    let events = search.events(&x)?;
    Ok(Solution {
        status,
        violated: violated(p, &values),
        delta_v: delta_v(&events, &fork.plan.world),
        evaluations: search.evaluations,
        events,
        x,
        values,
    })
}

/// A maneuver's delta-v, m/s, or a burn's force, N.
fn vector(e: Event) -> Vector3<f64> {
    match e {
        Event::Maneuver(_, m) => m.delta_v,
        Event::Burn(_, u) => u.thrust.force,
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => Vector3::zeros(),
    }
}

/// Total delta-v of `events`, m/s: |dv| of a maneuver, g0 isp ln(m0 / m1) of a burn (ADR 0016), with the
/// propellant of `w`, the world at their start, spent burn by burn.
fn delta_v(events: &[Event], w: &World) -> f64 {
    let mut propellant: Vec<f64> = w.state().spacecraft.iter().map(|s| s.propellant_mass).collect();
    let dv = |e: &Event| match e {
        Event::Maneuver(_, m) => m.delta_v.norm(),
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => 0.0,
        Event::Burn(id, u) => {
            let i = id.0 as usize;
            let m0 = w.config()[i].dry_mass + propellant[i];
            let spent = u.thrust.mass_flow() * (u.stop(propellant[i]) - u.start).to_seconds();
            propellant[i] -= spent;
            G0 * u.thrust.isp * (m0 / (m0 - spent)).ln()
        }
    };
    Schedule::new(events.to_vec()).events().iter().map(dv).sum()
}

/// What `c` reads of `w`, or takes from `least`, the least margins of the [`Quantity::Margin`] conditions in order; NaN
/// for a spacecraft or component that does not exist, an element without `mu` or a margin that is NaN throughout.
fn value(c: &Condition, w: &WorldState, mu: Option<f64>, least: &mut Margins) -> f64 {
    let orbit = |id: SpacecraftId| w.spacecraft.get(id.0 as usize).map(|s| s.orbit);
    let less = |id| orbit(c.spacecraft).zip(orbit(id)).map(|(a, b)| a.to_vector() - b.to_vector());
    match c.quantity {
        Quantity::State(k) => orbit(c.spacecraft).and_then(|o| o.to_vector().get(k).copied()),
        Quantity::Relative(id, k) => less(id).and_then(|d| d.get(k).copied()),
        Quantity::Range(id) => less(id).map(|d| d.fixed_rows::<3>(0).norm()),
        Quantity::Element(e) => orbit(c.spacecraft).zip(mu).map(|(o, mu)| {
            let k = to_keplerian(&o, mu);
            match e {
                Element::SemiMajorAxis => k.semi_major_axis,
                Element::Eccentricity => k.eccentricity,
                Element::Inclination => k.inclination,
                Element::Raan => k.raan,
                Element::ArgPeriapsis => k.arg_periapsis,
                Element::TrueAnomaly => k.true_anomaly,
            }
        }),
        Quantity::Margin(_) => least.next().flatten().map(|l| l.0),
    }
    .unwrap_or(f64::NAN)
}

/// `a - b` of `q`, in (-pi, pi] for an angle.
fn difference(q: Quantity, a: f64, b: f64) -> f64 {
    match q {
        Quantity::Element(Element::Raan | Element::ArgPeriapsis | Element::TrueAnomaly) => {
            PI - (PI - (a - b)).rem_euclid(TAU)
        }
        _ => a - b,
    }
}

/// The misses of `values` over their tolerances: 0 for an inequality that holds, an angle's in (-pi, pi].
fn scaled(p: &Problem, values: &[f64]) -> DVector<f64> {
    let miss = |c: &Condition, v: f64| match c.bound {
        Bound::Equal(b) => difference(c.quantity, v, b),
        Bound::AtLeast(b) => (v - b).min(0.0),
        Bound::AtMost(b) => (v - b).max(0.0),
    };
    let rows = p.conditions.iter().zip(values).map(|(c, v)| miss(c, *v) / c.tolerance);
    DVector::from_iterator(values.len(), rows)
}

/// The conditions whose miss is over their tolerance; one equal to it is met.
fn violated(p: &Problem, values: &[f64]) -> Vec<usize> {
    let miss = scaled(p, values);
    (0..values.len()).filter(|&i| miss[i].abs() > 1.0).collect()
}

/// The rows of `jac` whose miss in `r` is not 0, over their tolerances; the others 0.
fn missed(p: &Problem, jac: &Mat, r: &Col) -> Mat {
    DMatrix::from_fn(r.len(), jac.ncols(), |i, k| {
        if r[i].abs() > 0.0 { jac[(i, k)] / p.conditions[i].tolerance } else { 0.0 }
    })
}

/// -J+ r, the least-norm step that best cancels `r`, by [`solve`] on [0 J; J^T 0], whose eigenvalues are plus and minus
/// J's singular values and whose pseudo-inverse is [0 J+^T; J+ 0].
fn step(j: &Mat, r: &Col) -> Col {
    let (m, n) = j.shape();
    let mut k = Mat::zeros(m + n, m + n);
    k.view_mut((0, m), (m, n)).copy_from(j);
    k.view_mut((m, 0), (n, m)).tr_copy_from(j);
    solve(k, &r.clone().resize_vertically(m + n, 0.0)).0.rows(m, n).into_owned()
}

/// The least-norm s of K s = -r, K symmetric, without its eigenvalues under 1e-12 of the greatest, and whether it holds
/// to 1e-6 of r. By eigenvalues, as nalgebra 0.35.0's SVD gets some of these matrices wrong (ADR 0056).
fn solve(k: Mat, r: &Col) -> (Col, bool) {
    let (e, r) = (k.clone().symmetric_eigen(), -r);
    let least = 1e-12 * e.eigenvalues.amax();
    let part = |q: f64, l: f64| if l.abs() > least { q / l } else { 0.0 };
    let of = |r: &Col| &e.eigenvectors * e.eigenvectors.tr_mul(r).zip_map(&e.eigenvalues, part);
    let s = of(&r);
    // Refined once: a B of 250 beside unit rows else leaves 3e-11 of a step that is 0, and it climbs.
    let s = &s + of(&(&r - &k * &s));
    let solved = (k * &s - &r).norm() <= 1e-6 * r.norm();
    (s, solved)
}

/// `b` kept from singular, as |dv| has no curvature along itself: 1e-6 of its greatest diagonal entry more on each.
fn floored(b: &Mat) -> Mat {
    b + Mat::from_diagonal_element(b.nrows(), b.ncols(), 1e-6 * b.diagonal().max())
}

/// Whether `x` is on the least and the greatest edge of `v`, to 1e-9 of the box, or of the edge (at least 1) if the box
/// has only one: rounding ends a step 1e-15 inside.
fn on_edge(v: &Variable, x: f64) -> [bool; 2] {
    let span = Some(v.max - v.min).filter(|s| s.is_finite());
    let near = |edge: f64| 1e-9 * span.unwrap_or(edge.abs().max(1.0));
    [v.min, v.max].map(|edge| edge.is_finite() && (x - edge).abs() <= near(edge))
}

/// Whether a step `d` down `g` is spent: it climbs by 4 ulp of the delta-v `cost` at most, and is 1e-6 or gains no more.
fn spent(d: &Col, g: &Col, cost: f64) -> bool {
    let (gain, least) = (-g.dot(d), 4.0 * (cost.next_up() - cost));
    gain >= -least && (gain <= least || d.amax() <= 1e-6)
}

/// The difference step of `v` at `x`, in its unit: see [`Search::jacobian`].
fn signed_step(v: &Variable, x: f64) -> f64 {
    let h = match v.control {
        Control::DeltaV(..) => 1e-3,
        Control::Pointing(..) => 1e-4,
        _ => 0.1,
    };
    if x + h > v.max && x - h >= v.min { -h } else { h }
}

/// Whether a margin's row of `other`, by the opposite steps, is off that of `jac` by more than 1e-2 of its norm: 1.2 or
/// more where a tie passed for a minimum, at most 7.5e-3 at a smooth one (ADR 0054, the margin's item 8). Only a row
/// that holds the minimum counts, by its multiplier in `l`: 1e-9 of the delta-v's slope is over rounding.
fn apart(p: &Problem, jac: &Mat, other: &Mat, l: &Col) -> bool {
    let margin = |i: &usize| matches!(p.conditions[*i].quantity, Quantity::Margin(_));
    let holds = |i: &usize| l[*i].abs() * jac.row(*i).norm() > 1e-9;
    let off = |i| (other.row(i) - jac.row(i)).norm() > 1e-2 * jac.row(i).norm();
    (0..jac.nrows()).filter(margin).filter(holds).any(off)
}

/// The BFGS update of `b` for a step `s` that changed the gradient by `dg` and the Jacobian, of multipliers `l`, by `dj`,
/// damped to 0.2 of `b`'s curvature (Powell; Nocedal & Wright 2e, 18.2); a `b` still I is first scaled (Shanno-Phua).
fn bfgs(mut b: Mat, s: &Col, dg: &Col, dj: &Mat, l: &Col) -> Mat {
    let y = &(dg + dj.tr_mul(l));
    let sy = s.dot(y);
    if b.is_identity(0.0) && sy > 0.0 {
        b *= y.norm_squared() / sy;
    }
    let bs = &b * s;
    let sbs = s.dot(&bs);
    let theta = if sy >= 0.2 * sbs { 1.0 } else { 0.8 * sbs / (sbs - sy) };
    let r = theta * y + (1.0 - theta) * &bs;
    b - &bs * bs.transpose() / sbs + &r * r.transpose() / s.dot(&r)
}

/// A run's errors as the search's; a value that is not finite is the error of its condition.
fn checked(r: Result<Vec<f64>, RunError>) -> Result<Vec<f64>, OptimiseError> {
    let v = r.map_err(|e| match e {
        RunError::Branch(b) => OptimiseError::Branch(b),
        e => OptimiseError::Run(e),
    })?;
    v.iter().position(|v| !v.is_finite()).map_or(Ok(v), |i| Err(OptimiseError::NotFinite(i)))
}

type Mat = DMatrix<f64>;
type Col = DVector<f64>;
type Margins = std::vec::IntoIter<Option<(f64, Epoch)>>;

struct Search<'a> {
    p: &'a Problem,
    mu: Option<f64>,
    s: &'a Schedule,
    fork: &'a Branch<'a>,
    /// The bands the [`Quantity::Margin`] conditions name, in the conditions' order: all an evaluation watches.
    bands: &'a [Constraint],
    threads: NonZeroUsize,
    cancel: &'a AtomicBool,
    evaluations: u64,
}

impl<'a> Search<'a> {
    /// The events `x` changes, by index in the nominal schedule.
    fn edits(&self, x: &[f64]) -> Result<BTreeMap<usize, Event>, BranchError> {
        let (mut events, mut tilt) = (BTreeMap::new(), BTreeMap::new());
        for (v, &x) in self.p.variables.iter().zip(x) {
            let ns = (x * 1e9).round() * Unit::Nanosecond;
            let set = |d: Vector3<f64>, a| Vector3::from_fn(|k, _| if k == a { x } else { d[k] });
            match v.control {
                Control::DeltaV(i, a) => {
                    stage(&mut events, self.s, i, |e| Ok(with_vector(e, |d| set(d, a))))?;
                }
                Control::Epoch(i) => stage(&mut events, self.s, i, |e| match e {
                    Event::Maneuver(id, m) => {
                        Ok(Event::Maneuver(id, ImpulsiveManeuver { epoch: m.epoch + ns, ..m }))
                    }
                    Event::Burn(..)
                    | Event::Command(..)
                    | Event::Failure(..)
                    | Event::Ascent(..) => Err(BranchError::NoSuchEvent),
                })?,
                Control::Start(i) => stage(&mut events, self.s, i, |e| shifted(e, x))?,
                Control::Duration(i) => stage(&mut events, self.s, i, |e| match e {
                    Event::Burn(id, u) => Ok(Event::Burn(id, FiniteBurn { duration: ns, ..u })),
                    Event::Maneuver(..)
                    | Event::Command(..)
                    | Event::Failure(..)
                    | Event::Ascent(..) => Err(BranchError::NoSuchEvent),
                })?,
                Control::Pointing(i, k) => {
                    let e = self.s.events().get(i).ok_or(BranchError::NoSuchEvent)?;
                    let (u1, u2) = tangents(vector(*e));
                    *tilt.entry(i).or_insert_with(Vector3::zeros) +=
                        x * if k == 0 { u1 } else { u2 };
                }
            }
        }
        for (i, t) in tilt {
            let point = |f: Vector3<f64>| f.norm() * (f.normalize() + t).normalize();
            stage(&mut events, self.s, i, |e| Ok(with_vector(e, point)))?;
        }
        Ok(events)
    }

    fn events(&self, x: &[f64]) -> Result<Vec<Event>, BranchError> {
        let edits = self.edits(x)?;
        Ok(self.s.events().iter().enumerate().map(|(i, e)| *edits.get(&i).unwrap_or(e)).collect())
    }

    /// The total delta-v at `x`, m/s.
    fn cost(&self, x: &[f64]) -> Result<f64, BranchError> {
        Ok(delta_v(&self.events(x)?, &self.fork.plan.world))
    }

    /// The gradient of [`Self::cost`]: central differences of 1e-3 in each unit, free of a run and so of its noise.
    fn gradient(&self, x: &[f64]) -> Result<Col, BranchError> {
        let x = DVector::from_column_slice(x);
        let slope = |j| {
            let h = DMatrix::identity(x.len(), x.len()).column(j) * 1e-3;
            Ok((self.cost((&x + &h).as_slice())? - self.cost((&x - &h).as_slice())?) / 2e-3)
        };
        (0..x.len()).map(slope).collect::<Result<Vec<_>, _>>().map(DVector::from_vec)
    }

    /// The fork with `x` applied, ending at the problem's epoch.
    fn branch(&self, x: &[f64]) -> Result<Branch<'a>, BranchError> {
        let mut b = self.fork.clone();
        b.constrain(self.bands);
        let late: Vec<_> = b
            .plan
            .schedule
            .events()
            .iter()
            .filter(|e| et(e.epoch()) > et(self.p.epoch))
            .copied()
            .collect();
        for e in &late {
            b.cancel(e)?;
        }
        b.set_end(self.p.epoch)?;
        for (i, e) in self.edits(x)? {
            b.cancel(&self.s.events()[i])?;
            b.schedule(e)?;
        }
        Ok(b)
    }

    /// The conditions' values at the end of `run`; its samples, which cost, are pulled only to fold margins.
    fn read(&self, mut run: Run<'_>) -> Result<Vec<f64>, RunError> {
        if !self.bands.is_empty() {
            while run.next_sample()?.is_some() {}
        }
        let (mut least, w) = (run.least().into_iter(), run.finish()?);
        Ok(self.p.conditions.iter().map(|c| value(c, w.state(), self.mu, &mut least)).collect())
    }

    /// The values at each of `xs`, by slot; `None` if they would pass the budget or the search is cancelled.
    fn batch(&mut self, xs: &[Vec<f64>]) -> Option<Vec<Result<Vec<f64>, RunError>>> {
        let n = xs.len() as u64;
        if self.cancel.load(Relaxed) || self.evaluations + n > self.p.max_evaluations {
            return None;
        }
        self.evaluations += n;
        let branch = |k: usize| self.branch(&xs[k]);
        let out = predict(self.threads, xs.len(), self.cancel, branch, |_, run| self.read(run));
        (!self.cancel.load(Relaxed)).then_some(out)
    }

    fn stopped(&self) -> Status {
        if self.cancel.load(Relaxed) { Status::Cancelled } else { Status::Budget }
    }

    /// The forward-difference Jacobian at `x`, with the `values` there, as n + 1 branches; h is 1e-3 m/s, 1e-4 or
    /// 0.1 s, and -h where x + h would pass the max and x - h not the min (ADR 0052).
    fn jacobian(
        &mut self,
        x: &[f64],
        values: &mut Vec<f64>,
    ) -> Result<Option<DMatrix<f64>>, OptimiseError> {
        let p = self.p;
        let h = |j: usize| signed_step(&p.variables[j], x[j]);
        let xs: Vec<_> = (0..=x.len())
            .map(|k| (0..x.len()).map(|j| x[j] + if j + 1 == k { h(j) } else { 0.0 }).collect())
            .collect();
        let Some(out) = self.batch(&xs) else { return Ok(None) };
        let f = out.into_iter().map(checked).collect::<Result<Vec<_>, _>>()?;
        let d = DMatrix::from_fn(f[0].len(), x.len(), |i, j| {
            difference(self.p.conditions[i].quantity, f[j + 1][i], f[0][i]) / h(j)
        });
        values.clone_from(&f[0]);
        Ok(Some(d))
    }

    /// `Converged` at a minimum `x` if the opposite steps that stay in the box give the margins' rows of `jac` again: one
    /// that mixes tied minima by column can make a step look spent (ADR 0054). A step that cannot run confirms nothing.
    fn confirmed(&mut self, x: &[f64], values: &[f64], jac: &Mat, l: &Col) -> Status {
        let (p, vars) = (self.p, &self.p.variables);
        let h = |j: usize| signed_step(&vars[j], x[j]);
        let back = |j: usize, k: usize| x[k] - if k == j { h(j) } else { 0.0 };
        let inside = |&j: &usize| (vars[j].min..=vars[j].max).contains(&back(j, j));
        let free: Vec<_> = (0..x.len()).filter(inside).collect();
        let xs: Vec<_> = free.iter().map(|&j| (0..x.len()).map(|k| back(j, k)).collect()).collect();
        let Some(out) = self.batch(&xs) else { return self.stopped() };
        let same = out.into_iter().map(checked).collect::<Result<Vec<_>, _>>().is_ok_and(|f| {
            // A column not retaken stays as it is: no difference, but in the row's norm.
            let mut other = jac.clone();
            for (&j, f) in free.iter().zip(&f) {
                let rise = Col::from_column_slice(values) - Col::from_column_slice(f);
                other.set_column(j, &(rise / h(j)));
            }
            !apart(p, jac, &other, l)
        });
        if same { Status::Converged } else { Status::Stalled }
    }

    /// Phase 1 (ADR 0052): damped least-norm Newton steps on the misses over their tolerances, a violated
    /// inequality held at its bound, each trial clamped to the box.
    fn newton(&mut self, x: &mut Vec<f64>, values: &mut Vec<f64>) -> Result<Status, OptimiseError> {
        let p = self.p;
        loop {
            let Some(jac) = self.jacobian(x, values)? else { return Ok(self.stopped()) };
            let r = scaled(p, values);
            if violated(p, values).is_empty() {
                return Ok(Status::Converged);
            }
            let mut j = missed(p, &jac, &r);
            // A variable at an edge whose step leaves the box is held there; the others make up for it.
            let dx = loop {
                let dx = step(&j, &r);
                let out = |&k: &usize| {
                    let v = &p.variables[k];
                    j.column(k).amax() > 0.0
                        && (x[k] <= v.min && dx[k] < 0.0 || x[k] >= v.max && dx[k] > 0.0)
                };
                let Some(k) = (0..x.len()).find(out) else { break dx };
                j.column_mut(k).fill(0.0);
            };
            let clamp = |k: usize, y: f64| y.max(p.variables[k].min).min(p.variables[k].max);
            let mut taken = None;
            for a in (0..11).map(|k| 0.5_f64.powi(k)) {
                let y: Vec<_> = (0..x.len()).map(|k| clamp(k, x[k] + a * dx[k])).collect();
                let Some(out) = self.batch(std::slice::from_ref(&y)) else {
                    return Ok(self.stopped());
                };
                let v = out.into_iter().next().and_then(|r| checked(r).ok());
                if let Some(v) = v.filter(|v| scaled(p, v).norm() < r.norm()) {
                    taken = Some((y, v));
                    break;
                }
            }
            let Some((y, v)) = taken else { return Ok(Status::Stalled) };
            (*x, *values) = (y, v);
            if violated(p, values).is_empty() {
                return Ok(Status::Converged);
            }
        }
    }

    /// Phase 2 (ADR 0052): feasible reduced-gradient SQP on the delta-v, from an `x` that meets the conditions.
    fn sqp(&mut self, x: &mut Vec<f64>, values: &mut Vec<f64>) -> Result<Status, OptimiseError> {
        let mut b = DMatrix::identity(x.len(), x.len());
        let Some(mut jac) = self.jacobian(x, values)? else { return Ok(self.stopped()) };
        let mut g = self.gradient(x)?;
        loop {
            let (d, l, least) = self.direction(&floored(&b), &g, &jac, x, values);
            let cost = self.cost(x)?;
            if least && spent(&d, &g, cost) {
                let tied = !self.bands.is_empty();
                return Ok(if tied {
                    self.confirmed(x, values, &jac, &l)
                } else {
                    Status::Converged
                });
            }
            let [y, v] = match self.lower(x, cost, &d, &jac) {
                Ok(taken) => taken,
                Err(status) => return Ok(status),
            };
            let s = DVector::from_fn(x.len(), |k, _| y[k] - x[k]);
            (*x, *values) = (y, v);
            let Some(jac1) = self.jacobian(x, values)? else { return Ok(self.stopped()) };
            let g1 = self.gradient(x)?;
            b = bfgs(b, &s, &(&g1 - g), &(&jac1 - jac), &l);
            (jac, g) = (jac1, g1);
        }
    }

    /// The step d of [B A^T; A 0] [d; l] = [-g; c], the conditions' multipliers, and whether it can be a least: the system
    /// holds and every held row's multiplier has the right sign. A holds the equalities (c = 0) and, added singly, the
    /// row d passes furthest: an inequality's bound (c the way left to it) or an edge x is on (c = 0). A held row that d
    /// would gain by leaving is released, the most wrong first, once.
    fn direction(&self, b: &Mat, g: &Col, jac: &Mat, x: &[f64], v: &[f64]) -> (Col, Col, bool) {
        let ((m, n), p) = (jac.shape(), self.p);
        // Unit rows, the conditions' then the variables', keep the singular values near B's; a zero row stays zero.
        let norm = |i: usize| Some(jac.row(i).norm()).filter(|n| n.is_normal()).unwrap_or(1.0);
        let a = DMatrix::from_fn(m + n, n, |i, k| {
            if i < m { jac[(i, k)] / norm(i) } else { f64::from(i - m == k) }
        });
        // The way `w` left to the bound of condition i along its row, none within its tolerance.
        let way = |i: usize, w: f64| w * f64::from(w.abs() > p.conditions[i].tolerance) / norm(i);
        // `ad`, a row's A d, kept to what its bound or edge allows.
        let allowed = |i: usize, ad: f64| match p.conditions.get(i).map(|c| c.bound) {
            Some(Bound::Equal(_)) => 0.0,
            Some(Bound::AtLeast(b)) => ad.max(way(i, b - v[i])),
            Some(Bound::AtMost(b)) => ad.min(way(i, b - v[i])),
            None => {
                let on = on_edge(&p.variables[i - m], x[i - m]);
                let [least, most] = on.map(|on| if on { 0.0 } else { f64::INFINITY });
                ad.max(-least).min(most)
            }
        };
        let equal = |i: &usize| matches!(p.conditions[*i].bound, Bound::Equal(_));
        // By row, c and the side of 0 where its multiplier is wrong: under at a greatest value, over at a least, else none.
        let mut held: BTreeMap<_, _> = (0..m).filter(equal).map(|i| (i, (0.0, None))).collect();
        let mut released = BTreeSet::new();
        loop {
            let mut kkt = b.clone().resize(n + m + n, n + m + n, 0.0);
            let mut r = g.clone().resize_vertically(n + m + n, 0.0);
            for (&i, &(c, _)) in &held {
                kkt.view_mut((n + i, 0), (1, n)).copy_from(&a.row(i));
                kkt.view_mut((0, n + i), (n, 1)).tr_copy_from(&a.row(i));
                r[n + i] = -c;
            }
            let (sol, solved) = solve(kkt, &r);
            let mut wrong: Vec<_> = held.iter().map(|(&i, h)| (i, sol[n + i], h.1)).collect();
            wrong.retain(|(_, l, side)| l.partial_cmp(&0.0) == *side);
            let worst = wrong.iter().filter(|w| !released.contains(&w.0));
            if let Some(&(i, ..)) = worst.max_by(|p, q| p.1.abs().total_cmp(&q.1.abs())) {
                held.remove(&i);
                released.insert(i);
                continue;
            }
            let ad = &a * sol.rows(0, n);
            let free = (0..m + n).filter(|i| !held.contains_key(i));
            let past = free.map(|i| (i, allowed(i, ad[i]))).map(|(i, c)| (i, c, (ad[i] - c).abs()));
            // A row passed by no more than the solution's rounding is not passed.
            let past = past.filter(|p| p.2 > 1e-12 * sol.norm());
            let Some((i, c, _)) = past.max_by(|p, q| p.2.total_cmp(&q.2)) else {
                let d = DVector::from_fn(n, |k, _| allowed(m + k, sol[k]));
                let l = DVector::from_fn(m, |i, _| sol[n + i] / norm(i));
                return (d, l, solved && wrong.is_empty());
            };
            held.insert(i, (c, 0.0.partial_cmp(&ad[i])));
        }
    }

    /// The first plan along `d` from `x` that meets the conditions under `cost` m/s, and its values: the largest step
    /// in the box up to 1, halved to 1e-6, restored by chord Newton steps on the variables off their edges.
    fn lower(&mut self, x: &[f64], cost: f64, d: &Col, jac: &Mat) -> Result<[Vec<f64>; 2], Status> {
        let (p, vars) = (self.p, &self.p.variables);
        let edge = |k: usize| if d[k].is_sign_negative() { vars[k].min } else { vars[k].max };
        // The step that takes a variable to its edge; infinite or NaN for one that d leaves alone.
        let reach = |k: usize| (edge(k) - x[k]) / d[k];
        let most = (0..x.len()).map(reach).fold(1.0, f64::min);
        for a in (0..20).map(|k| most * 0.5_f64.powi(k)) {
            let to = |k| if reach(k) <= a { edge(k) } else { x[k] + a * d[k] };
            let mut y: Vec<_> = (0..x.len()).map(to).collect();
            let off = |k: usize| on_edge(&vars[k], y[k]) == [false; 2];
            let free = Mat::from_fn(jac.nrows(), x.len(), |i, k| jac[(i, k)] * f64::from(off(k)));
            for _ in 0..=10 {
                let out = self.batch(std::slice::from_ref(&y)).ok_or_else(|| self.stopped())?;
                let Some(v) = out.into_iter().next().and_then(|r| checked(r).ok()) else { break };
                let r = scaled(p, &v);
                if violated(p, &v).is_empty() {
                    let fit = vars.iter().zip(&y).all(|(v, y)| (v.min..=v.max).contains(y));
                    if fit && self.cost(&y).is_ok_and(|c| c < cost) {
                        return Ok([y, v]);
                    }
                    break;
                }
                y.iter_mut().zip(&step(&missed(p, &free, &r), &r)).for_each(|(y, dy)| *y += dy);
            }
        }
        Err(Status::Stalled)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint::Level;
    use crate::run::Plan;
    use crate::world::{Phase, SpacecraftConfig, SpacecraftState};
    use approx::assert_relative_eq;
    use apsis_core::force::{ForceModel, PointMass};
    use apsis_core::maneuver::{Axes, Thrust};
    use apsis_core::propagator::{Integrator, Method};
    use apsis_core::{frame::FrameId, state::CartesianState};
    use std::sync::LazyLock;

    static FORCES: LazyLock<[Vec<Box<dyn ForceModel>>; 1]> =
        LazyLock::new(|| [vec![Box::new(PointMass { mu: 3.986004418e14 }) as _]]);

    /// A 7000 km circle at 0.5 rad of inclination, 10 kg dry and 50 kg of propellant, running `events`.
    fn plan(events: Vec<Event>) -> Plan {
        let (epoch, frame, v) = (Epoch::from_et_seconds(0.0), FrameId::EARTH_J2000, 7546.0);
        let (position, velocity) =
            ([7e6, 0.0, 0.0].into(), [0.0, v * 0.5_f64.cos(), v * 0.5_f64.sin()].into());
        let orbit = CartesianState { epoch, frame, position, velocity };
        let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
        let integrator = Integrator { method, max_steps: 100_000 };
        let (drag, radiation) = (None, None);
        let c = SpacecraftConfig {
            name: "s".into(),
            dry_mass: 10.0,
            drag,
            radiation,
            integrator,
            mass_properties: None,
            subsystems: None,
            control: None,
            vehicle: None,
        };
        let state = SpacecraftState {
            orbit,
            propellant_mass: 50.0,
            covariance: None,
            attitude: None,
            subsystems: None,
            control: None,
            phase: Phase::Free,
        };
        let world = World::new(vec![c].into(), WorldState { spacecraft: vec![state] }).unwrap();
        let end = epoch + Unit::Second * 20_000;
        Plan { world, end, output: end - epoch, schedule: Schedule::new(events) }
    }

    /// The nominal schedule of `events` and a branch forked at the start.
    fn fork(events: Vec<Event>) -> (Schedule, Branch<'static>) {
        let plan = plan(events);
        let s = plan.schedule.clone();
        let mut run = Run::new(plan, &*FORCES, &[], &[]).unwrap();
        run.next_sample().unwrap();
        (s, run.fork().unwrap())
    }

    /// Conditions on the components `bounds` of the state, at `t` s, to 1e-3, over `controls`.
    fn problem(t: f64, controls: &[Control], bounds: &[(usize, Bound)], most: u64) -> Problem {
        let state = |&(k, bound)| Condition {
            spacecraft: SpacecraftId(0),
            quantity: Quantity::State(k),
            bound,
            tolerance: 1e-3,
        };
        let variable = |&control| Variable { control, min: -1e4, max: 1e4 };
        Problem {
            epoch: Epoch::from_et_seconds(t),
            variables: controls.iter().map(variable).collect(),
            conditions: bounds.iter().map(state).collect(),
            delta_v: false,
            max_evaluations: most,
        }
    }

    fn maneuver(t: f64, dv: [f64; 3]) -> Event {
        let (epoch, delta_v, axes) = (Epoch::from_et_seconds(t), dv.into(), Axes::Inertial);
        Event::Maneuver(SpacecraftId(0), ImpulsiveManeuver { epoch, delta_v, axes })
    }

    fn burn(t: f64, isp: f64, seconds: i64) -> Event {
        let thrust = Thrust { force: [10.0, 0.0, 0.0].into(), isp, axes: Axes::Inertial };
        let (start, duration) = (Epoch::from_et_seconds(t), Unit::Second * seconds);
        Event::Burn(SpacecraftId(0), FiniteBurn { start, duration, thrust })
    }

    // Three periods after the impulse. The ADR 0052 prototype puts a forward step of 1e-3 m/s within 1.3e-7 of a
    // central one of 1e-2 m/s. A pointing column errs h / 2 = 5e-5 at a = 0, where unit(F^ + a u1)'' is -F^;
    // a central step of 1e-3 errs 2e-7.
    #[test]
    fn forward_jacobian_matches_central_differences() {
        let (s, fork) = fork(vec![maneuver(600.0, [10.0, 20.0, 5.0])]);
        let controls = [0, 1, 2].map(|a| Control::DeltaV(0, a));
        let controls = [&controls[..], &[Control::Pointing(0, 0)]].concat();
        let p =
            problem(20_000.0, &controls, &[0, 1, 2, 3, 4, 5].map(|k| (k, Bound::Equal(0.0))), 100);
        let mut search = search(&p, &s, &fork);
        let (x, h) = ([10.0, 20.0, 5.0, 0.0], [1e-2, 1e-2, 1e-2, 1e-3]);
        let forward = search.jacobian(&x, &mut vec![]).unwrap().unwrap();
        let xs: Vec<_> = (0..8)
            .map(|k| {
                let mut y = x.to_vec();
                y[k / 2] += if k % 2 == 0 { h[k / 2] } else { -h[k / 2] };
                y
            })
            .collect();
        let f: Vec<_> = search.batch(&xs).unwrap().into_iter().map(Result::unwrap).collect();
        let central = DMatrix::from_fn(6, 4, |i, j| (f[2 * j][i] - f[2 * j + 1][i]) / (2.0 * h[j]));
        for (j, tol) in [1e-5, 1e-5, 1e-5, 1e-4].into_iter().enumerate() {
            let (a, b) = (forward.column(j), central.column(j));
            assert_relative_eq!(a, b, epsilon = tol * b.amax(), max_relative = tol);
        }
    }

    // A 500 m/s prograde impulse at the epoch gives e = 0.14 and a true anomaly of atan2 of the radial velocity,
    // r v_t / (mu e) = 1e-3 rad per m/s of it: just under 2 pi at the -0.3 m/s guess. Met to 1e-8 rad, then
    // 5e-4 m/s short of it, a forward step of 1e-3 m/s crosses periapsis: it must read the central difference,
    // not -2 pi / h; 1e-5 as above.
    #[test]
    fn a_true_anomaly_of_0_is_met_from_just_under_2_pi() {
        let (epoch, delta_v) = (Epoch::from_et_seconds(600.0), [-0.3, 500.0, 0.0].into());
        let impulse = ImpulsiveManeuver { epoch, delta_v, axes: Axes::Rtn };
        let (s, fork) = fork(vec![Event::Maneuver(SpacecraftId(0), impulse)]);
        let mut p = problem(600.0, &[Control::DeltaV(0, 0)], &[(0, Bound::Equal(0.0))], 100);
        let anomaly = Quantity::Element(Element::TrueAnomaly);
        (p.conditions[0].quantity, p.conditions[0].tolerance) = (anomaly, 1e-8);
        let mut search = Search { mu: Some(3.986004418e14), ..search(&p, &s, &fork) };
        let (mut x, mut values) = (vec![-0.3], vec![]);
        assert_eq!(search.newton(&mut x, &mut values), Ok(Status::Converged));
        let y = x[0] - 5e-4;
        let forward = search.jacobian(&[y], &mut values).unwrap().unwrap()[(0, 0)];
        let f = search.batch(&[vec![y + 1e-3], vec![y - 1e-3]]).unwrap();
        let [a, b] = [&f[0], &f[1]].map(|r| r.as_ref().unwrap()[0]);
        assert_relative_eq!(forward, (a - b + TAU) / 2e-3, max_relative = 1e-5);
    }

    fn search<'a>(p: &'a Problem, s: &'a Schedule, fork: &'a Branch<'a>) -> Search<'a> {
        static CANCEL: AtomicBool = AtomicBool::new(false);
        let (threads, cancel) = (NonZeroUsize::MIN, &CANCEL);
        Search { p, mu: None, s, fork, bands: &[], threads, cancel, evaluations: 0 }
    }

    // d|dv| is dv's unit vector, a burn's F / m1 (its last mass) per s; a difference of 10 times the step errs 1e-7.
    #[test]
    fn delta_v_gradient_matches_closed_forms_and_a_central_difference() {
        use Control::{DeltaV, Duration};
        let (s, fork) = fork(vec![maneuver(600.0, [10.0, 20.0, 5.0]), burn(700.0, 100.0, 60)]);
        let p = problem(800.0, &[DeltaV(0, 0), DeltaV(0, 1), DeltaV(0, 2), Duration(1)], &[], 0);
        let search = search(&p, &s, &fork);
        let x = DVector::from_column_slice(&[10.0, 20.0, 5.0, 60.0]);
        let (n, m1) = (525_f64.sqrt(), 60.0 - 600.0 / 980.665);
        let g = search.gradient(x.as_slice()).unwrap();
        for (j, want) in [10.0 / n, 20.0 / n, 5.0 / n, 10.0 / m1].into_iter().enumerate() {
            let h = DMatrix::identity(4, 4).column(j) * 1e-2;
            let [a, b] = [&x + &h, &x - &h].map(|y| search.cost(y.as_slice()).unwrap());
            assert_relative_eq!(g[j], want, max_relative = 1e-5);
            assert_relative_eq!(g[j], (a - b) / 2e-2, max_relative = 1e-5);
        }
    }

    /// [`Search::direction`] of impulse parts under `bounds`, to 1e-3, on the rows `jac` of values `v`: d, then l.
    fn direct(bounds: &[(usize, Bound)], [b, g, jac, x, v]: [&[f64]; 5]) -> (Vec<f64>, bool) {
        let ((s, fork), m, n) = (fork(vec![]), v.len(), x.len());
        let p = problem(1.0, &vec![Control::DeltaV(0, 0); n], bounds, 0);
        let (b, jac) = (Mat::from_row_slice(n, n, b), Mat::from_row_slice(m, n, jac));
        let got = search(&p, &s, &fork).direction(&b, &Col::from_column_slice(g), &jac, x, v);
        ([got.0.as_slice(), got.1.as_slice()].concat(), got.2)
    }

    // B = I: d is the pull less its part along the rows held. A pull along 80 deg passes row 1 (0 deg, at its bound) and
    // further row 2 (70 deg, norm 2, 0.02 off), held alone at the least. An edge holds only an outward pull.
    #[test]
    fn a_step_holds_the_row_it_passes_furthest_and_an_edge_only_outward() {
        let unit = |deg: f64| [deg.to_radians().cos(), deg.to_radians().sin()];
        let ([a, b], (sin, cos)) = (unit(70.0), 10_f64.to_radians().sin_cos());
        let [c, d] = [0, 1].map(|k| sin * unit(160.0)[k] + 0.01 * unit(70.0)[k]);
        for (g, x, v, want) in [
            (unit(260.0), [0.0; 2], [3.0, 2.98], [c, d, 0.0, (cos - 0.01) / 2.0]),
            ([-1.0; 2], [-1e4, 1e4], [-9.0; 2], [1.0, 0.0, 0.0, 0.0]),
            ([1.0; 2], [-1e4, 1e4], [-9.0; 2], [0.0, -1.0, 0.0, 0.0]),
        ] {
            let at = [&[1.0, 0.0, 0.0, 1.0][..], &g, &[1.0, 0.0, 2.0 * a, 2.0 * b], &x, &v];
            let got = direct(&[(0, Bound::AtMost(3.0)); 2], at);
            assert_relative_eq!(got.0[..], want[..], epsilon = 1e-14);
        }
    }

    // The pull (1, 2) passes row 0, (1, 0), by 4 and row 1, (0.6, 0.8), by 2.8. Row 1 alone has l = 2.8 / 1.6 = 1.75 and
    // d = B^-1 (pull - 1.75 row 1), inside row 0: held first, 0 is released with l = -0.5. Then mirrored, row 0 an edge.
    // Last, g = -(7 row 0 + 12 row 2), so d = 0 is least, but a row returns and three are held: no minimum to report.
    #[test]
    fn a_held_row_of_a_wrong_signed_multiplier_is_released_beside_one_that_stays() {
        let (b, jac) = ([0.25, 0.0, 0.0, 4.0], [1.0, 0.0, 0.6, 0.8]);
        let (most, least) = ((0, Bound::AtMost(3.0)), (0, Bound::AtLeast(3.0)));
        for (sign, bound, x, v) in [(1.0, most, 0.0, 3.0), (-1.0, least, -1e4, 9.0)] {
            let got = direct(&[bound; 2], [&b, &[-sign, -2.0 * sign], &jac, &[x, 0.0], &[v, 3.0]]);
            let want = [-0.2, 0.15, 0.0, 1.75].map(|w| w * sign);
            assert_relative_eq!(got.0[..], want[..], epsilon = 1e-14);
            assert!(got.1);
        }
        let (b, jac) = ([11.0, -4.0, -4.0, 3.0], [-2.0, 1.0, -4.0, -3.0, 1.0, -1.0]);
        let got = direct(&[most; 3], [&b, &[2.0, 5.0], &jac, &[0.0; 2], &[3.0, -2.0, 3.0]]);
        assert!(got.0[0].abs() > 0.1 && !got.1);
    }

    // Case 14 of the ADR 0052 validation, exact in rationals. Released least wrong first, d stays 0 and l = [0, 4.5].
    #[test]
    fn the_most_wrong_multiplier_is_released_first() {
        let b = [15.0, 8.0, -7.0, 8.0, 13.0, 4.0, -7.0, 4.0, 15.0];
        let (g, jac) = ([-3.0, 9.0, 8.0], [-1.0, 3.0, 0.0, 3.0, -2.0, -2.0]);
        let bounds = [(0, Bound::AtLeast(0.0)), (0, Bound::AtMost(0.0))];
        let got = direct(&bounds, [&b, &g, &jac, &[-1e4, 1e4, -1e4], &[1.0, 0.0]]);
        assert_relative_eq!(got.0[..], [0.0, -0.05, 0.05, 0.0, 4.275], epsilon = 1e-11);
        assert!(got.1);
    }

    // Two variables on three rows, held together with rightly signed multipliers: they contradict, so no minimum.
    #[test]
    fn held_rows_that_contradict_are_no_minimum() {
        let (b, jac) = ([9.0, -4.0, -4.0, 3.0], [-3.0, 2.0, 1.0, 0.0, -2.0, 3.0]);
        let v = [3.0, 2.0, 3.0 - 13_f64.sqrt()];
        let got = direct(&[(0, Bound::AtMost(3.0)); 3], [&b, &[-3.0, -5.0], &jac, &[0.0; 2], &v]);
        assert!(got.0[2..].iter().all(|&l| l > 0.0) && !got.1, "{got:?}");
    }

    // Case 13 of the ADR 0052 validation, condition 153, by LU at 50 digits. The SVD gives -813.5 for 145.0.
    #[test]
    fn a_kkt_matrix_the_svd_gets_wrong_is_solved() {
        let [c, p, q] = [0.00043494429892031546, 0.8788171127259792, 0.4771587601417097];
        #[rustfmt::skip]
        let k = [
            0.006535874488978532, -0.00015298928262108568, 1.217315306232652e-5, 0.0, 0.0,
            -0.00015298928262108568, 0.00408444970447327, c, p, q,
            1.217315306232652e-5, c, 0.005238862422210754, -q, p,
            0.0, p, -q, 0.0, 0.0,
            0.0, q, p, 0.0, 0.0,
        ];
        let r = [-0.95419151649878, 0.29205841100577, -0.064964870460926, 44.967607916551, 0.0];
        let s = solve(Mat::from_row_slice(5, 5, &k), &Col::from_column_slice(&r)).0;
        let want = [145.0279447178, -39.518303355, 21.45668804, -0.088239102124, -0.084346347301];
        assert_relative_eq!(s.as_slice(), &want[..], max_relative = 1e-10);
    }

    // An eigenvalue of 1e-12 of the greatest is dropped, and its part of r missed: 1e-6 of r may be. Last, an edge under a
    // stiff B holds a step at 0: unrefined, that is 5e-13 and the multiplier errs 1.6e-8.
    #[test]
    fn a_solve_drops_no_more_than_1e_6_of_the_right_side_and_is_refined() {
        for (k, r, want, holds) in [
            ([1.0, 0.0, 0.0, 1e-12], [1e3, 1e-4], [-1e3, 0.0], true),
            ([1e6, 0.0, 0.0, 1e-7], [1e6, 1e1], [-1.0, 0.0], false),
            ([1e6, 0.0, 0.0, -1e-5], [1e6, 1e1], [-1.0, 1e6], true),
            ([3e4, 1.0, 1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], true),
        ] {
            let [r, want] = [r, want].map(|v| Col::from_column_slice(&v));
            let (s, solved) = solve(Mat::from_row_slice(2, 2, &k), &r);
            assert_relative_eq!(s, want, epsilon = 1e-15, max_relative = 1e-15);
            assert_eq!(solved, holds);
        }
    }

    #[test]
    fn a_curvature_is_floored_at_1e_6_of_the_greatest() {
        let b = floored(&Mat::from_row_slice(2, 2, &[2e6, 3.0, 3.0, 0.0]));
        assert_eq!(b, Mat::from_row_slice(2, 2, &[2e6 + 2.0, 3.0, 3.0, 2.0]));
    }

    // B = I and one row. A zero one holds nothing, one of 1e14 does not drown B. 1 tolerance from the bound is at it, 2 are
    // a way of 2; passing it by 1e-12 of the solution is not passing it.
    #[test]
    fn a_row_is_held_by_its_tolerance_and_not_by_rounding() {
        let most = Bound::AtMost(1e-3);
        for (row, bound, v, g, want) in [
            (1e14, most, 0.0, [-1.0, -1.0], [0.0, 1.0, 1e-14]),
            (0.0, Bound::Equal(0.0), 0.0, [-1.0, -1.0], [1.0, 1.0, 0.0]),
            (1.0, most, 0.0, [-1.0, -1.0], [0.0, 1.0, 1.0]),
            (1.0, most, -1e-3, [-1.0, -1.0], [2e-3, 1.0, 1.0 - 2e-3]),
            (1.0, most, 1e-3, [-1e-12 * 4.0, -4.0], [1e-12 * 4.0, 4.0, 0.0]),
        ] {
            let at = [&[1.0, 0.0, 0.0, 1.0][..], &g, &[row, 0.0], &[0.0; 2], &[v]];
            assert_relative_eq!(direct(&[(0, bound)], at).0[..], want[..], epsilon = 1e-14);
        }
    }

    // 1e-9 of a box of 2e9 is 2. A box with one edge has 1e-9 of that, at least 1e-9; its other side has no edge.
    #[test]
    fn an_edge_reaches_1e_9_of_the_box() {
        let on = |min, max, x| on_edge(&Variable { control: Control::Epoch(0), min, max }, x);
        let near = [-1e9 + 1.9, -1e9 + 2.1, 1e9 - 1.9, 1e9 - 2.1].map(|x| on(-1e9, 1e9, x));
        assert_eq!(near, [[true, false], [false; 2], [false, true], [false; 2]]);
        let near = [20.0 - 1e-8, 20.0 - 3e-8, 0.0].map(|x| on(f64::NEG_INFINITY, 20.0, x));
        assert_eq!(near, [[false, true], [false; 2], [false; 2]]);
        assert_eq!([9e-10, 2e-9].map(|x| on(0.0, f64::INFINITY, x)), [[true, false], [false; 2]]);
    }

    // At 5e15 an ulp is 1: a gain of 4 is spent, of 5 not, unless the step is 1e-6 or less; a climb of 5 never.
    #[test]
    fn a_step_is_spent_at_1e_6_or_a_gain_of_4_ulp_but_not_uphill() {
        let of = |(d, g): (_, f64)| spent(&Col::from_vec(vec![d]), &Col::from_vec(vec![-g]), 5e15);
        let steps = [(1.0, 4.0), (1.0, 5.0), (1e-6, 1e9), (2e-6, 1e9), (1.0, -4.0), (1e-6, -5e7)];
        assert_eq!(steps.map(of), [true, false, true, false, true, false]);
    }

    // v_x after impulses a (beside 300 m/s along y) and b at the epoch is v + a + b. A step of a to twice its edge,
    // 100, stops there and b alone makes up for it, or, if b passes its min, half is split. No step beats itself.
    #[test]
    fn a_step_is_restored_off_its_edge_and_taken_in_the_box_if_cheaper() {
        let (s, fork) = fork(vec![maneuver(600.0, [0.0, 300.0, 0.0]), maneuver(600.0, [0.0; 3])]);
        let both = [Control::DeltaV(0, 0), Control::DeltaV(1, 0)];
        let mut p = problem(600.0, &both, &[(3, Bound::Equal(0.0))], 100);
        let v = search(&p, &s, &fork).batch(&[vec![0.0; 2]]).unwrap().remove(0).unwrap()[0];
        (p.variables[0].min, p.variables[0].max) = (-100.0, 100.0);
        for (b, min, a) in [(500.0, -1e4, 100.0), (-500.0, -1e4, -100.0), (500.0, 420.0, 25.0)] {
            (p.conditions[0].bound, p.variables[1].min) = (Bound::Equal(v + b), min);
            let (d, jac) = (Col::from_vec(vec![0.4 * b, 0.0]), DMatrix::from_element(1, 2, 1.0));
            let lower = |cost| search(&p, &s, &fork).lower(&[0.0, b], cost, &d, &jac);
            let [y, _] = lower(800.0).unwrap();
            assert_relative_eq!(&y[..], &[a, b - a][..], epsilon = 1e-9);
            assert_eq!(lower(search(&p, &s, &fork).cost(&y).unwrap()), Err(Status::Stalled));
        }
    }

    // dj adds (1, 1) to y. I is first scaled by y y / y s = 5 / 2, unless y s = 0. B s = y, or damped s B s = 0.2 of old.
    #[test]
    fn bfgs_meets_the_secant_condition_or_a_damped_curvature() {
        for (b, y, want) in [
            ([1.0, 1.0], [2.0, 1.0], [2.0, 1.0, 1.0, 3.0]),
            ([1.0, 1.0], [0.0, 1.0], [0.2, 0.8, 0.8, 4.2]),
            ([2.0, 1.0], [-1.0, 0.0], [0.4, 0.0, 0.0, 1.0]),
        ] {
            let [b, s, y] = [b, [1.0, 0.0], y].map(|v| DVector::from_column_slice(&v));
            let (dj, l) = (Mat::from_element(1, 2, 1.0), Col::from_element(1, 1.0));
            let b = bfgs(Mat::from_diagonal(&b), &s, &y.add_scalar(-1.0), &dj, &l);
            assert_relative_eq!(b, DMatrix::from_row_slice(2, 2, &want), epsilon = 1e-15);
        }
    }

    // [1 2] dx = -5 at least norm: dx = -[1 2]^T 5 / (1 + 4).
    #[test]
    fn least_norm_step_of_a_1_by_2_system() {
        let dx = step(&DMatrix::from_row_slice(1, 2, &[1.0, 2.0]), &DVector::from_element(1, 5.0));
        assert_relative_eq!(dx, DVector::from_column_slice(&[-1.0, -2.0]), max_relative = 1e-15);
    }

    // Rank 2, null vector (-11, 1, -8): (4, 4, -5) is orthogonal to it and J (4, 4, -5) = -r, exactly, so 1e-14
    // is rounding. nalgebra 0.35.0's SVD gives (3.77, 3.86, -4.69) (ADR 0056).
    #[test]
    fn least_norm_step_of_a_rank_2_matrix_the_svd_gets_wrong() {
        let j = DMatrix::from_row_slice(3, 3, &[-4.0, -4.0, 5.0, -4.0, 4.0, 6.0, 2.0, 6.0, -2.0]);
        let dx = step(&j, &DVector::from_column_slice(&[57.0, 30.0, -42.0]));
        assert_relative_eq!(dx, DVector::from_column_slice(&[4.0, 4.0, -5.0]), epsilon = 1e-14);
    }

    // diag(1e6, 1e-7): 1e-7 is under 1e-12 of 1e6, so its row is dropped, not inverted to a step of 1e7.
    #[test]
    fn a_singular_value_under_1e_12_of_the_largest_is_dropped() {
        let j = DMatrix::from_diagonal(&DVector::from_column_slice(&[1e6, 1e-7]));
        let dx = step(&j, &DVector::from_column_slice(&[1e6, 1.0]));
        assert_relative_eq!(dx, DVector::from_column_slice(&[-1.0, 0.0]), max_relative = 1e-15);
    }

    // Misses over a tolerance of 2: raan 0.1 against 2 pi - 0.1 misses by 0.2 (wrapped), 3 against -3 by
    // 6 - 2 pi, a semi-major axis is not wrapped; an inequality misses only past its bound.
    #[test]
    fn misses_wrap_angles_and_vanish_inside_inequalities() {
        let (a, raan) =
            (Quantity::Element(Element::SemiMajorAxis), Quantity::Element(Element::Raan));
        let cases = [
            (raan, Bound::Equal(TAU - 0.1), 0.1, 0.2),
            (raan, Bound::Equal(-3.0), 3.0, 6.0 - TAU),
            (a, Bound::Equal(TAU - 0.1), 0.1, 0.2 - TAU),
            (a, Bound::AtLeast(5.0), 3.0, -2.0),
            (a, Bound::AtLeast(5.0), 7.0, 0.0),
            (a, Bound::AtMost(5.0), 7.0, 2.0),
            (a, Bound::AtMost(5.0), 3.0, 0.0),
        ];
        let condition = |&(quantity, bound, ..): &(Quantity, Bound, f64, f64)| Condition {
            spacecraft: SpacecraftId(0),
            quantity,
            bound,
            tolerance: 2.0,
        };
        let p = Problem {
            conditions: cases.iter().map(condition).collect(),
            ..problem(1.0, &[], &[], 1)
        };
        let miss = scaled(&p, &cases.map(|c| c.2));
        let want = DVector::from_iterator(cases.len(), cases.iter().map(|c| c.3 / 2.0));
        assert_relative_eq!(miss, want, epsilon = 1e-15);
    }

    // v_x just after an impulse at the epoch is linear in the impulse: one step meets it, 3 runs, as long as
    // the inequality that holds is left free (kept, least squares would halve the step).
    #[test]
    fn a_linear_condition_is_met_in_one_step_beside_an_inequality_that_holds() {
        let (s, fork) = fork(vec![maneuver(600.0, [0.0; 3])]);
        let bounds = [(3, Bound::Equal(0.0)), (3, Bound::AtLeast(-1e9))];
        let p = problem(600.0, &[Control::DeltaV(0, 0)], &bounds, 3);
        let sol =
            optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false)).unwrap();
        assert_eq!((sol.status, sol.evaluations), (Status::Converged, 3));
    }

    // DeltaV and Epoch are a maneuver's, Start and Duration a burn's, Pointing a (0) or b (1) of either. With no
    // run allowed, a refusal at a guess is the error and an accepted guess ends at the budget.
    #[test]
    fn a_control_its_event_lacks_is_refused_at_the_guess() {
        use Control::{DeltaV, Duration, Epoch, Pointing, Start};
        let (s, fork) = fork(vec![maneuver(600.0, [1.0, 0.0, 0.0]), burn(700.0, 100.0, 60)]);
        let solve = |controls: &[Control]| {
            let p = problem(800.0, controls, &[(0, Bound::Equal(0.0))], 0);
            optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false))
                .map(|s| s.status)
        };
        assert_eq!(
            solve(&[DeltaV(0, 0), Epoch(0), Start(1), Duration(1), Pointing(1, 1)]),
            Ok(Status::Budget)
        );
        for c in [DeltaV(1, 0), DeltaV(0, 3), Epoch(1), Start(0), Duration(0), Pointing(0, 2)] {
            assert_eq!(solve(&[c]), Err(OptimiseError::Branch(BranchError::NoSuchEvent)), "{c:?}");
        }
    }

    // v_x just after two impulses at the epoch is v_x0 + a + b, v_x0 = -4550 m/s. To 0 or -9100 m/s, the
    // least-norm step splits 4550 evenly; a stops at its upper or lower edge, and b must take the rest. Clamped
    // instead of held, a keeps half of each step and the miss only halves: 22 steps of 4 runs to 1e-3, past
    // the 20 allowed (Budget).
    #[test]
    fn a_variable_held_at_its_edge_leaves_the_step_to_the_others() {
        let (s, fork) = fork(vec![maneuver(600.0, [0.0; 3]), maneuver(600.0, [0.0, 0.0, 1.0])]);
        let both = [Control::DeltaV(0, 0), Control::DeltaV(1, 0)];
        for (min, max, target, edge) in [(0.0, 100.0, 0.0, 100.0), (-100.0, 0.0, -9100.0, -100.0)] {
            let mut p = problem(600.0, &both, &[(3, Bound::Equal(target))], 20);
            (p.variables[0].min, p.variables[0].max) = (min, max);
            let sol =
                optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false)).unwrap();
            assert_eq!((sol.status, sol.x[0]), (Status::Converged, edge));
        }
    }

    // The maneuver is at the epoch and may only move earlier. Its epoch shifted 0.1 s later would be refused
    // (`Outside`), and with it the Jacobian: the difference must be taken backward, inside the box, also where
    // x - h reaches the min (-0.1) but does not pass it.
    #[test]
    fn a_variable_at_its_max_is_differenced_backward() {
        let (s, fork) = fork(vec![maneuver(600.0, [0.0; 3])]);
        let both = [Control::Epoch(0), Control::DeltaV(0, 0)];
        let mut p = problem(600.0, &both, &[(3, Bound::Equal(0.0))], 20);
        for min in [-1e4, -0.1] {
            (p.variables[0].min, p.variables[0].max) = (min, 0.0);
            let sol = optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false));
            assert_eq!(sol.map(|s| s.status), Ok(Status::Converged), "{min}");
        }
    }

    // 0.05 s after the fork, 0.1 s earlier is refused (`Outside`): forward is kept where x + h reaches
    // the max, not past it, and in a box narrower than h. A budget of 2: the guess and its Jacobian.
    #[test]
    fn a_forward_step_to_the_max_or_in_a_box_narrower_than_h_is_kept() {
        let (s, fork) = fork(vec![maneuver(0.05, [0.0; 3])]);
        let mut p = problem(600.0, &[Control::Epoch(0)], &[(3, Bound::Equal(0.0))], 2);
        for (min, max) in [(-0.1, 0.1), (-0.05, 0.05)] {
            (p.variables[0].min, p.variables[0].max) = (min, max);
            let sol = optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false));
            assert_eq!(sol.map(|s| s.status), Ok(Status::Budget), "{max}");
        }
    }

    // An impulse at 700 s cannot change the state at 600 s, where the branch ends: a variable on it is refused.
    #[test]
    fn a_variable_on_an_event_after_the_epoch_is_refused() {
        let (s, fork) = fork(vec![maneuver(700.0, [0.0; 3])]);
        let p = problem(600.0, &[Control::DeltaV(0, 0)], &[(3, Bound::Equal(0.0))], 20);
        assert_eq!(
            optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false)),
            Err(OptimiseError::Branch(BranchError::Outside))
        );
    }

    // With nothing free the step is empty: 12 runs are the guess and 11 trials, each the plan as written.
    #[test]
    fn a_missed_condition_with_no_variable_stalls_or_ends_at_the_budget() {
        let (s, fork) = fork(vec![]);
        for (most, want) in [(100, (Status::Stalled, 12)), (1, (Status::Budget, 1))] {
            let p = problem(600.0, &[], &[(0, Bound::Equal(0.0))], most);
            let sol = optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false));
            assert_eq!(sol.map(|s| (s.status, s.evaluations)), Ok(want));
        }
    }

    // A miss of 0.5 against a tolerance of 0.5 is met, exactly in f64; 0.75 is not.
    #[test]
    fn a_miss_equal_to_its_tolerance_is_met() {
        let mut p = problem(1.0, &[], &[(0, Bound::Equal(1.0)); 4], 1);
        for c in &mut p.conditions {
            c.tolerance = 0.5;
        }
        assert_eq!(violated(&p, &[1.5, 1.75, 0.5, 0.25]), [1, 3]);
    }

    /// A floor 6900 km from the centre, a gap of no station, which a run refuses, and i in [0.2, 3] rad.
    fn watched() -> [Constraint; 3] {
        let floor = Limit::Band(Level::Altitude(6e6), 9e5, f64::INFINITY);
        let tilt = Limit::Band(Level::Element(Element::Inclination, 3.986004418e14), 0.2, 3.0);
        [floor, Limit::LongestGap(vec![], 60.0), tilt]
            .map(|limit| Constraint { spacecraft: SpacecraftId(0), limit })
    }

    // Under the circular speed at 7000 km: perigee 2a - 7000 km (vis-viva), half of the 5828 s period on, to ADR 0054's
    // 1e-5 m; i is 0.5 rad throughout. Each condition reads its own place, past the gap and beside a non-margin.
    #[test]
    fn margins_named_out_of_order_are_each_read_by_their_own_condition() {
        let (cs, mu, (s, mut fork)) = (watched(), 3.986004418e14, fork(vec![]));
        fork.constrain(&cs);
        let mut p = problem(6000.0, &[], &[(0, Bound::AtLeast(0.0)); 3], 1);
        let axis = Quantity::Element(Element::SemiMajorAxis);
        let read = [Quantity::Margin(2), axis, Quantity::Margin(0)];
        p.conditions.iter_mut().zip(read).for_each(|(c, q)| c.quantity = q);
        let sol = optimise(&p, Some(mu), &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false));
        let a = 1.0 / (2.0 / 7e6 - 7546.0_f64.powi(2) / mu);
        let want = [0.5 - 0.2, a, 2.0 * a - 7e6 - 6.9e6];
        assert_relative_eq!(sol.unwrap().values[..], want[..], epsilon = 1e-5, max_relative = 0.0);
    }

    // Rows of norm 500: off by 5 is 1e-2 of it, a multiplier of 2e-12 is 1e-9 over it. A state's row may differ.
    #[test]
    fn a_margins_row_is_apart_past_1e_2_of_its_norm() {
        let mut p = problem(1.0, &[], &[(0, Bound::Equal(0.0)); 2], 0);
        p.conditions[1].quantity = Quantity::Margin(0);
        let j = |a, b| Mat::from_row_slice(2, 2, &[a, 0.0, 300.0, b]);
        for (a, b, l, want) in [
            (1.0, 405.0, 1.0, false),
            (9.0, 400.0, 1.0, false),
            (1.0, 406.0, 1.0, true),
            (1.0, 394.0, 1.0, true),
            (1.0, 800.0, 1e-9 / 500.0, false),
            (1.0, 800.0, -2.1e-12, true),
        ] {
            let l = Col::from_vec(vec![1.0, l]);
            assert_eq!(apart(&p, &j(1.0, 400.0), &j(a, b), &l), want, "{a} {b} {l}");
        }
    }

    /// An impulse by the node of 10 m/s against the velocity, at 0.5 rad from y: i is 0.5 rad before and after it.
    const BACK: [f64; 3] = [0.0, -8.775825618903728, -4.79425538604203];

    /// Status and runs of a search over `free` controls and their boxes, from [`BACK`] and 0 at the epoch, with the least
    /// i at its bound. That is the minimum at once: n + 1 runs for each phase's Jacobian, then the check's.
    fn check(free: &[(Control, f64, f64)], q: Quantity, delta_v: bool, most: u64) -> (Status, u64) {
        let events = vec![maneuver(0.05, BACK), maneuver(600.0, [0.0; 3])];
        let (cs, (s, mut fork)) = (watched(), fork(events));
        fork.constrain(&cs);
        assert!(fork.clone().start().is_err());
        let mut p = problem(600.0, &[], &[(0, Bound::AtLeast(0.5 - 0.2))], most);
        p.variables = free.iter().map(|v| Variable { control: v.0, min: v.1, max: v.2 }).collect();
        (p.conditions[0].quantity, p.delta_v) = (q, delta_v);
        let sol = optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false));
        sol.map(|s| (s.status, s.evaluations)).unwrap()
    }

    // A run refuses the fork's constraints, so the search succeeds only if it leaves them out; it checks no minimum.
    #[test]
    fn a_problem_without_a_margin_constrains_nothing() {
        let got = check(&[(Control::DeltaV(1, 0), -1.0, 1.0)], Quantity::State(0), true, 9);
        assert_eq!(got, (Status::Converged, 4));
    }

    // Targeting alone claims no minimum. A step to before the fork, in the box, is refused and confirms nothing.
    #[test]
    fn a_minimum_over_a_margin_is_confirmed_within_the_budget() {
        let of = |c, delta_v, most| check(&[(c, -1.0, 1.0)], Quantity::Margin(2), delta_v, most);
        assert_eq!(of(Control::DeltaV(1, 0), true, 5), (Status::Converged, 5));
        assert_eq!(of(Control::DeltaV(1, 0), true, 4), (Status::Budget, 4));
        assert_eq!(of(Control::DeltaV(1, 0), false, 9), (Status::Converged, 2));
        assert_eq!(of(Control::Epoch(0), true, 9), (Status::Stalled, 5));
    }

    // Less of the impulse's y is cheaper but lowers i, and more leaves the coast the least: the band binds at a kink in
    // y. So it does in z, which its max keeps from less. An impulse at the epoch moves no margin and can be no later.
    // The runs past 6, or 4, are the steps back in the box.
    #[test]
    fn a_variable_on_its_edge_is_not_stepped_out_and_does_not_decide_the_status() {
        let of = |free: &[_]| check(free, Quantity::Margin(2), true, 9);
        let (y, z) = (Control::DeltaV(0, 1), (Control::DeltaV(0, 2), -99.0, BACK[2]));
        let still = (Control::DeltaV(1, 0), -1.0, 1.0);
        assert_eq!(of(&[(y, BACK[1], 99.0), still]), (Status::Converged, 7));
        assert_eq!(of(&[(y, -99.0, 99.0), still]), (Status::Stalled, 8));
        assert_eq!(of(&[z, (y, -99.0, 99.0)]), (Status::Stalled, 7));
        assert_eq!(of(&[(Control::Epoch(1), -1.0, 0.0)]), (Status::Converged, 4));
    }

    // Pulling a sample of a cancelled run is an error, finishing it is not.
    #[test]
    fn an_evaluation_pulls_samples_only_for_a_margin() {
        let (s, fork) = fork(vec![]);
        let p = problem(600.0, &[], &[(0, Bound::AtLeast(0.0))], 1);
        let (cs, cancelled) = (watched(), AtomicBool::new(true));
        for (bands, want) in [(&[][..], Ok(1)), (&cs[..1], Err(RunError::Cancelled))] {
            let mut run = fork.clone().start().unwrap();
            run.cancel_on(&cancelled);
            let got = Search { bands, ..search(&p, &s, &fork) }.read(run);
            assert_eq!(got.map(|v| v.len()), want);
        }
    }

    // The guess is the plan as written, a 60 s burn; 2 runs are its value and its Jacobian, and no trial.
    #[test]
    fn a_budget_of_n_plus_1_runs_the_guess_and_its_jacobian_only() {
        let (s, fork) = fork(vec![burn(600.0, 100.0, 60)]);
        let p = problem(700.0, &[Control::Duration(0)], &[(3, Bound::Equal(0.0))], 2);
        let sol =
            optimise(&p, None, &s, &fork, NonZeroUsize::MIN, &AtomicBool::new(false)).unwrap();
        assert_eq!(
            (sol.status, sol.evaluations, sol.x, sol.values.len()),
            (Status::Budget, 2, vec![60.0], 1)
        );
    }

    // Tsiolkovsky, g0 isp ln(m0 / m1): 10 N at isp 100 s for 1000 s spends s = 1e4 / (100 g0) of 60 kg, then
    // isp 200 s runs dry to the 10 kg dry mass; the stop at depletion truncates to the ns, 1e-12 kg.
    #[test]
    fn delta_v_adds_impulses_and_burns_in_time_order() {
        let events = [
            burn(6000.0, 200.0, 100_000),
            maneuver(10.0, [3.0, 4.0, 0.0]),
            burn(100.0, 100.0, 1000),
        ];
        let m: f64 = 60.0 - 1e4 / 980.665;
        let want = 5.0 + 980.665 * (60.0 / m).ln() + 1961.33 * (m / 10.0).ln();
        assert_relative_eq!(delta_v(&events, &plan(vec![]).world), want, max_relative = 1e-9);
    }
}
