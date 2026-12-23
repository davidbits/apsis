//! Maneuvers that meet conditions, at the least delta-v when asked (ADR 0052).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::branch::{Branch, BranchError, predict};
use crate::campaign::{shifted, stage, tangents, with_vector};
use crate::run::{Run, RunError};
use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftId, World, WorldState};
use apsis_core::elements::to_keplerian;
use apsis_core::maneuver::{FiniteBurn, G0, ImpulsiveManeuver};
use hifitime::{Epoch, Unit};
use nalgebra::{DMatrix, DVector, Vector3};
use std::collections::BTreeMap;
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
    /// No step improved the plan.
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
    let mut search = Search { p, mu, s, fork, threads, cancel, evaluations: 0 };
    let mut values = vec![];
    let status = search.newton(&mut x, &mut values)?;
    let edits = search.edits(&x)?;
    let events: Vec<_> =
        s.events().iter().enumerate().map(|(i, e)| *edits.get(&i).unwrap_or(e)).collect();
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
        Event::Command(..) | Event::Failure(..) => Vector3::zeros(),
    }
}

/// Total delta-v of `events`, m/s: |dv| of a maneuver, g0 isp ln(m0 / m1) of a burn (ADR 0016), with the
/// propellant of `w`, the world at their start, spent burn by burn.
fn delta_v(events: &[Event], w: &World) -> f64 {
    let mut propellant: Vec<f64> = w.state().spacecraft.iter().map(|s| s.propellant_mass).collect();
    let dv = |e: &Event| match e {
        Event::Maneuver(_, m) => m.delta_v.norm(),
        Event::Command(..) | Event::Failure(..) => 0.0,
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

/// What `c` reads of `w`; NaN for a spacecraft or component that does not exist, or an element without `mu`.
fn value(c: &Condition, w: &WorldState, mu: Option<f64>) -> f64 {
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

/// -J+ r, the least-norm step that best cancels `r`; singular values under 1e-12 of the largest are dropped.
fn step(j: DMatrix<f64>, r: &DVector<f64>) -> DVector<f64> {
    let svd = j.svd(true, true);
    let eps = 1e-12 * svd.singular_values.max();
    -svd.solve(r, eps).expect("U and V computed")
}

/// A run's errors as the search's; a value that is not finite is the error of its condition.
fn checked(r: Result<Vec<f64>, RunError>) -> Result<Vec<f64>, OptimiseError> {
    let v = r.map_err(|e| match e {
        RunError::Branch(b) => OptimiseError::Branch(b),
        e => OptimiseError::Run(e),
    })?;
    v.iter().position(|v| !v.is_finite()).map_or(Ok(v), |i| Err(OptimiseError::NotFinite(i)))
}

struct Search<'a> {
    p: &'a Problem,
    mu: Option<f64>,
    s: &'a Schedule,
    fork: &'a Branch<'a>,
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
                    Event::Burn(..) | Event::Command(..) | Event::Failure(..) => {
                        Err(BranchError::NoSuchEvent)
                    }
                })?,
                Control::Start(i) => stage(&mut events, self.s, i, |e| shifted(e, x))?,
                Control::Duration(i) => stage(&mut events, self.s, i, |e| match e {
                    Event::Burn(id, u) => Ok(Event::Burn(id, FiniteBurn { duration: ns, ..u })),
                    Event::Maneuver(..) | Event::Command(..) | Event::Failure(..) => {
                        Err(BranchError::NoSuchEvent)
                    }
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

    /// The fork with `x` applied, ending at the problem's epoch.
    fn branch(&self, x: &[f64]) -> Result<Branch<'a>, BranchError> {
        let mut b = self.fork.clone();
        let late: Vec<_> =
            b.plan.schedule.events().iter().filter(|e| e.epoch() > self.p.epoch).copied().collect();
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

    /// The values at each of `xs`, by slot; `None` if they would pass the budget or the search is cancelled.
    fn batch(&mut self, xs: &[Vec<f64>]) -> Option<Vec<Result<Vec<f64>, RunError>>> {
        let n = xs.len() as u64;
        if self.cancel.load(Relaxed) || self.evaluations + n > self.p.max_evaluations {
            return None;
        }
        self.evaluations += n;
        let read = |_, run: Run<'a>| {
            let w = run.finish()?;
            Ok(self.p.conditions.iter().map(|c| value(c, w.state(), self.mu)).collect())
        };
        let out = predict(self.threads, xs.len(), self.cancel, |k| self.branch(&xs[k]), read);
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
        let h = |j: usize| {
            let v = &self.p.variables[j];
            let h = match v.control {
                Control::DeltaV(..) => 1e-3,
                Control::Pointing(..) => 1e-4,
                _ => 0.1,
            };
            if x[j] + h > v.max && x[j] - h >= v.min { -h } else { h }
        };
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
            let held = |i: usize, k| {
                if r[i].abs() > 0.0 { jac[(i, k)] / p.conditions[i].tolerance } else { 0.0 }
            };
            let mut j = DMatrix::from_fn(r.len(), x.len(), held);
            // A variable at an edge whose step leaves the box is held there; the others make up for it.
            let dx = loop {
                let dx = step(j.clone(), &r);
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::run::Plan;
    use crate::world::{SpacecraftConfig, SpacecraftState};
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
        };
        let state = SpacecraftState {
            orbit,
            propellant_mass: 50.0,
            covariance: None,
            attitude: None,
            subsystems: None,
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
        let (threads, cancel) = (NonZeroUsize::MIN, AtomicBool::new(false));
        let mut search = Search {
            p: &p,
            mu: None,
            s: &s,
            fork: &fork,
            threads,
            cancel: &cancel,
            evaluations: 0,
        };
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
        let cancel = AtomicBool::new(false);
        let mut search = Search {
            p: &p,
            mu: Some(3.986004418e14),
            s: &s,
            fork: &fork,
            threads: NonZeroUsize::MIN,
            cancel: &cancel,
            evaluations: 0,
        };
        let (mut x, mut values) = (vec![-0.3], vec![]);
        assert_eq!(search.newton(&mut x, &mut values), Ok(Status::Converged));
        let y = x[0] - 5e-4;
        let forward = search.jacobian(&[y], &mut values).unwrap().unwrap()[(0, 0)];
        let f = search.batch(&[vec![y + 1e-3], vec![y - 1e-3]]).unwrap();
        let [a, b] = [&f[0], &f[1]].map(|r| r.as_ref().unwrap()[0]);
        assert_relative_eq!(forward, (a - b + TAU) / 2e-3, max_relative = 1e-5);
    }

    // [1 2] dx = -5 at least norm: dx = -[1 2]^T 5 / (1 + 4).
    #[test]
    fn least_norm_step_of_a_1_by_2_system() {
        let dx = step(DMatrix::from_row_slice(1, 2, &[1.0, 2.0]), &DVector::from_element(1, 5.0));
        assert_relative_eq!(dx, DVector::from_column_slice(&[-1.0, -2.0]), max_relative = 1e-15);
    }

    // diag(1e6, 1e-7): 1e-7 is under 1e-12 of 1e6, so its row is dropped, not inverted to a step of 1e7.
    #[test]
    fn a_singular_value_under_1e_12_of_the_largest_is_dropped() {
        let j = DMatrix::from_diagonal(&DVector::from_column_slice(&[1e6, 1e-7]));
        let dx = step(j, &DVector::from_column_slice(&[1e6, 1.0]));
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

    // A miss of 0.5 against a tolerance of 0.5 is met, exactly in f64; 0.75 is not.
    #[test]
    fn a_miss_equal_to_its_tolerance_is_met() {
        let mut p = problem(1.0, &[], &[(0, Bound::Equal(1.0)); 4], 1);
        for c in &mut p.conditions {
            c.tolerance = 0.5;
        }
        assert_eq!(violated(&p, &[1.5, 1.75, 0.5, 0.25]), [1, 3]);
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
