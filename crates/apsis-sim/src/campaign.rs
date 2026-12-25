//! Monte Carlo campaigns: per-branch outcomes and their statistics (ADR 0039).
use crate::branch::{Branch, BranchError};
use crate::random::Draws;
use crate::run::{Run, RunError};
use crate::schedule::{Event, Schedule};
use crate::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use apsis_core::estimate::Covariance;
use apsis_core::maneuver::{FiniteBurn, ImpulsiveManeuver, Thrust};
use hifitime::{Epoch, Unit};
use nalgebra::{Cholesky, Matrix6, Vector3, Vector6};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// A quantity of a spacecraft scaled by a log-normal factor.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Scale {
    /// Drag coefficient.
    Cd,
    /// Radiation pressure coefficient.
    Cr,
    /// Dry mass.
    DryMass,
    /// Propellant mass at the fork.
    Propellant,
}

/// One sampled input (ADR 0039). An event index is the global index in the nominal `Schedule::events()`.
/// Each `f64` is a sigma, finite and positive.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Variation {
    /// The state at the fork plus L z, L the covariance's Cholesky factor (m, m/s): 6 normals, 6 inputs.
    State(SpacecraftId, Covariance),
    /// The quantity times exp(sigma z): 1 normal, 1 input (the factor).
    Scale(SpacecraftId, Scale, f64),
    /// A maneuver's delta-v or a burn's thrust, its magnitude times exp(sigma z): 1 normal, 1 input.
    Magnitude(usize, f64),
    /// Its direction turned by sigma z about two axes, rad: 2 normals, 2 inputs (a and b).
    Pointing(usize, f64),
    /// A burn's start plus sigma z, s, to the nanosecond: 1 normal, 1 input.
    Start(usize, f64),
}

/// A Monte Carlo campaign: branch k draws its variations, in order, from `Draws::branch(seed, k)`, and its controlled
/// spacecraft their sensor noise from stream k of their own seeds.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Campaign {
    /// The campaign seed.
    pub seed: u64,
    /// The sampled inputs, in draw order.
    pub variations: Vec<Variation>,
}

/// Why a campaign stopped: the first failing branch k and its failure.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum CampaignError {
    /// A sampled change was refused.
    #[error("branch {0}: {1}")]
    Branch(u64, BranchError),
    /// The branch's run failed.
    #[error("branch {0}: {1}")]
    Run(u64, RunError),
    /// An output is not finite.
    #[error("branch {0}: an output is not finite")]
    NotFinite(u64),
}

/// `f` of the event's vector: a maneuver's delta-v or a burn's thrust force.
pub(crate) fn with_vector(e: Event, f: impl FnOnce(Vector3<f64>) -> Vector3<f64>) -> Event {
    match e {
        Event::Maneuver(id, m) => {
            Event::Maneuver(id, ImpulsiveManeuver { delta_v: f(m.delta_v), ..m })
        }
        Event::Burn(id, u) => {
            let thrust = Thrust { force: f(u.thrust.force), ..u.thrust };
            Event::Burn(id, FiniteBurn { thrust, ..u })
        }
        Event::Command(..) | Event::Failure(..) | Event::Ascent(..) => e,
    }
}

/// u1 = unit(d x e), e the axis least along `d` (first on ties), and u2 = unit(d x u1) (ADR 0039).
pub(crate) fn tangents(d: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let e = (0..3).min_by(|&i, &j| d[i].abs().total_cmp(&d[j].abs())).unwrap_or(0);
    let u1 = d.cross(&Vector3::ith(e, 1.0)).normalize();
    (u1, d.cross(&u1).normalize())
}

/// `d` turned by hypot(a, b) toward a u1 + b u2 (ADR 0039), keeping its length.
fn turn(d: Vector3<f64>, a: f64, b: f64) -> Vector3<f64> {
    let (u1, u2) = tangents(d);
    let t = a.hypot(b);
    d.norm() * (libm::cos(t) * d.normalize() + libm::sin(t) * (a * u1 + b * u2).normalize())
}

/// The burn `e` starting `shift` s later, to the nanosecond; a maneuver has no start.
pub(crate) fn shifted(e: Event, shift: f64) -> Result<Event, BranchError> {
    let Event::Burn(id, u) = e else { return Err(BranchError::NoSuchEvent) };
    let start = u.start + (shift * 1e9).round() * Unit::Nanosecond;
    Ok(Event::Burn(id, FiniteBurn { start, ..u }))
}

/// Replaces event `i` (as already edited, else the nominal one) by `f` of it.
pub(crate) fn stage(
    events: &mut BTreeMap<usize, Event>,
    nominal: &Schedule,
    i: usize,
    f: impl FnOnce(Event) -> Result<Event, BranchError>,
) -> Result<(), BranchError> {
    let old = events.get(&i).or(nominal.events().get(i)).ok_or(BranchError::NoSuchEvent)?;
    events.insert(i, f(*old)?);
    Ok(())
}

/// The config of each controlled spacecraft of `b`, its sensor noise on stream `k`, and its propellant at the fork, kg.
fn streamed(b: &Branch<'_>, k: u64) -> BTreeMap<SpacecraftId, (SpacecraftConfig, f64)> {
    let crafts = b.plan.world.config().iter().zip(&b.at.world.spacecraft);
    let streamed = (0..).map(SpacecraftId).zip(crafts).filter_map(|(id, (c, s))| {
        let mut c = c.clone();
        c.control.as_mut()?.sensors.stream = k;
        Some((id, (c, s.propellant_mass)))
    });
    streamed.collect()
}

impl Campaign {
    /// Draws branch `k`'s inputs, all of them and in order, then applies them to `b`, forked at `at` from
    /// the run of the nominal schedule `s`: `displace`, `configure`, `cancel` and `schedule`, and empties its
    /// constraint tallies. Every controlled spacecraft of `b` is configured with the noise stream `k`, so one that is
    /// burning at the fork is refused. Returns the inputs, one column per drawn value. A refusal leaves `b` unchanged.
    ///
    /// # Panics
    /// Never for a `Covariance`, which is positive definite by construction.
    pub fn apply(
        &self,
        k: u64,
        s: &Schedule,
        at: &World,
        b: &mut Branch<'_>,
    ) -> Result<Vec<f64>, BranchError> {
        let mut draws = Draws::branch(self.seed, k);
        let (mut inputs, mut moves) = (vec![], vec![]);
        let mut configs = streamed(b, k);
        let mut events: BTreeMap<usize, Event> = BTreeMap::new();
        for v in &self.variations {
            match *v {
                Variation::State(id, p) => {
                    let l = Cholesky::new(p.matrix()).expect("positive definite");
                    let by = draws.multivariate(&Vector6::zeros(), &l);
                    inputs.extend(by.iter());
                    moves.push((id, by));
                }
                Variation::Scale(id, scale, sigma) => {
                    let factor = libm::exp(sigma * draws.normal());
                    let i = id.0 as usize;
                    let state = at.state().spacecraft.get(i).ok_or(BranchError::Spacecraft)?;
                    let (c, propellant) = configs
                        .entry(id)
                        .or_insert_with(|| (at.config()[i].clone(), state.propellant_mass));
                    let x = match scale {
                        Scale::Cd => c.drag.as_mut().map(|a| &mut a.coefficient),
                        Scale::Cr => c.radiation.as_mut().map(|a| &mut a.coefficient),
                        Scale::DryMass => Some(&mut c.dry_mass),
                        Scale::Propellant => Some(propellant),
                    };
                    *x.ok_or(BranchError::Spacecraft)? *= factor;
                    inputs.push(factor);
                }
                Variation::Magnitude(i, sigma) => {
                    let factor = libm::exp(sigma * draws.normal());
                    inputs.push(factor);
                    stage(&mut events, s, i, |e| Ok(with_vector(e, |d| d * factor)))?;
                }
                Variation::Pointing(i, sigma) => {
                    let (a, b) = (sigma * draws.normal(), sigma * draws.normal());
                    inputs.extend([a, b]);
                    stage(&mut events, s, i, |e| Ok(with_vector(e, |d| turn(d, a, b))))?;
                }
                Variation::Start(i, sigma) => {
                    let shift = sigma * draws.normal();
                    inputs.push(shift);
                    stage(&mut events, s, i, |e| shifted(e, shift))?;
                }
            }
        }
        let mut t = Branch { plan: b.plan.clone(), at: b.at.clone(), ..*b };
        t.at.constraints.clear();
        for (id, by) in moves {
            t.displace(id, &by)?;
        }
        for (id, (c, propellant)) in configs {
            t.configure(id, c, propellant)?;
        }
        for (i, new) in events {
            t.cancel(&s.events()[i])?;
            t.schedule(new)?;
        }
        *b = t;
        Ok(inputs)
    }
}

/// Drains `run` and returns its outputs: per spacecraft the end state (m, m/s) and propellant (kg), then
/// for each of `events` (a spacecraft and a detector id) the first such event in s after the epoch the
/// run starts at (the plan's start, or the fork epoch of a resumed run), NaN if none; then, per constraint
/// given to [`Run::constrain`] and in its order, the least margin in the constraint's unit (NaN if none was
/// judged) and the first violation's start in s after that epoch (0.0 if open at the start, NaN if none). On a
/// resumed run that keeps its tallies the margin covers the whole run, the start only violations reported after
/// the resume.
pub fn record(run: Run<'_>, events: &[(SpacecraftId, u32)]) -> Result<Vec<f64>, RunError> {
    record_each(run, events, |_| ())
}

/// [`record`], giving `each` every sample of the run in order; the run's end is one only at an output epoch.
pub fn record_each(
    mut run: Run<'_>,
    events: &[(SpacecraftId, u32)],
    mut each: impl FnMut(&WorldState),
) -> Result<Vec<f64>, RunError> {
    // A run has a spacecraft, so a fresh one's world is at the plan's start.
    let from = run.origin().fork.or(run.world().state().spacecraft.first().map(|s| s.orbit.epoch));
    let since = |to: Epoch| from.map_or(f64::NAN, |from| (to - from).to_seconds());
    let mut first = vec![f64::NAN; events.len()];
    let mut violated = vec![f64::NAN; run.least().len()];
    loop {
        let more = run.next_sample()?.map(&mut each).is_some();
        for e in run.events() {
            for (t, id) in first.iter_mut().zip(events) {
                if t.is_nan() && *id == (e.spacecraft, e.detector) {
                    *t = since(e.state.epoch);
                }
            }
        }
        for v in run.violations() {
            let t = &mut violated[v.constraint];
            if t.is_nan() {
                *t = v.start.map_or(0.0, since);
            }
        }
        if !more {
            break;
        }
    }
    let (mut out, least) = (vec![], run.least());
    for s in &run.finish()?.state().spacecraft {
        out.extend(s.orbit.to_vector().iter().chain([&s.propellant_mass]));
    }
    out.extend(first);
    let margins = least.into_iter().map(|l| l.map_or(f64::NAN, |(margin, _)| margin));
    out.extend(margins.zip(violated).flat_map(<[f64; 2]>::from));
    Ok(out)
}

/// One branch: the sampled inputs and the recorded outputs, in the campaign's column order.
#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    /// The values drawn for this branch, one per input column.
    pub inputs: Vec<f64>,
    /// Per spacecraft i, outputs 7i..7i+6 are its end state (m, m/s) and 7i+6 its propellant (kg);
    /// after them, one first-event time (s after the fork) per event column, NaN if none, then per
    /// constraint its least margin and first violation start, as [`record`] appends them.
    pub outputs: Vec<f64>,
}

/// Probabilities of `Statistics::quantiles`.
pub const QUANTILES: [f64; 9] = [0.0, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99, 1.0];

/// Statistics of one output column over its v values that are not NaN, of n branches.
#[derive(Clone, Debug, PartialEq)]
pub struct Statistics {
    /// v, the number of branches whose value is not NaN.
    pub valid: u64,
    /// `x_0 + sum(x_k - x_0) / v` in branch order, `x_0` the first valid value; NaN if v = 0.
    pub mean: f64,
    /// Sample standard deviation about the mean over v - 1; NaN if v < 2.
    pub sd: f64,
    /// Hyndman-Fan type 7 quantiles at `QUANTILES` on a `total_cmp` sort; NaN if v = 0.
    pub quantiles: [f64; 9],
    /// v / n and its Wilson 95 % interval, low then high (z = 1.959963985).
    pub fraction: [f64; 3],
    /// Pearson r with each input column over the valid branches; NaN if v < 2 or either is constant.
    pub correlation: Vec<f64>,
}

/// Statistics of a campaign.
#[derive(Clone, Debug, PartialEq)]
pub struct Summary {
    /// One per output column, in order.
    pub columns: Vec<Statistics>,
    /// Sample covariance (over n - 1) of each spacecraft's end state, `[i]` for `SpacecraftId(i)`.
    pub covariance: Vec<Matrix6<f64>>,
}

/// z of the Wilson 95 % interval.
const Z: f64 = 1.959963985;

/// Shifted mean of the slice, NaN if empty.
#[allow(clippy::cast_precision_loss)]
fn mean(x: &[f64]) -> f64 {
    x.first().map_or(f64::NAN, |x0| x0 + x.iter().fold(0.0, |s, v| s + (v - x0)) / x.len() as f64)
}

/// Sum of (a - mean a)(b - mean b).
fn cross(a: &[f64], b: &[f64]) -> f64 {
    let (ma, mb) = (mean(a), mean(b));
    a.iter().zip(b).map(|(a, b)| (a - ma) * (b - mb)).sum()
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_precision_loss)] // h is in [0, v - 1]
fn statistics(x: &[f64], outcomes: &[Outcome]) -> Statistics {
    let valid = |i: usize| {
        (0..x.len()).filter(|&k| !x[k].is_nan()).map(|k| outcomes[k].inputs[i]).collect::<Vec<_>>()
    };
    let mut y: Vec<f64> = x.iter().copied().filter(|v| !v.is_nan()).collect();
    let (v, nf) = (y.len() as f64, x.len() as f64);
    let correlation = (0..outcomes.first().map_or(0, |o| o.inputs.len()))
        .map(|i| {
            let u = valid(i);
            cross(&u, &y) / (cross(&u, &u) * cross(&y, &y)).sqrt()
        })
        .collect();
    let mean = mean(&y);
    let sd = if y.is_empty() { f64::NAN } else { (cross(&y, &y) / (v - 1.0)).sqrt() };
    y.sort_by(f64::total_cmp);
    let quantiles = QUANTILES.map(|p| {
        let h = (v - 1.0) * p;
        let lo = h.floor();
        y.get(lo as usize)
            .map_or(f64::NAN, |l| l + (h - lo) * (y[(lo as usize + 1).min(y.len() - 1)] - l))
    });
    let (p, z2) = (v / nf, Z * Z);
    let half = Z * (p * (1.0 - p) / nf + z2 / (4.0 * nf * nf)).sqrt();
    let wilson = |s: f64| (p + z2 / (2.0 * nf) + s * half) / (1.0 + z2 / nf);
    Statistics {
        valid: y.len() as u64,
        mean,
        sd,
        quantiles,
        fraction: [p, wilson(-1.0), wilson(1.0)],
        correlation,
    }
}

/// The statistics of `outcomes` (one per branch, in branch order) for `spacecraft` spacecraft.
#[must_use]
#[allow(clippy::cast_precision_loss)]
pub fn summarize(outcomes: &[Outcome], spacecraft: usize) -> Summary {
    let n = outcomes.len();
    let column = |c: usize| outcomes.iter().map(|o| o.outputs[c]).collect::<Vec<_>>();
    let columns = (0..outcomes.first().map_or(0, |o| o.outputs.len()))
        .map(|c| statistics(&column(c), outcomes))
        .collect();
    let covariance = (0..spacecraft)
        .map(|s| {
            let state: Vec<_> = (0..6).map(|i| column(7 * s + i)).collect();
            Matrix6::from_fn(|i, j| cross(&state[i], &state[j]) / (n as f64 - 1.0))
        })
        .collect();
    Summary { columns, covariance }
}

/// The sums of one spacecraft at one sample over the branches, d = branch - nominal.
#[derive(Clone, Debug)]
struct Sums {
    nominal: Vector6<f64>,
    d: Vector6<f64>,
    ddt: Matrix6<f64>,
}

/// A campaign's spread along time (ADR 0057): of each spacecraft at each sample, the mean and covariance of its
/// branches about the nominal. Its size does not grow with the branches.
#[derive(Clone, Debug)]
pub struct Spread {
    branches: u32,
    /// Per sample, then per spacecraft.
    samples: Vec<Vec<Sums>>,
}

impl Spread {
    /// No branch yet; `nominal` is the samples of the run without variations.
    #[must_use]
    pub fn new(nominal: Vec<WorldState>) -> Self {
        let sums = |s: SpacecraftState| Sums {
            nominal: s.orbit.to_vector(),
            d: Vector6::zeros(),
            ddt: Matrix6::zeros(),
        };
        let samples =
            nominal.into_iter().map(|w| w.spacecraft.into_iter().map(sums).collect()).collect();
        Self { branches: 0, samples }
    }

    /// Adds a branch: its states (m, m/s) in the nominal's frame, per sample, then per spacecraft. The bits of
    /// [`Spread::at`] depend on the order of the branches, so add them in branch order.
    ///
    /// # Panics
    /// If `branch` has not one state per sample and spacecraft of the nominal.
    pub fn add(&mut self, branch: &[Vector6<f64>]) {
        let states = self.samples.iter().map(Vec::len).sum::<usize>();
        assert_eq!(branch.len(), states, "one state per sample and spacecraft");
        self.branches += 1;
        for (s, y) in self.samples.iter_mut().flatten().zip(branch) {
            let d = y - s.nominal;
            s.d += d;
            s.ddt += d * d.transpose();
        }
    }

    /// The mean less the nominal (m, m/s) and the sample covariance (over n - 1) of `id` at `sample`, counted from
    /// 0; `None` under 2 branches, past the last sample or for an unknown spacecraft.
    ///
    /// A variance that should be 0 can round to below it when the branches lie off the nominal (by 1e-14 of the squared
    /// offset at 200 branches, more with more of them), so clamp it before a square root.
    #[must_use]
    pub fn at(&self, sample: usize, id: SpacecraftId) -> Option<(Vector6<f64>, Matrix6<f64>)> {
        let s = self.samples.get(sample)?.get(id.0 as usize)?;
        let n = f64::from(self.branches);
        (n >= 2.0).then(|| (s.d / n, (s.ddt - s.d * s.d.transpose() / n) / (n - 1.0)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_branch_shorter_or_longer_than_the_nominal_is_refused() {
        let sums = Sums { nominal: Vector6::zeros(), d: Vector6::zeros(), ddt: Matrix6::zeros() };
        let spread = Spread { branches: 0, samples: vec![vec![sums]] };
        for states in [0, 2] {
            let add = || spread.clone().add(&vec![Vector6::zeros(); states]);
            assert!(std::panic::catch_unwind(add).is_err(), "{states} states for 1");
        }
    }
}
