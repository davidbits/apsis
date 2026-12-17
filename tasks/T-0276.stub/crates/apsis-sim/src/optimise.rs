//! Maneuvers that meet conditions, at the least delta-v when asked (ADR 0052).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::branch::{Branch, BranchError};
use crate::run::RunError;
use crate::schedule::{Event, Schedule};
use crate::world::SpacecraftId;
use hifitime::Epoch;
use std::num::NonZeroUsize;
use std::sync::atomic::AtomicBool;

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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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
pub fn optimise(
    p: &Problem,
    mu: Option<f64>,
    s: &Schedule,
    fork: &Branch<'_>,
    threads: NonZeroUsize,
    cancel: &AtomicBool,
) -> Result<Solution, OptimiseError> {
    unimplemented!()
}
