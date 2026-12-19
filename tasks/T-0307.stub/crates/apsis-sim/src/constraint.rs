//! Mission constraints: margins, violations and their tally (ADR 0054).
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::optimise::Element;
use crate::world::SpacecraftId;
use apsis_core::access::Access;
use apsis_core::event::Eclipse;
use apsis_core::propagator::Piece;
use apsis_core::subsystem;
use hifitime::Epoch;
use serde::{Deserialize, Serialize};

/// A level quantity of a spacecraft, in its unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Level {
    /// |r| minus this radius, m, about the frame centre.
    Altitude(f64),
    /// An osculating element by `to_keplerian` with this mu, m3/s2.
    Element(Element, f64),
    /// Distance to another spacecraft, m.
    Range(SpacecraftId),
    /// A subsystem quantity: J, bit or K.
    Subsystem(subsystem::Quantity),
}

/// What a constraint requires.
pub enum Limit {
    /// The level stays in [min, max].
    Band(Level, f64, f64),
    /// No stretch without access to any of the stations is longer than this, s.
    LongestGap(Vec<Access>, f64),
    /// No eclipse is longer than this, s.
    LongestEclipse(Eclipse, f64),
    /// Each whole 86 400 s window from the plan start has at least this much access, s.
    LeastContactPerDay(Vec<Access>, f64),
}

/// One limit on one spacecraft.
pub struct Constraint {
    pub spacecraft: SpacecraftId,
    pub limit: Limit,
}

/// One stretch in which a constraint is not met.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Violation {
    /// The constraint's place in the slice given to the run.
    pub constraint: usize,
    /// `None`: open at the tally's first epoch.
    pub start: Option<Epoch>,
    /// `None`: open at the end.
    pub end: Option<Epoch>,
    /// The worst margin, in the constraint's unit; negative.
    pub worst: f64,
    /// Where `worst` is reached.
    pub at: Epoch,
}

/// How a tally folds pieces (ADR 0054, "Amendment: the tally").
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fold {
    /// A band: runs of negative pieces.
    Level,
    /// Negative runs longer than this, s.
    Longest(f64),
    /// Met time per 86 400 s window from this epoch under this, s.
    Daily(f64, Epoch),
}

/// The state of one constraint between calls.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Tally {}

impl Tally {
    /// Folds one call's pieces and returns the violations they end.
    pub fn fold(&mut self, f: Fold, c: usize, epoch: Epoch, negative: bool, p: &[Piece]) -> Vec<Violation> {
        unimplemented!()
    }

    /// Ends the tally at the plan's end and returns the violation still open.
    pub fn close(&mut self, f: Fold, c: usize, end: Epoch) -> Option<Violation> {
        unimplemented!()
    }

    /// The least margin so far and its epoch.
    pub fn least(&self) -> Option<(f64, Epoch)> {
        unimplemented!()
    }
}
