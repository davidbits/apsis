//! Spacecraft subsystems beside the orbit: the substeps of one step (ADR 0050, "Amendment: the integration").
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::run::RunError;
use crate::schedule::Event;
use crate::world::SpacecraftId;
use apsis_core::propagator::PropagationError;
use apsis_core::subsystem::{Failure, Quantity, SubsystemState, Subsystems};
use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};

/// What a subsystem state crossed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crossing {
    /// A quantity reached its capacity.
    Full(Quantity),
    /// A quantity reached zero.
    Empty(Quantity),
    /// The rule at this place in `Subsystems::rules` fired.
    Rule(u16),
}

/// One crossing of one spacecraft, and the mode after it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Change {
    pub spacecraft: SpacecraftId,
    pub epoch: Epoch,
    pub crossing: Crossing,
    pub mode: u16,
}

/// What the environment gives the subsystems at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sky {
    /// The Sun from the spacecraft, m.
    pub sun: Vector3<f64>,
    /// The visible fraction of the Sun's disc.
    pub lit: f64,
    /// Columns R, T, N in the frame.
    pub rtn: Matrix3<f64>,
}

/// What the failures so far have left.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Health {
    /// The array's remaining fraction.
    pub array: f64,
    /// The battery's remaining fraction of capacity.
    pub battery: f64,
    pub transmitter: bool,
    pub thruster: bool,
}

impl Health {
    /// From full health, each failure applied in order.
    pub fn of(failures: &[Failure]) -> Self {
        unimplemented!()
    }
}

/// The subsystems at the start of one substep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sub {
    /// Seconds since the segment epoch.
    pub t: f64,
    pub z: SubsystemState,
    pub health: Health,
    /// Whether a station is in contact through the substep.
    pub contact: bool,
}

/// One spacecraft's subsystems on one segment.
#[derive(Clone, Copy, Debug)]
pub struct Bus<'a> {
    pub config: &'a Subsystems,
    pub id: SpacecraftId,
    /// The segment epoch.
    pub epoch: Epoch,
}

impl Bus<'_> {
    /// Advances the last `Sub` to `to` (amendment items 1 to 5) and returns the changes on the way.
    pub fn advance(
        &self,
        subs: &mut Vec<Sub>,
        to: f64,
        cuts: &[f64],
        acts: &[Event],
        sky: impl FnMut(f64) -> Result<Sky, PropagationError>,
        contact: impl FnMut(f64) -> Result<bool, PropagationError>,
    ) -> Result<Vec<Change>, RunError> {
        unimplemented!()
    }

    /// The state at `t` within the substep `sub` starts.
    pub fn at(
        &self,
        sub: &Sub,
        t: f64,
        sky: impl FnMut(f64) -> Result<Sky, PropagationError>,
    ) -> Result<SubsystemState, PropagationError> {
        unimplemented!()
    }
}
