//! Prediction branches (ADR 0035): a run's plan and checkpoint, started as [`Run::resume`], so unchanged it is the run.

use crate::run::{Detector, PairDetector, Plan, Run, RunCheckpoint, RunError};
use apsis_core::force::ForceModel;
use hifitime::Epoch;

/// What a run was at a fork.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Origin {
    /// SHA-256 of postcard(plan).
    pub plan: [u8; 32],
    /// The fork epoch; `None` before the first sample.
    pub fork: Option<Epoch>,
}

/// Where a branch came from and the earliest epoch it changed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Provenance {
    /// The live run at the fork.
    pub origin: Origin,
    /// The earliest changed epoch; `None` for an unchanged branch.
    pub until: Option<Epoch>,
}

impl Provenance {
    /// Whether the branch still predicts the live run `live`: the same plan, and its last sample before `until`.
    #[must_use]
    pub fn current(&self, live: &Origin) -> bool {
        self.origin.plan == live.plan && self.until.is_none_or(|u| live.fork.is_none_or(|f| f < u))
    }
}

/// Why a change to a branch was refused.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum BranchError {
    /// An epoch outside the branch's span.
    #[error("epoch outside the branch")]
    Outside,
    /// The event to cancel is not scheduled.
    #[error("no such event")]
    NoSuchEvent,
    /// The spacecraft cannot be reconfigured.
    #[error("spacecraft cannot be reconfigured")]
    Spacecraft,
    /// The output interval is not usable.
    #[error("invalid output interval")]
    Output,
}

/// A prediction forked from a [`Run`] at its last sample; `Send + Sync`, unlike the run.
pub struct Branch<'a> {
    pub(crate) plan: Plan,
    pub(crate) at: RunCheckpoint,
    pub(crate) forces: &'a [Vec<Box<dyn ForceModel>>],
    pub(crate) detectors: &'a [Vec<Detector>],
    pub(crate) pairs: &'a [PairDetector],
    pub(crate) provenance: Provenance,
}

impl<'a> Branch<'a> {
    /// Where the branch came from; read before [`Branch::start`].
    #[must_use]
    pub fn provenance(&self) -> Provenance {
        self.provenance
    }

    /// The branch as a run, from the fork on.
    pub fn start(self) -> Result<Run<'a>, RunError> {
        Run::resume(self.plan, self.forces, self.detectors, self.pairs, self.at)
    }
}
