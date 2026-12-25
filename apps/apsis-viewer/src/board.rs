//! The margin board: each constraint's least margin over the latest prediction (ADR 0059 item 5).

use apsis_io::scenario::{ConstraintKind, Physics};
use hifitime::Epoch;

use crate::events::margin_unit;
use crate::source::{Shown, State, least};

/// How far a prediction has got.
#[derive(Clone, Debug, PartialEq)]
pub enum Progress {
    /// No part of it is out.
    Awaited,
    /// More parts are to come.
    Growing,
    /// It covers its plan.
    Whole,
    /// It stopped, and why.
    Failed(String),
    /// No more of it is to come, as the session has ended.
    Stopped,
}

impl Progress {
    /// Of the latest prediction of `shown`.
    #[must_use]
    pub fn of(shown: &Shown) -> Self {
        let ended = shown.live.as_ref().is_some_and(|health| health.ended.is_some());
        match shown.prediction.last().map(|part| &part.stop) {
            Some(Some(Ok(()))) => Self::Whole,
            Some(Some(Err(why))) => Self::Failed(why.to_string()),
            _ if ended => Self::Stopped,
            Some(None) => Self::Growing,
            None => Self::Awaited,
        }
    }
}

/// A constraint on the board.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Row {
    /// Its place in the scenario's list.
    pub constraint: usize,
    /// The least margin so far, SI, and its epoch; `None` when there is none yet.
    pub least: Option<(f64, Epoch)>,
    /// Whether it limits a duration, which counts from the plan's start.
    pub counted: bool,
}

/// All constraints, the least margin first, each in the unit it is shown in: so the violated ones come first, and those
/// without a margin last.
#[derive(Clone, Debug)]
pub struct Board {
    /// Whose margins they are: the latest prediction's or, before its first part, those of the one before it.
    pub state: State,
    /// Where that prediction begins and what it has covered.
    pub span: (Epoch, Epoch),
    /// How far the latest prediction has got.
    pub progress: Progress,
    /// The constraints.
    pub rows: Vec<Row>,
}

impl Board {
    /// The board of `shown`.
    #[must_use]
    pub fn new(physics: &Physics, shown: &Shown) -> Self {
        let latest = shown.latest();
        let (state, of) = match shown.older.first().filter(|_| shown.stale()) {
            Some(old) => (State::Outdated, old),
            None if shown.live.is_some() => (State::Predicted, &latest),
            None => (State::Recorded, &latest),
        };
        let start = of.plan.0.world.state().spacecraft[0].orbit.epoch;
        let least = least(&of.parts);
        let terms = physics.constraints.iter().enumerate();
        let rows = terms.map(|(constraint, term)| Row {
            constraint,
            least: least.get(constraint).copied().flatten(),
            counted: !matches!(term.kind, ConstraintKind::Band(..)),
        });
        let mut rows: Vec<_> = rows.collect();
        let value = |row: &Row| {
            let unit = margin_unit(&physics.constraints[row.constraint].kind);
            row.least.map_or(f64::INFINITY, |(least, _)| least / unit.per)
        };
        rows.sort_by(|a, b| value(a).total_cmp(&value(b)));
        Self { state, span: (start, of.reach()), progress: Progress::of(shown), rows }
    }
}
