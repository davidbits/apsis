//! Map from simulation time to wall time, for pacing a run (ADR 0011).

use hifitime::Duration;
use serde::{Deserialize, Serialize};

/// How fast a run is released relative to wall time.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum ClockMode {
    /// One simulated second per wall second.
    Realtime,
    /// `factor` simulated seconds per wall second; finite and positive.
    Accelerated {
        /// Speed-up over real time.
        factor: f64,
    },
    /// No pacing.
    Unbounded,
}

impl ClockMode {
    /// Wall time after the run began to release a sample `sim` after its start; `None` means at once.
    #[must_use]
    pub fn release_at(&self, sim: Duration) -> Option<std::time::Duration> {
        let wall = match self {
            Self::Unbounded => return None,
            Self::Realtime => sim.to_seconds(),
            Self::Accelerated { factor } => sim.to_seconds() / factor,
        };
        Some(std::time::Duration::from_secs_f64(wall.max(0.0)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn release_at_maps_sim_to_wall() {
        let s = |x| Some(std::time::Duration::from_secs_f64(x));
        let sim = Duration::from_seconds(90.0);
        assert_eq!(ClockMode::Unbounded.release_at(sim), None);
        assert_eq!(ClockMode::Realtime.release_at(sim), s(90.0));
        assert_eq!(ClockMode::Accelerated { factor: 60.0 }.release_at(sim), s(1.5));
        assert_eq!(ClockMode::Realtime.release_at(-sim), s(0.0));
    }
}
