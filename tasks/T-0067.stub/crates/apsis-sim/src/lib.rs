//! Simulation clock, event schedule and world (ADR 0011, 0013).
//! ```
//! assert!(apsis_sim::schedule::Schedule::new(vec![]).events().is_empty());
//! ```

pub mod clock;
pub mod run;
pub mod schedule;
pub mod snapshot;
pub mod world;
