//! Simulation clock and event schedule (ADR 0011).
//! ```
//! assert!(apsis_sim::schedule::Schedule::new(vec![]).events().is_empty());
//! ```

pub mod clock;
pub mod run;
pub mod schedule;
