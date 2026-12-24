//! Simulation clock, event schedule, world, run and run snapshots (ADR 0011, 0013, 0015, 0019, 0040).
//! ```
//! assert!(apsis_sim::schedule::Schedule::new(vec![]).events().is_empty());
//! ```

pub mod branch;
pub mod campaign;
pub mod clock;
pub mod constraint;
mod control;
pub mod optimise;
pub mod random;
pub mod run;
pub mod schedule;
pub mod snapshot;
pub mod subsystem;
pub mod twin;
pub mod world;
