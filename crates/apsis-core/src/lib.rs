//! Core types shared by every Apsis crate.
//!
//! ```
//! use apsis_core::{frame::FrameId, state::CartesianState};
//! use hifitime::Epoch;
//! use nalgebra::{Vector3, Vector6};
//!
//! let state = CartesianState {
//!     epoch: Epoch::from_et_seconds(0.0),
//!     frame: FrameId::EARTH_J2000,
//!     position: Vector3::new(7.0e6, 0.0, 0.0),
//!     velocity: Vector3::new(0.0, 7.5e3, 0.0),
//! };
//! assert_eq!(state.to_vector(), Vector6::new(7.0e6, 0.0, 0.0, 0.0, 7.5e3, 0.0));
//! ```

pub mod access;
pub mod ascent;
pub mod atmosphere;
pub mod attitude;
pub mod catalogue;
pub mod control;
pub mod elements;
pub mod ephemeris;
pub mod estimate;
pub mod event;
pub mod filter;
pub mod force;
pub mod frame;
pub mod gravity;
pub mod kepler;
pub mod lambert;
pub mod maneuver;
pub mod propagator;
pub mod radiation;
pub mod sight;
pub mod space_weather;
pub mod state;
pub mod subsystem;
pub mod time;
