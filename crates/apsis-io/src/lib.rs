//! Dataset manifest, cache lookup and verification (ADR 0007). No network code.
//!
//! ```
//! assert_eq!(apsis_io::dataset::manifest()["de440s"].file_name(), "de440s.bsp");
//! ```

pub mod campaign;
pub mod catalogue;
pub mod ccsds;
pub mod dataset;
pub mod record;
pub mod scenario;
pub mod session;
pub mod telemetry;
pub mod trajectory;
