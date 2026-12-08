//! Dataset manifest, cache lookup and verification (ADR 0007). No network code.
//!
//! ```
//! use apsis_io::dataset::manifest;
//!
//! let de440s = &manifest()["de440s"];
//! assert_eq!(de440s.file_name(), "de440s.bsp");
//! ```

pub mod dataset;
