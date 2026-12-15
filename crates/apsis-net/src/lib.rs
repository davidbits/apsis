//! Sockets and session threads around the digital twin (ADR 0040).
//!
//! ```
//! use apsis_io::scenario::{Format, parse};
//!
//! let scenario = parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml)?;
//! let record = std::fs::File::create(concat!(env!("CARGO_MANIFEST_DIR"), "/../../target/doc-session"))?;
//! let session = apsis_net::session::spawn(scenario, record);
//! drop(session.inputs);
//! session.thread.join().map_err(|_| "session panicked")??;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

pub mod session;
