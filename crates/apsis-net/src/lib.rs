//! Sockets and session threads around the digital twin (ADR 0040).
//! ```
//! use apsis_io::scenario::{Format, parse};
//! let scenario = parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml)?;
//! let session = apsis_net::session::spawn(scenario, std::fs::File::create("/dev/null")?);
//! drop(session.inputs);
//! session.thread.join().map_err(|_| "session panicked")??;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

pub mod catalogue;
pub mod ingest;
pub mod service;
pub mod session;
pub mod wire;

/// The gRPC schema `apsis.v1` (ADR 0046), generated at build time from `proto/apsis.proto`.
// Generated code is not written to this workspace's pedantic standard, and has no docs.
#[allow(missing_docs, clippy::pedantic)]
pub mod proto {
    tonic::include_proto!("apsis.v1");
}
