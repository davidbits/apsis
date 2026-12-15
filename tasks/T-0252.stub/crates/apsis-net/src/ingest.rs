//! Stub of telemetry ingestion for T-0251's tests (ADR 0044); T-0252 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::session::Reply;
use apsis_io::telemetry::Counts;
use apsis_sim::twin::Input;
use std::{io, path::PathBuf, time::Duration};
use tokio::sync::{mpsc, watch};

pub enum Transport {
    Tcp(String),
    File(PathBuf),
}

pub const MAX_LINE: u64 = 65_536;
pub const BACKOFF_MIN: Duration = Duration::from_millis(100);
pub const BACKOFF_MAX: Duration = Duration::from_secs(30);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Health {
    pub counts: Counts,
    pub connected: bool,
    pub connections: u64,
    pub torn: u64,
    pub stale: u64,
}

pub async fn ingest(
    from: Transport,
    stale: Duration,
    to: mpsc::Sender<(Input, Option<Reply>)>,
    health: watch::Sender<Health>,
) -> io::Result<()> {
    unimplemented!()
}
