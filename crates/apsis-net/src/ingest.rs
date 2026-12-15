//! Telemetry ingestion (ADR 0044): dial or open a source, read JSON Lines, gate them, send what is delivered.
//! The wall clock appears only as `tokio::time::{timeout, sleep}`.

use crate::session::Reply;
use apsis_io::telemetry::{Counts, Gate};
use apsis_sim::twin::Input;
use std::{io, path::PathBuf, time::Duration};
use tokio::io::{AsyncBufRead, AsyncBufReadExt, AsyncReadExt, BufReader};
use tokio::{fs::File, net::TcpStream, sync::mpsc, sync::watch, time::sleep, time::timeout};

/// Where telemetry comes from.
pub enum Transport {
    /// A `host:port` to dial, and dial again when the connection ends.
    Tcp(String),
    /// A file read once to its end.
    File(PathBuf),
}

/// Longest line read, bytes; a longer one ends the connection.
pub const MAX_LINE: u64 = 65_536;
/// First wait before a dial, and after a complete line.
pub const BACKOFF_MIN: Duration = Duration::from_millis(100);
/// Longest wait before a dial.
pub const BACKOFF_MAX: Duration = Duration::from_secs(30);

/// What ingestion has seen; windows and counts survive a redial.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Health {
    /// The gate's counts over all connections.
    pub counts: Counts,
    /// A connection is open.
    pub connected: bool,
    /// Connections opened, a file counting one.
    pub connections: u64,
    /// Connections that ended inside a line.
    pub torn: u64,
    /// Connections that ended for want of a complete line within `stale`.
    pub stale: u64,
}

struct State {
    gate: Gate,
    health: Health,
    backoff: Duration,
    stale: Duration,
    to: mpsc::Sender<(Input, Option<Reply>)>,
    tx: watch::Sender<Health>,
}

impl State {
    fn publish(&mut self) {
        self.health.counts = self.gate.counts;
        let now = self.health;
        self.tx.send_if_modified(|seen| std::mem::replace(seen, now) != now);
    }

    /// Reads one connection to its end; true when `to` is closed.
    async fn serve(&mut self, mut reader: impl AsyncBufRead + Unpin) -> bool {
        self.health.connected = true;
        self.health.connections += 1;
        self.publish();
        let mut buf = Vec::new();
        loop {
            buf.clear();
            match timeout(self.stale, (&mut reader).take(MAX_LINE).read_until(b'\n', &mut buf))
                .await
            {
                Err(_) if self.to.is_closed() => return true,
                Err(_) => self.health.stale += 1,
                Ok(Ok(_)) if buf.ends_with(b"\n") => {
                    self.backoff = BACKOFF_MIN;
                    let record = self.gate.admit(&buf);
                    self.publish();
                    if let Some(record) = record
                        && self.to.send((record.input, None)).await.is_err()
                    {
                        return true;
                    }
                    continue;
                }
                Ok(_) => {}
            }
            self.health.torn += u64::from(!buf.is_empty());
            self.health.connected = false;
            self.publish();
            return false;
        }
    }
}

/// Reads `from` until `to` is closed or the file ends, sending each delivered input as `(input, None)`.
///
/// `stale` bounds each line read and each dial. `Err` only when the file cannot be read.
pub async fn ingest(
    from: Transport,
    stale: Duration,
    to: mpsc::Sender<(Input, Option<Reply>)>,
    health: watch::Sender<Health>,
) -> io::Result<()> {
    let mut state = State {
        gate: Gate::default(),
        health: Health::default(),
        backoff: BACKOFF_MIN,
        stale,
        to,
        tx: health,
    };
    let addr = match from {
        Transport::File(path) => {
            state.serve(BufReader::new(File::open(path).await?)).await;
            return Ok(());
        }
        Transport::Tcp(addr) => addr,
    };
    loop {
        if let Ok(Ok(socket)) = timeout(stale, TcpStream::connect(&addr)).await
            && state.serve(BufReader::new(socket)).await
        {
            return Ok(());
        }
        sleep(state.backoff).await;
        state.backoff = next_backoff(state.backoff);
    }
}

fn next_backoff(backoff: Duration) -> Duration {
    (backoff * 2).min(BACKOFF_MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn backoff_doubles_from_min_and_clamps_at_max() {
        let mut b = BACKOFF_MIN;
        for ms in [200, 400, 800, 1_600, 3_200, 6_400, 12_800, 25_600, 30_000, 30_000] {
            b = next_backoff(b);
            assert_eq!(b, Duration::from_millis(ms));
        }
    }
}
