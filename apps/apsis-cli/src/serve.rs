//! `apsis serve` (ADR 0046): a twin session, its telemetry sources and the gRPC service in one process.
//!
//! Start: scenario, bind, record, session, one ingest task per source, `listening <addr>`. Stop on SIGINT, SIGTERM, the
//! twin's end or an ingestion error: the runtime and every sender are dropped, the twin records what is queued.
use super::positive;
use anyhow::{Context, anyhow};
use apsis_io::scenario::{self, Scenario};
use apsis_net::ingest::{Health, Transport, ingest};
use apsis_net::{service, session};
use apsis_sim::snapshot::SnapshotError;
use std::{
    fs::OpenOptions, io::Write, net::SocketAddr, path::Path, pin::pin, thread::JoinHandle,
    time::Duration,
};
use tokio::signal::unix::{SignalKind, signal};
use tokio::{runtime::Builder, select, sync::watch, task::JoinSet};
use tonic::transport::{Server, server::TcpIncoming};

/// A positive number of seconds.
pub(crate) fn stale(text: &str) -> Result<Duration, String> {
    Duration::try_from_secs_f64(positive(text)?).map_err(|e| e.to_string())
}

/// A `--telemetry` argument: its text names the source in `Health`.
#[derive(Clone)]
pub(crate) struct Source {
    name: String,
    tcp: bool,
    target: String,
}

/// `tcp:<host:port>` or `file:<path>`.
pub(crate) fn telemetry(text: &str) -> Result<Source, String> {
    let port = |a: &str| {
        a.rsplit_once(':').is_some_and(|(h, p)| !h.is_empty() && p.parse::<u16>().is_ok())
    };
    let source = |tcp, target: &str| Ok(Source { name: text.into(), tcp, target: target.into() });
    match text.split_once(':') {
        Some(("tcp", a)) if port(a) => source(true, a),
        Some(("file", p)) if !p.is_empty() => source(false, p),
        _ => Err("expected tcp:<host:port> or file:<path>".into()),
    }
}

/// Serves `scenario` on `listen`, recording to `record`, until a stop; `Ok` after a signal.
pub(crate) fn serve(
    scenario: &Path,
    record: &Path,
    listen: SocketAddr,
    sources: &[Source],
    stale: Duration,
    stdout: &mut impl Write,
) -> anyhow::Result<()> {
    let scenario = scenario::load(scenario)?;
    let rt = Builder::new_current_thread().enable_all().build()?;
    let (thread, stopped) = rt.block_on(run(scenario, record, listen, sources, stale, stdout))?;
    drop(rt);
    let recorded = thread.join().map_err(|_| anyhow!("the twin thread panicked"))?;
    stopped?;
    Ok(recorded?)
}

/// Starts everything and waits for the first stop; returns the twin's thread with why it stopped,
/// after dropping the tasks, the server and every sender.
async fn run(
    scenario: Scenario,
    record: &Path,
    listen: SocketAddr,
    sources: &[Source],
    stale: Duration,
    stdout: &mut impl Write,
) -> anyhow::Result<(JoinHandle<Result<(), SnapshotError>>, anyhow::Result<()>)> {
    let incoming =
        TcpIncoming::bind(listen).with_context(|| listen.to_string())?.with_nodelay(Some(true));
    let (mut interrupt, mut terminate) =
        (signal(SignalKind::interrupt())?, signal(SignalKind::terminate())?);
    let listening = format!("listening {}", incoming.local_addr()?);
    let file = OpenOptions::new().write(true).create_new(true).open(record);
    let session = session::spawn(scenario, file.with_context(|| record.display().to_string())?);
    let (mut tasks, mut healths) = (JoinSet::new(), vec![]);
    for Source { name, tcp, target } in sources.iter().cloned() {
        let from = if tcp { Transport::Tcp(target) } else { Transport::File(target.into()) };
        let (tx, rx) = watch::channel(Health::default());
        healths.push((name.clone(), rx));
        let inputs = session.inputs.clone();
        tasks.spawn(async move { ingest(from, stale, inputs, tx).await.with_context(|| name) });
    }
    let announced = writeln!(stdout, "{listening}").and_then(|()| stdout.flush());
    let mut server = pin!(
        Server::builder()
            .add_service(service::server(&session, healths))
            .serve_with_incoming(incoming)
    );
    let stopped = if let Err(e) = announced {
        Err(e.into())
    } else {
        loop {
            select! {
                _ = interrupt.recv() => break Ok(()),
                _ = terminate.recv() => break Ok(()),
                () = session.inputs.closed() => break Ok(()),
                served = &mut server => break served.context("serving"),
                Some(done) = tasks.join_next() => if let Err(e) = done.map_err(anyhow::Error::from).and_then(|r| r) { break Err(e) },
            }
        }
    };
    Ok((session.thread, stopped))
}
