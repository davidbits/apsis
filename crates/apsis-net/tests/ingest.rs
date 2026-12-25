//! `apsis_net::ingest` against ADR 0044 (Transports, Stale, Reconnect, Rule 2): a loopback `TcpListener` plays the
//! source, files are written under `CARGO_TARGET_TMPDIR`. Records carry their sequence number as their spacecraft id,
//! so what `ingest` delivers can be read back from the channel. Only `ingest`'s own `stale` argument and the backoff it
//! implies run on a clock; nothing waits on elapsed time, states are awaited on the `watch` or the channel.
//!
//! Left open by the ADR, and what these tests assume (each marked `ASSUMES`):
//! - an unterminated last line of a file is `torn`, not delivered (EOF ends a connection, "a partial line counting
//!   `torn`");
//! - an over-long line is the partial line the ADR counts `torn`, not `invalid`, and is not in `lines`;
//! - `connected` is false once a file has ended;
//! - whether `MAX_LINE` includes the `\n` (the tests stay far from the limit);
//! - the first dial is made at once, before any backoff sleep.

use apsis_io::scenario::{self, Format, Scenario};
use apsis_io::{
    session::{Frame, read},
    telemetry::{Counts, parse},
};
use apsis_net::ingest::{BACKOFF_MAX, BACKOFF_MIN, Health, MAX_LINE, Transport, ingest};
use apsis_net::session::{Reply, spawn};
use apsis_sim::{snapshot::digest, twin::*, world::SpacecraftId};
use std::{fs::File, future::Future, io, path::PathBuf, time::Duration};
use tokio::io::AsyncWriteExt;
use tokio::net::{TcpListener, TcpSocket, TcpStream};
use tokio::sync::{mpsc, watch};
use tokio::task::JoinHandle;

/// Never fires inside a test: the tests that need a stale tick pass `SMALL`.
const STALE: Duration = Duration::from_secs(10);
const SMALL: Duration = Duration::from_millis(30);
const EPOCH: &str = "2025-06-01T12:01:00Z";

fn block_on<F: Future>(f: F) -> F::Output {
    tokio::runtime::Builder::new_current_thread().enable_all().build().expect("runtime").block_on(f)
}

/// One wire line (ADR 0044): a diagonal covariance, a LEO state in GCRF.
fn wire(sequence: u32, spacecraft: u32, epoch: &str) -> String {
    let diagonal = [0, 2, 5, 9, 14, 20];
    let cov: Vec<_> =
        (0..21).map(|i| if diagonal.contains(&i) { "100.0" } else { "0.0" }).collect();
    let cov = cov.join(",");
    format!(
        r#"{{"source":"s","sequence":{sequence},"time_system":"UTC","epoch":"{epoch}","input":{{"estimate":{{"spacecraft":{spacecraft},"ref_frame":"GCRF","center_name":"EARTH","r_m":[6800000.0,0.0,0.0],"v_m_s":[0.0,7600.0,0.0],"covariance":[{cov}]}}}}}}"#
    ) + "\n"
}

fn line(n: u32) -> String {
    wire(n, n, EPOCH)
}

fn script(ids: impl IntoIterator<Item = u32>) -> String {
    ids.into_iter().map(line).collect()
}

fn path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("ingest-{name}"))
}

type Taken = mpsc::Receiver<(Input, Option<Reply>)>;

fn start(
    from: Transport,
    stale: Duration,
) -> (JoinHandle<io::Result<()>>, Taken, watch::Receiver<Health>) {
    let (to, taken) = mpsc::channel(256);
    let (out, health) = watch::channel(Health::default());
    (tokio::spawn(ingest(from, stale, to, out)), taken, health)
}

async fn listen() -> (TcpListener, String) {
    let listener = TcpListener::bind("127.0.0.1:0").await.expect("binds");
    let addr = listener.local_addr().expect("bound").to_string();
    (listener, addr)
}

/// The next `n` inputs as spacecraft ids, each without a reply.
async fn take(taken: &mut Taken, n: usize) -> Vec<u32> {
    let mut ids = vec![];
    while ids.len() < n {
        match taken.recv().await.expect("ingest delivers") {
            (Input::Estimate(SpacecraftId(id), _), None) => ids.push(id),
            other => panic!("an estimate without a reply, not {:?}", other.0),
        }
    }
    ids
}

/// The first health that satisfies `f`, as it was when it did.
async fn until(health: &mut watch::Receiver<Health>, f: impl FnMut(&Health) -> bool) -> Health {
    *health.wait_for(f).await.expect("ingest runs")
}

/// A closed `to` that does not end `ingest` hangs the test: there is no wall-clock guard.
/// Closes `to`, shows `ingest` a new line on `source`, and checks that it ends `Ok`: a closed `to` seen on a send.
async fn end(taken: Taken, source: &mut TcpStream, task: JoinHandle<io::Result<()>>) {
    drop(taken);
    source.write_all(line(1000).as_bytes()).await.expect("writes");
    assert!(task.await.expect("no panic").is_ok());
}

fn counts(lines: u64, delivered: u64) -> Counts {
    Counts { lines, delivered, ..Counts::default() }
}

/// Per source `s`, sequence numbers 0..60. Connection 1 sends 0..10, the pair 11 10, 12..15, then
/// half of 15 and closes. Connection 2 resends from 12, sends the pairs 21 20 and 31 30, doubles 25 and 50, leaves out
/// 40..44, and ends at 59.
///
/// Derived from ADR 0044's window rule and its `lines = delivered + duplicate + expired + invalid`:
/// - lines: connection 1 has 10 + 2 + 3 = 15 whole lines and one torn; connection 2 has 8 (12..20) + 2 + 4 (22..26)
///   + 1 (25 again) + 4 (26..30) + 2 + 8 (32..40) + 7 (44..51) + 1 (50 again) + 9 (51..60) = 46. lines 61, torn 1.
/// - duplicate: 12, 13, 14 resent, 25 and 50 doubled = 5.
/// - delivered: 61 - 5 = 56 = the 60 sent, less the 4 left out.
/// - late: 10, 20, 30 each come after their successor and fill its gap = 3.
/// - missing: 11, 21, 31 each skip one, filled by the late one (+1 - 1); 44 skips 40..44 and nothing fills them = 4.
/// - expired, invalid 0 (no number is 128 below its mark); connections 2; stale 0; connected: connection 2 is open.
#[test]
fn the_adr_script_gives_its_health_and_each_distinct_record_once_in_arrival_order() {
    block_on(async {
        let (listener, addr) = listen().await;
        let (task, mut taken, mut health) = start(Transport::Tcp(addr), STALE);
        let (mut one, _) = listener.accept().await.expect("dials");
        let cut = line(15);
        let first = script((0..10).chain([11, 10]).chain(12..15)) + &cut[..cut.len() / 2];
        one.write_all(first.as_bytes()).await.expect("writes");
        drop(one);
        let (mut two, _) = listener.accept().await.expect("redials");
        let second =
            (12..20).chain([21, 20]).chain(22..26).chain([25]).chain(26..30).chain([31, 30]);
        let second = second.chain(32..40).chain(44..51).chain([50]).chain(51..60);
        two.write_all(script(second).as_bytes()).await.expect("writes");

        let arrival = (0..10).chain([11, 10]).chain(12..20).chain([21, 20]).chain(22..30);
        let arrival = arrival.chain([31, 30]).chain(32..40).chain(44..60);
        assert_eq!(take(&mut taken, 56).await, arrival.collect::<Vec<_>>());
        let seen = until(&mut health, |h| h.counts.lines == 61).await;
        let expected = Counts { duplicate: 5, late: 3, missing: 4, ..counts(61, 56) };
        assert_eq!(
            seen,
            Health { counts: expected, connected: true, connections: 2, torn: 1, stale: 0 }
        );
        end(taken, &mut two, task).await;
    });
}

#[test]
fn a_file_is_delivered_in_order_and_its_unterminated_last_line_is_torn() {
    // ASSUMES: an unterminated last line is torn, not delivered; `connected` is false after the end.
    let file = path("torn.jsonl");
    std::fs::write(&file, script(0..5) + line(5).trim_end()).expect("writes");
    block_on(async {
        let (to, mut taken) = mpsc::channel(256);
        let (out, health) = watch::channel(Health::default());
        assert!(ingest(Transport::File(file), STALE, to, out).await.is_ok());
        assert_eq!(take(&mut taken, 5).await, [0, 1, 2, 3, 4]);
        assert!(taken.recv().await.is_none());
        let expected =
            Health { counts: counts(5, 5), connected: false, connections: 1, torn: 1, stale: 0 };
        assert_eq!(*health.borrow(), expected);
    });
}

#[test]
fn a_missing_file_is_an_error() {
    let (to, _taken) = mpsc::channel(1);
    let (out, _health) = watch::channel(Health::default());
    let ended = block_on(ingest(Transport::File(path("absent.jsonl")), STALE, to, out));
    assert_eq!(ended.expect_err("no such file").kind(), io::ErrorKind::NotFound);
}

fn scenario() -> Scenario {
    scenario::parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
}

/// Twenty estimates of spacecraft 0, a minute apart from `2025-06-01T12:01:00Z`, in a file.
fn twenty(name: &str) -> (PathBuf, Vec<String>) {
    let lines: Vec<_> =
        (0..20).map(|k| wire(k, 0, &format!("2025-06-01T12:{:02}:00Z", k + 1))).collect();
    let file = path(name);
    std::fs::write(&file, lines.concat()).expect("writes");
    (file, lines)
}

/// Spawns a session, feeds it `file` through `ingest`, and returns what it recorded.
fn ingested(name: &str, file: PathBuf) -> (PathBuf, Vec<Frame>) {
    let record = path(name);
    let session = spawn(scenario(), File::create(&record).expect("creates"));
    let (out, _health) = watch::channel(Health::default());
    block_on(ingest(Transport::File(file), STALE, session.inputs, out)).expect("file read");
    session.thread.join().expect("no panic").expect("recorded");
    let s = scenario();
    let frames = read(File::open(&record).expect("opens"), &s.plan, &s.physics).expect("reads");
    (record, frames)
}

#[test]
fn a_recorded_file_session_replays_to_its_recorded_digests() {
    let (file, lines) = twenty("replay.jsonl");
    let (_, frames) = ingested("replay.rec", file);
    let inputs: Vec<_> =
        lines.iter().zip(0..).map(|(l, k)| parse(l.as_bytes(), k).expect("valid").input).collect();
    assert_eq!(frames.iter().map(|f| f.0.clone()).collect::<Vec<_>>(), inputs);
    let s = scenario();
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    for (input, recorded) in &frames {
        let folded = twin.apply(input).map(|()| digest(twin.plan(), &s.physics).expect("ok"));
        assert_eq!(folded.ok(), *recorded);
    }
    assert!(frames.iter().any(|f| f.1.is_some()), "a replay of refusals only would prove nothing");
}

#[test]
fn the_same_file_ingested_twice_gives_byte_equal_records() {
    let (file, _) = twenty("twice.jsonl");
    let (a, frames) = ingested("twice-a.rec", file.clone());
    let (b, _) = ingested("twice-b.rec", file);
    assert_eq!(frames.len(), 20);
    assert_eq!(std::fs::read(a).expect("reads"), std::fs::read(b).expect("reads"));
}

#[test]
fn silence_counts_stale_ends_the_connection_and_redials() {
    block_on(async {
        let (listener, addr) = listen().await;
        let (_task, _taken, mut health) = start(Transport::Tcp(addr), SMALL);
        let (_one, _) = listener.accept().await.expect("dials");
        let counted = until(&mut health, |h| h.counts.lines == 0 && h.stale >= 1).await;
        assert_eq!((counted.stale, counted.connections), (1, 1));
        let ended = until(&mut health, |h| h.stale >= 1 && !h.connected).await;
        assert_eq!((ended.stale, ended.connections, ended.torn), (1, 1, 0));
        let (_two, _) = listener.accept().await.expect("redials");
        let again = until(&mut health, |h| h.connected && h.connections == 2).await;
        assert_eq!((again.stale, again.counts), (1, Counts::default()));
    });
}

#[test]
fn a_line_over_max_line_ends_the_connection_as_torn_and_the_redial_is_delivered() {
    // ASSUMES: the over-long line is the partial line of ADR 0044 and counts `torn`; it is not `invalid`, not a line.
    block_on(async {
        let (listener, addr) = listen().await;
        let (task, mut taken, mut health) = start(Transport::Tcp(addr), STALE);
        let (mut one, _) = listener.accept().await.expect("dials");
        one.write_all(line(0).as_bytes()).await.expect("writes");
        assert_eq!(take(&mut taken, 1).await, [0]);
        let long = vec![b'x'; 2 * usize::try_from(MAX_LINE).expect("fits")];
        // The reader may close the socket before all of it is written.
        let _ = one.write_all(&[&long[..], b"\n"].concat()).await;
        let (mut two, _) = listener.accept().await.expect("redials");
        two.write_all(line(1).as_bytes()).await.expect("writes");
        assert_eq!(take(&mut taken, 1).await, [1]);
        let seen = until(&mut health, |h| h.counts.lines == 2 && h.connections == 2).await;
        assert_eq!(
            seen,
            Health { counts: counts(2, 2), connected: true, connections: 2, torn: 1, stale: 0 }
        );
        end(taken, &mut two, task).await;
    });
}

#[test]
fn a_closed_to_ends_ingest_ok_when_a_line_is_sent() {
    block_on(async {
        let (listener, addr) = listen().await;
        let (task, taken, _health) = start(Transport::Tcp(addr), STALE);
        let (mut source, _) = listener.accept().await.expect("dials");
        end(taken, &mut source, task).await;
    });
}

#[test]
fn a_closed_to_ends_ingest_ok_at_a_stale_tick_without_data() {
    block_on(async {
        let (listener, addr) = listen().await;
        let (task, taken, _health) = start(Transport::Tcp(addr), SMALL);
        drop(taken);
        let (_source, _) = listener.accept().await.expect("dials");
        assert!(task.await.expect("no panic").is_ok());
    });
}

#[test]
fn a_refused_dial_is_retried_until_a_listener_appears() {
    // ASSUMES: `Health` cannot show a refused dial, so the test cannot await one. The socket is bound for the whole
    // test and listens only after the sleep, so every earlier dial is refused and no other process can take the port.
    // The sleep gives the first dial time to be refused; nothing is asserted on elapsed time, and a stalled machine
    // only weakens the test (the first dial then finds the listener), it never fails it.
    block_on(async {
        let socket = TcpSocket::new_v4().expect("socket");
        socket.bind("127.0.0.1:0".parse().expect("address")).expect("binds");
        let addr = socket.local_addr().expect("bound");
        let refused = TcpStream::connect(addr).await.expect_err("bound, not listening");
        assert_eq!(refused.kind(), io::ErrorKind::ConnectionRefused);
        let (task, mut taken, _health) = start(Transport::Tcp(addr.to_string()), STALE);
        tokio::time::sleep(2 * BACKOFF_MIN).await;
        let listener = socket.listen(1).expect("listens");
        let (mut source, _) = listener.accept().await.expect("dials again");
        source.write_all(line(7).as_bytes()).await.expect("writes");
        assert_eq!(take(&mut taken, 1).await, [7]);
        end(taken, &mut source, task).await;
    });
}

#[test]
fn the_wire_limits_are_the_adrs() {
    assert_eq!(
        (MAX_LINE, BACKOFF_MIN, BACKOFF_MAX),
        (65_536, Duration::from_millis(100), Duration::from_secs(30))
    );
}

#[test]
fn an_invalid_line_is_counted_and_the_connection_goes_on() {
    block_on(async {
        let (listener, addr) = listen().await;
        let (task, mut taken, mut health) = start(Transport::Tcp(addr), STALE);
        let (mut source, _) = listener.accept().await.expect("dials");
        source.write_all((line(0) + "not json\n" + &line(1)).as_bytes()).await.expect("writes");
        assert_eq!(take(&mut taken, 2).await, [0, 1]);
        let seen = until(&mut health, |h| h.counts.lines == 3).await;
        let expected = Counts { invalid: 1, ..counts(3, 2) };
        assert_eq!(
            seen,
            Health { counts: expected, connected: true, connections: 1, torn: 0, stale: 0 }
        );
        end(taken, &mut source, task).await;
    });
}
