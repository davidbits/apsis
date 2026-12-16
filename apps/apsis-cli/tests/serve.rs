//! `apsis serve` (ADR 0046): the binary on loopback, port 0, read from its `listening` line.

use apsis_core::state::CartesianState;
use apsis_io::{scenario, session::read};
use apsis_net::proto::{
    self, input::Input as Msg, outcome::Outcome as Out, twin_client::TwinClient,
};
use apsis_net::wire;
use apsis_sim::twin::Input;
use hifitime::Unit;
use std::io::{BufRead, BufReader};
use std::process::{Child, Command, Stdio};
use std::{fs, net::TcpListener, path::Path};
use tonic::transport::{Channel, Endpoint};

const LEO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
const TMP: &str = env!("CARGO_TARGET_TMPDIR");

/// A running `apsis serve`, killed when dropped so that no failure leaves it behind.
struct Served(Child, String);

impl Drop for Served {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

impl Served {
    fn signal(&mut self, name: &str) -> Option<i32> {
        let pid = self.0.id().to_string();
        assert!(Command::new("kill").args([name, &pid]).status().expect("kill").success());
        self.0.wait().expect("exits").code()
    }
}

fn apsis(args: &[&str]) -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_apsis"));
    c.args(args);
    c
}

/// The record's path, not yet existing.
fn fresh(name: &str) -> String {
    let path = format!("{TMP}/serve-{name}.rec");
    let _ = fs::remove_file(&path);
    path
}

fn start(record: &str, extra: &[&str]) -> Served {
    let mut c = apsis(&["serve", LEO, "--record", record, "--listen", "127.0.0.1:0"]);
    let mut child = c.args(extra).stdout(Stdio::piped()).spawn().expect("spawns");
    let mut line = String::new();
    BufReader::new(child.stdout.take().expect("piped")).read_line(&mut line).expect("reads");
    let served = Served(child, line.trim_end().to_owned());
    assert!(served.1.starts_with("listening 127.0.0.1:"), "{}", served.1);
    served
}

fn exit(args: &[&str]) -> (i32, String) {
    let o = apsis(args).output().expect("runs");
    (o.status.code().expect("exits"), String::from_utf8(o.stderr).expect("utf-8"))
}

async fn client(served: &Served) -> TwinClient<Channel> {
    let url = served.1.replace("listening ", "http://");
    TwinClient::new(Endpoint::from_shared(url).expect("uri").connect().await.expect("connects"))
}

/// An estimate of spacecraft 0 one second after the start, `k` metres further along x.
fn estimate(k: f64) -> proto::Input {
    let s = scenario::load(Path::new(LEO)).expect("loads");
    let o = s.plan.world.state().spacecraft[0].orbit;
    let state =
        CartesianState { epoch: o.epoch + Unit::Second, position: o.position.map(|x| x + k), ..o };
    let covariance =
        (0..21).map(|i| f64::from(u8::from([0, 2, 5, 9, 14, 20].contains(&i)))).collect();
    let state = Some(wire::state(&state).expect("encodes"));
    proto::Input {
        input: Some(Msg::Estimate(proto::Estimate { spacecraft: 0, state, covariance })),
    }
}

async fn submit_20(client: &mut TwinClient<Channel>) -> Vec<Vec<u8>> {
    let mut digests = vec![];
    for k in 0..20 {
        let reply = client.submit(estimate(f64::from(k))).await.expect("answered").into_inner();
        let Some(Out::Plan(digest)) = reply.outcome else { panic!("refused: {reply:?}") };
        digests.push(digest);
    }
    digests
}

#[tokio::test(flavor = "current_thread")]
async fn a_term_stops_with_exit_0_and_a_record_that_replays() {
    let record = fresh("term");
    let mut served = start(&record, &[]);
    let digests = submit_20(&mut client(&served).await).await;
    assert_eq!(served.signal("-TERM"), Some(0));
    assert_eq!(exit(&["replay", LEO, "--session", &record]).0, 0);
    let s = scenario::load(Path::new(LEO)).expect("loads");
    let frames = read(fs::File::open(&record).expect("opens"), &s.plan, &s.physics).expect("reads");
    let held: Vec<_> = frames.iter().map(|f| f.1.map(Vec::from)).collect();
    assert_eq!(held, digests.into_iter().map(Some).collect::<Vec<_>>());
}

#[test]
fn an_int_also_stops_with_exit_0() {
    let mut served = start(&fresh("int"), &[]);
    assert_eq!(served.signal("-INT"), Some(0));
}

#[tokio::test(flavor = "current_thread")]
async fn a_telemetry_file_is_in_the_record_and_in_health_under_its_argument() {
    let (record, file) = (fresh("file"), format!("{TMP}/serve-telemetry.jsonl"));
    let cov: Vec<_> =
        (0..21).map(|i| if [0, 2, 5, 9, 14, 20].contains(&i) { "100.0" } else { "0.0" }).collect();
    let line = |n: u32| {
        format!(
            r#"{{"source":"s","sequence":{n},"time_system":"UTC","epoch":"2025-06-01T12:01:00Z","input":{{"estimate":{{"spacecraft":0,"ref_frame":"GCRF","center_name":"EARTH","r_m":[6800000.0,0.0,0.0],"v_m_s":[0.0,7600.0,0.0],"covariance":[{}]}}}}}}{}"#,
            cov.join(","),
            "\n"
        )
    };
    fs::write(&file, (1..=3).map(line).collect::<String>()).expect("writes");
    let name = format!("file:{file}");
    let mut served = start(&record, &["--telemetry", &name]);
    let mut twin = client(&served).await;
    let source = poll_health(&mut twin).await;
    assert_eq!((source.transport, source.lines, source.delivered), (name, 3, 3));
    assert_eq!(served.signal("-TERM"), Some(0));
    let s = scenario::load(Path::new(LEO)).expect("loads");
    let frames = read(fs::File::open(&record).expect("opens"), &s.plan, &s.physics).expect("reads");
    assert!(frames.len() == 3 && frames.iter().all(|f| matches!(f.0, Input::Estimate(..))));
}

/// Asks `Health` until the one file source has been read to its end.
async fn poll_health(client: &mut TwinClient<Channel>) -> proto::Source {
    loop {
        let sources = client.health(proto::Empty {}).await.expect("answered").into_inner().sources;
        if let [source] = &sources[..]
            && source.delivered == 3
        {
            return source.clone();
        }
    }
}

#[tokio::test(flavor = "current_thread")]
async fn a_tcp_source_that_is_down_is_listed_and_does_not_stop_the_server() {
    let name = "tcp:127.0.0.1:1";
    let mut served = start(&fresh("down"), &["--telemetry", name]);
    let mut twin = client(&served).await;
    let sources = twin.health(proto::Empty {}).await.expect("answered").into_inner().sources;
    let [source] = &sources[..] else { panic!("{sources:?}") };
    assert_eq!((&source.transport[..], source.connected, source.delivered), (name, false, 0));
    submit_20(&mut twin).await;
    assert_eq!(served.signal("-TERM"), Some(0));
}

#[test]
fn an_existing_record_is_an_error_and_is_left_alone() {
    let record = fresh("exists");
    fs::write(&record, b"keep").expect("writes");
    let (code, err) = exit(&["serve", LEO, "--record", &record, "--listen", "127.0.0.1:0"]);
    assert!(code == 1 && err.contains("serve-exists.rec"), "{err}");
    assert_eq!(fs::read(&record).expect("reads"), b"keep");
}

#[test]
fn a_taken_port_is_an_error_and_leaves_no_record() {
    let (record, taken) = (fresh("taken"), TcpListener::bind("127.0.0.1:0").expect("binds"));
    let listen = taken.local_addr().expect("bound").to_string();
    assert_eq!(exit(&["serve", LEO, "--record", &record, "--listen", &listen]).0, 1);
    assert!(!Path::new(&record).exists());
}

#[test]
fn an_unreadable_telemetry_file_is_an_error_naming_it() {
    let missing = format!("{TMP}/serve-missing.jsonl");
    let source = format!("file:{missing}");
    let args = ["serve", LEO, "--record", &fresh("unreadable"), "--listen", "127.0.0.1:0"];
    let (code, err) = exit(&[&args[..], &["--telemetry", &source]].concat());
    assert!(code == 1 && err.contains(&missing), "{err}");
}

/// A usage error exits 2 before printing anything; a server that starts instead is killed by its guard.
#[test]
fn malformed_options_are_usage_errors() {
    let listen = ["--listen", "127.0.0.1:0"];
    let cases = [
        vec!["--telemetry", "ftp:x"],
        vec!["--telemetry", "tcp:nohost"],
        vec!["--telemetry", "tcp::80"],
        vec!["--telemetry", "tcp:host:notaport"],
        vec!["--telemetry", "tcp:host:99999"],
        vec!["--telemetry", "file:"],
        vec!["--stale-s", "0"],
        vec!["--listen", "nowhere"],
    ];
    for extra in cases {
        let record = fresh("usage");
        let more: &[&str] = if extra[0] == "--listen" { &[] } else { &listen };
        let mut child = apsis(&[&["serve", LEO, "--record", &record], more, &extra[..]].concat())
            .stdout(Stdio::piped())
            .spawn()
            .expect("spawns");
        let mut line = String::new();
        BufReader::new(child.stdout.take().expect("piped")).read_line(&mut line).expect("reads");
        let mut served = Served(child, line);
        assert!(served.1.is_empty(), "{extra:?} started: {}", served.1);
        assert_eq!(served.0.wait().expect("exits").code(), Some(2), "{extra:?}");
    }
}
