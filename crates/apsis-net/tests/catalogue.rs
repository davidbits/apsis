//! `catalogue::fetch` against a loopback server replaying recorded `CelesTrak` replies (ADR 0047).
//! No test reaches the internet or the real cache.

use apsis_io::catalogue::{CatalogueFileError as E, Stored, load};
use apsis_net::catalogue::{CELESTRAK, FetchError, Group, Query, fetch};
use std::io::{Read, Write};
use std::net::TcpListener;
use std::sync::{Arc, atomic::AtomicBool, atomic::Ordering};
use std::{fs, path::PathBuf, thread::JoinHandle};

const REPLY: &[u8] = include_bytes!("data/25544.json");
const REPLY_GZ: &[u8] = include_bytes!("data/25544.json.gz");
/// `sha256sum 25544.json`, ADR 0047's hash and `apsis-io`'s fixture hash.
const SHA: &str = "4df42411af6ff83d3674b139bedf3d71403d38508a31a39b807ab30c3a99c55e";
const THROTTLE: &str = "GP data has not updated since your last successful download";

/// A fresh, empty directory under the test target directory.
fn fresh(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("net-catalogue").join(name);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("temp dir");
    dir
}

fn http(status: &str, headers: &str, body: &[u8]) -> Vec<u8> {
    let head = format!(
        "HTTP/1.1 {status}\r\n{headers}Content-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    );
    [head.as_bytes(), body].concat()
}

/// A loopback server that answers one connection, if any arrives before [`Server::finish`].
struct Server {
    base: String,
    stop: Arc<AtomicBool>,
    thread: JoinHandle<(String, TcpListener)>,
}

impl Server {
    fn start(reply: Vec<u8>) -> Self {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
        listener.set_nonblocking(true).expect("nonblocking");
        let base =
            format!("http://127.0.0.1:{}/gp.php", listener.local_addr().expect("addr").port());
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let thread = std::thread::spawn(move || {
            let mut request = Vec::new();
            while !flag.load(Ordering::Acquire) {
                let Ok((mut stream, _)) = listener.accept() else { continue };
                stream.set_nonblocking(false).expect("blocking");
                while !request.ends_with(b"\r\n\r\n") {
                    let mut byte = [0];
                    stream.read_exact(&mut byte).expect("request");
                    request.push(byte[0]);
                }
                stream.write_all(&reply).expect("reply");
                break;
            }
            (String::from_utf8(request).expect("ascii"), listener)
        });
        Self { base, stop, thread }
    }

    /// Stops waiting; returns the request head (empty if none came) and the open listener.
    fn finish(self) -> (String, TcpListener) {
        self.stop.store(true, Ordering::Release);
        self.thread.join().expect("server")
    }
}

const ISS: Query = Query::Catnr(25544);

/// Fetches `reply` for the ISS into a fresh directory; returns the result, the directory's file count, and the request.
fn run(name: &str, reply: Vec<u8>) -> (Result<Stored, FetchError>, usize, String) {
    let dir = fresh(name);
    let server = Server::start(reply);
    let result = fetch(&server.base, &ISS, &dir);
    let (request, _) = server.finish();
    (result, fs::read_dir(&dir).expect("dir").count(), request)
}

#[test]
fn a_200_is_stored_under_its_hash_and_loads_back() {
    let dir = fresh("ok");
    let server = Server::start(http("200 OK", "", REPLY));
    let stored = fetch(&server.base, &ISS, &dir).expect("stored");
    server.finish();
    assert_eq!((stored.sha256.as_str(), stored.objects, stored.size_bytes), (SHA, 1, 423));
    assert_eq!(load(&dir, SHA).expect("loads")[0].norad_id, 25544);
}

#[test]
fn the_request_is_one_get_with_the_query_asking_for_gzip() {
    let (_, _, request) = run("request", http("200 OK", "", REPLY));
    assert_eq!(request.lines().next(), Some("GET /gp.php?CATNR=25544&FORMAT=JSON HTTP/1.1"));
    assert!(request.to_lowercase().contains("accept-encoding: gzip"));
}

#[test]
fn a_gzip_body_stores_the_same_hash() {
    let (result, _, _) = run("gzip", http("200 OK", "Content-Encoding: gzip\r\n", REPLY_GZ));
    assert_eq!(result.expect("stored").sha256, SHA);
}

#[test]
fn a_non_200_is_a_status_with_the_reason_and_writes_nothing() {
    for (line, status, text) in [
        ("403 Forbidden", 403, THROTTLE),
        ("404 Not Found", 404, "Not found"),
        ("301 Moved Permanently", 301, "moved"),
    ] {
        let (result, files, _) = run(&format!("status-{status}"), http(line, "", text.as_bytes()));
        match result {
            Err(FetchError::Status { status: s, body }) => {
                assert_eq!((s, body.as_str()), (status, text));
            }
            other => panic!("{status}: {other:?}"),
        }
        assert_eq!(files, 0, "{status}");
    }
}

#[test]
fn a_status_body_is_cut_to_200_bytes() {
    let (result, _, _) = run("long", http("403 Forbidden", "", &[b'x'; 500]));
    assert!(matches!(result, Err(FetchError::Status { body, .. }) if body.len() == 200));
}

#[test]
fn an_empty_array_is_store_empty_and_writes_nothing() {
    let (result, files, _) = run("empty", http("200 OK", "", b"[]"));
    assert!(matches!(result, Err(FetchError::Store(E::Empty))));
    assert_eq!(files, 0);
}

#[test]
fn a_non_json_200_is_store_json_and_writes_nothing() {
    let (result, files, _) = run("text", http("200 OK", "", b"No GP data found"));
    assert!(matches!(result, Err(FetchError::Store(E::Json(_)))));
    assert_eq!(files, 0);
}

#[test]
fn a_closed_port_is_transport_and_writes_nothing() {
    let dir = fresh("closed");
    let port = TcpListener::bind("127.0.0.1:0").expect("bind").local_addr().expect("addr").port();
    let result = fetch(&format!("http://127.0.0.1:{port}/gp.php"), &ISS, &dir);
    assert!(matches!(result, Err(FetchError::Transport(_))));
    assert_eq!(fs::read_dir(&dir).expect("dir").count(), 0);
}

#[test]
fn a_failed_fetch_makes_one_connection() {
    let dir = fresh("once");
    let server = Server::start(http("403 Forbidden", "", THROTTLE.as_bytes()));
    assert!(fetch(&server.base, &ISS, &dir).is_err());
    let (_, listener) = server.finish();
    assert_eq!(
        listener.accept().expect_err("no second connection").kind(),
        std::io::ErrorKind::WouldBlock
    );
}

#[test]
fn urls_follow_the_adr() {
    let group = Query::Group(Group::new("stations").expect("valid"));
    assert_eq!(
        ISS.url(CELESTRAK),
        "https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=JSON"
    );
    assert_eq!(group.url("http://h/gp.php"), "http://h/gp.php?GROUP=stations&FORMAT=JSON");
}

#[test]
fn a_bad_group_name_builds_no_query() {
    for name in ["", "Stations", "a b", "a&b", "a=b", "é", "a/b"] {
        assert!(Group::new(name).is_none(), "{name:?}");
    }
    assert!(Group::new("gps-ops").is_some());
}
