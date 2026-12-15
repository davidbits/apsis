//! `apsis catalogue fetch` and `state` against ADR 0047's recorded `CelesTrak` reply, served from a
//! loopback listener or seeded into a throwaway cache; never the internet or the real cache.

use nalgebra::Vector3;
use std::{fs, io::Read, io::Write, net::TcpListener};
use std::{path::Path, path::PathBuf, process::Command, process::Output};

const REPLY: &[u8] = include_bytes!("data/catalogue/25544.json");
/// `sha256sum 25544.json`, also ADR 0047's hash.
const SHA: &str = "4df42411af6ff83d3674b139bedf3d71403d38508a31a39b807ab30c3a99c55e";
/// The element epoch of the reply, as `format_utc` writes it.
const EPOCH: &str = "2026-12-12T05:26:46.910976000Z";

/// A fresh, empty cache directory under the test target directory.
fn cache(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("catalogue").join(name);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create test directory");
    dir
}

/// A cache already holding the reply under its hash.
fn seeded(name: &str) -> PathBuf {
    let dir = cache(name);
    fs::create_dir_all(dir.join("catalogue")).expect("create catalogue directory");
    fs::write(dir.join(format!("catalogue/{SHA}.json")), REPLY).expect("seed");
    dir
}

fn apsis(cache: &Path, args: &[&str]) -> Output {
    let mut command = Command::new(env!("CARGO_BIN_EXE_apsis"));
    command.args(args).env("APSIS_DATA_DIR", cache).output().expect("run apsis")
}

/// A loopback listener that answers one request, and the `--base` URL for it.
fn serve(status: &'static str, body: &'static [u8]) -> (String, TcpListener) {
    let listener = TcpListener::bind("127.0.0.1:0").expect("bind");
    let base = format!("http://{}/gp.php", listener.local_addr().expect("address"));
    let accepting = listener.try_clone().expect("clone");
    std::thread::spawn(move || {
        let (mut stream, _) = accepting.accept().expect("accept");
        let (mut request, mut buf) = (vec![], [0; 1024]);
        while !request.ends_with(b"\r\n\r\n") {
            let n = stream.read(&mut buf).expect("read");
            request.extend_from_slice(&buf[..n]);
        }
        let head = format!(
            "HTTP/1.1 {status}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            body.len()
        );
        stream.write_all(head.as_bytes()).expect("head");
        stream.write_all(body).expect("body");
    });
    (base, listener)
}

fn out(o: &Output) -> String {
    String::from_utf8_lossy(&o.stdout).into_owned()
}

fn err(o: &Output) -> String {
    String::from_utf8_lossy(&o.stderr).into_owned()
}

fn state(cache: &Path, hash: &str, catnr: &str, at: &str, days: &str) -> Output {
    apsis(
        cache,
        &["catalogue", "state", hash, "--catnr", catnr, "--at", at, "--max-age-days", days],
    )
}

#[test]
fn fetch_prints_the_hash_line_and_stores_the_reply() {
    let dir = cache("fetch");
    let (base, _listener) = serve("200 OK", REPLY);
    let o = apsis(&dir, &["catalogue", "fetch", "--catnr", "25544", "--base", &base]);
    assert!(o.status.success(), "{}", err(&o));
    assert_eq!(out(&o), format!("{SHA} 423 1 {base}?CATNR=25544&FORMAT=JSON\n"));
    assert_eq!(fs::read(dir.join(format!("catalogue/{SHA}.json"))).expect("stored"), REPLY);
}

#[test]
fn fetch_refused_with_403_prints_the_reason_and_stores_nothing() {
    let dir = cache("forbidden");
    let text: &[u8] = b"GP data has not updated since your last successful download";
    let (base, _listener) = serve("403 Forbidden", text);
    let o = apsis(&dir, &["catalogue", "fetch", "--catnr", "25544", "--base", &base]);
    assert_eq!(o.status.code(), Some(1));
    assert!(err(&o).contains("403") && err(&o).contains("has not updated"), "{}", err(&o));
    assert_eq!(fs::read_dir(&dir).expect("dir").count(), 0);
}

#[test]
fn fetch_usage_errors_make_no_request() {
    let cases: [&[&str]; 3] =
        [&["--catnr", "25544", "--group", "stations"], &[], &["--group", "Stations;x"]];
    for extra in cases {
        let (base, listener) = serve("200 OK", REPLY);
        listener.set_nonblocking(true).expect("nonblocking");
        let args = [&["catalogue", "fetch", "--base", base.as_str()], extra].concat();
        let o = apsis(&cache("usage"), &args);
        assert_eq!(o.status.code(), Some(2), "{extra:?}: {}", err(&o));
        let idle = listener.accept().expect_err("no connection").kind();
        assert_eq!(idle, std::io::ErrorKind::WouldBlock, "{extra:?}");
    }
}

#[test]
fn state_at_the_epoch_matches_python_sgp4() {
    let o = state(&seeded("state"), SHA, "25544", EPOCH, "30");
    assert!(o.status.success(), "{}", err(&o));
    let line = out(&o);
    let w: Vec<&str> = line.split_whitespace().collect();
    assert_eq!(w.len(), 13, "{line}");
    assert_eq!(
        [w[0], w[1], w[2], w[3], w[7], w[11], w[12]],
        ["25544", "TEME", EPOCH, "r_m", "v_m_s", "elements", EPOCH]
    );
    let x: Vec<f64> = [4, 5, 6, 8, 9, 10].map(|k| w[k].parse().expect("float")).to_vec();
    // python-sgp4 2.27 `omm.initialize` at the element epoch (ADR 0047), TEME, m and m/s.
    let (r, v) = (
        [-5126623.801550, 4465184.583323, 0.140022],
        [-3112.466478153, -3590.784384305, 6006.434900582],
    );
    assert!((Vector3::from_column_slice(&x[..3]) - Vector3::from(r)).norm() < 1e-3, "{line}");
    assert!((Vector3::from_column_slice(&x[3..]) - Vector3::from(v)).norm() < 1e-6, "{line}");
    // The printed floats are the shortest that re-read to the same bits.
    assert_eq!(
        x.iter().map(f64::to_string).collect::<Vec<_>>(),
        [w[4], w[5], w[6], w[8], w[9], w[10]]
    );
}

#[test]
fn state_with_an_unknown_hash_names_it_and_suggests_fetch() {
    let hash = "0".repeat(64);
    let o = state(&cache("unknown"), &hash, "25544", EPOCH, "30");
    assert_eq!(o.status.code(), Some(1));
    assert!(err(&o).contains(&hash) && err(&o).contains("apsis catalogue fetch"), "{}", err(&o));
}

#[test]
fn state_of_an_object_not_in_the_reply_fails_naming_it() {
    let o = state(&seeded("absent"), SHA, "99999", EPOCH, "30");
    assert_eq!(o.status.code(), Some(1));
    assert!(err(&o).contains("99999") && err(&o).contains(SHA), "{}", err(&o));
}

#[test]
fn state_beyond_the_max_age_is_stale() {
    let o = state(&seeded("stale"), SHA, "25544", "2026-12-14T05:26:46.910976000Z", "1");
    assert_eq!(o.status.code(), Some(1));
    assert!(err(&o).contains("stale"), "{}", err(&o));
}
