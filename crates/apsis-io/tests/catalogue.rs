//! The catalogue cache against ADR 0047's recorded `CelesTrak` reply, `data/catalogue/25544.json`
//! (ISS, 423 bytes). Reference state: python-sgp4 2.27 `omm.initialize` at the element epoch,
//! printed by `data/catalogue/reference.py`.

use apsis_core::catalogue::Sgp4;
use apsis_io::catalogue::{CatalogueFileError as E, dir, load, store};
use hifitime::{Duration, Epoch};
use nalgebra::Vector3;
use std::{fs, path::PathBuf};

const REPLY: &[u8] = include_bytes!("data/catalogue/25544.json");
/// `sha256sum 25544.json`, also ADR 0047's hash.
const SHA: &str = "4df42411af6ff83d3674b139bedf3d71403d38508a31a39b807ab30c3a99c55e";
/// `sha256sum` of the reply with `ZARYA` replaced by `ZARYB`.
const EDITED_SHA: &str = "e828df182653cbd4f425fc9d6f9123a4fd18fe2b68ad67b891cfb96741986af1";
const URL: &str = "https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=JSON";

/// A fresh, empty directory under the test target directory.
fn fresh(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("catalogue").join(name);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("temp dir");
    dir
}

fn retrieved() -> Epoch {
    Epoch::from_gregorian_utc(2026, 12, 12, 16, 8, 58, 0)
}

/// Sorted names of the files in `dir`.
fn names(dir: &std::path::Path) -> Vec<String> {
    let mut v: Vec<String> = fs::read_dir(dir)
        .expect("readable")
        .map(|e| e.expect("entry").file_name().into_string().expect("utf-8"))
        .collect();
    v.sort();
    v
}

#[test]
fn store_writes_the_reply_and_its_record() {
    let dir = fresh("store");
    let stored = store(&dir, REPLY, URL, retrieved()).expect("stores");
    assert_eq!((stored.sha256.as_str(), stored.objects, stored.size_bytes), (SHA, 1, 423));
    assert_eq!(names(&dir), [format!("{SHA}.json"), format!("{SHA}.toml")], "no .part left");
    assert_eq!(fs::read(dir.join(format!("{SHA}.json"))).expect("json"), REPLY);
    let record: toml::Table =
        fs::read_to_string(dir.join(format!("{SHA}.toml"))).expect("toml").parse().expect("TOML");
    assert_eq!(record["url"].as_str(), Some(URL));
    assert_eq!(
        record["retrieved"].as_datetime().map(ToString::to_string).as_deref(),
        Some("2026-12-12T16:08:58Z")
    );
    assert_eq!(
        (record["size_bytes"].as_integer(), record["objects"].as_integer()),
        (Some(423), Some(1))
    );
}

#[test]
fn storing_twice_leaves_the_same_files() {
    let dir = fresh("twice");
    store(&dir, REPLY, URL, retrieved()).expect("first");
    let before: Vec<_> = names(&dir).iter().map(|n| fs::read(dir.join(n)).expect("file")).collect();
    store(&dir, REPLY, URL, retrieved()).expect("second");
    let after: Vec<_> = names(&dir).iter().map(|n| fs::read(dir.join(n)).expect("file")).collect();
    assert_eq!((names(&dir).len(), before), (2, after));
}

#[test]
fn loaded_elements_give_python_sgp4_state_at_the_epoch() {
    let dir = fresh("state");
    store(&dir, REPLY, URL, retrieved()).expect("stores");
    let elements = load(&dir, SHA).expect("loads");
    assert_eq!(elements.len(), 1);
    let sgp4 = Sgp4::new(&elements[0], Duration::from_days(1.0)).expect("elements accepted");
    let state = sgp4.teme(sgp4.epoch()).expect("propagates").state;
    // reference.py output, as printed in ADR 0047 (TEME, WGS 72, m and m/s), to 1e-6 m and 1e-9 m/s.
    let r = Vector3::new(-5126623.801550, 4465184.583323, 0.140022);
    let v = Vector3::new(-3112.466478153, -3590.784384305, 6006.434900582);
    // Both are SGP4 in WGS 72 at one epoch: the bounds are the ADR's 1 mm and 1e-6 m/s, three
    // orders above the printed digits, and fail on any mapping error (a swapped angle is km).
    assert!((state.position - r).norm() < 1e-3, "{:?}", state.position);
    assert!((state.velocity - v).norm() < 1e-6, "{:?}", state.velocity);
}

#[test]
fn load_of_an_edited_file_is_a_mismatch() {
    let dir = fresh("edited");
    store(&dir, REPLY, URL, retrieved()).expect("stores");
    let edited = String::from_utf8_lossy(REPLY).replace("ZARYA", "ZARYB");
    fs::write(dir.join(format!("{SHA}.json")), edited).expect("edit");
    match load(&dir, SHA) {
        Err(E::Mismatch { expected, actual }) => {
            assert_eq!((expected.as_str(), actual.as_str()), (SHA, EDITED_SHA));
        }
        other => panic!("{other:?}"),
    }
}

/// ADR 0047 names `Missing` for an absent hash only; `Missing` for a malformed name is the lead's
/// decision (T-0244): no path is built from it, so `../x` must not reach `<dir>/../x.json`.
#[test]
fn load_of_an_absent_or_malformed_hash_is_missing() {
    let dir = fresh("missing");
    let outside = dir.parent().expect("parent").join("x.json");
    fs::write(&outside, REPLY).expect("decoy outside the directory");
    // Only a 64-digit lowercase hex name is looked up (`store` writes lowercase): a file that
    // exists inside `dir` under any other name, uppercase hex included, is still `Missing`.
    let upper = SHA.to_uppercase();
    let non_hex = format!("{}g", "0".repeat(63));
    let malformed = [
        "abc".to_string(),
        "0".repeat(63),
        non_hex,
        upper,
        "../x".into(),
        "x".into(),
        String::new(),
    ];
    store(&dir, REPLY, URL, retrieved()).expect("stores");
    let absent = "0".repeat(64);
    assert!(matches!(load(&dir, &absent), Err(E::Missing(m)) if m.contains(&absent)));
    for name in &malformed {
        fs::write(dir.join(format!("{name}.json")), REPLY).ok();
        match load(&dir, name) {
            Err(E::Missing(m)) => assert!(m.contains(name.as_str()), "{m}"),
            other => panic!("{name}: {other:?}"),
        }
    }
}

#[test]
fn store_refuses_what_is_not_a_catalogue_and_writes_nothing() {
    let missing_key = String::from_utf8_lossy(REPLY).replace("\"MEAN_MOTION\"", "\"MEAN_MOTIO\"");
    let cases: [(&str, &[u8], bool); 4] = [
        ("empty", b"[]", false),
        ("truncated", &REPLY[..200], true),
        ("text", b"No GP data found", true),
        ("key", missing_key.as_bytes(), true),
    ];
    for (name, body, json) in cases {
        let dir = fresh(name);
        match store(&dir, body, URL, retrieved()) {
            Err(E::Json(_)) if json => {}
            Err(E::Empty) if !json => {}
            other => panic!("{name}: {other:?}"),
        }
        assert!(names(&dir).is_empty(), "{name}: {:?}", names(&dir));
    }
}

#[test]
fn dir_is_the_catalogue_folder_of_the_cache() {
    assert_eq!(dir(), apsis_io::dataset::cache_dir().join("catalogue"));
}
