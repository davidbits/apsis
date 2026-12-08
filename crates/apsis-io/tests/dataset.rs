//! Dataset verification and lookup through the public API.

use apsis_io::dataset::{Dataset, DatasetError, cache_dir, locate, manifest};
use std::{fs, path::PathBuf};

// FIPS 180-2 appendix B.1: SHA-256("abc").
const ABC_SHA256: &str = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";

fn abc_pin() -> Dataset {
    Dataset { sha256: ABC_SHA256.to_owned(), size_bytes: 3, ..manifest()["naif0012"].clone() }
}

fn write(name: &str, bytes: &[u8]) -> PathBuf {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    fs::write(&path, bytes).expect("write fixture");
    path
}

#[test]
fn de440s_file_name_and_path() {
    let de440s = &manifest()["de440s"];
    assert_eq!(de440s.file_name(), "de440s.bsp");
    assert!(de440s.path().ends_with(format!("{}/de440s.bsp", de440s.sha256)));
}

#[test]
fn verify_accepts_fips_abc_vector() {
    abc_pin().verify(&write("abc", b"abc")).expect("abc verifies");
}

#[test]
fn verify_rejects_wrong_size() {
    let err = abc_pin().verify(&write("abcd", b"abcd")).unwrap_err();
    assert!(matches!(err, DatasetError::Mismatch { ref actual, .. } if actual == "4 bytes"));
}

#[test]
fn verify_rejects_wrong_content_of_right_size() {
    let err = abc_pin().verify(&write("xyz", b"xyz")).unwrap_err();
    assert!(
        matches!(err, DatasetError::Mismatch { ref actual, .. } if actual.starts_with("3 bytes, sha256 "))
    );
}

#[test]
fn verify_reports_io_for_absent_file() {
    let path = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("absent");
    assert!(matches!(abc_pin().verify(&path), Err(DatasetError::Io(_))));
}

#[test]
fn locate_rejects_unknown_name() {
    assert!(matches!(locate("nope"), Err(DatasetError::Unknown(n)) if n == "nope"));
}

#[test]
fn cache_dir_is_never_empty() {
    assert!(!cache_dir().as_os_str().is_empty());
}
