//! Dataset verification and lookup through the public API.

use apsis_io::dataset::{Dataset, DatasetError, locate, manifest};
use std::{fs, path::PathBuf};

// FIPS 180-2 appendix B.1: SHA-256("abc").
const ABC: &str = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";

fn tmp(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name)
}

#[test]
fn de440s_file_name_and_path() {
    let de440s = &manifest()["de440s"];
    assert_eq!(de440s.file_name(), "de440s.bsp");
    assert!(de440s.path().ends_with(format!("{}/de440s.bsp", de440s.sha256)));
}

#[test]
fn verify_checks_size_then_hash() {
    let pin = Dataset { sha256: ABC.to_owned(), size_bytes: 3, ..manifest()["naif0012"].clone() };
    let expected = format!("3 bytes, sha256 {ABC}");
    // (content, observed `actual`; `None` verifies)
    let cases: [(&[u8], Option<&str>); 3] = [
        (b"abc", None),
        (b"abcd", Some("4 bytes")),
        (
            b"xyz",
            Some(
                "3 bytes, sha256 3608bca1e44ea6c4d268eb6db02260269892c0b42b86bbf1e77a6fa16c3c9282",
            ),
        ),
    ];
    for (bytes, observed) in cases {
        fs::write(tmp("fixture"), bytes).expect("write fixture");
        match (pin.verify(&tmp("fixture")), observed) {
            (Ok(()), None) => {}
            (Err(DatasetError::Mismatch { expected: e, actual, .. }), Some(o)) => {
                assert_eq!((e, actual), (expected.clone(), o.to_owned()));
            }
            (result, _) => panic!("{bytes:?}: {result:?}"),
        }
    }
    assert!(matches!(pin.verify(&tmp("absent")), Err(DatasetError::Io(_))));
}

#[test]
fn locate_rejects_unknown_name() {
    assert!(matches!(locate("nope"), Err(DatasetError::Unknown(n)) if n == "nope"));
}
