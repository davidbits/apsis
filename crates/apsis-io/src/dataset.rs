//! Pinned datasets: the embedded manifest, the shared cache and per-lookup verification (ADR 0007).

use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{collections::BTreeMap, fs::File, io, path::Path, path::PathBuf};

/// One pinned dataset of `datasets.toml`.
#[derive(Debug, Clone, Deserialize)]
pub struct Dataset {
    /// Download URL; its last segment is the file name.
    pub url: String,
    /// Release the pin refers to.
    pub version: String,
    /// Retrieval time, UTC.
    pub retrieved: toml::value::Datetime,
    /// First valid epoch, `TimeScale::ET` (ADR 0003); `None` when unbounded.
    pub valid_from: Option<String>,
    /// Last valid epoch, `TimeScale::ET` (ADR 0003); `None` when unbounded.
    pub valid_to: Option<String>,
    /// SHA-256 of the file, 64 lowercase hex digits.
    pub sha256: String,
    /// File size, bytes.
    pub size_bytes: u64,
    /// Licence or terms of use.
    pub licence: String,
}

/// Why a dataset cannot be used.
#[derive(Debug, thiserror::Error)]
pub enum DatasetError {
    /// The name is not in the manifest.
    #[error("unknown dataset `{0}`")]
    Unknown(String),
    /// The file is not in the cache.
    #[error("dataset `{name}` not found at {}: run `cargo xtask fetch`", path.display())]
    Missing {
        /// Manifest name.
        name: String,
        /// Expected cache path.
        path: PathBuf,
    },
    /// The file differs from the pin.
    #[error("{} does not match its pin: expected {expected}, found {actual}", path.display())]
    Mismatch {
        /// The offending file.
        path: PathBuf,
        /// Pinned size and hash.
        expected: String,
        /// Observed size, and hash when the size matched.
        actual: String,
    },
    /// The file could not be read.
    #[error(transparent)]
    Io(#[from] io::Error),
}

/// The embedded manifest, by dataset name.
///
/// # Panics
/// If the embedded `datasets.toml` is malformed.
#[must_use]
pub fn manifest() -> BTreeMap<String, Dataset> {
    toml::from_str(include_str!("../datasets.toml")).expect("datasets.toml is malformed")
}

/// Cache root: `$APSIS_DATA_DIR`, else `$XDG_CACHE_HOME/apsis`, else `$HOME/.cache/apsis`.
#[must_use]
pub fn cache_dir() -> PathBuf {
    cache_dir_with(|key| std::env::var_os(key).map(PathBuf::from))
}

fn cache_dir_with(env: impl Fn(&str) -> Option<PathBuf>) -> PathBuf {
    env("APSIS_DATA_DIR")
        .or_else(|| env("XDG_CACHE_HOME").map(|p| p.join("apsis")))
        .or_else(|| env("HOME").map(|p| p.join(".cache/apsis")))
        .unwrap_or_else(|| PathBuf::from(".cache/apsis"))
}

impl Dataset {
    /// Last segment of the URL.
    #[must_use]
    pub fn file_name(&self) -> &str {
        self.url.rsplit('/').next().unwrap_or(&self.url)
    }

    /// Cache path `<cache>/<sha256>/<file name>`.
    #[must_use]
    pub fn path(&self) -> PathBuf {
        self.path_in(&cache_dir())
    }

    fn path_in(&self, cache: &Path) -> PathBuf {
        cache.join(&self.sha256).join(self.file_name())
    }

    /// Checks the size, then the SHA-256, of `file` against the pin.
    pub fn verify(&self, file: &Path) -> Result<(), DatasetError> {
        let mismatch = |actual: String| DatasetError::Mismatch {
            path: file.to_owned(),
            expected: format!("{} bytes, sha256 {}", self.size_bytes, self.sha256),
            actual,
        };
        let size = file.metadata()?.len();
        if size != self.size_bytes {
            return Err(mismatch(format!("{size} bytes")));
        }
        let hash = sha256(file)?;
        if hash != self.sha256 {
            return Err(mismatch(format!("{size} bytes, sha256 {hash}")));
        }
        Ok(())
    }
}

/// SHA-256 of the file's bytes, 64 lowercase hex digits.
pub fn sha256(file: &Path) -> io::Result<String> {
    let mut hasher = Sha256::new();
    io::copy(&mut File::open(file)?, &mut hasher)?;
    Ok(format!("{:x}", hasher.finalize()))
}

/// Verified cache path of the named dataset; never downloads.
pub fn locate(name: &str) -> Result<PathBuf, DatasetError> {
    locate_in(manifest(), name, &cache_dir())
}

fn locate_in(
    mut manifest: BTreeMap<String, Dataset>,
    name: &str,
    cache: &Path,
) -> Result<PathBuf, DatasetError> {
    let dataset = manifest.remove(name).ok_or_else(|| DatasetError::Unknown(name.to_owned()))?;
    let path = dataset.path_in(cache);
    if !path.exists() {
        return Err(DatasetError::Missing { name: name.to_owned(), path });
    }
    dataset.verify(&path)?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn manifest_parses_with_the_twelve_pinned_datasets() {
        let manifest = manifest();
        assert_eq!(
            manifest.keys().collect::<Vec<_>>(),
            [
                "blue_marble",
                "de440s",
                "earth_bpc",
                "egm2008",
                "gm_de440",
                "mar099s",
                "moon_color",
                "naif0012",
                "pck00011",
                "sgp4_tcppver",
                "sgp4_ver_tle",
                "space_weather",
            ]
        );
        for d in manifest.values() {
            let hex = |c: char| c.is_ascii_digit() || ('a'..='f').contains(&c);
            assert!(d.sha256.len() == 64 && d.sha256.chars().all(hex));
        }
    }

    #[test]
    fn cache_dir_precedence() {
        let cases: [(&[(&str, &str)], &str); 4] = [
            (&[("APSIS_DATA_DIR", "/d"), ("XDG_CACHE_HOME", "/x"), ("HOME", "/h")], "/d"),
            (&[("XDG_CACHE_HOME", "/x"), ("HOME", "/h")], "/x/apsis"),
            (&[("HOME", "/h")], "/h/.cache/apsis"),
            (&[], ".cache/apsis"),
        ];
        for (vars, expected) in cases {
            let env = |key: &str| vars.iter().find(|v| v.0 == key).map(|v| PathBuf::from(v.1));
            assert_eq!(cache_dir_with(env), Path::new(expected));
        }
    }

    // FIPS 180-2 appendix B.1: SHA-256("abc").
    const ABC: &str = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";

    #[test]
    fn path_is_root_sha256_file_name() {
        let de440s = &manifest()["de440s"];
        let expected = format!("/r/{}/de440s.bsp", de440s.sha256);
        assert_eq!(de440s.path_in(Path::new("/r")), Path::new(&expected));
        assert!(!cache_dir().as_os_str().is_empty());
    }

    #[test]
    fn locate_in_checks_presence_then_verifies() {
        let abc =
            Dataset { sha256: ABC.to_owned(), size_bytes: 3, ..manifest()["naif0012"].clone() };
        let pins = || BTreeMap::from([("abc".to_owned(), abc.clone())]);
        let cache = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/apsis-io-test-cache");
        let file = abc.path_in(&cache);
        let _ = fs::remove_dir_all(&cache);
        let err = locate_in(pins(), "abc", &cache).unwrap_err();
        assert!(matches!(err, DatasetError::Missing { .. }));
        assert!(err.to_string().contains("cargo xtask fetch"));
        fs::create_dir_all(file.parent().expect("has parent")).expect("create cache");
        fs::write(&file, b"abc").expect("write fixture");
        assert_eq!(locate_in(pins(), "abc", &cache).expect("verifies"), file);
        fs::write(&file, b"xyz").expect("write fixture");
        assert!(matches!(locate_in(pins(), "abc", &cache), Err(DatasetError::Mismatch { .. })));
    }
}
