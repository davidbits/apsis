//! Content-addressed cache of `CelesTrak` GP replies (ADR 0047). No network code.

use crate::dataset::{cache_dir, sha256};
use hifitime::Epoch;
use sha2::{Digest, Sha256};
use std::{fs, io, path::Path, path::PathBuf};

/// A reply held in the cache.
#[derive(Clone, Debug)]
pub struct Stored {
    /// SHA-256 of the reply, 64 lowercase hex digits.
    pub sha256: String,
    /// Number of GP objects in the reply.
    pub objects: usize,
    /// Reply size, bytes.
    pub size_bytes: u64,
}

/// Why a reply cannot be stored or loaded.
#[derive(Debug, thiserror::Error)]
pub enum CatalogueFileError {
    /// The file could not be read or written.
    #[error(transparent)]
    Io(#[from] io::Error),
    /// The reply is not a JSON array of GP records.
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    /// The reply is a valid array with no object.
    #[error("the reply holds no object")]
    Empty,
    /// No cached reply has this name.
    #[error("{0}: run `apsis catalogue fetch`")]
    Missing(String),
    /// The file's hash is not its name.
    #[error("expected {expected}, found {actual}")]
    Mismatch {
        /// The hash named by the caller.
        expected: String,
        /// The hash of the file's bytes.
        actual: String,
    },
}

/// The catalogue folder of the shared cache.
#[must_use]
pub fn dir() -> PathBuf {
    cache_dir().join("catalogue")
}

/// Writes through `.part` and a rename, so a reader never sees half a file.
fn write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let part = path.with_added_extension("part");
    fs::write(&part, bytes)?;
    fs::rename(part, path)
}

/// Stores `body`, a GP reply fetched from `url` at `retrieved` (UTC), under its hash.
///
/// Nothing is written unless the body parses to at least one object.
pub fn store(
    dir: &Path,
    body: &[u8],
    url: &str,
    retrieved: Epoch,
) -> Result<Stored, CatalogueFileError> {
    let objects = serde_json::from_slice::<Vec<sgp4::Elements>>(body)?.len();
    if objects == 0 {
        return Err(CatalogueFileError::Empty);
    }
    let sha256 = format!("{:x}", Sha256::digest(body));
    let stored = Stored { sha256, objects, size_bytes: body.len() as u64 };
    let (y, mo, d, h, mi, s, _) = retrieved.to_gregorian_utc();
    let record = format!(
        "url = {}\nretrieved = {y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}Z\nsize_bytes = {}\nobjects = {objects}\n",
        toml::Value::from(url),
        stored.size_bytes
    );
    fs::create_dir_all(dir)?;
    write(&dir.join(format!("{}.json", stored.sha256)), body)?;
    write(&dir.join(format!("{}.toml", stored.sha256)), record.as_bytes())?;
    Ok(stored)
}

/// Loads the reply named by its full lowercase `sha256` (64 hex digits; any other name is `Missing`), re-hashing the file first.
pub fn load(dir: &Path, sha256_hex: &str) -> Result<Vec<sgp4::Elements>, CatalogueFileError> {
    let hex = |c: char| c.is_ascii_digit() || ('a'..='f').contains(&c);
    let file = dir.join(format!("{sha256_hex}.json"));
    if sha256_hex.len() != 64 || !sha256_hex.chars().all(hex) || !file.exists() {
        return Err(CatalogueFileError::Missing(format!("no cached reply `{sha256_hex}`")));
    }
    let actual = sha256(&file)?;
    if actual != sha256_hex {
        return Err(CatalogueFileError::Mismatch { expected: sha256_hex.to_owned(), actual });
    }
    Ok(serde_json::from_slice(&fs::read(file)?)?)
}
