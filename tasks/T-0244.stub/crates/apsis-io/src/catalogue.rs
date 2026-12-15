//! Stub of the catalogue cache for T-0243's tests (ADR 0047); T-0244 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use hifitime::Epoch;
use std::io;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug)]
pub struct Stored {
    pub sha256: String,
    pub objects: usize,
    pub size_bytes: u64,
}

#[derive(Debug, thiserror::Error)]
pub enum CatalogueFileError {
    #[error(transparent)]
    Io(#[from] io::Error),
    #[error(transparent)]
    Json(#[from] serde_json::Error),
    #[error("the reply holds no object")]
    Empty,
    #[error("{0}: run `apsis catalogue fetch`")]
    Missing(String),
    #[error("expected {expected}, found {actual}")]
    Mismatch { expected: String, actual: String },
}

pub fn dir() -> PathBuf {
    unimplemented!()
}

pub fn store(dir: &Path, body: &[u8], url: &str, retrieved: Epoch) -> Result<Stored, CatalogueFileError> {
    unimplemented!()
}

pub fn load(dir: &Path, sha256: &str) -> Result<Vec<sgp4::Elements>, CatalogueFileError> {
    unimplemented!()
}
