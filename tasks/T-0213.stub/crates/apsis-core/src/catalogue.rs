//! Stub of `apsis_core::catalogue` for T-0212's tests (ADR 0042); T-0213 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::state::CartesianState;
use hifitime::{Duration, Epoch};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug)]
pub struct Sgp4 {
    constants: sgp4::Constants,
    epoch: Epoch,
    max_age: Duration,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Catalogue {
    pub state: CartesianState,
    pub elements: Epoch,
}

#[derive(Debug, thiserror::Error)]
pub enum CatalogueError {
    #[error("elements: {0}")]
    Elements(#[from] sgp4::ElementsError),
    #[error("diverged: {0}")]
    Diverged(#[from] sgp4::Error),
    #[error("decayed at {epoch}")]
    Decayed { epoch: Epoch },
    #[error("stale at {epoch}")]
    Stale { epoch: Epoch },
}

impl Sgp4 {
    pub fn new(elements: &sgp4::Elements, max_age: Duration) -> Result<Self, CatalogueError> {
        unimplemented!()
    }

    pub fn epoch(&self) -> Epoch {
        unimplemented!()
    }

    pub fn teme(&self, epoch: Epoch) -> Result<Catalogue, CatalogueError> {
        unimplemented!()
    }
}
