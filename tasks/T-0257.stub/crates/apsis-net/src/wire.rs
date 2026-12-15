//! Stub of the `apsis.v1` conversions for T-0256's tests (ADR 0046's T-0255 amendment); T-0257 replaces it.
#![allow(unused, clippy::all, clippy::pedantic, missing_docs)]

use crate::proto;
use apsis_core::estimate::CovarianceError;
use apsis_core::state::CartesianState;
use tonic::Status;

/// Why a message is not a domain value; the field is named `Message.field` as in `apsis.proto`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum WireError {
    #[error("{0} is missing")]
    Missing(&'static str),
    #[error("{0} must hold {1} values")]
    Length(&'static str, usize),
    #[error("{0} is not finite")]
    NotFinite(&'static str),
    #[error("Observe.sigma must be positive")]
    Sigma,
    #[error("Event.axes {0} is unknown")]
    Axes(i32),
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
    #[error("an epoch is more than 2^63 ns from J2000")]
    Epoch,
}

/// `Epoch`: `OUT_OF_RANGE`; every other variant: `INVALID_ARGUMENT`; the message is the error's text.
impl From<WireError> for Status {
    fn from(e: WireError) -> Self {
        unimplemented!()
    }
}

/// `s` with its doubles' bits, its epoch in ET ns past J2000.
pub fn state(s: &CartesianState) -> Result<proto::State, WireError> {
    unimplemented!()
}

/// The state `s` carries, its epoch in ET.
pub fn cartesian(s: &proto::State) -> Result<CartesianState, WireError> {
    unimplemented!()
}
