//! Conversions between the `apsis.v1` messages and the domain types (ADR 0046). Doubles keep their bits; an epoch is
//! ET nanoseconds past J2000; a covariance is the lower triangle by rows (ADR 0044).

use crate::proto;
use apsis_core::estimate::CovarianceError;
use apsis_core::frame::FrameId;
use apsis_core::state::CartesianState;
use hifitime::{Duration, Epoch, TimeScale::ET};
use tonic::Status;

/// Why a message is not a domain value; the field is named `Message.field` as in `apsis.proto`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum WireError {
    /// A field that must be set is not.
    #[error("{0} is missing")]
    Missing(&'static str),
    /// A repeated field has the wrong number of values.
    #[error("{0} must hold {1} values")]
    Length(&'static str, usize),
    /// A double is NaN or infinite.
    #[error("{0} is not finite")]
    NotFinite(&'static str),
    /// A standard deviation is zero or negative.
    #[error("Observe.sigma must be positive")]
    Sigma,
    /// An axes value the schema does not name.
    #[error("Event.axes {0} is unknown")]
    Axes(i32),
    /// The 21 values are not a covariance.
    #[error(transparent)]
    Covariance(#[from] CovarianceError),
    /// An epoch is beyond what the schema's `sfixed64` holds.
    #[error("an epoch is more than 2^63 ns from J2000")]
    Epoch,
}

/// `Epoch`: `OUT_OF_RANGE`; every other variant: `INVALID_ARGUMENT`; the message is the error's text.
impl From<WireError> for Status {
    fn from(e: WireError) -> Self {
        let code = if e == WireError::Epoch {
            tonic::Code::OutOfRange
        } else {
            tonic::Code::InvalidArgument
        };
        Self::new(code, e.to_string())
    }
}

fn finite(field: &'static str, x: f64) -> Result<f64, WireError> {
    x.is_finite().then_some(x).ok_or(WireError::NotFinite(field))
}

fn array<const N: usize>(field: &'static str, v: &[f64]) -> Result<[f64; N], WireError> {
    let a = <[f64; N]>::try_from(v).map_err(|_| WireError::Length(field, N))?;
    a.iter().try_for_each(|&x| finite(field, x).map(drop))?;
    Ok(a)
}

fn doubles(field: &'static str, v: &[f64]) -> Result<Vec<f64>, WireError> {
    v.iter().map(|&x| finite(field, x)).collect()
}

fn epoch(ns: i64) -> Epoch {
    Epoch::from_duration(Duration::from_total_nanoseconds(ns.into()), ET)
}

fn nanos(e: Epoch) -> Result<i64, WireError> {
    i64::try_from(e.to_duration_in_time_scale(ET).total_nanoseconds()).map_err(|_| WireError::Epoch)
}

fn frame(f: Option<&proto::Frame>, field: &'static str) -> Result<FrameId, WireError> {
    let f = f.ok_or(WireError::Missing(field))?;
    Ok(FrameId { centre: f.centre, orientation: f.orientation })
}

/// `s` with its doubles' bits, its epoch in ET ns past J2000.
pub fn state(s: &CartesianState) -> Result<proto::State, WireError> {
    Ok(proto::State {
        epoch: nanos(s.epoch)?,
        frame: Some(proto::Frame { centre: s.frame.centre, orientation: s.frame.orientation }),
        r: doubles("State.r", s.position.as_slice())?,
        v: doubles("State.v", s.velocity.as_slice())?,
    })
}

/// The state `s` carries, its epoch in ET.
pub fn cartesian(s: &proto::State) -> Result<CartesianState, WireError> {
    Ok(CartesianState {
        epoch: epoch(s.epoch),
        frame: frame(s.frame.as_ref(), "State.frame")?,
        position: array("State.r", &s.r)?.into(),
        velocity: array("State.v", &s.v)?.into(),
    })
}
