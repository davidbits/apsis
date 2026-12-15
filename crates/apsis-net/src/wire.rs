//! Conversions between the `apsis.v1` messages and the domain types (ADR 0046). Doubles keep their bits; an epoch is
//! ET nanoseconds past J2000; a covariance is the lower triangle by rows (ADR 0044).

use crate::ingest::Health;
use crate::proto::{self, input::Input as Msg, observe::Measurement as Meas};
use crate::session::Prediction;
use apsis_core::estimate::{Covariance, CovarianceError, EstimatedState, Provenance};
use apsis_core::filter::{Measurement, Observation};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::state::CartesianState;
use apsis_sim::run::{Plan, RunError, StateEvent};
use apsis_sim::schedule::Event;
use apsis_sim::twin::Input;
use apsis_sim::world::{SpacecraftId, SpacecraftState, WorldState};
use hifitime::{Duration, Epoch, TimeScale::ET};
use nalgebra::Matrix6;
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

/// (row, column) of each covariance value on the wire: the lower triangle by rows.
fn lower() -> impl Iterator<Item = (usize, usize)> {
    (0..6).flat_map(|i| (0..=i).map(move |j| (i, j)))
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

fn estimate(e: &proto::Estimate) -> Result<Input, WireError> {
    let state = cartesian(e.state.as_ref().ok_or(WireError::Missing("Estimate.state"))?)?;
    let mut p = Matrix6::zeros();
    for ((i, j), x) in lower().zip(array::<21>("Estimate.covariance", &e.covariance)?) {
        (p[(i, j)], p[(j, i)]) = (x, x);
    }
    let covariance = Covariance::new(&p)?;
    Ok(Input::Estimate(
        SpacecraftId(e.spacecraft),
        EstimatedState { state, covariance, provenance: Provenance::Given },
    ))
}

fn observe(o: &proto::Observe) -> Result<Input, WireError> {
    let sigma = finite("Observe.sigma", o.sigma.ok_or(WireError::Missing("Observe.sigma"))?)?;
    if sigma <= 0.0 {
        return Err(WireError::Sigma);
    }
    let frame = frame(o.frame.as_ref(), "Observe.frame")?;
    let measurement =
        match o.measurement.as_ref().ok_or(WireError::Missing("Observe.measurement"))? {
            Meas::Position(p) => {
                Measurement::Position { r: array("Position.r", &p.r)?.into(), sigma }
            }
            Meas::Range(r) => Measurement::Range {
                station: array("Range.station", &r.station)?.into(),
                range: finite("Range.range", r.range.ok_or(WireError::Missing("Range.range"))?)?,
                sigma,
            },
        };
    let observation = Observation { epoch: epoch(o.epoch), frame, measurement };
    Ok(Input::Observe(SpacecraftId(o.spacecraft), observation))
}

fn event(e: &proto::Event) -> Result<Event, WireError> {
    let axes = match proto::Axes::try_from(e.axes) {
        Ok(proto::Axes::Inertial) => Axes::Inertial,
        Ok(proto::Axes::Rtn) => Axes::Rtn,
        Err(_) => return Err(WireError::Axes(e.axes)),
    };
    let id = SpacecraftId(e.spacecraft);
    Ok(match e.event.as_ref().ok_or(WireError::Missing("Event.event"))? {
        proto::event::Event::Maneuver(m) => Event::Maneuver(
            id,
            ImpulsiveManeuver {
                epoch: epoch(m.epoch),
                delta_v: array("Maneuver.delta_v", &m.delta_v)?.into(),
                axes,
            },
        ),
        proto::event::Event::Burn(b) => {
            let isp = finite("Burn.isp", b.isp.ok_or(WireError::Missing("Burn.isp"))?)?;
            let force = array("Burn.force", &b.force)?.into();
            let duration = Duration::from_total_nanoseconds(b.duration.into());
            Event::Burn(
                id,
                FiniteBurn { start: epoch(b.start), duration, thrust: Thrust { force, isp, axes } },
            )
        }
    })
}

pub(crate) fn input(i: &proto::Input) -> Result<Input, WireError> {
    match i.input.as_ref().ok_or(WireError::Missing("Input.input"))? {
        Msg::Estimate(e) => estimate(e),
        Msg::Observe(o) => observe(o),
        Msg::Schedule(e) => event(e).map(Input::Schedule),
        Msg::Cancel(e) => event(e).map(Input::Cancel),
    }
}

pub(crate) fn outcome(reply: Result<[u8; 32], RunError>) -> proto::Outcome {
    proto::Outcome {
        outcome: Some(match reply {
            Ok(digest) => proto::outcome::Outcome::Plan(digest.to_vec()),
            Err(e) => proto::outcome::Outcome::Refused(e.to_string()),
        }),
    }
}

/// Each world's spacecraft as an estimate, by epoch of the worlds, then id.
fn estimates<'a>(
    worlds: impl IntoIterator<Item = &'a WorldState>,
) -> Result<Vec<proto::Estimate>, WireError> {
    let each = worlds.into_iter().flat_map(|w| w.spacecraft.iter().zip(0..));
    each.map(|(SpacecraftState { orbit, covariance, .. }, id)| {
        let covariance = covariance.map_or_else(Vec::new, |c| {
            let m = c.matrix();
            lower().map(|ij| m[ij]).collect()
        });
        Ok(proto::Estimate { spacecraft: id, state: Some(state(orbit)?), covariance })
    })
    .collect()
}

pub(crate) fn plan((plan, digest): &(Plan, [u8; 32])) -> Result<proto::Plan, WireError> {
    Ok(proto::Plan { digest: digest.to_vec(), spacecraft: estimates([plan.world.state()])? })
}

fn crossing(e: &StateEvent) -> Result<proto::Crossing, WireError> {
    Ok(proto::Crossing {
        spacecraft: e.spacecraft.0,
        detector: e.detector,
        rising: e.rising,
        state: Some(state(&e.state)?),
        other: e.other.map(|o| o.0),
    })
}

pub(crate) fn prediction(p: &Prediction) -> Result<proto::Prediction, WireError> {
    let origin = p.provenance.origin;
    Ok(proto::Prediction {
        plan: origin.plan.to_vec(),
        fork: origin.fork.map(nanos).transpose()?,
        until: p.provenance.until.map(nanos).transpose()?,
        stop: p.stop.as_ref().err().map_or_else(String::new, ToString::to_string),
        samples: estimates(&p.samples)?,
        events: p.events.iter().map(crossing).collect::<Result<_, _>>()?,
    })
}

pub(crate) fn source(name: &str, h: Health) -> proto::Source {
    proto::Source {
        transport: name.to_owned(),
        connected: h.connected,
        connections: h.connections,
        torn: h.torn,
        stale: h.stale,
        lines: h.counts.lines,
        delivered: h.counts.delivered,
        late: h.counts.late,
        duplicate: h.counts.duplicate,
        expired: h.counts.expired,
        missing: h.counts.missing,
        invalid: h.counts.invalid,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_crossing_keeps_its_ids_direction_state_and_partner() {
        let state = CartesianState {
            epoch: epoch(5),
            frame: FrameId::EARTH_J2000,
            position: [1.0, 2.0, 3.0].into(),
            velocity: [4.0, 5.0, 6.0].into(),
        };
        let event = StateEvent {
            spacecraft: SpacecraftId(2),
            detector: 7,
            rising: true,
            state,
            other: Some(SpacecraftId(3)),
        };
        let want = proto::Crossing {
            spacecraft: 2,
            detector: 7,
            rising: true,
            state: Some(super::state(&state).unwrap()),
            other: Some(3),
        };
        assert_eq!(crossing(&event), Ok(want));
    }
}
