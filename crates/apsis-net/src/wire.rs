//! Conversions between the `apsis.v1` messages and the domain types (ADR 0046). Doubles keep their bits; an epoch is
//! ET nanoseconds past J2000; a covariance is the lower triangle by rows (ADR 0044).

use crate::ingest::Health;
use crate::proto::{
    self, event::Event as Ev, failure::Part, input::Input as Msg, observe::Measurement as Meas,
};
use crate::session::{Drafted, Parts, Prediction};
use apsis_core::estimate::{Covariance, CovarianceError, EstimatedState, Provenance};
use apsis_core::filter::{Measurement, Observation};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{Failure, Quantity};
use apsis_sim::constraint::Violation;
use apsis_sim::run::{Plan, RunError, StateEvent};
use apsis_sim::schedule::{Event, Fate, Outcome};
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::twin::{Edit, Input};
use apsis_sim::world::{SpacecraftId, SpacecraftState, WorldState};
use hifitime::{Duration, Epoch, TimeScale::ET};
use nalgebra::Matrix6;
use std::sync::Arc;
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
    /// A command's mode does not fit a `u16`.
    #[error("Command.mode is over 65535")]
    Mode,
    /// A failure's wheel or couple index does not fit a `u8`.
    #[error("{0} is over 255")]
    Index(&'static str),
    /// A failure's fraction is not in [0, 1).
    #[error("{0} must be in [0, 1)")]
    Fraction(&'static str),
    /// A failure's flag is false: no failure.
    #[error("{0} must be true")]
    Flag(&'static str),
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
        r: array::<3>("State.r", s.position.as_slice())?.into(),
        v: array::<3>("State.v", s.velocity.as_slice())?.into(),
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
    let given = EstimatedState { state, covariance, provenance: Provenance::Given };
    Ok(Input::Estimate(SpacecraftId(e.spacecraft), given))
}

fn observe(o: &proto::Observe) -> Result<Input, WireError> {
    let sigma = finite("Observe.sigma", o.sigma.ok_or(WireError::Missing("Observe.sigma"))?)?;
    if sigma <= 0.0 {
        return Err(WireError::Sigma);
    }
    let frame = frame(o.frame.as_ref(), "Observe.frame")?;
    let measurement = match o
        .measurement
        .as_ref()
        .ok_or(WireError::Missing("Observe.measurement"))?
    {
        Meas::Position(p) => Measurement::Position { r: array("Position.r", &p.r)?.into(), sigma },
        Meas::Range(r) => {
            let range = finite("Range.range", r.range.ok_or(WireError::Missing("Range.range"))?)?;
            Measurement::Range { station: array("Range.station", &r.station)?.into(), range, sigma }
        }
    };
    let observation = Observation { epoch: epoch(o.epoch), frame, measurement };
    Ok(Input::Observe(SpacecraftId(o.spacecraft), observation))
}

fn event(e: &proto::Event) -> Result<Event, WireError> {
    let axes = match proto::Axes::try_from(e.axes) {
        Ok(proto::Axes::Inertial) => Axes::Inertial,
        Ok(proto::Axes::Rtn) => Axes::Rtn,
        Ok(proto::Axes::Body) => Axes::Body,
        Err(_) => return Err(WireError::Axes(e.axes)),
    };
    let id = SpacecraftId(e.spacecraft);
    Ok(match e.event.as_ref().ok_or(WireError::Missing("Event.event"))? {
        Ev::Maneuver(m) => {
            let delta_v = array("Maneuver.delta_v", &m.delta_v)?.into();
            Event::Maneuver(id, ImpulsiveManeuver { epoch: epoch(m.epoch), delta_v, axes })
        }
        Ev::Burn(b) => {
            let isp = finite("Burn.isp", b.isp.ok_or(WireError::Missing("Burn.isp"))?)?;
            let force = array("Burn.force", &b.force)?.into();
            let duration = Duration::from_total_nanoseconds(b.duration.into());
            let thrust = Thrust { force, isp, axes };
            Event::Burn(id, FiniteBurn { start: epoch(b.start), duration, thrust })
        }
        Ev::Command(c) => {
            let mode = u16::try_from(c.mode).map_err(|_| WireError::Mode)?;
            Event::Command(id, epoch(c.epoch), mode)
        }
        Ev::Failure(f) => {
            let fraction = |field, x| {
                finite(field, x).and_then(|x| {
                    (0.0..1.0).contains(&x).then_some(x).ok_or(WireError::Fraction(field))
                })
            };
            let index = |field, i| u8::try_from(i).map_err(|_| WireError::Index(field));
            let failure = match f.part.ok_or(WireError::Missing("Failure.part"))? {
                Part::Array(x) => Failure::Array(fraction("Failure.array", x)?),
                Part::Battery(x) => Failure::Battery(fraction("Failure.battery", x)?),
                Part::Transmitter(true) => Failure::Transmitter,
                Part::Thruster(true) => Failure::Thruster,
                Part::Wheel(i) => Failure::Wheel(index("Failure.wheel", i)?),
                Part::Couple(i) => Failure::Couple(index("Failure.couple", i)?),
                Part::Transmitter(false) => return Err(WireError::Flag("Failure.transmitter")),
                Part::Thruster(false) => return Err(WireError::Flag("Failure.thruster")),
            };
            Event::Failure(id, epoch(f.epoch), failure)
        }
    })
}

pub(crate) fn input(i: &proto::Input) -> Result<Input, WireError> {
    match i.input.as_ref().ok_or(WireError::Missing("Input.input"))? {
        Msg::Estimate(e) => estimate(e),
        Msg::Observe(o) => observe(o),
        Msg::Schedule(e) => event(e).map(Input::Schedule),
        Msg::Cancel(e) => event(e).map(Input::Cancel),
        Msg::Edit(e) => edit(e).map(Input::Edit),
    }
}

pub(crate) fn edit(e: &proto::Edit) -> Result<Edit, WireError> {
    let events = |v: &[proto::Event]| v.iter().map(event).collect::<Result<_, _>>();
    Ok(Edit { remove: events(&e.remove)?, add: events(&e.add)? })
}

/// [`event`]'s inverse. A launch step has no message: it is refused as the event it cannot set.
fn scheduled(e: &Event) -> Result<proto::Event, WireError> {
    let framed = |a| match a {
        Axes::Inertial => proto::Axes::Inertial,
        Axes::Rtn => proto::Axes::Rtn,
        Axes::Body => proto::Axes::Body,
    };
    let (id, axes, event) = match *e {
        Event::Maneuver(id, m) => {
            let delta_v = m.delta_v.as_slice().to_vec();
            let message = proto::Maneuver { epoch: nanos(m.epoch)?, delta_v };
            (id, framed(m.axes), Ev::Maneuver(message))
        }
        Event::Burn(id, b) => {
            let message = proto::Burn {
                start: nanos(b.start)?,
                duration: i64::try_from(b.duration.total_nanoseconds())
                    .map_err(|_| WireError::Epoch)?,
                force: b.thrust.force.as_slice().to_vec(),
                isp: Some(b.thrust.isp),
            };
            (id, framed(b.thrust.axes), Ev::Burn(message))
        }
        Event::Command(id, at, mode) => {
            let message = proto::Command { epoch: nanos(at)?, mode: mode.into() };
            (id, proto::Axes::Inertial, Ev::Command(message))
        }
        Event::Failure(id, at, failure) => {
            let part = Some(match failure {
                Failure::Array(x) => Part::Array(x),
                Failure::Battery(x) => Part::Battery(x),
                Failure::Transmitter => Part::Transmitter(true),
                Failure::Thruster => Part::Thruster(true),
                Failure::Wheel(i) => Part::Wheel(i.into()),
                Failure::Couple(i) => Part::Couple(i.into()),
            });
            let message = proto::Failure { epoch: nanos(at)?, part };
            (id, proto::Axes::Inertial, Ev::Failure(message))
        }
        Event::Ascent(..) => return Err(WireError::Missing("Event.event")),
    };
    Ok(proto::Event { spacecraft: id.0, axes: axes.into(), event: Some(event) })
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
        let covariance = covariance.iter().flat_map(|c| lower().map(|ij| c.matrix()[ij])).collect();
        Ok(proto::Estimate { spacecraft: id, state: Some(state(orbit)?), covariance })
    })
    .collect()
}

/// What a world's spacecraft hold beside their estimates, in the order of [`estimates`].
fn crafts<'a>(worlds: impl IntoIterator<Item = &'a WorldState>) -> Vec<proto::Craft> {
    let each = worlds.into_iter().flat_map(|w| &w.spacecraft);
    each.map(|s| proto::Craft {
        propellant: Some(s.propellant_mass),
        attitude: s.attitude.map(|a| proto::Attitude {
            q: a.orientation.coords.as_slice().to_vec(),
            rate: a.rate.as_slice().to_vec(),
        }),
        levels: s.subsystems.map(|z| proto::Levels {
            mode: z.mode.into(),
            energy: z.energy,
            data: z.data,
            temperature: z.temperature,
        }),
        control: s.control.map(|c| proto::Control {
            momentum: c.momentum.to_vec(),
            propellant: Some(c.propellant),
            dumping: c.dumping,
        }),
    })
    .collect()
}

pub(crate) fn plan(
    (plan, digest): &(Plan, [u8; 32]),
    start: &[u8; 32],
) -> Result<proto::Plan, WireError> {
    Ok(proto::Plan {
        digest: digest.to_vec(),
        spacecraft: estimates([plan.world.state()])?,
        events: plan.schedule.events().iter().map(scheduled).collect::<Result<_, _>>()?,
        start: start.to_vec(),
    })
}

fn change(c: &Change) -> Result<proto::Change, WireError> {
    let quantity = |q| match q {
        Quantity::Energy => proto::Quantity::Energy,
        Quantity::Data => proto::Quantity::Data,
        Quantity::Temperature => proto::Quantity::Temperature,
    };
    let crossing = match c.crossing {
        Crossing::Full(q) => proto::change::Crossing::Full(quantity(q).into()),
        Crossing::Empty(q) => proto::change::Crossing::Empty(quantity(q).into()),
        Crossing::Rule(i) => proto::change::Crossing::Rule(i.into()),
    };
    Ok(proto::Change {
        spacecraft: c.spacecraft.0,
        epoch: nanos(c.epoch)?,
        mode: c.mode.into(),
        crossing: Some(crossing),
    })
}

fn flown(o: &Outcome) -> Result<proto::Flown, WireError> {
    let fate = match o.fate {
        Fate::Applied => proto::Fate::Applied,
        Fate::Completed => proto::Fate::Completed,
        Fate::Depleted => proto::Fate::Depleted,
        Fate::Cut => proto::Fate::Cut,
        Fate::Open => proto::Fate::Open,
        Fate::Failed => proto::Fate::Failed,
        Fate::Mode(_) => proto::Fate::Mode,
        Fate::Empty => proto::Fate::Empty,
        Fate::Grounded => proto::Fate::Grounded,
    };
    Ok(proto::Flown {
        spacecraft: o.spacecraft.0,
        index: u32::try_from(o.index).expect("fewer than 2^32 events"),
        start: nanos(o.start)?,
        end: nanos(o.end)?,
        fate: fate.into(),
        mode: if let Fate::Mode(m) = o.fate { Some(m.into()) } else { None },
    })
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

fn violation(v: &Violation) -> Result<proto::Violation, WireError> {
    Ok(proto::Violation {
        constraint: u32::try_from(v.constraint).expect("fewer than 2^32 constraints"),
        start: v.start.map(nanos).transpose()?,
        end: v.end.map(nanos).transpose()?,
        worst: v.worst,
        worst_epoch: nanos(v.at)?,
    })
}

fn margin(least: Option<(f64, Epoch)>) -> Result<proto::Margin, WireError> {
    let epoch = least.map(|(_, at)| nanos(at)).transpose()?;
    Ok(proto::Margin { value: least.map(|(value, _)| value), epoch })
}

/// Consecutive parts of a prediction as one message, without its `first`.
pub(crate) fn prediction(parts: &[Arc<Prediction>]) -> Result<proto::Prediction, WireError> {
    let end = parts.last().expect("a message has a part");
    let origin = end.provenance.origin;
    let stop = end.stop.as_ref().and_then(|stop| stop.as_ref().err());
    let violations = parts.iter().flat_map(|p| &p.violations);
    let samples = || parts.iter().flat_map(|p| &p.samples);
    let changes = parts.iter().flat_map(|p| &p.changes);
    let outcomes = parts.iter().flat_map(|p| p.outcomes.iter().flatten());
    let last = end.last.as_ref().map(|w| {
        Ok::<_, WireError>(proto::World { spacecraft: estimates([w])?, craft: crafts([w]) })
    });
    Ok(proto::Prediction {
        plan: origin.plan.to_vec(),
        fork: origin.fork.map(nanos).transpose()?,
        until: end.provenance.until.map(nanos).transpose()?,
        stop: stop.map_or_else(String::new, ToString::to_string),
        samples: estimates(samples())?,
        events: parts.iter().flat_map(|p| &p.events).map(crossing).collect::<Result<_, _>>()?,
        violations: violations.map(violation).collect::<Result<_, _>>()?,
        least: end.least.iter().copied().map(margin).collect::<Result<_, _>>()?,
        first: 0,
        ended: end.stop.is_some(),
        craft: crafts(samples()),
        open: end.open.iter().map(violation).collect::<Result<_, _>>()?,
        changes: changes.map(change).collect::<Result<_, _>>()?,
        outcomes: outcomes.map(flown).collect::<Result<_, _>>()?,
        last: last.transpose()?,
    })
}

/// The parts that a client which had `seen` has not had, as one message: all of them after another prediction's,
/// `None` if there are none. `seen` becomes `parts`.
pub(crate) fn unsent(
    seen: &mut Parts,
    parts: &Parts,
) -> Option<Result<proto::Prediction, WireError>> {
    // A prediction keeps its first part for as long as it grows.
    let grown = seen.first().zip(parts.first()).is_some_and(|(a, b)| Arc::ptr_eq(a, b));
    let from = if grown { seen.len() } else { 0 };
    *seen = parts.clone();
    (from < parts.len()).then(|| {
        let samples = parts[..from].iter().flat_map(|p| &p.samples);
        let first = samples.map(|w| w.spacecraft.len() as u64).sum();
        Ok(proto::Prediction { first, ..prediction(&parts[from..])? })
    })
}

/// A draft's answer, its prediction the parts [`unsent`] after `seen`.
pub(crate) fn drafted(seen: &mut Parts, d: &Drafted) -> Result<proto::Drafted, WireError> {
    let events = |v: &[Event]| v.iter().map(scheduled).collect::<Result<_, _>>();
    let grown = d.outcome.as_ref().ok().and_then(|parts| unsent(seen, parts));
    Ok(proto::Drafted {
        edit: Some(proto::Edit { remove: events(&d.edit.remove)?, add: events(&d.edit.add)? }),
        on: d.on.1.to_vec(),
        refused: d.outcome.as_ref().err().map_or_else(String::new, ToString::to_string),
        grown: grown.transpose()?,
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
    use apsis_sim::branch::{Origin, Provenance};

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

    #[test]
    fn a_predictions_parts_join_in_order_under_the_last_parts_margins() {
        let origin = Origin { plan: [1; 32], fork: None };
        let part = |detector, constraint, least, stop| {
            let state = CartesianState {
                epoch: epoch(5),
                frame: FrameId::EARTH_J2000,
                position: [1.0, 2.0, 3.0].into(),
                velocity: [4.0, 5.0, 6.0].into(),
            };
            let (spacecraft, at) = (SpacecraftId(0), epoch(5));
            let event = StateEvent { spacecraft, detector, rising: true, state, other: None };
            let (start, end) = (Some(epoch(3)), Some(epoch(9)));
            Arc::new(Prediction {
                provenance: Provenance { origin, until: None },
                samples: vec![],
                events: vec![event],
                violations: vec![Violation { constraint, start, end, worst: -1.5, at }],
                open: vec![],
                least,
                stop,
                changes: vec![],
                outcomes: Some(vec![]),
                last: None,
            })
        };
        let first = part(7, 2, vec![Some((-0.5, epoch(4))), None], None);
        let last = part(8, 0, vec![Some((-1.5, epoch(5))), None], Some(Ok(())));
        let got = prediction(&[first, last]).unwrap();
        assert_eq!(got.events.iter().map(|e| e.detector).collect::<Vec<_>>(), [7, 8]);
        let violation = |constraint| proto::Violation {
            constraint,
            start: Some(3),
            end: Some(9),
            worst: -1.5,
            worst_epoch: 5,
        };
        assert_eq!(got.violations, [violation(2), violation(0)]);
        // ADR 0057: a part's `least` is of the run up to its end, so the whole's is the last part's.
        let least = proto::Margin { value: Some(-1.5), epoch: Some(5) };
        assert_eq!(got.least, [least, proto::Margin::default()]);
    }
}
