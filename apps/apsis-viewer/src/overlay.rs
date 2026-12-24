//! What a viewport draws about a spacecraft over its trajectory: vectors, lines of sight and shadow arcs, all from
//! recorded states and recorded events (ADR 0059 items 3 and 8).

use apsis_core::access::Station;
use apsis_core::event::Shadow;
use apsis_core::frame::Geodetic;
use apsis_core::maneuver::Axes as Given;
use apsis_io::scenario::DetectorKind;
use hifitime::{Epoch, Unit};
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

use crate::events::{Kind, When};
use crate::frame::{Axes, Frame, rtn};
use crate::ground::normal;
use crate::interpolate::Drawn;
use crate::objects::Object;
use crate::quantity::M_S;
use crate::recording::Recording;
use crate::view::Eye;

/// What a viewport draws over the trajectories.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Layers {
    /// The vectors at the spacecraft selected.
    pub vectors: bool,
    /// The lines of sight of what is selected.
    pub access: bool,
    /// The trajectories' stretches in umbra.
    pub shadows: bool,
}

/// What a vector is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Vector {
    /// Of the spacecraft.
    Velocity,
    /// From the spacecraft to the Sun.
    Sun,
    /// A maneuver's, at its epoch.
    DeltaV,
    /// A burn's, while it lasts or at its start.
    Thrust,
}

/// A vector to draw; its length says nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct Arrow {
    /// What it is.
    pub what: Vector,
    /// Where it begins, m in the viewport's frame.
    pub at: Vector3<f64>,
    /// Its unit direction there.
    pub along: Vector3<f64>,
    /// Its name and size.
    pub text: String,
}

/// A contact or a link under way.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sightline {
    /// Its place in the run's events.
    pub event: usize,
    /// The detector that found it.
    pub detector: usize,
    /// The station or the spacecraft that sees, and the spacecraft seen, m in the viewport's frame.
    pub ends: [Vector3<f64>; 2],
}

/// The run at the cursor in a viewport's frame.
#[derive(Clone, Copy)]
pub struct Now<'a> {
    /// The run.
    pub run: &'a Recording,
    /// The viewport's frame.
    pub frame: Frame,
    /// The cursor.
    pub at: Epoch,
    /// Every spacecraft then, in the run's frame.
    pub world: &'a [Drawn],
    /// The viewport's frame then.
    pub axes: Axes,
}

impl<'a> Now<'a> {
    /// `run` at `at` in `frame`, when the spacecraft are as in `world`.
    #[must_use]
    pub fn new(run: &'a Recording, frame: Frame, at: Epoch, world: &'a [Drawn]) -> Self {
        Self { run, frame, at, world, axes: frame.axes(run, at, world) }
    }

    /// The vectors of spacecraft `id`; those of maneuvers and burns from `around` its start to its end.
    #[must_use]
    pub fn arrows(&self, id: usize, around: [Epoch; 2]) -> Vec<Arrow> {
        let own = &self.world[id];
        let at = self.axes.point(&own.position);
        // Against the ground in its axes; elsewhere the run's own velocity, as the inspector has it.
        let (velocity, against) = if self.frame == Frame::Fixed {
            let against = format!("{}-fixed", self.run.body.name);
            (self.axes.velocity(&own.position, &own.velocity), against)
        } else {
            (self.axes.direction(&own.velocity), "inertial".to_owned())
        };
        let speed = format!("v {}, {against}", M_S.with(velocity.norm()));
        let sun = self.run.body.at(self.at).sun.map(|sun| self.axes.direction(&sun));
        let found = [
            Some((Vector::Velocity, velocity, speed)),
            sun.map(|sun| (Vector::Sun, sun, "Sun".to_owned())),
        ];
        let arrow = |(what, along, text): (_, Vector3<f64>, _)| {
            Some(Arrow { what, at, along: along.try_normalize(0.0)?, text })
        };
        let mut arrows: Vec<_> = found.into_iter().flatten().filter_map(arrow).collect();
        arrows.extend(self.pushes(id, around));
        arrows
    }

    /// The maneuvers and burns of spacecraft `id` that were flown.
    fn pushes(&self, id: usize, [from, to]: [Epoch; 2]) -> Vec<Arrow> {
        let events = &self.run.events;
        let pushed = |lane: &&crate::events::Lane| {
            lane.craft == Some(id) && matches!(lane.kind, Kind::Maneuver | Kind::Burn)
        };
        let own = events.lanes.iter().filter(pushed).flat_map(|lane| &lane.events);
        let arrow = |k: &usize| {
            let event = &events.all[*k];
            let (push, axes) = event.push.filter(|_| event.done)?;
            let (what, begin, end) = match event.when {
                When::At(at) => (Vector::DeltaV, at, at),
                When::Between([begin, end]) => (Vector::Thrust, begin?, end?),
            };
            let at = if begin <= self.at && self.at < end { self.at } else { begin };
            if at < from || at > to {
                return None;
            }
            let world = self.run.at(at);
            // A maneuver's axes are those of the state before it.
            let before = &self.run.at(at - 1 * Unit::Nanosecond)[id];
            let push = match axes {
                Given::Inertial => push,
                Given::Rtn => rtn(self.run, before)? * push,
                Given::Body => before.attitude? * push,
            };
            let then = self.frame.axes(self.run, at, &world);
            let name = if what == Vector::DeltaV { "\u{394}v" } else { "thrust" };
            Some(Arrow {
                what,
                at: then.point(&world[id].position),
                along: then.direction(&push).try_normalize(0.0)?,
                text: format!("{name} {}", event.what),
            })
        };
        own.filter_map(arrow).collect()
    }

    /// Where `station` is, m in the viewport's frame, and the unit vector up from it; `None` where the engine does not
    /// have the Earth's axes.
    #[must_use]
    pub fn station(&self, station: &Station) -> Option<[Vector3<f64>; 2]> {
        let (to_run, _) = self.run.body.fixed(self.at)?;
        let Geodetic { longitude, latitude, .. } = station.location;
        let up = self.axes.direction(&(to_run * normal(longitude, latitude)));
        Some([self.axes.point(&(to_run * station.location.itrf93())), up])
    }

    /// The contacts and links under way of `of`, a station or a spacecraft.
    #[must_use]
    pub fn sightlines(&self, of: Object) -> Vec<Sightline> {
        let craft = |id: usize| self.axes.point(&self.world[id].position);
        let line = |lane: &crate::events::Lane| {
            let (detector, own) = (lane.detector?, lane.craft?);
            let kind = &self.run.physics.detectors[detector].kind;
            let other = match kind {
                DetectorKind::LineOfSight { between, .. } => Some(between[1].0 as usize),
                _ => None,
            };
            let asked = match of {
                Object::Station(k) => k == detector,
                object => object.craft().is_some_and(|id| id == own || Some(id) == other),
            };
            let event = asked.then(|| self.run.events.current(lane, self.at))??;
            let from = match kind {
                DetectorKind::Access(station) => self.station(station)?[0],
                DetectorKind::LineOfSight { .. } => craft(other?),
                DetectorKind::Eclipse { .. } => return None,
            };
            Some(Sightline { event, detector, ends: [from, craft(own)] })
        };
        self.run.events.lanes.iter().filter_map(line).collect()
    }
}

/// Whether the run has a detector of umbras.
#[must_use]
pub fn has_umbra(run: &Recording) -> bool {
    run.physics.detectors.iter().any(|d| is_umbra(&d.kind))
}

fn is_umbra(kind: &DetectorKind) -> bool {
    matches!(kind, DetectorKind::Eclipse { shadow: Shadow::Umbra, .. })
}

/// The recorded stretches of spacecraft `id` in an umbra, cut to those from `from` to `to`.
#[must_use]
pub fn umbras(run: &Recording, id: usize, [from, to]: [Epoch; 2]) -> Vec<[Epoch; 2]> {
    let detected = |k: usize| is_umbra(&run.physics.detectors[k].kind);
    let own = |lane: &&crate::events::Lane| {
        lane.craft == Some(id) && lane.kind == Kind::Eclipse && lane.detector.is_some_and(detected)
    };
    let stretches = run.events.lanes.iter().filter(own).flat_map(|lane| &lane.events);
    let cut = |k: &usize| {
        let When::Between([begin, end]) = run.events.all[*k].when else { return None };
        let stretch = [begin.unwrap_or(from).max(from), end.unwrap_or(to).min(to)];
        (stretch[0] < stretch[1]).then_some(stretch)
    };
    stretches.filter_map(cut).collect()
}

/// The lines of an arrow from `at` along the unit vector `along`, each m from `eye`: the shaft, `length` pixels where
/// it is square to the view, and the head. `None` for one that begins behind the eye.
#[must_use]
pub fn arrow(
    eye: &Eye,
    at: &Vector3<f64>,
    along: &Vector3<f64>,
    length: f64,
) -> Option<[Vec<Vector3<f64>>; 2]> {
    let from = at - eye.position;
    let depth = -eye.orientation.inverse_transform_vector(&from).z;
    if depth.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return None;
    }
    let shaft = along * (length * depth / eye.focal());
    let tip = from + shaft;
    // Square to the view, or any way for an arrow along it.
    let side = along.cross(&from.normalize()).try_normalize(1e-6)?;
    let head = [1.0, -1.0].map(|way| tip - shaft * 0.14 + side * (way * 0.06 * shaft.norm()));
    Some([vec![from, tip], vec![head[0], tip, head[1]]])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::{Camera, Focus};
    use approx::assert_relative_eq;

    #[test]
    fn an_arrow_has_the_same_length_in_pixels_from_near_and_far() {
        let at = Vector3::new(7e6, 1e6, -2e6);
        let length = |distance: f64, along: &Vector3<f64>| {
            let camera = Camera::towards(Focus::Craft(0), &Vector3::new(1.0, 1.0, 0.5), distance);
            let eye = camera.eye(&at, (&Vector3::zeros(), 6e6), [1600.0, 900.0]);
            let [shaft, _] = arrow(&eye, &at, along, 80.0).expect("in front");
            let [a, b] = [0, 1].map(|i| eye.project(&(eye.position + shaft[i])).expect("in front"));
            (a[0] - b[0]).hypot(a[1] - b[1])
        };
        for along in [Vector3::z(), Vector3::new(0.6, -0.8, 0.0)] {
            assert_relative_eq!(length(1e4, &along), length(3e8, &along), max_relative = 1e-6);
        }
        // Square to the view it has all of its length.
        let square = Vector3::new(1.0, -1.0, 0.0).normalize();
        assert_relative_eq!(length(1e5, &square), 80.0, max_relative = 1e-6);
    }
}
