//! The quantities of a spacecraft that a run's files carry, or that follow from them by the engine's own
//! definitions, with their units; one that the files do not carry reads "not computed" (ADR 0059 item 5).

use std::f64::consts::PI;

use apsis_core::elements::{KeplerianElements, to_keplerian};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::Quantity as Stored;
use apsis_io::scenario::ConstraintKind;
use apsis_sim::constraint::Level;
use apsis_sim::optimise::Element;
use serde::{Deserialize, Serialize};

use crate::interpolate::Drawn;
use crate::plot::Curve;
use crate::recording::Recording;

/// How a quantity is shown, and what its SI unit is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Unit {
    /// As shown; empty for a number without one.
    pub symbol: &'static str,
    /// Of the SI unit; empty for a number without one.
    pub si: &'static str,
    /// SI units in one of those shown.
    pub per: f64,
    /// Decimals shown, always the same, so that a changing value does not shake.
    pub decimals: usize,
}

impl Unit {
    const fn new(symbol: &'static str, si: &'static str, per: f64, decimals: usize) -> Self {
        Self { symbol, si, per, decimals }
    }

    /// `value`, SI, rounded in the unit shown, without its symbol.
    #[must_use]
    pub fn show(&self, value: f64) -> String {
        let text = format!("{:.*}", self.decimals, value / self.per);
        // No minus on a zero.
        match text.strip_prefix('-') {
            Some(size) if size.chars().all(|c| "0.".contains(c)) => size.to_owned(),
            _ => text,
        }
    }

    /// `value`, SI, rounded, with its symbol.
    #[must_use]
    pub fn with(&self, value: f64) -> String {
        format!("{} {}", self.show(value), self.symbol).trim_end().to_owned()
    }

    /// `value` as it is, all of its digits, in SI.
    #[must_use]
    pub fn exact(&self, value: f64) -> String {
        format!("{value} {}", self.si).trim_end().to_owned()
    }
}

/// Lengths.
pub const KM: Unit = Unit::new("km", "m", 1e3, 3);
/// Speeds.
pub const M_S: Unit = Unit::new("m/s", "m/s", 1.0, 3);
/// Angles.
pub const DEGREES: Unit = Unit::new("\u{b0}", "rad", PI / 180.0, 4);
/// Turn rates.
pub const DEGREES_S: Unit = Unit::new("\u{b0}/s", "rad/s", PI / 180.0, 5);
/// Masses.
pub const KG: Unit = Unit::new("kg", "kg", 1.0, 3);
/// Stored energy.
pub const WH: Unit = Unit::new("Wh", "J", 3600.0, 3);
/// Stored data.
pub const MBIT: Unit = Unit::new("Mbit", "bit", 1e6, 3);
/// Temperatures.
pub const KELVIN: Unit = Unit::new("K", "K", 1.0, 2);
/// Durations.
pub const SECONDS: Unit = Unit::new("s", "s", 1.0, 1);
/// Ratios.
pub const RATIO: Unit = Unit::new("", "", 1.0, 7);

/// An axis of the frame or of the body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[expect(missing_docs, reason = "x, y and z")]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    /// All three.
    pub const ALL: [Self; 3] = [Self::X, Self::Y, Self::Z];

    fn name(self) -> &'static str {
        ["x", "y", "z"][self as usize]
    }
}

/// A quantity of one spacecraft over time.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Quantity {
    /// |r| less the body's equatorial radius, as the engine's constraints take it.
    Altitude,
    /// From the frame's centre.
    Distance,
    /// |v| in the frame.
    Speed,
    /// Osculating, by the engine's `to_keplerian`.
    SemiMajorAxis,
    /// Osculating.
    Eccentricity,
    /// Osculating.
    Inclination,
    /// Right ascension of the ascending node, osculating.
    Raan,
    /// Argument of periapsis, osculating.
    ArgPeriapsis,
    /// Osculating.
    TrueAnomaly,
    /// Propellant left.
    Propellant,
    /// Dry mass and propellant.
    Mass,
    /// Energy in the battery.
    Energy,
    /// Data in the store.
    Data,
    /// Of the thermal node.
    Temperature,
    /// To the spacecraft of this id.
    Range(usize),
    /// Along the frame's axis.
    Position(Axis),
    /// Along the frame's axis.
    Velocity(Axis),
    /// Of the body about its own axis.
    Rate(Axis),
    /// Position uncertainty.
    Sigma,
    /// Of the constraint in this place.
    Margin(usize),
}

impl Quantity {
    /// Those that do not name another spacecraft or a constraint, in the order they are offered in.
    pub const PLAIN: [Self; 24] = [
        Self::Altitude,
        Self::Distance,
        Self::Speed,
        Self::Energy,
        Self::Data,
        Self::Temperature,
        Self::Propellant,
        Self::Mass,
        Self::SemiMajorAxis,
        Self::Eccentricity,
        Self::Inclination,
        Self::Raan,
        Self::ArgPeriapsis,
        Self::TrueAnomaly,
        Self::Position(Axis::X),
        Self::Position(Axis::Y),
        Self::Position(Axis::Z),
        Self::Velocity(Axis::X),
        Self::Velocity(Axis::Y),
        Self::Velocity(Axis::Z),
        Self::Rate(Axis::X),
        Self::Rate(Axis::Y),
        Self::Rate(Axis::Z),
        Self::Sigma,
    ];

    /// Everything that can be asked of spacecraft `id`: the plain ones, its range to each other and its constraints'
    /// margins.
    #[must_use]
    pub fn all(run: &Recording, id: usize) -> Vec<Self> {
        let others = (0..run.names.len()).filter(|other| *other != id).map(Self::Range);
        let terms = run.physics.constraints.iter().enumerate();
        let own = terms.filter(|(_, term)| term.spacecraft.0 as usize == id);
        Self::PLAIN.into_iter().chain(others).chain(own.map(|(k, _)| Self::Margin(k))).collect()
    }

    /// Its name, the same for every spacecraft.
    #[must_use]
    pub fn name(self, run: &Recording) -> String {
        let unknown = "a spacecraft not in this run";
        match self {
            Self::Altitude => "altitude".into(),
            Self::Distance => "distance from centre".into(),
            Self::Speed => "speed".into(),
            Self::SemiMajorAxis => "semi-major axis".into(),
            Self::Eccentricity => "eccentricity".into(),
            Self::Inclination => "inclination".into(),
            Self::Raan => "RAAN".into(),
            Self::ArgPeriapsis => "argument of periapsis".into(),
            Self::TrueAnomaly => "true anomaly".into(),
            Self::Propellant => "propellant".into(),
            Self::Mass => "mass".into(),
            Self::Energy => "battery level".into(),
            Self::Data => "data stored".into(),
            Self::Temperature => "temperature".into(),
            Self::Range(id) => {
                format!("range to {}", run.names.get(id).map_or(unknown, String::as_str))
            }
            Self::Position(axis) => format!("position {}", axis.name()),
            Self::Velocity(axis) => format!("velocity {}", axis.name()),
            Self::Rate(axis) => format!("body rate {}", axis.name()),
            Self::Sigma => "position 1-sigma".into(),
            Self::Margin(k) => {
                let term = run.physics.constraints.get(k);
                format!("margin of {}", term.map_or("a constraint not in this run", |t| &t.name))
            }
        }
    }

    /// The unit it is shown in.
    #[must_use]
    pub fn unit(self) -> Unit {
        match self {
            Self::Altitude
            | Self::Distance
            | Self::SemiMajorAxis
            | Self::Range(_)
            | Self::Position(_)
            | Self::Sigma => KM,
            Self::Speed | Self::Velocity(_) => M_S,
            Self::Eccentricity | Self::Margin(_) => RATIO,
            Self::Inclination | Self::Raan | Self::ArgPeriapsis | Self::TrueAnomaly => DEGREES,
            Self::Rate(_) => DEGREES_S,
            Self::Propellant | Self::Mass => KG,
            Self::Energy => WH,
            Self::Data => MBIT,
            Self::Temperature => KELVIN,
        }
    }

    /// Why the run has no such value of spacecraft `id`; `None` when it has.
    #[must_use]
    pub fn absent(self, run: &Recording, id: usize) -> Option<String> {
        let (name, config) = (&run.names[id], &run.config()[id]);
        let has = |there: bool, what: &str| (!there).then(|| format!("{name} has no {what}"));
        let own = config.subsystems.as_ref();
        // A part added to the scenario after the run is in no row of its files.
        let lacks = |held: bool| {
            let what = self.name(run);
            (!held).then(|| {
                let from = run.holder();
                format!(
                    "{from} hold no {what} of {name}: was it added to the scenario after the run?"
                )
            })
        };
        let held = &run.held[id];
        let why = match self {
            Self::Altitude if run.body.radii.is_none() => {
                Some(format!("the size of {} is not known", run.body.name))
            }
            Self::SemiMajorAxis
            | Self::Eccentricity
            | Self::Inclination
            | Self::Raan
            | Self::ArgPeriapsis
            | Self::TrueAnomaly
                if run.mu.is_none() =>
            {
                Some(format!("{} has no gravitational parameter", run.body.name))
            }
            Self::Energy => has(own.is_some_and(|s| s.battery.is_some()), "battery")
                .or_else(|| lacks(held.energy)),
            Self::Data => has(own.is_some_and(|s| s.storage.is_some()), "data store")
                .or_else(|| lacks(held.data)),
            Self::Temperature => has(own.is_some_and(|s| s.thermal.is_some()), "thermal node")
                .or_else(|| lacks(held.temperature)),
            Self::Rate(_) => {
                has(config.mass_properties.is_some(), "attitude").or_else(|| lacks(held.attitude))
            }
            Self::Range(other) if other == id => Some(format!("{name} is the spacecraft itself")),
            Self::Range(other) if other >= run.names.len() => {
                Some("no such spacecraft in this run".to_owned())
            }
            Self::Sigma if run.live.is_some() => {
                return Some("not shown: the viewer does not read a covariance yet".to_owned());
            }
            Self::Sigma => Some("the files hold no covariance".to_owned()),
            Self::Margin(_) => {
                Some(format!("{} hold only a constraint's least margin", run.holder()))
            }
            _ => None,
        };
        why.map(|why| format!("not computed: {why}"))
    }

    /// The other spacecraft it needs.
    #[must_use]
    pub fn other(self) -> Option<usize> {
        if let Self::Range(id) = self { Some(id) } else { None }
    }

    /// Its value, SI, for spacecraft `id` when all are as in `world`, or why there is none.
    pub fn value(self, run: &Recording, id: usize, world: &[Drawn]) -> Result<f64, String> {
        if let Some(why) = self.absent(run, id) {
            return Err(why);
        }
        let value = self.of(run, id, &world[id], self.other().map(|other| &world[other]));
        // Such as the node of a fall along the radius.
        let defined = (!value.is_nan()).then_some(value);
        defined.ok_or_else(|| "not computed: it is not defined in this state".to_owned())
    }

    /// Its value, SI, for spacecraft `id` as drawn, with [`Quantity::other`] as drawn; NaN where it is
    /// [`Quantity::absent`] or not defined.
    fn of(self, run: &Recording, id: usize, own: &Drawn, other: Option<&Drawn>) -> f64 {
        let element = |of: fn(KeplerianElements) -> f64| {
            let (position, velocity) = (own.position, own.velocity);
            // The conversion reads neither the epoch nor the frame.
            let state =
                CartesianState { epoch: run.span().0, frame: run.frame, position, velocity };
            run.mu.map_or(f64::NAN, |mu| of(to_keplerian(&state, mu)))
        };
        let level = |x: Option<Option<f64>>| x.flatten().unwrap_or(f64::NAN);
        match self {
            Self::Altitude => own.position.norm() - run.body.radii.map_or(f64::NAN, |r| r.x),
            Self::Distance => own.position.norm(),
            Self::Speed => own.velocity.norm(),
            Self::SemiMajorAxis => element(|e| e.semi_major_axis),
            Self::Eccentricity => element(|e| e.eccentricity),
            Self::Inclination => element(|e| e.inclination),
            Self::Raan => element(|e| e.raan),
            Self::ArgPeriapsis => element(|e| e.arg_periapsis),
            Self::TrueAnomaly => element(|e| e.true_anomaly),
            Self::Propellant => own.propellant,
            Self::Mass => run.config()[id].dry_mass + own.propellant,
            Self::Energy => level(own.subsystems.map(|s| s.energy)),
            Self::Data => level(own.subsystems.map(|s| s.data)),
            Self::Temperature => level(own.subsystems.map(|s| s.temperature)),
            Self::Range(_) => other.map_or(f64::NAN, |o| (o.position - own.position).norm()),
            Self::Position(axis) => own.position[axis as usize],
            Self::Velocity(axis) => own.velocity[axis as usize],
            Self::Rate(axis) => own.rate.map_or(f64::NAN, |rate| rate[axis as usize]),
            Self::Sigma | Self::Margin(_) => f64::NAN,
        }
    }

    /// The recorded states of spacecraft `id` as a curve of it, in the unit shown over seconds from the run's start,
    /// or why there is none.
    pub fn curve(self, run: &Recording, id: usize) -> Result<Curve, String> {
        if let Some(why) = self.absent(run, id) {
            return Err(why);
        }
        let start = run.span().0;
        let y = |k: usize| {
            let other = self.other().map(|other| run.recorded(k, other));
            self.of(run, id, &run.recorded(k, id), other.as_ref()) / self.unit().per
        };
        let mut y: Vec<_> = (0..run.states()).map(y).collect();
        if y.iter().all(|y| y.is_nan()) {
            return Err("not computed: it is not defined in any state".to_owned());
        }
        let mut x: Vec<_> = run.epochs().map(|at| (at - start).to_seconds()).collect();
        // Nothing joins the states of two predictions.
        for span in run.spans[1..].iter().rev() {
            x.insert(span.before(), (span.ends.0 - start).to_seconds());
            y.insert(span.before(), f64::NAN);
        }
        Ok(Curve { x, y })
    }

    /// The constraints on it of spacecraft `id`: the name, the least and the greatest value allowed, SI.
    #[must_use]
    pub fn limits(self, run: &Recording, id: usize) -> Vec<(&str, f64, f64)> {
        let terms = run.physics.constraints.iter().filter(|t| t.spacecraft.0 as usize == id);
        let own = terms.filter_map(|term| match term.kind {
            ConstraintKind::Band(level, least, most) if Self::limited(level) == Some(self) => {
                Some((term.name.as_str(), least, most))
            }
            _ => None,
        });
        own.collect()
    }

    /// What a constraint on `level` limits.
    fn limited(level: Level) -> Option<Self> {
        Some(match level {
            Level::Altitude(_) => Self::Altitude,
            Level::Range(other) => Self::Range(other.0 as usize),
            Level::Element(Element::SemiMajorAxis, _) => Self::SemiMajorAxis,
            Level::Element(Element::Eccentricity, _) => Self::Eccentricity,
            Level::Element(Element::Inclination, _) => Self::Inclination,
            Level::Element(..) => return None,
            Level::Subsystem(Stored::Energy) => Self::Energy,
            Level::Subsystem(Stored::Data) => Self::Data,
            Level::Subsystem(Stored::Temperature) => Self::Temperature,
        })
    }
}

/// The limits of a band in `unit`: `at least 36000.000 km`.
#[must_use]
pub fn band(unit: Unit, least: f64, most: f64) -> String {
    match (least.is_finite(), most.is_finite()) {
        (true, true) => format!("{} to {}", unit.show(least), unit.with(most)),
        (true, false) => format!("at least {}", unit.with(least)),
        _ => format!("at most {}", unit.with(most)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_value_is_rounded_where_shown_and_whole_where_copied() {
        assert_eq!(
            (KM.with(500_123.456_7), KM.exact(500_123.456_7)),
            ("500.123 km".into(), "500123.4567 m".into())
        );
        assert_eq!(
            (DEGREES.show(PI / 6.0), DEGREES.exact(0.1 + 0.2)),
            ("30.0000".into(), "0.30000000000000004 rad".into())
        );
        assert_eq!(
            (RATIO.with(-1e-9), RATIO.exact(-1e-9)),
            ("0.0000000".into(), "-0.000000001".into())
        );
        assert_eq!(M_S.show(-0.001), "-0.001");
    }

    #[test]
    fn a_band_open_at_one_end_names_the_other() {
        assert_eq!(band(KM, 3.6e7, f64::INFINITY), "at least 36000.000 km");
        assert_eq!(band(WH, f64::NEG_INFINITY, 3600.0), "at most 1.000 Wh");
        assert_eq!(band(KELVIN, 270.0, 300.0), "270.00 to 300.00 K");
    }
}
