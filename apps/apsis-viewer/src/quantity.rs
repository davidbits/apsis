//! The quantities of a spacecraft that a run's files carry, or that follow from them by the engine's own
//! definitions, with their units; one that the files do not carry reads "not computed" (ADR 0059 item 5).

use std::f64::consts::PI;

use apsis_core::elements::{KeplerianElements, to_keplerian};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::Quantity as Stored;
use apsis_io::scenario::ConstraintKind;
use apsis_sim::constraint::{Level, margin};
use apsis_sim::optimise::Element;
use apsis_sim::subsystem::power;
use apsis_sim::world::SpacecraftId;
use hifitime::Epoch;
use serde::{Deserialize, Serialize};

use crate::events::margin_unit;
use crate::interpolate::Drawn;
use crate::plot::Curve;
use crate::recording::Recording;
use crate::source::State;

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
/// Power.
pub const WATT: Unit = Unit::new("W", "W", 1.0, 2);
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
    /// Position uncertainty: the root of the sum of the three axes' variances.
    Sigma,
    /// From the solar array, by the engine's `power`.
    ArrayPower,
    /// Into the battery, by the engine's `power`.
    BatteryPower,
    /// Of the constraint in this place.
    Margin(usize),
}

impl Quantity {
    /// Those that do not name another spacecraft or a constraint, in the order they are offered in.
    pub const PLAIN: [Self; 26] = [
        Self::Altitude,
        Self::Distance,
        Self::Speed,
        Self::Energy,
        Self::ArrayPower,
        Self::BatteryPower,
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
            Self::ArrayPower => "array power".into(),
            Self::BatteryPower => "power into battery".into(),
            Self::Margin(k) => {
                let term = run.physics.constraints.get(k);
                format!("margin of {}", term.map_or("a constraint not in this run", |t| &t.name))
            }
        }
    }

    /// The unit it is shown in, of a margin its constraint's.
    #[must_use]
    pub fn unit(self, run: &Recording) -> Unit {
        match self {
            Self::Altitude
            | Self::Distance
            | Self::SemiMajorAxis
            | Self::Range(_)
            | Self::Position(_)
            | Self::Sigma => KM,
            Self::Speed | Self::Velocity(_) => M_S,
            Self::Eccentricity => RATIO,
            Self::Margin(k) => {
                run.physics.constraints.get(k).map_or(RATIO, |term| margin_unit(&term.kind))
            }
            Self::ArrayPower | Self::BatteryPower => WATT,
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
            Self::Sigma if held.covariance => None,
            Self::Sigma => Some(if run.row(0).1.spacecraft[id].covariance.is_some() {
                "the run is older than its covariance file".to_owned()
            } else {
                format!("{name} has no covariance")
            }),
            Self::ArrayPower | Self::BatteryPower => self.unpowered(run, id),
            Self::Margin(k) => unbounded(run, id, k),
            _ => None,
        };
        why.map(|why| format!("not computed: {why}"))
    }

    /// Why there is no power of spacecraft `id`.
    fn unpowered(self, run: &Recording, id: usize) -> Option<String> {
        let (name, held, from) = (&run.names[id], &run.held[id], run.holder());
        let own = run.config()[id].subsystems.as_ref();
        let array = own.and_then(|s| s.array.as_ref());
        let fixed = array.is_some_and(|a| a.normal_body.is_some());
        if self == Self::ArrayPower && array.is_none() {
            Some(format!("{name} has no solar array"))
        } else if self == Self::BatteryPower && own.is_none_or(|s| s.battery.is_none()) {
            Some(format!("{name} has no battery"))
        } else if self == Self::BatteryPower && !held.energy {
            Some(format!("{from} hold no battery level of {name}"))
        } else if fixed && !held.attitude {
            Some(format!("{from} hold no attitude of {name}, which its solar array turns with"))
        } else if run.scene.environment.get(id).is_none() {
            Some("the scenario gives no Sun".to_owned())
        } else {
            None
        }
    }

    /// The other spacecraft it needs.
    #[must_use]
    pub fn other(self) -> Option<usize> {
        if let Self::Range(id) = self { Some(id) } else { None }
    }

    /// The spacecraft that it is of whichever is selected.
    #[must_use]
    pub fn owner(self, run: &Recording) -> Option<usize> {
        let Self::Margin(k) = self else { return None };
        Some(run.physics.constraints.get(k)?.spacecraft.0 as usize)
    }

    /// Whether the engine evaluates it, at its own rows only: between two there is no value (ADR 0057). A long run takes
    /// longer than a frame.
    #[must_use]
    pub fn by_rows(self) -> bool {
        matches!(self, Self::Margin(_) | Self::ArrayPower | Self::BatteryPower)
    }

    /// The least margin that the run located, between its rows too, and its epoch, where the prediction that it is of
    /// is shown.
    fn located(self, run: &Recording) -> Option<(f64, Epoch)> {
        let Self::Margin(k) = self else { return None };
        let least = run.board.rows.iter().find(|row| row.constraint == k)?.least;
        least.filter(|(_, at)| run.state(*at) == Some(run.board.state))
    }

    /// The epoch that [`Quantity::value`] at the cursor `at` is of: for what has values at rows only the last row's, but
    /// where the run located the least margin.
    #[must_use]
    pub fn valued(self, run: &Recording, at: Epoch) -> Epoch {
        if !self.by_rows() || self.located(run).is_some_and(|(_, least)| least == at) {
            return at;
        }
        run.epoch(run.until(at).saturating_sub(1))
    }

    /// What to say of its value at the cursor `at`.
    #[must_use]
    pub fn says(self, run: &Recording, at: Epoch) -> &'static str {
        let known = matches!(run.state(at), Some(State::Recorded | State::Past | State::Predicted));
        match self.by_rows() && run.sample(at).is_none() {
            true if self.valued(run, at) == at => "the least, as located",
            true if known => "at the row before",
            true if run.state(at).is_some() => "outdated, at the row before",
            _ => run.says(at),
        }
    }

    /// What its values leave out or are made of, if that is not in its name.
    #[must_use]
    pub fn note(self, run: &Recording, id: usize) -> Option<&'static str> {
        let noisy = run.physics.process_noise.get(id).is_some_and(|q| *q > 0.0);
        match self {
            Self::Sigma if noisy => {
                Some("root sum square of the axes; without the scenario's process noise")
            }
            Self::Sigma => Some("root sum square of the axes"),
            Self::BatteryPower => Some("charging above zero"),
            Self::Margin(_) => Some("broken below zero"),
            _ => None,
        }
    }

    /// Its value, SI, for spacecraft `id` in the state `k`, by the engine's own function; NaN without one.
    fn at_row(self, run: &Recording, id: usize, k: usize) -> f64 {
        let (plan, world) = run.row(k);
        let value = if let Self::Margin(k) = self {
            run.physics.constraints.get(k).and_then(|term| match &term.kind {
                ConstraintKind::Band(level, least, most) => {
                    margin(level, *least, *most, term.spacecraft, world)
                }
                _ => None,
            })
        } else {
            let (craft, sun) = (&world.spacecraft[id], run.scene.environment.get(id));
            let own = SpacecraftId(u32::try_from(id).expect("ids are u32"));
            let power = sun.and_then(|sun| power(plan, own, sun, craft));
            power.and_then(|p| if self == Self::ArrayPower { p.array } else { p.battery })
        };
        value.unwrap_or(f64::NAN)
    }

    /// Its value, SI, for spacecraft `id` at the cursor `at`, when all are as in `world`, or why there is none; what
    /// epoch it is of is [`Quantity::valued`].
    pub fn value(
        self,
        run: &Recording,
        id: usize,
        at: Epoch,
        world: &[Drawn],
    ) -> Result<f64, String> {
        if let Some(why) = self.absent(run, id) {
            return Err(why);
        }
        let value = if self.by_rows() {
            let least = self.located(run).filter(|(_, least)| *least == at);
            let row = run.until(at).saturating_sub(1);
            least.map_or_else(|| self.at_row(run, id, row), |(least, _)| least)
        } else {
            self.of(run, id, &world[id], self.other().map(|other| &world[other]))
        };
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
            Self::Sigma => {
                own.covariance.map_or(f64::NAN, |p| p.fixed_view::<3, 3>(0, 0).trace().sqrt())
            }
            Self::Margin(_) | Self::ArrayPower | Self::BatteryPower => f64::NAN,
        }
    }

    /// The recorded states of spacecraft `id` as a curve of it, in the unit shown over seconds from the run's start,
    /// or why there is none.
    pub fn curve(self, run: &Recording, id: usize) -> Result<Curve, String> {
        if let Some(why) = self.absent(run, id) {
            return Err(why);
        }
        let (start, per) = (run.span().0, self.unit(run).per);
        let y = |k: usize| {
            if self.by_rows() {
                return self.at_row(run, id, k) / per;
            }
            let other = self.other().map(|other| run.recorded(k, other));
            self.of(run, id, &run.recorded(k, id), other.as_ref()) / per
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
        // It may be lower than at every row.
        if let Some((least, at)) = self.located(run) {
            let at = (at - start).to_seconds();
            let place = x.partition_point(|x| *x < at);
            if x.get(place) != Some(&at) {
                x.insert(place, at);
                y.insert(place, least / per);
            }
        }
        Ok(Curve { x, y })
    }

    /// The constraints on it of spacecraft `id`: the name, the least and the greatest value allowed, SI.
    #[must_use]
    pub fn limits(self, run: &Recording, id: usize) -> Vec<(&str, f64, f64)> {
        if let Self::Margin(k) = self {
            let term = run.physics.constraints.get(k);
            return term.map(|term| (term.name.as_str(), 0.0, f64::INFINITY)).into_iter().collect();
        }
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

/// Why spacecraft `id` has no margin of the constraint `k`.
fn unbounded(run: &Recording, id: usize, k: usize) -> Option<String> {
    let Some(term) = run.physics.constraints.get(k) else {
        return Some("no such constraint in this run".to_owned());
    };
    let owner = term.spacecraft.0 as usize;
    if owner != id {
        return Some(format!("{} is a constraint on {}", term.name, run.names[owner]));
    }
    let band = matches!(term.kind, ConstraintKind::Band(..));
    (!band).then(|| "a limit on a duration has no margin at an instant".to_owned())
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
