//! What there is to read of an object at one epoch, as sections of fields (ADR 0059 item 5).

use apsis_core::access::Station;
use apsis_core::propagator::Method;
use apsis_core::subsystem::{Mode, Quantity as Stored, Rule, Subsystems};
use apsis_io::scenario::{ConstraintKind, DetectorKind, ForceTerm};
use hifitime::Epoch;

use crate::events::{Edge, Kind};
use crate::format;
use crate::interpolate::Drawn;
use crate::objects::{Object, Part};
use crate::quantity::{self, Axis, Quantity, Unit};
use crate::recording::Recording;

/// What a field holds.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// A number in SI with the unit it is shown in.
    Number(f64, Unit),
    /// Words.
    Text(String),
}

impl Value {
    /// As shown: the text and its unit.
    #[must_use]
    pub fn shown(&self) -> (String, &'static str) {
        match self {
            Self::Number(x, unit) => (unit.show(*x), unit.symbol),
            Self::Text(text) => (text.clone(), ""),
        }
    }

    /// As copied: a number with all of its digits, in SI.
    #[must_use]
    pub fn exact(&self) -> String {
        match self {
            Self::Number(x, unit) => unit.exact(*x),
            Self::Text(text) => text.clone(),
        }
    }
}

/// A named value.
#[derive(Clone, Debug, PartialEq)]
pub struct Field {
    /// Its name, the only one in its section.
    pub name: String,
    /// Its value.
    pub value: Value,
    /// What to plot to see it over time.
    pub plot: Option<Quantity>,
}

/// Fields that belong together.
#[derive(Clone, Debug, PartialEq)]
pub struct Section {
    /// Its title.
    pub title: &'static str,
    /// Its fields, in the order shown.
    pub fields: Vec<Field>,
}

fn text(name: &str, value: impl Into<String>) -> Field {
    Field { name: name.to_owned(), value: Value::Text(value.into()), plot: None }
}

fn number(name: &str, value: f64, unit: Unit) -> Field {
    Field { name: name.to_owned(), value: Value::Number(value, unit), plot: None }
}

/// A unit that is shown as it is stored.
const fn plain(symbol: &'static str, decimals: usize) -> Unit {
    Unit { symbol, si: symbol, per: 1.0, decimals }
}

/// The run at the cursor.
struct Now<'a> {
    run: &'a Recording,
    at: Epoch,
    /// Every spacecraft then.
    world: &'a [Drawn],
}

/// Everything to read of `object` at `at`, when the spacecraft are as in `world`.
#[must_use]
pub fn inspect(run: &Recording, object: Object, at: Epoch, world: &[Drawn]) -> Vec<Section> {
    let now = Now { run, at, world };
    let own = |id: usize| run.config()[id].subsystems.as_ref();
    match object {
        Object::Body => vec![now.body(), now.source()],
        Object::Station(k) => match &run.physics.detectors[k].kind {
            DetectorKind::Access(station) => vec![place(station), now.contacts(k)],
            _ => vec![],
        },
        Object::Craft(id) => now.craft(id),
        Object::Part(id, Part::Attitude) => vec![now.attitude(id)],
        Object::Part(id, part) => own(id).map_or_else(Vec::new, |parts| now.part(id, part, parts)),
    }
}

/// Where a station is.
fn place(station: &Station) -> Section {
    let at = station.location;
    let least = station.mask.iter().map(|m| m.1).fold(f64::INFINITY, f64::min);
    let fields = vec![
        number("latitude", at.latitude, quantity::DEGREES),
        number("longitude", at.longitude, quantity::DEGREES),
        number("height", at.height, plain("m", 1)),
        number("least elevation", least, quantity::DEGREES),
        text(
            "available",
            match &station.availability {
                None => "always".to_owned(),
                Some(windows) => format!("in {} windows", windows.len()),
            },
        ),
    ];
    Section { title: "PLACE, WGS 84", fields }
}

fn force(term: &ForceTerm) -> String {
    match term {
        ForceTerm::PointMass { .. } => "point mass".into(),
        ForceTerm::ThirdBody { body, .. } => format!("third body {body}"),
        ForceTerm::GravityField { degree, order, .. } => format!("gravity field {degree}x{order}"),
        ForceTerm::Drag { .. } => "drag".into(),
        ForceTerm::SolarRadiation => "solar radiation".into(),
        ForceTerm::Ascent => "ascent".into(),
    }
}

impl Now<'_> {
    fn quantity(&self, id: usize, quantity: Quantity) -> Field {
        let run = self.run;
        let value = quantity
            .value(run, id, self.at, self.world)
            .map_or_else(Value::Text, |x| Value::Number(x, quantity.unit(run)));
        let plot = matches!(value, Value::Number(..)).then_some(quantity);
        Field { name: quantity.name(run), value, plot }
    }

    fn quantities(&self, title: &'static str, id: usize, all: &[Quantity]) -> Section {
        Section { title, fields: all.iter().map(|q| self.quantity(id, *q)).collect() }
    }

    /// Which row what has values at rows only is of.
    fn row(&self, quantity: Quantity) -> Field {
        let at = quantity.valued(self.run, self.at);
        let since = format::elapsed((at - self.run.span().0).to_seconds());
        text("evaluated at", format!("T+{since}, {}", quantity.says(self.run, self.at)))
    }

    /// The power of one part, and of when it is.
    fn power(&self, id: usize, quantity: Quantity) -> Vec<Field> {
        let power = self.quantity(id, quantity);
        let row = matches!(power.value, Value::Number(..)).then(|| self.row(quantity));
        [power].into_iter().chain(row).collect()
    }

    fn craft(&self, id: usize) -> Vec<Section> {
        const STATE: [Quantity; 9] = [
            Quantity::Altitude,
            Quantity::Speed,
            Quantity::Position(Axis::X),
            Quantity::Position(Axis::Y),
            Quantity::Position(Axis::Z),
            Quantity::Velocity(Axis::X),
            Quantity::Velocity(Axis::Y),
            Quantity::Velocity(Axis::Z),
            Quantity::Sigma,
        ];
        const ELEMENTS: [Quantity; 6] = [
            Quantity::SemiMajorAxis,
            Quantity::Eccentricity,
            Quantity::Inclination,
            Quantity::Raan,
            Quantity::ArgPeriapsis,
            Quantity::TrueAnomaly,
        ];
        let mut state = self.quantities("STATE", id, &STATE);
        if self.run.held[id].covariance {
            let note = Quantity::Sigma.note(self.run, id);
            state.fields.extend(note.map(|note| text("of the sigma", note)));
        }
        let elements = self.quantities("ORBIT, OSCULATING", id, &ELEMENTS);
        let mut carried = self.quantities("CARRIED", id, &[Quantity::Mass, Quantity::Propellant]);
        if let Some(own) = &self.run.config()[id].subsystems {
            carried.fields.push(text("mode", self.mode(id)));
            let levels = [
                (own.battery.is_some(), Quantity::Energy),
                (own.storage.is_some(), Quantity::Data),
                (own.thermal.is_some(), Quantity::Temperature),
            ];
            let declared = levels.into_iter().filter(|l| l.0);
            carried.fields.extend(declared.map(|(_, level)| self.quantity(id, level)));
        }
        vec![carried, state, elements, self.events(id), self.constraints(id), self.model(id)]
    }

    /// The mode in force, as the timeline has it: the files' samples miss a change until the next one.
    fn mode(&self, id: usize) -> String {
        let events = &self.run.events;
        let mut current = events.under_way(id, self.at).map(|k| &events.all[k]);
        let mode = current.find(|e| e.kind == Kind::Mode);
        mode.map_or("not computed".into(), |e| format!("{}{}", e.outdated(), e.what))
    }

    fn events(&self, id: usize) -> Section {
        let events = &self.run.events;
        let mut fields = vec![];
        for k in events.under_way(id, self.at) {
            let event = &events.all[k];
            if event.kind != Kind::Mode {
                fields.push(text(
                    event.kind.name(),
                    format!("under way: {}{}", event.outdated(), event.what),
                ));
            }
        }
        for (name, mark) in ["last", "next"].into_iter().zip(events.about(id, self.at)) {
            let what = mark.map_or("none in this run".to_owned(), |k| {
                let mark = &events.marks[k];
                let event = &events.all[mark.event];
                let edge = match mark.edge {
                    Edge::Whole => "",
                    Edge::Begin => " begins",
                    Edge::End => " ends",
                };
                let since = format::elapsed((mark.at - self.run.span().0).to_seconds());
                let (outdated, kind) = (event.outdated(), event.kind.name());
                format!("T+{since} {outdated}{kind}{edge}, {}", event.what)
            });
            fields.push(text(name, what));
        }
        Section { title: "EVENTS", fields }
    }

    fn constraints(&self, id: usize) -> Section {
        let events = &self.run.events;
        let lanes = events.lanes.iter();
        let own = lanes.filter(|l| l.kind == Kind::Violation && l.craft == Some(id));
        let terms = self.run.physics.constraints.iter().filter(|t| t.spacecraft.0 as usize == id);
        let mut fields: Vec<_> = terms
            .zip(own)
            .map(|(term, lane)| {
                let [count, outdated] = events.tally(lane);
                let own = match count {
                    0 => lane.note.clone(),
                    _ => format!("violated {count} times in this run"),
                };
                text(&term.name, own + &more(outdated))
            })
            .collect();
        let all = self.run.physics.constraints.iter().enumerate();
        let bands = all.filter(|(_, term)| {
            term.spacecraft.0 as usize == id && matches!(term.kind, ConstraintKind::Band(..))
        });
        for (k, _) in bands {
            fields.push(self.quantity(id, Quantity::Margin(k)));
            // One may be where its least is, and the next not.
            fields.push(self.row(Quantity::Margin(k)));
        }
        if fields.is_empty() {
            fields.push(text("constraints", "none in the scenario"));
        }
        Section { title: "CONSTRAINTS", fields }
    }

    fn model(&self, id: usize) -> Section {
        let run = self.run;
        let forces: Vec<_> = run.physics.forces[id].iter().map(force).collect();
        let integrator = run.config()[id].integrator;
        let method = match integrator.method {
            Method::Rk4 { step } => format!("RK4, {step} s steps"),
            Method::Dopri5 { rtol, atol } => format!("DOPRI5, tolerances {rtol:e} and {atol:e}"),
            Method::Dop853 { rtol, atol } => format!("DOP853, tolerances {rtol:e} and {atol:e}"),
        };
        let mut section = self.source();
        section.fields.insert(0, text("forces", forces.join(", ")));
        section.fields.insert(1, text("integrator", method));
        section
    }

    fn source(&self) -> Section {
        let run = self.run;
        let mut fields = vec![
            text(if run.live.is_some() { "source" } else { "file" }, &run.file),
            text("frame", format!("{}-centred, {}", run.body.name, run.axes())),
            text(
                "states",
                format!(
                    "{} {}",
                    run.states(),
                    if run.live.is_some() { "predicted" } else { "recorded" }
                ),
            ),
        ];
        if let Some(radii) = run.body.radii {
            let radius = quantity::KM.with(radii.x);
            fields.push(text("altitude", format!("over the equatorial radius, {radius}")));
        }
        Section { title: "MODEL AND SOURCE", fields }
    }

    fn body(&self) -> Section {
        let run = self.run;
        let pose = run.body.at(self.at);
        let mut fields = match run.body.radii {
            Some(radii) => vec![
                number("equatorial radius", radii.x, quantity::KM),
                number("polar radius", radii.z, quantity::KM),
            ],
            None => vec![text("radius", "not computed: the kernels do not give it")],
        };
        fields.push(match run.mu {
            Some(mu) => number(
                "GM",
                mu,
                Unit { symbol: "km\u{b3}/s\u{b2}", si: "m^3/s^2", per: 1e9, decimals: 4 },
            ),
            None => text("GM", "not computed: the scenario gives none"),
        });
        fields.push(text("drawn", run.body.notes(&pose)));
        Section { title: "BODY", fields }
    }

    /// Whom the station of detector `k` sees.
    fn contacts(&self, k: usize) -> Section {
        let events = &self.run.events;
        let lanes = events.lanes.iter().filter(|lane| lane.detector == Some(k));
        let fields = lanes.filter_map(|lane| {
            let id = lane.craft?;
            let what = match (events.current(lane, self.at), events.tally(lane)) {
                (Some(k), _) => format!("{}in view", events.all[k].outdated()),
                (None, [0, outdated]) => lane.note.clone() + &more(outdated),
                (None, [count, outdated]) => {
                    format!("not in view; {count} contacts in this run") + &more(outdated)
                }
            };
            Some(text(&self.run.names[id], what))
        });
        Section { title: "CONTACTS", fields: fields.collect() }
    }

    fn attitude(&self, id: usize) -> Section {
        let why = Quantity::Rate(Axis::X).absent(self.run, id);
        let mut fields: Vec<_> = match self.world[id].attitude.filter(|_| why.is_none()) {
            Some(q) => ["x", "y", "z", "w"]
                .into_iter()
                .zip(q.coords.iter())
                .map(|(name, x)| number(&format!("quaternion {name}"), *x, quantity::RATIO))
                .collect(),
            None => why.map(|why| text("quaternion", why)).into_iter().collect(),
        };
        fields.extend(Axis::ALL.map(|axis| self.quantity(id, Quantity::Rate(axis))));
        Section { title: "ATTITUDE, BODY TO FRAME", fields }
    }

    fn part(&self, id: usize, part: Part, own: &Subsystems) -> Vec<Section> {
        let mut fields = vec![];
        let title = match part {
            Part::Modes => {
                fields.push(text("mode", self.mode(id)));
                fields.extend(own.modes.iter().map(mode));
                fields.extend(own.rules.iter().map(|rule| rule_of(rule, &own.modes)));
                "MODES AND RULES"
            }
            Part::Array => {
                if let Some(array) = &own.array {
                    fields.push(number("area", array.area, plain("m\u{b2}", 3)));
                    fields.push(number("efficiency", array.efficiency, plain("", 3)));
                    fields.extend(self.power(id, Quantity::ArrayPower));
                }
                "SOLAR ARRAY"
            }
            Part::Battery => {
                if let Some(battery) = &own.battery {
                    fields.push(self.quantity(id, Quantity::Energy));
                    fields.push(number("capacity", battery.capacity, quantity::WH));
                    fields.push(number("charge efficiency", battery.charge, plain("", 3)));
                    fields.push(number("discharge efficiency", battery.discharge, plain("", 3)));
                    fields.extend(self.power(id, Quantity::BatteryPower));
                }
                "BATTERY"
            }
            Part::Storage => {
                if let Some(store) = &own.storage {
                    fields.push(self.quantity(id, Quantity::Data));
                    fields.push(number("capacity", store.capacity, quantity::MBIT));
                    let rate = Unit { symbol: "Mbit/s", si: "bit/s", per: 1e6, decimals: 3 };
                    fields.push(number("downlink rate", store.rate, rate));
                    fields.push(number("transmitter power", store.power, plain("W", 1)));
                    fields.push(text("stations", store.stations.len().to_string()));
                }
                "DATA STORE"
            }
            Part::Thermal => {
                if let Some(node) = &own.thermal {
                    fields.push(self.quantity(id, Quantity::Temperature));
                    fields.push(number("heat capacity", node.capacity, plain("J/K", 1)));
                    fields.push(number("absorptance", node.absorptance, plain("", 3)));
                    fields.push(number("emissivity", node.emissivity, plain("", 3)));
                    fields.push(number("sunlit area", node.sun_area, plain("m\u{b2}", 3)));
                    fields.push(number("radiating area", node.area, plain("m\u{b2}", 3)));
                }
                "THERMAL NODE"
            }
            Part::Attitude => return vec![self.attitude(id)],
        };
        vec![Section { title, fields }]
    }
}

/// What to add to a count of what the latest prediction has.
fn more(outdated: usize) -> String {
    if outdated == 0 { String::new() } else { format!(", {outdated} only in outdated predictions") }
}

fn mode(mode: &Mode) -> Field {
    let not = |can: bool| if can { "" } else { "no " };
    let what = format!(
        "{} W load, {} kbit/s, {}thrust, {}downlink",
        mode.load,
        mode.data / 1e3,
        not(mode.thrust),
        not(mode.transmit)
    );
    text(&format!("mode {}", mode.name), what)
}

fn rule_of(rule: &Rule, modes: &[Mode]) -> Field {
    let (level, unit) = match rule.quantity {
        Stored::Energy => ("battery", quantity::WH),
        Stored::Data => ("data", quantity::MBIT),
        Stored::Temperature => ("temperature", quantity::KELVIN),
    };
    let side = if rule.rising { "over" } else { "under" };
    let to = rule.mode.and_then(|mode| modes.get(usize::from(mode)));
    let then = to.map_or("reported".to_owned(), |mode| format!("to mode {}", mode.name));
    text(
        &format!("rule {}", rule.name),
        format!("{level} {side} {}: {then}", unit.with(rule.level)),
    )
}
