//! What a run is of, as a tree: the central body, its stations, the spacecraft and what each carries (ADR 0059 item 8).

use std::collections::HashSet;

use apsis_io::scenario::DetectorKind;
use apsis_sim::world::SpacecraftConfig;

use crate::camera::Focus;
use crate::palette::Names;
use crate::recording::Recording;

/// A part of a spacecraft.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Part {
    /// Its mode and the rules that change it.
    Modes,
    /// Solar array.
    Array,
    /// Battery.
    Battery,
    /// Data store and transmitter.
    Storage,
    /// Thermal node.
    Thermal,
    /// Orientation and body rate.
    Attitude,
}

impl Part {
    /// As the tree names it.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::Modes => "modes",
            Self::Array => "solar array",
            Self::Battery => "battery",
            Self::Storage => "data store",
            Self::Thermal => "thermal node",
            Self::Attitude => "attitude",
        }
    }

    /// Those that `config` declares.
    fn of(config: &SpacecraftConfig) -> impl Iterator<Item = Self> + use<> {
        let own = config.subsystems.as_ref();
        [
            (Self::Modes, own.is_some()),
            (Self::Array, own.is_some_and(|s| s.array.is_some())),
            (Self::Battery, own.is_some_and(|s| s.battery.is_some())),
            (Self::Storage, own.is_some_and(|s| s.storage.is_some())),
            (Self::Thermal, own.is_some_and(|s| s.thermal.is_some())),
            (Self::Attitude, config.mass_properties.is_some()),
        ]
        .into_iter()
        .filter_map(|(part, has)| has.then_some(part))
    }
}

/// Something that can be selected.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Object {
    /// The central body.
    Body,
    /// The ground station that this detector watches from.
    Station(usize),
    /// A spacecraft, by id.
    Craft(usize),
    /// A part of a spacecraft.
    Part(usize, Part),
}

impl Object {
    /// The spacecraft it is or belongs to.
    #[must_use]
    pub fn craft(self) -> Option<usize> {
        match self {
            Self::Craft(id) | Self::Part(id, _) => Some(id),
            Self::Body | Self::Station(_) => None,
        }
    }

    /// Where the camera looks to see it.
    #[must_use]
    pub fn focus(self) -> Focus {
        self.craft().map_or(Focus::Body, Focus::Craft)
    }
}

/// More rows than this are not all shown at first.
const MANY: usize = 40;

/// A row of the tree.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    /// What it stands for.
    pub object: Object,
    /// The row it is under.
    pub parent: Option<usize>,
    /// Its own name.
    pub name: String,
    /// What it is.
    pub kind: &'static str,
    /// Whether there are rows under it.
    pub parted: bool,
}

/// Every object of a run, each after the one it is under.
pub struct Objects {
    /// The rows, the central body's first.
    pub rows: Vec<Row>,
    names: Names,
}

impl Objects {
    /// The objects of `run`.
    #[must_use]
    pub fn new(run: &Recording) -> Self {
        let row = |object, parent, name: &str, kind| Row {
            object,
            parent,
            name: name.to_owned(),
            kind,
            parted: false,
        };
        let mut rows = vec![row(Object::Body, None, &run.body.name, "central body")];
        let detectors = run.physics.detectors.iter().enumerate();
        let stations = detectors.filter(|(_, term)| matches!(term.kind, DetectorKind::Access(_)));
        rows.extend(stations.map(|(k, d)| row(Object::Station(k), Some(0), &d.name, "station")));
        for (id, config) in run.config().iter().enumerate() {
            let own = rows.len();
            rows.push(row(Object::Craft(id), Some(0), &config.name, "spacecraft"));
            for part in Part::of(config) {
                rows.push(row(Object::Part(id, part), Some(own), part.name(), "part"));
                rows[own].parted = true;
            }
        }
        rows[0].parted = rows.len() > 1;
        let mut objects = Self { rows, names: Names::new::<&str>([]) };
        objects.names = Names::new(objects.full_names());
        objects
    }

    /// The name of `row` that tells it from all others: `battery of leo`.
    fn full(&self, row: &Row) -> String {
        match (row.object, row.parent) {
            (Object::Part(..), Some(parent)) => {
                format!("{} of {}", row.name, self.rows[parent].name)
            }
            _ => row.name.clone(),
        }
    }

    /// The full names of all rows, in order.
    pub fn full_names(&self) -> impl Iterator<Item = String> {
        self.rows.iter().map(|row| self.full(row))
    }

    /// The full name of `object`; empty for one that is not in the run.
    #[must_use]
    pub fn name(&self, object: Object) -> String {
        let row = self.rows.iter().find(|row| row.object == object);
        row.map_or_else(String::new, |row| self.full(row))
    }

    /// The objects whose rows are folded away at first: the spacecraft, when there are many.
    #[must_use]
    pub fn closed(&self) -> HashSet<Object> {
        let many = self.rows.len() > MANY;
        let parted = self.rows.iter().filter(|r| many && r.parted && r.object != Object::Body);
        parted.map(|r| r.object).collect()
    }

    /// How deep a row is.
    #[must_use]
    pub fn depth(&self, row: usize) -> usize {
        std::iter::successors(self.rows[row].parent, |k| self.rows[*k].parent).count()
    }

    /// The rows on show, in order: with a `filter`, those it finds and all they are under; without one, those under no
    /// row of `closed`.
    #[must_use]
    pub fn shown(&self, filter: &str, closed: &HashSet<Object>) -> Vec<usize> {
        let mut on = vec![false; self.rows.len()];
        if filter.trim().is_empty() {
            for (k, row) in self.rows.iter().enumerate() {
                on[k] = row.parent.is_none_or(|p| on[p] && !closed.contains(&self.rows[p].object));
            }
        } else {
            for k in self.names.find(filter, 0) {
                let mut next = Some(k);
                while let Some(k) = next.filter(|k| !on[*k]) {
                    on[k] = true;
                    next = self.rows[k].parent;
                }
            }
        }
        (0..on.len()).filter(|k| on[*k]).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Earth, a station, and leo with a battery.
    fn objects() -> Objects {
        let rows = [
            (Object::Body, None, "Earth"),
            (Object::Station(0), Some(0), "turin"),
            (Object::Craft(0), Some(0), "leo"),
            (Object::Part(0, Part::Battery), Some(2), "battery"),
        ];
        let rows = rows.map(|(object, parent, name)| Row {
            object,
            parent,
            name: name.into(),
            kind: "",
            parted: name == "Earth" || name == "leo",
        });
        let mut objects = Objects { rows: rows.into(), names: Names::new::<&str>([]) };
        objects.names = Names::new(objects.full_names());
        objects
    }

    #[test]
    fn a_filter_keeps_what_it_finds_under_what_it_belongs_to() {
        let objects = objects();
        let closed = HashSet::from([Object::Craft(0)]);
        for (filter, rows) in [
            ("", &[0, 1, 2][..]),
            ("tur", &[0, 1]),
            // Also inside a closed one, and by the name of its spacecraft.
            ("batt", &[0, 2, 3]),
            ("leo", &[0, 2, 3]),
            ("mars", &[]),
        ] {
            assert_eq!(objects.shown(filter, &closed), rows, "{filter}");
        }
        assert_eq!(objects.shown("", &HashSet::from([Object::Body])), [0]);
        assert_eq!(objects.name(Object::Part(0, Part::Battery)), "battery of leo");
        assert_eq!([0, 2, 3].map(|k| objects.depth(k)), [0, 1, 2]);
        assert!(objects.closed().is_empty());
    }
}
