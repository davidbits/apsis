//! Runs made as `apsis run` does, written to files and read back.
#![allow(dead_code, reason = "each test binary uses a part")]

pub mod cost;

use apsis_core::access::Station;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::frame::Geodetic;
use apsis_core::subsystem::{
    Array, Battery, Mode, Quantity, Rule, Storage, SubsystemState, Subsystems, Thermal,
};
use apsis_io::record::{Output, Product, covariance_path, outcomes_path, write_tracks};
use apsis_io::scenario::{self, DetectorKind, DetectorTerm, Format, Scenario, parse};
use apsis_sim::run::{Run, StateEvent};
use apsis_sim::subsystem::{Change, Crossing};
use apsis_sim::{schedule::Event, schedule::Schedule, world::SpacecraftId, world::World};
use apsis_viewer::recording::Recording;
use hifitime::Unit;
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use std::path::{Path, PathBuf};

/// Needs no dataset.
pub const LEO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");

/// What a run of `s` gives.
pub fn product(s: &Scenario) -> Product {
    let (plan, env) = (s.plan.clone(), &s.environment);
    let mut run =
        Run::with_subsystems(plan, &s.forces, &s.detectors, &s.pairs, env, None).expect("starts");
    run.constrain(&s.constraints).expect("watches");
    let mut p = Product {
        tracks: vec![vec![]; s.plan.world.config().len()],
        events: vec![],
        violations: vec![],
        least: vec![],
        changes: vec![],
        outcomes: vec![],
    };
    let mut more = true;
    while more {
        more = match run.next_sample().expect("runs") {
            Some(world) => {
                p.tracks.iter_mut().zip(&world.spacecraft).for_each(|(t, s)| t.push(*s));
                true
            }
            None => false,
        };
        p.events.extend_from_slice(run.events());
        p.violations.extend_from_slice(run.violations());
        p.changes.extend_from_slice(run.changes());
        p.outcomes.extend_from_slice(run.outcomes());
    }
    p.least = run.least();
    p
}

/// Writes `p` into a directory of the test's own, `name`, and returns its `--out` path.
pub fn write(s: &Scenario, p: &Product, name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&dir).expect("creates");
    let out = dir.join("leo.csv");
    write_tracks(&Output { path: out.clone(), binary: false }, s, p).expect("writes");
    out
}

/// The run of the scenario `text`, read back from its files.
pub fn recorded(text: &str, name: &str) -> Recording {
    let s = parse(text, Format::Toml).expect("valid");
    let out = Output { path: write(&s, &product(&s), name), binary: false };
    Recording::read(name.into(), s, &out).expect("reads")
}

/// As [`recorded`], of a run older than its outcomes file.
pub fn older(text: &str, name: &str) -> Recording {
    let s = parse(text, Format::Toml).expect("valid");
    let out = Output { path: write(&s, &product(&s), name), binary: false };
    make_older(&out);
    Recording::read(name.into(), s, &out).expect("reads")
}

/// Writes the files of `leo-24h` and returns their `--out` path.
pub fn run_files(name: &str) -> PathBuf {
    let s = scenario::load(Path::new(LEO)).expect("valid");
    write(&s, &product(&s), name)
}

/// `leo-24h`, read back.
pub fn recording(name: &str) -> Recording {
    recorded(include_str!("../../../../scenarios/leo-24h.toml"), name)
}

/// `leo-24h` with 1e5 commands and 1e3 eclipses that no run would have, written and read back as any run's.
pub fn crowded(name: &str) -> Recording {
    let mut s =
        parse(include_str!("../../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid");
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let mut p = product(&s);
    let commands = (1..=100_000)
        .map(|k| Event::Command(SpacecraftId(0), start + f64::from(k) * 0.8 * Unit::Second, 0));
    s.plan.schedule = Schedule::new(commands.collect());
    p.outcomes.clear();
    let kind = DetectorKind::Eclipse { body: 399, shadow: apsis_core::event::Shadow::Umbra };
    s.physics.detectors.push(DetectorTerm { name: "umbra".into(), kind });
    let mut state = p.tracks[0][0].orbit;
    p.events.extend((0..2000).map(|k| {
        state.epoch = start + (f64::from(k) + 0.5) * 43.0 * Unit::Second;
        let spacecraft = SpacecraftId(0);
        StateEvent { spacecraft, detector: 0, rising: k % 2 == 1, state, other: None }
    }));
    let out = Output { path: write(&s, &p, name), binary: false };
    Recording::read(name.into(), s, &out).expect("reads")
}

/// Every part, two modes, and a rule that saves the battery.
pub fn subsystems() -> Subsystems {
    let mode = |name: &str, thrust| Mode {
        name: name.into(),
        load: 100.0,
        data: 0.0,
        pointing: None,
        thrust,
        transmit: true,
    };
    let (quantity, level) = (Quantity::Energy, 45.0 * 3600.0);
    let low = Rule { name: "low".into(), quantity, level, rising: false, mode: Some(1) };
    Subsystems {
        array: Some(Array { normal_body: None, area: 1.5, efficiency: 0.3 }),
        battery: Some(Battery { capacity: 540_000.0, charge: 0.9, discharge: 0.9 }),
        storage: Some(Storage { capacity: 8e9, rate: 1e7, power: 30.0, stations: vec![] }),
        thermal: Some(Thermal {
            capacity: 5e4,
            absorptance: 0.25,
            emissivity: 0.8,
            sun_area: 1.25,
            area: 4.0,
        }),
        modes: vec![mode("nominal", true), mode("safe", false)],
        rules: vec![low],
    }
}

/// `leo-constraints`, 6 h of leo and chaser from 12:00, with a station, a link and leo's subsystems that no engine
/// ran: a detector event every 1000 s, a level crossing every 600 s, a battery that loses 10 J each minute and a node
/// that cools by 0.01 K.
fn equipment() -> (Scenario, Product) {
    let mut s = parse(include_str!("../../../../scenarios/leo-constraints.toml"), Format::Toml)
        .expect("valid");
    let mut p = product(&s);
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let location = Geodetic { latitude: 0.8, longitude: 0.1, height: 300.0 };
    let turin = Station { location, mask: vec![(0.0, 0.1)], availability: None };
    let link = [SpacecraftId(0), SpacecraftId(1)];
    s.physics.detectors = vec![
        DetectorTerm { name: "turin".into(), kind: DetectorKind::Access(turin) },
        DetectorTerm {
            name: "crosslink".into(),
            kind: DetectorKind::LineOfSight { between: link, body: 399, margin: 0.0 },
        },
    ];
    // Of leo: turin loses it at 1000 s, sees it from 2000 s to 3000 s and from 4000 s on; the link the other way.
    let mut state = p.tracks[0][0].orbit;
    for k in 1..=4 {
        state.epoch = start + f64::from(k) * 1000.0 * Unit::Second;
        for (detector, rising, other) in [(0, k % 2 == 0, None), (1, k % 2 == 1, Some(link[1]))] {
            p.events.push(StateEvent { spacecraft: link[0], detector, rising, state, other });
        }
    }

    let mut config = s.plan.world.config().to_vec();
    config[0].subsystems = Some(subsystems());
    let first = SubsystemState {
        mode: 0,
        energy: Some(540_000.0),
        data: Some(0.0),
        temperature: Some(290.0),
    };
    for (k, row) in p.tracks[0].iter_mut().enumerate() {
        let k = k as f64;
        let (energy, temperature) = (Some(540_000.0 - 10.0 * k), Some(290.0 - 0.01 * k));
        row.subsystems = Some(SubsystemState { energy, temperature, ..first });
    }
    let mut state = s.plan.world.state().clone();
    state.spacecraft[0].subsystems = Some(first);
    s.plan.world = World::new(config.into(), state).expect("consistent");
    let quantities = [Quantity::Energy, Quantity::Data, Quantity::Temperature];
    let crossings = quantities.into_iter().flat_map(|q| [Crossing::Full(q), Crossing::Empty(q)]);
    p.changes = (1..)
        .zip(crossings.chain([Crossing::Rule(0)]))
        .map(|(k, crossing)| Change {
            spacecraft: SpacecraftId(0),
            epoch: start + f64::from(k) * 600.0 * Unit::Second,
            crossing,
            mode: u16::from(crossing == Crossing::Rule(0)),
        })
        .collect();
    (s, p)
}

/// The run of [`equipment`], written and read back.
pub fn equipped(name: &str) -> Recording {
    let (s, p) = equipment();
    let out = Output { path: write(&s, &p, name), binary: false };
    Recording::read(name.into(), s, &out).expect("reads")
}

/// Leaves of the files of `out` what a run older than its outcomes and its covariance had.
pub fn make_older(out: &Output) {
    std::fs::remove_file(outcomes_path(out)).expect("written before");
    // Of a run without a covariance there is none.
    let _absent = std::fs::remove_file(covariance_path(out));
}

/// As [`equipped`], but of an older run, and leo's thermal node and mass properties came into the scenario after the run.
pub fn edited_later(name: &str) -> Recording {
    let (mut s, mut p) = equipment();
    for z in p.tracks[0].iter_mut().filter_map(|row| row.subsystems.as_mut()) {
        z.temperature = None;
    }
    let out = Output { path: write(&s, &p, name), binary: false };
    make_older(&out);
    let (mut config, mut state) = (s.plan.world.config().to_vec(), s.plan.world.state().clone());
    let inertia = MassProperties::new(Matrix3::identity() * 100.0, Matrix3::zeros());
    config[0].mass_properties = Some(inertia.expect("physical"));
    state.spacecraft[0].attitude =
        Some(Attitude { orientation: UnitQuaternion::identity(), rate: Vector3::x() });
    s.plan.world = World::new(config.into(), state).expect("consistent");
    Recording::read(name.into(), s, &out).expect("reads")
}

/// `leo-24h` with 1e4 stations that see nothing.
pub fn stations(name: &str) -> Recording {
    let mut s =
        parse(include_str!("../../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid");
    let p = product(&s);
    let location = Geodetic { latitude: 0.8, longitude: 0.1, height: 300.0 };
    s.physics.detectors.extend((0..10_000).map(|k| {
        let station = Station { location, mask: vec![(0.0, 0.1)], availability: None };
        DetectorTerm { name: format!("station {k}"), kind: DetectorKind::Access(station) }
    }));
    let out = Output { path: write(&s, &p, name), binary: false };
    Recording::read(name.into(), s, &out).expect("reads")
}
