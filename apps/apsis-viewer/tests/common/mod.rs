//! Runs made as `apsis run` does, written to files and read back.
#![allow(dead_code, reason = "each test binary uses a part")]

use apsis_io::record::{Output, Product, write_tracks};
use apsis_io::scenario::{self, DetectorKind, DetectorTerm, Format, Scenario, parse};
use apsis_sim::{run::Run, schedule::Event, schedule::Schedule, world::SpacecraftId};
use apsis_viewer::recording::Recording;
use hifitime::Unit;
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
    let kind = DetectorKind::Eclipse { body: 399, shadow: apsis_core::event::Shadow::Umbra };
    s.physics.detectors.push(DetectorTerm { name: "umbra".into(), kind });
    let mut state = p.tracks[0][0].orbit;
    p.events.extend((0..2000).map(|k| {
        state.epoch = start + (f64::from(k) + 0.5) * 43.0 * Unit::Second;
        let spacecraft = SpacecraftId(0);
        apsis_sim::run::StateEvent {
            spacecraft,
            detector: 0,
            rising: k % 2 == 1,
            state,
            other: None,
        }
    }));
    let out = Output { path: write(&s, &p, name), binary: false };
    Recording::read(name.into(), s, &out).expect("reads")
}
