//! `leo-24h` run as `apsis run` does and written to files; it needs no dataset.

use apsis_io::record::{Output, Product, write_tracks};
use apsis_io::scenario;
use apsis_sim::run::Run;
use apsis_viewer::recording::Recording;
use std::path::{Path, PathBuf};

pub const LEO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");

/// Writes the run's files into a directory of the test's own, `name`, and returns its `--out` path.
pub fn run_files(name: &str) -> PathBuf {
    let s = scenario::load(Path::new(LEO)).expect("valid");
    let mut run = Run::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs).expect("starts");
    let mut track = vec![];
    while let Some(world) = run.next_sample().expect("runs") {
        track.push(world.spacecraft[0]);
    }
    let (events, violations, least, changes) = (vec![], vec![], vec![], vec![]);
    let product = Product { tracks: vec![track], events, violations, least, changes };
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&dir).expect("creates");
    let out = dir.join("leo.csv");
    write_tracks(&Output { path: out.clone(), binary: false }, &s, &product).expect("writes");
    out
}

/// The run, read back.
pub fn recording(name: &str) -> Recording {
    let out = Output { path: run_files(name), binary: false };
    let s = scenario::load(Path::new(LEO)).expect("valid");
    Recording::read(name.into(), s, &out).expect("reads")
}
