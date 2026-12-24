//! A run's files (ADR 0022): tracks read back as written, and the two refusals.

use apsis_core::state::CartesianState;
use apsis_io::record::{Output, Product, RecordError, read_events, read_track, write_tracks};
use apsis_io::scenario::{self, Format, Scenario};
use apsis_io::trajectory::TrajectoryError;
use apsis_sim::world::SpacecraftState;
use std::{fs, io::ErrorKind, path::PathBuf};

const SCENARIO: &str = "schema = 2\nepoch_utc = \"2025-06-01T12:00:00Z\"\nduration_s = 2.0\n\
    output_step_s = 1.0\nframe_orientation = 1\nforces = [\"point_mass\"]\n\
    central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }\n\
    integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 1000 }\n\
    [[spacecraft]]\nname = \"s\"\ndry_mass_kg = 1.0\npropellant_mass_kg = 0.5\n\
    initial_state.cartesian = { position_m = [7.0e6, 0.0, 0.0], velocity_m_s = [0.0, 7.5e3, 0.0] }\n";

fn scenario() -> Scenario {
    scenario::parse(SCENARIO, Format::Toml).expect("loads")
}

fn output(file: &str, binary: bool) -> Output {
    Output { path: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(file), binary }
}

/// Writes two samples of `s`, the scenario's state and one moved from it, and reads its track back.
fn round_trip(out: &Output) -> (Vec<SpacecraftState>, Vec<SpacecraftState>) {
    let s = scenario();
    let first = s.plan.world.state().spacecraft[0];
    let orbit = CartesianState { position: [1.0, -2.5, 0.125].into(), ..first.orbit };
    let track = vec![first, SpacecraftState { orbit, ..first }];
    let tracks = vec![track.clone()];
    let p = Product { tracks, events: vec![], violations: vec![], least: vec![], changes: vec![] };
    write_tracks(out, &s, &p).expect("writes");
    let file = out.path.with_extension(if out.binary { "s.bin" } else { "s.csv" });
    (track, read_track(out, &file).expect("reads"))
}

#[test]
fn csv_tracks_read_back_as_written() {
    let out = output("record_csv.csv", false);
    let (written, read) = round_trip(&out);
    assert_eq!(read, written);
    // The layout of ADR 0010 and 0024.
    let text = fs::read_to_string(out.path.with_extension("s.csv")).expect("named after --out");
    let mut lines = text.lines();
    assert_eq!(lines.next(), Some("# apsis-trajectory 3 399 1"));
    assert_eq!(lines.next(), Some("et_ns,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,propellant_kg"));
    assert!(lines.next().is_some_and(|row| row.ends_with(",7000000.0,0.0,0.0,0.0,7500.0,0.0,0.5")));
}

#[test]
fn binary_tracks_read_back_as_written() {
    let (written, read) = round_trip(&output("record_bin.csv", true));
    assert_eq!(read, written);
}

#[test]
fn a_missing_file_is_the_error_that_names_it() {
    let out = output("record_missing.csv", false);
    let path = out.path.with_extension("absent.csv");
    let error = read_track(&out, &path).expect_err("no such file");
    assert_eq!(error.to_string(), path.display().to_string());
    let RecordError::File { source: TrajectoryError::Io(cause), .. } = error else {
        panic!("{error:?}");
    };
    assert_eq!(cause.kind(), ErrorKind::NotFound);
}

#[test]
fn an_unknown_spacecraft_name_is_refused() {
    let path = output("record_ghost.events.csv", false).path;
    let text = "# apsis-events 2 399 1\n\
        et_ns,spacecraft,other,detector,rising,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n\
        0,ghost,,umbra,true,0.0,0.0,0.0,0.0,0.0,0.0\n";
    fs::write(&path, text).expect("writes");
    let error = read_events(&scenario(), &path).expect_err("no such spacecraft");
    let RecordError::File { source: TrajectoryError::UnknownName(name), .. } = error else {
        panic!("{error:?}");
    };
    assert_eq!(name, "ghost");
}
