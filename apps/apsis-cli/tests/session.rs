//! `apsis replay --session` (ADR 0040): a recorded twin session is folded through a new twin and every digest compared.

use apsis_core::{estimate::*, maneuver::*};
use apsis_io::scenario::{self, Scenario};
use apsis_io::session::{Frame, Recorder};
use apsis_sim::{schedule::Event, snapshot::digest, twin::Input, twin::Twin, world::SpacecraftId};
use hifitime::Unit;
use nalgebra::Matrix6;
use std::{fs, path::Path, process::Command};

const POWER: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-power.toml");
const LEO: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-24h.toml");
type Edit = fn(&mut Vec<Frame>);

/// An accepted estimate, a cancel, the same cancel again, then a schedule. The cancels are of the first filed event,
/// so the second is refused; with none filed both are.
fn recorded(s: &Scenario) -> Vec<Frame> {
    let orbit = s.plan.world.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let (id, delta_v) = (SpacecraftId(0), [1.0, 5.0, -4.0].into());
    let epoch = orbit.epoch + 1000 * Unit::Second;
    let burn = Event::Maneuver(id, ImpulsiveManeuver { epoch, delta_v, axes: Axes::Rtn });
    let filed = Input::Cancel(*s.plan.schedule.events().first().unwrap_or(&burn));
    let twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &s.process_noise);
    let mut twin = twin.with_environment(&s.environment);
    let mut plan_after =
        |i| twin.apply(&i).ok().map(|()| digest(twin.plan(), &s.physics).expect("serialises"));
    let estimate = EstimatedState { state: orbit, covariance, provenance: Provenance::Given };
    [Input::Estimate(id, estimate), filed.clone(), filed, Input::Schedule(burn)]
        .into_iter()
        .map(|i| (i.clone(), plan_after(i)))
        .collect()
}

/// Records the session of the scenario at `on` with `edit` applied and `cut` bytes cut off its end; returns its file.
fn record(name: &str, on: &str, edit: Edit, cut: usize) -> String {
    let s = scenario::load(Path::new(on)).expect("loads");
    let file = format!("{}/{name}.rec", env!("CARGO_TARGET_TMPDIR"));
    let mut frames = recorded(&s);
    edit(&mut frames);
    let mut bytes = vec![];
    let mut recorder = Recorder::new(&mut bytes, &s.plan, &s.physics).expect("writes the header");
    frames.iter().try_for_each(|(i, d)| recorder.append(i, *d)).expect("writes the frames");
    fs::write(&file, &bytes[..bytes.len() - cut]).expect("writes");
    file
}

/// Records leo-24h's session with `edit` applied and `cut` bytes cut off its end, replays it against `scenario`.
fn replay(name: &str, scenario: &str, edit: Edit, cut: usize) -> (i32, String) {
    run(&["replay", scenario, "--session", &record(name, LEO, edit, cut)])
}

fn run(words: &[&str]) -> (i32, String) {
    let o = Command::new(env!("CARGO_BIN_EXE_apsis")).args(words).output().expect("run apsis");
    let text = String::from_utf8([o.stdout, o.stderr].concat()).expect("utf-8");
    (o.status.code().expect("exits"), text)
}

#[test]
fn a_record_replays_with_exit_0_and_its_counts() {
    let (code, out) = replay("ok", LEO, |_| (), 0);
    assert!(code == 0 && out.ends_with(" 4 inputs, 1 refused\n"), "{out}");
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_record_on_a_scenario_with_subsystems_replays_twice_to_the_same_bytes() {
    let file = record("power", POWER, |_| (), 0);
    let replayed = || run(&["replay", POWER, "--session", &file]);
    let (code, out) = replayed();
    assert!(code == 0 && out.ends_with(" 4 inputs, 2 refused\n"), "{out}");
    assert_eq!(replayed(), (code, out));
}

#[test]
fn a_digest_that_differs_fails_at_its_index() {
    let tampered: [(usize, Edit); 3] =
        [(3, |f| f[3].1 = Some([0; 32])), (2, |f| f[2].1 = f[1].1), (0, |f| f[0].1 = None)];
    for (k, edit) in tampered {
        let (code, out) = replay("tampered", LEO, edit, 0);
        let want = format!("tampered.rec differs at input {k}");
        assert!(code == 1 && out.contains(&want), "{k}: {out}");
    }
}

#[test]
fn a_record_against_an_edited_scenario_is_a_mismatch() -> anyhow::Result<()> {
    let edited = format!("{}/leo.toml", env!("CARGO_TARGET_TMPDIR"));
    fs::write(&edited, fs::read_to_string(LEO)?.replace("86400.0", "43200.0"))?;
    let (code, out) = replay("edited", &edited, |_| (), 0);
    assert!(code == 1 && out.contains("edited.rec") && out.contains("another plan"), "{out}");
    Ok(())
}

#[test]
fn a_torn_record_fails_naming_the_file() {
    let (code, out) = replay("torn", LEO, |_| (), 1);
    assert!(code == 1 && out.contains("torn.rec") && out.contains("corrupt"), "{out}");
}

#[test]
fn record_with_session_and_neither_are_usage_errors() {
    let cases = ["--record a.csv --session b.rec", "", "--session b.rec --from c.snp"];
    for extra in cases {
        let words: Vec<_> = ["replay", LEO].into_iter().chain(extra.split_whitespace()).collect();
        assert_eq!(run(&words).0, 2, "{extra}");
    }
}

#[test]
fn a_record_made_with_process_noise_replays_only_against_a_scenario_carrying_it()
-> anyhow::Result<()> {
    let noisy = format!("{}/noisy.toml", env!("CARGO_TARGET_TMPDIR"));
    let text = fs::read_to_string(LEO)?.replacen(
        "dry_mass_kg",
        "process_noise_m2_s3 = 1e-9\ndry_mass_kg",
        1,
    );
    fs::write(&noisy, text)?;
    let file = record("noise", &noisy, |_| (), 0);
    let (code, out) = run(&["replay", &noisy, "--session", &file]);
    assert!(code == 0 && out.ends_with(" 4 inputs, 1 refused\n"), "{out}");
    let (code, out) = run(&["replay", LEO, "--session", &file]);
    assert!(code == 1 && out.contains("noise.rec") && out.contains("another plan"), "{out}");
    Ok(())
}
