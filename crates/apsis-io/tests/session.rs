//! The session record (ADR 0040): one spacecraft under point-mass gravity, a plan of 1500 s.

use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::filter::{Measurement, Observation};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_io::scenario::{Format, Scenario, parse};
use apsis_io::session::{Frame, Recorder, read};
use apsis_sim::schedule::Event;
use apsis_sim::snapshot::{SnapshotError, digest};
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::SpacecraftId;
use hifitime::Unit;
use nalgebra::Matrix6;

fn scenario() -> Scenario {
    parse(include_str!("../../../scenarios/leo-24h.toml"), Format::Toml).expect("valid")
}

fn inputs(s: &Scenario) -> [Input; 5] {
    let orbit = s.plan.world.state().spacecraft[0].orbit;
    let covariance = Covariance::new(&Matrix6::identity()).expect("positive definite");
    let estimate = EstimatedState { state: orbit, covariance, provenance: Provenance::Given };
    let epoch = orbit.epoch + 1000 * Unit::Second;
    let maneuver = ImpulsiveManeuver { epoch, delta_v: [1.0, 5.0, -4.0].into(), axes: Axes::Rtn };
    let measurement = Measurement::Position { r: orbit.position, sigma: 10.0 };
    let observation = Observation { epoch, frame: orbit.frame, measurement };
    let filed = s.plan.schedule.events()[0];
    [
        Input::Estimate(SpacecraftId(0), estimate),
        Input::Schedule(Event::Maneuver(SpacecraftId(0), maneuver)),
        Input::Cancel(filed),
        Input::Cancel(filed),
        Input::Observe(SpacecraftId(0), observation),
    ]
}

fn fold(s: &Scenario, inputs: impl IntoIterator<Item = Input>) -> Vec<Frame> {
    let mut twin = Twin::new(s.plan.clone(), &s.forces, &s.detectors, &s.pairs, &[]);
    let mut digest_of =
        |i| twin.apply(&i).ok().map(|()| digest(twin.plan(), &s.physics).expect("serialises"));
    inputs.into_iter().map(|i| (i.clone(), digest_of(i))).collect()
}

fn recorded(s: &Scenario) -> Vec<Frame> {
    fold(s, inputs(s))
}

fn write(s: &Scenario, frames: &[Frame]) -> Vec<u8> {
    let mut bytes = vec![];
    let mut recorder = Recorder::new(&mut bytes, &s.plan, &s.physics).expect("writes to memory");
    for (input, plan) in frames {
        recorder.append(input, *plan).expect("writes to memory");
    }
    bytes
}

fn load(s: &Scenario, bytes: &[u8]) -> Result<Vec<Frame>, SnapshotError> {
    read(bytes, &s.plan, &s.physics)
}

#[test]
fn frames_of_every_input_variant_with_and_without_a_digest_read_back_equal() {
    let s = scenario();
    let frames: Vec<Frame> =
        inputs(&s).into_iter().zip([Some([7; 32]), None, Some([8; 32]), None, None]).collect();
    assert_eq!(load(&s, &write(&s, &frames)).expect("reads"), frames);
    assert_eq!(load(&s, &write(&s, &[])).expect("reads"), []);
}

#[test]
fn a_record_is_refused_by_its_magic_version_plan_and_physics() {
    let s = scenario();
    let bytes = write(&s, &recorded(&s));
    let [mut magic, mut version] = [bytes.clone(), bytes.clone()];
    (magic[0], version[8]) = (b'X', 99);
    let other = Scenario {
        plan: apsis_sim::run::Plan { output: 30 * Unit::Second, ..s.plan.clone() },
        ..scenario()
    };
    assert!(matches!(load(&s, &magic), Err(SnapshotError::NotSnapshot)));
    assert!(matches!(load(&s, &version), Err(SnapshotError::UnsupportedVersion(_))));
    assert!(matches!(load(&other, &bytes), Err(SnapshotError::PlanMismatch)));
    assert!(matches!(read(&bytes[..], &s.plan, &0.0), Err(SnapshotError::PlanMismatch)));
}

#[test]
fn a_record_cut_inside_its_last_frame_is_corrupt_and_at_a_boundary_reads_the_rest() {
    let (s, frames) = (scenario(), recorded(&scenario()));
    let (full, before) = (write(&s, &frames), write(&s, &frames[..4]));
    assert_eq!(load(&s, &before).expect("reads"), frames[..4]);
    for cut in before.len() + 1..full.len() {
        assert!(matches!(load(&s, &full[..cut]), Err(SnapshotError::Corrupt)), "cut at {cut}");
    }
}

#[test]
fn a_frame_with_bytes_after_its_input_or_that_does_not_decode_is_corrupt() {
    let s = scenario();
    let mut extra = write(&s, &recorded(&s)[1..2]);
    extra[42] += 1;
    extra.push(0);
    let mut garbage = write(&s, &[]);
    garbage.extend([1, 0, 0, 0, 0xff]);
    for bytes in [extra, garbage] {
        assert!(matches!(load(&s, &bytes), Err(SnapshotError::Corrupt)));
    }
}

#[test]
fn the_same_inputs_written_twice_give_the_same_bytes() {
    let s = scenario();
    assert_eq!(write(&s, &recorded(&s)), write(&s, &recorded(&s)));
}

#[test]
fn folding_a_record_through_a_new_twin_reproduces_every_digest() {
    let s = scenario();
    let frames = load(&s, &write(&s, &recorded(&s))).expect("reads");
    assert_eq!(frames.iter().filter(|(_, d)| d.is_none()).count(), 2);
    assert_eq!(fold(&s, frames.iter().map(|f| f.0.clone())), frames);
}
