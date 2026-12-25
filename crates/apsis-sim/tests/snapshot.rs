//! Snapshots of a run (ADR 0019): restore is bit-identical, and nothing wrong is ever accepted.

use apsis_core::control::{Command, ControlState};
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, FiniteBurn, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::run::{Held, Plan, Run, RunCheckpoint};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::snapshot::{SnapshotError, VERSION, read, write};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix6, Vector3};
use sha2::{Digest, Sha256};
use std::iter::from_fn;

const MU: f64 = 3.986004418e14;
const DRY: f64 = 800.0;

fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + s * Unit::Second
}

/// Radius `r` m at `k` times circular speed, inclination `deg`, velocity perpendicular to the radius.
fn orbit(r: f64, k: f64, deg: f64) -> State {
    let (v, i) = (k * (MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: at(0.0), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

/// The world of tests/run.rs with 200 kg propellant each and the 300 s burn of tests/burn.rs on spacecraft 0.
fn plan(dry: f64, burn_start: Epoch) -> Plan {
    let orbits = [orbit(6.878e6, 1.005, 51.6), orbit(26.56e6, 1.0, 55.0), orbit(7e6, 1.3, 63.4)];
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let config = [dry, DRY, DRY].map(|dry_mass| SpacecraftConfig {
        name: "s".into(),
        dry_mass,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    });
    let spacecraft = orbits.map(|orbit| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    let burn = FiniteBurn { start: burn_start, duration: 300 * Unit::Second, thrust };
    Plan {
        world: World::new(config.to_vec().into(), WorldState { spacecraft: spacecraft.to_vec() })
            .expect("equal lengths"),
        end: at(1500.0),
        output: 60 * Unit::Second,
        schedule: Schedule::new(vec![Event::Burn(SpacecraftId(0), burn)]),
    }
}

fn base() -> Plan {
    plan(DRY, at(600.5))
}

/// The forces description: the gravitational parameters the forces are built from.
fn mus() -> Vec<f64> {
    vec![MU; 3]
}

fn forces() -> Vec<Vec<Box<dyn ForceModel>>> {
    mus().into_iter().map(|mu| vec![Box::new(PointMass { mu }) as Box<dyn ForceModel>]).collect()
}

/// The samples and the final state as Debug text, which prints floats exactly and tells -0.0 from 0.0.
fn drain(mut run: Run) -> Vec<String> {
    let mut states: Vec<_> = from_fn(|| run.next_sample().expect("propagates").cloned()).collect();
    states.push(run.finish().expect("propagates").state().clone());
    states.iter().map(|s| format!("{s:?}")).collect()
}

fn checkpoints() -> Vec<RunCheckpoint> {
    let f = forces();
    let mut run = Run::new(base(), &f, &[], &[]).expect("valid plan");
    let mut all = vec![run.checkpoint()];
    while run.next_sample().expect("propagates").is_some() {
        all.push(run.checkpoint());
    }
    all
}

fn covariance() -> Covariance {
    Covariance::new(&(Matrix6::identity() * 2.5)).expect("positive definite")
}

fn snapshot(cp: &RunCheckpoint) -> Vec<u8> {
    let mut out = vec![];
    write(&mut out, &base(), &mus(), cp).expect("writes to memory");
    out
}

/// The snapshot at 720 s, inside the burn (600.5 s to 900.5 s), so it holds the burn's stop.
fn mid_burn() -> Vec<u8> {
    let cp = checkpoints().swap_remove(12);
    assert!(cp.spacecraft[0].burn_stop.is_some(), "sample 12 is inside the burn");
    snapshot(&cp)
}

fn rejection(bytes: &[u8]) -> SnapshotError {
    read(bytes, &base(), &mus()).expect_err("must be rejected")
}

/// `bytes` with the version set to `v` and the 32-byte trailer recomputed over the changed bytes.
fn with_version(bytes: &[u8], v: u16) -> Vec<u8> {
    let mut b = bytes.to_vec();
    b[8..10].copy_from_slice(&v.to_le_bytes());
    b.truncate(b.len() - 32);
    b.extend_from_slice(&Sha256::digest(&b));
    b
}

#[test]
fn restore_after_every_sample_is_bit_identical_to_the_uninterrupted_run() {
    let f = forces();
    let want = drain(Run::new(base(), &f, &[], &[]).expect("valid plan"));
    for (k, cp) in checkpoints().into_iter().enumerate() {
        let back = read(&snapshot(&cp)[..], &base(), &mus()).expect("own snapshot reads");
        assert_eq!(back, cp, "checkpoint {k}");
        let mut with = cp.clone();
        with.world.spacecraft[1].covariance = Some(covariance());
        assert_eq!(read(&snapshot(&with)[..], &base(), &mus()).expect("reads"), with, "{k}");
        let rest = drain(Run::resume(base(), &f, &[], &[], back).expect("valid checkpoint"));
        assert_eq!(rest, want[k..], "resumed from {k}");
    }
}

#[test]
fn one_flipped_bit_is_rejected_by_its_region_and_every_cut_and_extension_is_rejected() {
    let bytes = mid_burn();
    for i in 0..bytes.len() {
        for bit in 0..8 {
            let mut b = bytes.clone();
            b[i] ^= 1 << bit;
            let got = rejection(&b);
            let ok = match i {
                0..8 => matches!(got, SnapshotError::NotSnapshot),
                8..10 => matches!(got, SnapshotError::UnsupportedVersion(v)
                    if v == u16::from_le_bytes([b[8], b[9]])),
                _ => matches!(got, SnapshotError::Corrupt),
            };
            assert!(ok, "byte {i} bit {bit}: {got:?}");
        }
    }
    // Includes the empty input and 41 bytes, one short of the header.
    for len in 0..bytes.len() {
        assert!(read(&bytes[..len], &base(), &mus()).is_err(), "truncated to {len}");
    }
    assert!(matches!(rejection(&[&bytes[..], &[0]].concat()), SnapshotError::Corrupt));
}

#[test]
fn bytes_are_deterministic_and_another_version_with_a_valid_trailer_is_unsupported() {
    let bytes = mid_burn();
    assert_eq!(bytes, mid_burn());
    assert!(bytes.starts_with(b"APSISSNP"));
    assert_eq!(bytes[8..10], VERSION.to_le_bytes());
    assert_eq!(with_version(&bytes, VERSION), bytes, "the helper changes only the version");
    for v in [0, VERSION + 1, 65535] {
        let got = rejection(&with_version(&bytes, v));
        assert!(matches!(got, SnapshotError::UnsupportedVersion(w) if w == v), "{v}: {got:?}");
    }
}

#[test]
fn a_changed_plan_or_forces_is_a_plan_mismatch_and_the_right_plan_still_reads() {
    let bytes = mid_burn();
    let cases = [
        ("burn start", plan(DRY, at(600.5) + Unit::Nanosecond), mus()),
        ("end", Plan { end: at(1560.0), ..base() }, mus()),
        ("output", Plan { output: 30 * Unit::Second, ..base() }, mus()),
        ("dry mass", plan(DRY + 1.0, at(600.5)), mus()),
        ("forces", base(), vec![MU, f64::from_bits(MU.to_bits() + 1), MU]),
    ];
    for (what, other, forces) in cases {
        let got = read(&bytes[..], &other, &forces).expect_err("another plan");
        assert!(matches!(got, SnapshotError::PlanMismatch), "{what}: {got:?}");
    }
    assert!(read(&bytes[..], &base(), &mus()).is_ok());
}

#[test]
fn a_controllers_sample_and_state_round_trip_bit_for_bit() {
    let state = ControlState {
        momentum: [0.1 + 0.2, -0.0, f64::MIN_POSITIVE, 4.0, -5.0, 6.0],
        propellant: 1.0 / 3.0,
        dumping: true,
    };
    let command = Command { torque: [-0.0; 6], on: [0.025_831_106; 12] };
    let mut cp = checkpoints().swap_remove(12);
    cp.world.spacecraft[1].control = Some(state);
    cp.spacecraft[1].control = Some(Held { next: 7, command, state, error: Some(1e-300) });
    let bytes = snapshot(&cp);
    let back = read(&bytes[..], &base(), &mus()).expect("own snapshot reads");
    assert_eq!(back, cp);
    // `==` holds -0.0 equal to 0.0; the bytes do not.
    assert_eq!(snapshot(&back), bytes);
}

#[test]
fn version_22_is_written_and_versions_1_to_21_are_refused() {
    assert_eq!(VERSION, 22);
    for v in 1..22 {
        let got = rejection(&with_version(&mid_burn(), v));
        assert!(matches!(got, SnapshotError::UnsupportedVersion(w) if w == v), "{v}: {got:?}");
    }
}

/// Spacecraft 0's propellant, bit patterns, at each remaining sample and in the final world.
fn propellant_bits(mut run: Run) -> Vec<u64> {
    let sample = |run: &mut Run| run.next_sample().expect("propagates").map(|w| w.spacecraft[0]);
    let mut bits: Vec<_> =
        from_fn(|| sample(&mut run)).map(|s| s.propellant_mass.to_bits()).collect();
    bits.push(run.finish().expect("propagates").state().spacecraft[0].propellant_mass.to_bits());
    bits
}

#[test]
fn resume_from_three_samples_in_the_burn_gives_the_same_propellant_in_memory_and_from_a_file() {
    let f = forces();
    let want = propellant_bits(Run::new(base(), &f, &[], &[]).expect("valid plan"));
    let all = checkpoints();
    // Checkpoint k follows sample k - 1: samples 11, 13 and 15 (660 s, 780 s, 900 s) are inside the burn.
    for k in [12, 14, 16] {
        let cp = all[k].clone();
        assert!(f64::from_bits(want[k - 1]) < 200.0, "sample {} is in the burn", k - 1);
        assert_eq!(cp.world.spacecraft[0].propellant_mass.to_bits(), want[k - 1]);
        let from_file = read(&snapshot(&cp)[..], &base(), &mus()).expect("own snapshot reads");
        for from in [cp, from_file] {
            let rest =
                propellant_bits(Run::resume(base(), &f, &[], &[], from).expect("valid checkpoint"));
            assert_eq!(rest, want[k..], "resumed at {k}");
        }
    }
}
