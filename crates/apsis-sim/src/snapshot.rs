//! Snapshot of a run in progress: one `RunCheckpoint` in a versioned, checksummed file (ADR 0019).
use crate::run::{Plan, RunCheckpoint};
use serde::Serialize;
use sha2::{Digest, Sha256};
use std::io::{self, Read, Write};

const MAGIC: &[u8] = b"APSISSNP";
const HEADER: usize = 42;

/// Format version; any change to an encoded type bumps it, and a reader reads exactly this one.
pub const VERSION: u16 = 22;

/// Why a snapshot could not be written or read.
#[derive(Debug, thiserror::Error)]
pub enum SnapshotError {
    /// The reader or writer failed.
    #[error(transparent)]
    Io(#[from] io::Error),
    /// The body did not encode, or did not decode although its checksum matched.
    #[error(transparent)]
    Encoding(#[from] postcard::Error),
    /// The file does not start with the snapshot magic.
    #[error("not an Apsis snapshot")]
    NotSnapshot,
    /// The file has another format version.
    #[error("unsupported snapshot version {0}")]
    UnsupportedVersion(u16),
    /// The checksum does not match, or bytes are missing or left over.
    #[error("corrupt snapshot")]
    Corrupt,
    /// The snapshot was taken under another plan or other forces.
    #[error("the snapshot belongs to another plan or other forces")]
    PlanMismatch,
}

/// Writes `at`, a checkpoint of a run of `plan` under the forces that `forces` describes.
pub fn write(
    mut out: impl Write,
    plan: &Plan,
    forces: &impl Serialize,
    at: &RunCheckpoint,
) -> Result<(), SnapshotError> {
    let mut buf = [MAGIC, &VERSION.to_le_bytes(), &digest(plan, forces)?].concat();
    buf.extend(postcard::to_allocvec(at)?);
    buf.extend(Sha256::digest(&buf));
    Ok(out.write_all(&buf)?)
}

/// Reads a checkpoint written for the same `plan` and `forces`, to give to `Run::resume`.
pub fn read(
    mut input: impl Read,
    plan: &Plan,
    forces: &impl Serialize,
) -> Result<RunCheckpoint, SnapshotError> {
    let mut bytes = vec![];
    input.read_to_end(&mut bytes)?;
    if !bytes.starts_with(MAGIC) {
        return Err(SnapshotError::NotSnapshot);
    }
    let version = bytes.get(8..10).ok_or(SnapshotError::Corrupt)?;
    let version = u16::from_le_bytes([version[0], version[1]]);
    if version != VERSION {
        return Err(SnapshotError::UnsupportedVersion(version));
    }
    let (signed, trailer) = bytes.split_at(bytes.len().saturating_sub(32));
    if *Sha256::digest(signed) != *trailer {
        return Err(SnapshotError::Corrupt);
    }
    let (header, body) = signed.split_at_checked(HEADER).ok_or(SnapshotError::Corrupt)?;
    if header[10..] != digest(plan, forces)? {
        return Err(SnapshotError::PlanMismatch);
    }
    let (at, rest) = postcard::take_from_bytes(body)?;
    if rest.is_empty() { Ok(at) } else { Err(SnapshotError::Corrupt) }
}

/// SHA-256 of the postcard bytes of `plan` and `forces`, the digest a snapshot writes.
pub fn digest(plan: &Plan, forces: &impl Serialize) -> Result<[u8; 32], postcard::Error> {
    Ok(Sha256::digest(postcard::to_allocvec(&(plan, forces))?).into())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::run::Run;
    use crate::schedule::Schedule;
    use crate::world::{Phase, SpacecraftConfig, SpacecraftState, World, WorldState};
    use apsis_core::force::{ForceModel, PointMass};
    use apsis_core::frame::FrameId;
    use apsis_core::propagator::{Integrator, Method};
    use apsis_core::state::CartesianState;
    use hifitime::{Epoch, Unit};

    // A failure means the encoding changed: `VERSION` and this literal change together.
    #[test]
    fn the_bytes_of_a_fixed_snapshot_are_pinned() {
        let epoch = Epoch::from_et_seconds(1e8);
        let orbit = CartesianState {
            epoch,
            frame: FrameId::EARTH_J2000,
            position: [7e6, 0.0, 0.0].into(),
            velocity: [0.0, 7546.0, 0.0].into(),
        };
        let integrator =
            Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 1000 };
        let config = [SpacecraftConfig {
            name: "s".into(),
            dry_mass: 800.0,
            drag: None,
            radiation: None,
            integrator,
            mass_properties: None,
            subsystems: None,
            control: None,
            vehicle: None,
        }];
        let state = WorldState {
            spacecraft: vec![SpacecraftState {
                orbit,
                propellant_mass: 200.0,
                covariance: None,
                attitude: None,
                subsystems: None,
                control: None,
                phase: Phase::Free,
            }],
        };
        let plan = Plan {
            world: World::new(config.to_vec().into(), state).expect("equal lengths"),
            end: epoch + 600 * Unit::Second,
            output: 60 * Unit::Second,
            schedule: Schedule::new(vec![]),
        };
        let forces: Vec<Vec<Box<dyn ForceModel>>> =
            vec![vec![Box::new(PointMass { mu: 3.986e14 })]];
        let run = Run::new(plan.clone(), &forces, &[], &[]).expect("valid plan");
        let mut bytes = vec![];
        write(&mut bytes, &plan, &vec![3.986e14], &run.checkpoint()).expect("writes to memory");
        assert_eq!(bytes, PINNED);
    }

    const PINNED: [u8; 305] = [
        65, 80, 83, 73, 83, 83, 78, 80, 22, 0, 6, 34, 223, 94, 159, 116, 179, 92, 24, 84, 28, 12,
        255, 170, 99, 200, 70, 111, 183, 117, 255, 117, 99, 239, 97, 5, 42, 137, 180, 160, 200,
        226, 1, 22, 50, 48, 48, 51, 45, 48, 51, 45, 48, 51, 84, 50, 49, 58, 52, 54, 58, 52, 48, 32,
        69, 84, 158, 6, 2, 0, 0, 0, 0, 240, 179, 90, 65, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 122, 189, 64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 105, 64, 0, 0, 0, 0, 0, 1, 22, 50, 48, 48, 51, 45, 48, 51, 45, 48, 51, 84, 50, 49,
        58, 52, 54, 58, 52, 48, 32, 69, 84, 158, 6, 2, 0, 0, 0, 0, 0, 64, 143, 64, 0, 0, 0, 0, 0,
        22, 50, 48, 48, 51, 45, 48, 51, 45, 48, 51, 84, 50, 49, 58, 53, 54, 58, 52, 48, 32, 69, 84,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 240, 179, 90, 65, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 122, 189, 64, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 105, 64, 0, 0, 0, 0, 108, 243, 21, 13,
        122, 219, 122, 164, 145, 152, 165, 74, 135, 147, 75, 132, 51, 116, 82, 237, 188, 6, 180,
        71, 215, 32, 147, 89, 154, 50, 110, 66,
    ];
}
