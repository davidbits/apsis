//! The simulated world: immutable configuration and mutable state per spacecraft (ADR 0013).

use apsis_core::atmosphere::DragArea;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::estimate::Covariance;
use apsis_core::propagator::Integrator;
use apsis_core::radiation::RadiationArea;
use apsis_core::state::CartesianState;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Index of a spacecraft in [`World::config`] and [`WorldState::spacecraft`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct SpacecraftId(pub u32);

/// Fixed properties of a spacecraft for a run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpacecraftConfig {
    /// Display name.
    pub name: String,
    /// Dry mass, kg.
    pub dry_mass: f64,
    /// What the spacecraft presents to the atmosphere; `None` when no drag force acts on it (ADR 0027).
    pub drag: Option<DragArea>,
    /// What the spacecraft presents to sunlight; `None` when no radiation pressure acts on it (ADR 0028).
    pub radiation: Option<RadiationArea>,
    /// Integration method and limits for this spacecraft's track.
    pub integrator: Integrator,
    /// Dry inertia and its growth with propellant; `None`: no attitude is integrated (ADR 0049).
    pub mass_properties: Option<MassProperties>,
}

/// Changing state of a spacecraft.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpacecraftState {
    /// Orbit, with its own frame and epoch.
    pub orbit: CartesianState,
    /// Propellant mass, kg.
    pub propellant_mass: f64,
    /// Covariance of the state in the orbit's frame at its epoch; `None` when the spacecraft carries none.
    pub covariance: Option<Covariance>,
    /// Body to frame and the body's rate in body axes, rad/s, at the state's epoch; `None` without mass properties.
    pub attitude: Option<Attitude>,
}

/// The whole mutable world: the snapshot.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WorldState {
    /// One state per configuration, in id order.
    pub spacecraft: Vec<SpacecraftState>,
}

/// Why a [`World`] could not be built.
#[derive(Debug, PartialEq, thiserror::Error)]
pub enum WorldError {
    /// Configuration and state counts differ.
    #[error("configuration and state lengths differ")]
    LengthMismatch,
    /// A spacecraft has mass properties without an attitude, or an attitude without mass properties.
    #[error("a spacecraft has mass properties without an attitude, or the reverse")]
    Attitude,
}

/// Shared configuration and own state; `clone` is the fork.
#[derive(Clone, Debug, Serialize)]
pub struct World {
    config: Arc<[SpacecraftConfig]>,
    state: WorldState,
}

impl World {
    /// Pairs `config` with `state`, one entry each per spacecraft.
    pub fn new(config: Arc<[SpacecraftConfig]>, state: WorldState) -> Result<Self, WorldError> {
        if config.len() != state.spacecraft.len() {
            return Err(WorldError::LengthMismatch);
        }
        let paired = config.iter().zip(&state.spacecraft);
        if paired.into_iter().any(|(c, s)| c.mass_properties.is_some() != s.attitude.is_some()) {
            return Err(WorldError::Attitude);
        }
        Ok(Self { config, state })
    }

    /// The configuration, shared by every clone.
    #[must_use]
    pub fn config(&self) -> &Arc<[SpacecraftConfig]> {
        &self.config
    }

    /// The mutable state, read-only.
    #[must_use]
    pub fn state(&self) -> &WorldState {
        &self.state
    }

    /// The state of spacecraft `id`, or `None` past the end.
    pub fn spacecraft_mut(&mut self, id: SpacecraftId) -> Option<&mut SpacecraftState> {
        self.state.spacecraft.get_mut(id.0 as usize)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix3, UnitQuaternion, Vector3};
    use {apsis_core::frame::FrameId, apsis_core::propagator::Method, hifitime::Epoch};

    fn world(n: usize) -> World {
        let (epoch, frame, v) = (Epoch::from_et_seconds(0.0), FrameId::EARTH_J2000, [0.0; 3]);
        let orbit = CartesianState { epoch, frame, position: v.into(), velocity: v.into() };
        let spacecraft =
            vec![
                SpacecraftState { orbit, propellant_mass: 1.0, covariance: None, attitude: None };
                n
            ];
        let config = (0..n).map(|_| SpacecraftConfig {
            name: "s".into(),
            dry_mass: 1.0,
            drag: None,
            radiation: None,
            integrator: Integrator { method: Method::Rk4 { step: 1.0 }, max_steps: 1 },
            mass_properties: None,
        });
        World::new(config.collect(), WorldState { spacecraft }).unwrap()
    }

    #[test]
    fn new_requires_equal_lengths() {
        let (w, empty) = (world(2), WorldState { spacecraft: vec![] });
        let err = World::new(w.config().clone(), empty.clone()).err();
        assert_eq!(err, Some(WorldError::LengthMismatch));
        assert!(World::new(Arc::from([]), empty).is_ok());
    }

    #[test]
    fn new_requires_mass_properties_and_attitude_together() {
        let (w, i) = (world(1), Matrix3::identity());
        let props = Some(MassProperties::new(i, i).unwrap());
        let attitude =
            Some(Attitude { orientation: UnitQuaternion::identity(), rate: Vector3::zeros() });
        let pair = |mass_properties, attitude| {
            let config = [SpacecraftConfig { mass_properties, ..w.config()[0].clone() }];
            let state = WorldState {
                spacecraft: vec![SpacecraftState { attitude, ..w.state().spacecraft[0] }],
            };
            World::new(Arc::new(config), state).err()
        };
        assert_eq!(pair(props, None), Some(WorldError::Attitude));
        assert_eq!(pair(None, attitude), Some(WorldError::Attitude));
        assert_eq!(pair(props, attitude), None);
        assert_eq!(pair(None, None), None);
        let two = WorldState {
            spacecraft: vec![SpacecraftState { attitude, ..w.state().spacecraft[0] }; 2],
        };
        assert_eq!(World::new(w.config().clone(), two).err(), Some(WorldError::LengthMismatch));
    }

    #[test]
    fn spacecraft_mut_changes_only_that_state() {
        let mut w = world(2);
        let before = w.state().clone();
        w.spacecraft_mut(SpacecraftId(1)).unwrap().propellant_mass = 5.0;
        let (a, b) = (&before.spacecraft, &w.state().spacecraft);
        assert_eq!((a[0], b[1]), (b[0], SpacecraftState { propellant_mass: 5.0, ..a[1] }));
        assert_ne!(a[1], b[1]);
        assert!(w.spacecraft_mut(SpacecraftId(2)).is_none());
    }

    #[test]
    fn clone_shares_config_and_state_change_leaves_original() {
        let w = world(2);
        let mut f = w.clone();
        f.spacecraft_mut(SpacecraftId(0)).unwrap().propellant_mass = 5.0;
        assert!(Arc::ptr_eq(w.config(), f.config()));
        assert_ne!(w.state(), f.state());
        assert_eq!(w.state(), world(2).state());
    }
}
