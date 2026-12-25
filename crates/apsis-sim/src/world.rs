//! The simulated world: immutable configuration and mutable state per spacecraft (ADR 0013).

use apsis_core::ascent::Vehicle;
use apsis_core::atmosphere::DragArea;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Control, ControlState};
use apsis_core::estimate::Covariance;
use apsis_core::propagator::Integrator;
use apsis_core::radiation::RadiationArea;
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{SubsystemState, Subsystems};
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
    /// Power, data, thermal and modes (ADR 0050); `None`: no subsystem is integrated.
    pub subsystems: Option<Subsystems>,
    /// Attitude control (ADR 0053); `None`: no controller. It needs mass properties.
    pub control: Option<Control>,
    /// The launch vehicle of which this craft is the stack (ADR 0051); `None`: it launches nothing.
    pub vehicle: Option<Vehicle>,
}

/// Where a craft is in a launch.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Phase {
    /// Flying on its own.
    Free,
    /// Part of the stack of this id.
    Attached(SpacecraftId),
    /// On the ground, after a fall.
    Impacted,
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
    /// Mode and the stored energy, data and temperature at the state's epoch; `None` without subsystems.
    pub subsystems: Option<SubsystemState>,
    /// Wheel momenta, thruster propellant and dumping at the state's epoch; `None` without a control.
    pub control: Option<ControlState>,
    /// Flying, part of a stack, or on the ground.
    pub phase: Phase,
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
    /// A spacecraft's subsystem state does not match its subsystems.
    #[error("a spacecraft's subsystem state does not match its subsystems")]
    Subsystems,
    /// A spacecraft has a control without mass properties, or only one of a control and its state.
    #[error(
        "a spacecraft has a control without mass properties, or only one of a control and its state"
    )]
    Control,
}

/// Whether the state has exactly the parts and a mode the subsystems declare.
fn matches(config: Option<&Subsystems>, state: Option<&SubsystemState>) -> bool {
    match (config, state) {
        (None, None) => true,
        (Some(c), Some(s)) => {
            usize::from(s.mode) < c.modes.len()
                && c.battery.is_some() == s.energy.is_some()
                && c.storage.is_some() == s.data.is_some()
                && c.thermal.is_some() == s.temperature.is_some()
        }
        _ => false,
    }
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
        let paired = || config.iter().zip(&state.spacecraft);
        if paired().any(|(c, s)| c.mass_properties.is_some() != s.attitude.is_some()) {
            return Err(WorldError::Attitude);
        }
        if paired().any(|(c, s)| !matches(c.subsystems.as_ref(), s.subsystems.as_ref())) {
            return Err(WorldError::Subsystems);
        }
        if paired().any(|(c, s)| {
            c.control.is_some() != s.control.is_some()
                || c.control.is_some() && c.mass_properties.is_none()
        }) {
            return Err(WorldError::Control);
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
    use apsis_core::control::{Law, Sensors, Target};
    use apsis_core::subsystem::{Battery, Mode, Storage, Thermal};
    use nalgebra::{Matrix3, UnitQuaternion, Vector3};
    use {apsis_core::frame::FrameId, apsis_core::propagator::Method, hifitime::Epoch};

    fn world(n: usize) -> World {
        let (epoch, frame, v) = (Epoch::from_et_seconds(0.0), FrameId::EARTH_J2000, [0.0; 3]);
        let orbit = CartesianState { epoch, frame, position: v.into(), velocity: v.into() };
        let spacecraft = vec![
            SpacecraftState {
                orbit,
                propellant_mass: 1.0,
                covariance: None,
                attitude: None,
                subsystems: None,
                control: None,
                phase: Phase::Free,
            };
            n
        ];
        let config = (0..n).map(|_| SpacecraftConfig {
            name: "s".into(),
            dry_mass: 1.0,
            drag: None,
            radiation: None,
            integrator: Integrator { method: Method::Rk4 { step: 1.0 }, max_steps: 1 },
            mass_properties: None,
            subsystems: None,
            control: None,
            vehicle: None,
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

    fn props() -> MassProperties {
        let i = Matrix3::identity();
        MassProperties::new(i, i).unwrap()
    }

    fn attitude() -> Attitude {
        Attitude { orientation: UnitQuaternion::identity(), rate: Vector3::zeros() }
    }

    /// One configuration and `n` states, with the given mass properties and attitude.
    fn pair(
        mass_properties: Option<MassProperties>,
        attitude: Option<Attitude>,
        n: usize,
    ) -> Option<WorldError> {
        let w = world(1);
        let config = [SpacecraftConfig { mass_properties, ..w.config()[0].clone() }];
        let state = SpacecraftState { attitude, ..w.state().spacecraft[0] };
        World::new(Arc::new(config), WorldState { spacecraft: vec![state; n] }).err()
    }

    #[test]
    fn new_refuses_mass_properties_without_attitude() {
        assert_eq!(pair(Some(props()), None, 1), Some(WorldError::Attitude));
    }

    #[test]
    fn new_refuses_attitude_without_mass_properties() {
        assert_eq!(pair(None, Some(attitude()), 1), Some(WorldError::Attitude));
    }

    #[test]
    fn new_accepts_both() {
        assert_eq!(pair(Some(props()), Some(attitude()), 1), None);
    }

    #[test]
    fn new_accepts_neither() {
        assert_eq!(pair(None, None, 1), None);
    }

    #[test]
    fn length_mismatch_wins_over_attitude_mismatch() {
        assert_eq!(pair(None, Some(attitude()), 2), Some(WorldError::LengthMismatch));
    }

    /// Subsystems declaring every part and two modes, with the state that matches them.
    fn full() -> (Subsystems, SubsystemState) {
        let mode = |name: &str| Mode {
            name: name.into(),
            load: 1.0,
            data: 1.0,
            pointing: None,
            thrust: true,
            transmit: true,
        };
        let subsystems = Subsystems {
            array: None,
            battery: Some(Battery { capacity: 1.0, charge: 1.0, discharge: 1.0 }),
            storage: Some(Storage { capacity: 1.0, rate: 1.0, power: 1.0, stations: vec![] }),
            thermal: Some(Thermal {
                capacity: 1.0,
                absorptance: 1.0,
                emissivity: 1.0,
                sun_area: 1.0,
                area: 1.0,
            }),
            modes: vec![mode("a"), mode("b")],
            rules: vec![],
        };
        let state =
            SubsystemState { mode: 1, energy: Some(1.0), data: Some(1.0), temperature: Some(1.0) };
        (subsystems, state)
    }

    /// The error of a world whose one spacecraft has `config` and `state` as subsystems and, with `attitude`, an
    /// attitude but no mass properties.
    fn subsystems_pair(
        config: Option<Subsystems>,
        state: Option<SubsystemState>,
        attitude: Option<Attitude>,
    ) -> Option<WorldError> {
        let w = world(1);
        let config = [SpacecraftConfig { subsystems: config, ..w.config()[0].clone() }];
        let state = SpacecraftState { subsystems: state, attitude, ..w.state().spacecraft[0] };
        World::new(Arc::new(config), WorldState { spacecraft: vec![state] }).err()
    }

    #[test]
    fn new_refuses_subsystems_without_state() {
        assert_eq!(subsystems_pair(Some(full().0), None, None), Some(WorldError::Subsystems));
    }

    #[test]
    fn new_refuses_subsystem_state_without_subsystems() {
        assert_eq!(subsystems_pair(None, Some(full().1), None), Some(WorldError::Subsystems));
    }

    #[test]
    fn new_accepts_matching_subsystems() {
        let (config, state) = full();
        assert_eq!(subsystems_pair(Some(config), Some(state), None), None);
    }

    #[test]
    fn new_refuses_a_part_without_its_state_and_the_reverse() {
        type Edit = fn(&mut Subsystems, &mut SubsystemState);
        let cases: [(&str, Edit); 6] = [
            ("battery without energy", |_, s| s.energy = None),
            ("storage without data", |_, s| s.data = None),
            ("thermal without temperature", |_, s| s.temperature = None),
            ("energy without battery", |c, _| c.battery = None),
            ("data without storage", |c, _| c.storage = None),
            ("temperature without thermal", |c, _| c.thermal = None),
        ];
        for (case, edit) in cases {
            let (mut config, mut state) = full();
            edit(&mut config, &mut state);
            let err = subsystems_pair(Some(config), Some(state), None);
            assert_eq!(err, Some(WorldError::Subsystems), "{case}");
        }
    }

    #[test]
    fn new_refuses_a_mode_out_of_range() {
        let (config, state) = full();
        let state = SubsystemState { mode: 2, ..state };
        assert_eq!(subsystems_pair(Some(config), Some(state), None), Some(WorldError::Subsystems));
    }

    #[test]
    fn attitude_mismatch_wins_over_subsystems_mismatch() {
        let err = subsystems_pair(Some(full().0), None, Some(attitude()));
        assert_eq!(err, Some(WorldError::Attitude));
    }

    fn control() -> (Control, ControlState) {
        let sensors =
            Sensors { attitude: 0.0, rate: 0.0, bias: Vector3::zeros(), seed: 0, stream: 0 };
        let control = Control {
            period: hifitime::Unit::Second * 1,
            law: Law::Damper { gain: 0.1 },
            target: Target::Inertial(UnitQuaternion::identity()),
            sensors,
            wheels: vec![],
            couples: vec![],
            dump: None,
        };
        (control, ControlState { momentum: [0.0; 6], propellant: 0.0, dumping: false })
    }

    #[test]
    fn new_takes_a_control_only_with_its_state_and_mass_properties() {
        let (c, z) = control();
        let body = (Some(props()), Some(attitude()));
        let cases = [
            ("all", body, Some(c.clone()), Some(z), None),
            (
                "no mass properties",
                (None, None),
                Some(c.clone()),
                Some(z),
                Some(WorldError::Control),
            ),
            ("no state", body, Some(c), None, Some(WorldError::Control)),
            ("no control", body, None, Some(z), Some(WorldError::Control)),
        ];
        for (case, (mass_properties, attitude), control, held, want) in cases {
            let w = world(1);
            let config = [SpacecraftConfig { mass_properties, control, ..w.config()[0].clone() }];
            let state = SpacecraftState { attitude, control: held, ..w.state().spacecraft[0] };
            let err = World::new(Arc::new(config), WorldState { spacecraft: vec![state] }).err();
            assert_eq!(err, want, "{case}");
        }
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
