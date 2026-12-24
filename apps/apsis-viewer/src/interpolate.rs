//! The world between two samples, for display only (ADR 0057).

use apsis_core::maneuver::{Axes, rtn_to_inertial};
use apsis_core::subsystem::{Failure, SubsystemState};
use apsis_sim::world::{SpacecraftState, WorldState};
use apsis_sim::{run::Plan, schedule::Event};
use hifitime::Epoch;
use nalgebra::{Matrix6, Rotation3, UnitQuaternion, Vector3};

/// One spacecraft as drawn at the cursor: no epoch and no frame, so it cannot become an input to the engine.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawn {
    /// Position, m, in the frame of the spacecraft's orbit.
    pub position: Vector3<f64>,
    /// Velocity, m/s.
    pub velocity: Vector3<f64>,
    /// Body to frame; `None` without mass properties.
    pub attitude: Option<UnitQuaternion<f64>>,
    /// Of the body against the frame, in body axes, rad/s; `None` without mass properties.
    pub rate: Option<Vector3<f64>>,
    /// Covariance of position and velocity; `None` when the spacecraft carries none.
    pub covariance: Option<Matrix6<f64>>,
    /// Propellant mass, kg.
    pub propellant: f64,
    /// Mode and levels; `None` without subsystems.
    pub subsystems: Option<SubsystemState>,
}

impl From<&SpacecraftState> for Drawn {
    /// A recorded state as it is.
    fn from(a: &SpacecraftState) -> Self {
        Self {
            position: a.orbit.position,
            velocity: a.orbit.velocity,
            attitude: a.attitude.map(|a| a.orientation),
            rate: a.attitude.map(|a| a.rate),
            covariance: a.covariance.map(|p| p.matrix()),
            propellant: a.propellant_mass,
            subsystems: a.subsystems,
        }
    }
}

/// Every spacecraft of the plan at `at`, in id order: `plan.world` is sample 0 at the plan's start and `samples[k]`
/// is at the start plus `(k + 1) * plan.output`; `at` is clamped to the span they cover.
///
/// # Panics
/// If a sample has fewer spacecraft than the plan.
#[must_use]
pub fn world_at(plan: &Plan, samples: &[WorldState], at: Epoch) -> Vec<Drawn> {
    let start = plan.world.state().spacecraft.iter().enumerate();
    let craft = start.map(|(i, start)| {
        let next = samples.partition_point(|w| w.spacecraft[i].orbit.epoch <= at);
        let a = next.checked_sub(1).map_or(start, |k| &samples[k].spacecraft[i]);
        match samples.get(next) {
            Some(w) => between(plan, i, next == 0, [a, &w.spacecraft[i]], at),
            None => Drawn::from(a),
        }
    });
    craft.collect()
}

/// Whether the run skips an impulse of spacecraft `i` at `tb`, in the interval from its sample `a` (ADR 0050): its
/// thruster has failed, or its mode has no thrust. A mode that a rule changes after `a` is not seen (ADR 0057).
fn skipped(plan: &Plan, i: usize, a: &SpacecraftState, tb: Epoch) -> bool {
    let mut mode = a.subsystems.map(|s| s.mode);
    let own = plan.schedule.events().iter().filter(|e| e.spacecraft().0 as usize == i);
    for event in own.take_while(|e| e.epoch() <= tb) {
        match *event {
            Event::Failure(_, _, Failure::Thruster) => return true,
            Event::Command(_, t, to) if t > a.orbit.epoch => mode = Some(to),
            _ => {}
        }
    }
    let subsystems = plan.world.config()[i].subsystems.as_ref();
    let mode = subsystems.zip(mode).and_then(|(s, mode)| s.modes.get(usize::from(mode)));
    mode.is_some_and(|m| !m.thrust)
}

/// Spacecraft `i` at `at`, or at `a` if that is later, between its consecutive samples `a` and `b`.
fn between(plan: &Plan, i: usize, first: bool, [a, b]: [&SpacecraftState; 2], at: Epoch) -> Drawn {
    let (t0, t1) = (a.orbit.epoch, b.orbit.epoch);
    let (t, h) = ((at.max(t0) - t0).to_seconds(), (t1 - t0).to_seconds());
    // Exact for a constant spin: the body rate turns on the right.
    let attitude = |t: f64| {
        a.attitude.zip(b.attitude).map(|(a, b)| {
            let from_a = a.orientation * UnitQuaternion::from_scaled_axis(a.rate * t);
            let from_b = b.orientation * UnitQuaternion::from_scaled_axis(b.rate * (t - h));
            from_a.slerp(&from_b, t / h)
        })
    };
    let (r0, v0) = (a.orbit.position, a.orbit.velocity);
    let (mut r1, mut v1) = (b.orbit.position, b.orbit.velocity);
    let (mut added_r, mut added_v) = (Vector3::zeros(), Vector3::zeros());
    let events = plan.schedule.events();
    let from = events.partition_point(|e| e.epoch() < t0);
    for event in events[from..].iter().take_while(|e| e.epoch() <= t1) {
        let Event::Maneuver(id, m) = event else { continue };
        // A sample is already burnt at its epoch, the plan's world is not.
        let inside = m.epoch > t0 || first;
        if id.0 as usize != i || !inside || skipped(plan, i, a, m.epoch) {
            continue;
        }
        let tb = (m.epoch - t0).to_seconds();
        let m = attitude(tb).map_or(*m, |q| m.to_inertial(&q));
        let dv = match rtn_to_inertial(&a.orbit) {
            // The axes at the burn: those at `a` turned at the orbit's rate about N.
            Ok(rtn) if m.axes == Axes::Rtn => {
                let angle = r0.cross(&v0).norm() / r0.norm_squared() * tb;
                rtn * (Rotation3::from_axis_angle(&Vector3::z_axis(), angle) * m.delta_v)
            }
            _ => m.delta_v,
        };
        r1 -= dv * (h - tb);
        v1 -= dv;
        if t >= tb {
            added_r += dv * (t - tb);
            added_v += dv;
        }
    }
    // Cubic Hermite and its derivative.
    let u = t / h;
    let s = 1.0 - u;
    let position = r0 * (s * s * (1.0 + 2.0 * u))
        + r1 * (u * u * (3.0 - 2.0 * u))
        + (v0 * s - v1 * u) * (h * u * s);
    let velocity =
        (r1 - r0) * (6.0 * u * s / h) + v0 * (s * (1.0 - 3.0 * u)) + v1 * (u * (3.0 * u - 2.0));
    let linear = |x: f64, y: f64| x + (y - x) * u;
    let level = |x: Option<f64>, y: Option<f64>| x.zip(y).map(|(x, y)| linear(x, y));
    Drawn {
        position: position + added_r,
        velocity: velocity + added_v,
        attitude: attitude(t),
        rate: a.attitude.zip(b.attitude).map(|(a, b)| a.rate.lerp(&b.rate, u)),
        covariance: (a.covariance.zip(b.covariance))
            .map(|(a, b)| a.matrix().zip_map(&b.matrix(), linear)),
        propellant: linear(a.propellant_mass, b.propellant_mass),
        subsystems: a.subsystems.zip(b.subsystems).map(|(a, b)| SubsystemState {
            mode: a.mode,
            energy: level(a.energy, b.energy),
            data: level(a.data, b.data),
            temperature: level(a.temperature, b.temperature),
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_sim::{schedule::Schedule, world::SpacecraftId};

    #[test]
    #[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
    fn commands_up_to_the_sample_later_failures_and_other_craft_skip_nothing() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/leo-power.toml");
        let mut plan = apsis_io::scenario::load(path.as_ref()).expect("loads").plan;
        let a = plan.world.state().spacecraft[0];
        let [sample, burn, after] = [0, 1, 2].map(|s| a.orbit.epoch + s * hifitime::Unit::Second);
        // The sample's mode, 0, stands over a command at its epoch to mode 1, which has no thrust.
        plan.schedule = Schedule::new(vec![
            Event::Command(SpacecraftId(0), sample, 1),
            Event::Failure(SpacecraftId(1), sample, Failure::Thruster),
            Event::Failure(SpacecraftId(0), after, Failure::Thruster),
        ]);
        assert!(!skipped(&plan, 0, &a, burn));
    }
}
