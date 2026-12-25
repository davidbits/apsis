//! The world between two samples, for display only (ADR 0057).

use apsis_core::maneuver::{Axes, ImpulsiveManeuver, rtn_to_inertial};
use apsis_core::subsystem::SubsystemState;
use apsis_sim::run::Plan;
use apsis_sim::schedule::{Event, Fate, Outcome};
use apsis_sim::world::{SpacecraftId, SpacecraftState, WorldState};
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

/// An impulse and whose it is.
pub type Impulse = (SpacecraftId, ImpulsiveManeuver);

/// The impulses that a run applied, of the maneuvers `decided` on; all of them when it is `older` than its outcomes.
#[must_use]
pub fn applied(decided: &[(Event, Option<Outcome>)], older: bool) -> Vec<Impulse> {
    let own = decided.iter().filter_map(|(event, outcome)| match *event {
        Event::Maneuver(id, m) if older || outcome.is_some_and(|o| o.fate == Fate::Applied) => {
            Some((id, m))
        }
        _ => None,
    });
    own.collect()
}

/// Every spacecraft of the plan at `at`, in id order: `plan.world` is sample 0 at the plan's start and `samples[k]`
/// is at the start plus `(k + 1) * plan.output`; `at` is clamped to the span they cover. `impulses` are those the run
/// applied, in time order.
///
/// # Panics
/// If a sample has fewer spacecraft than the plan.
#[must_use]
pub fn world_at(
    plan: &Plan,
    impulses: &[Impulse],
    samples: &[WorldState],
    at: Epoch,
) -> Vec<Drawn> {
    let start = plan.world.state().spacecraft.iter().enumerate();
    let craft = start.map(|(i, start)| {
        let next = samples.partition_point(|w| w.spacecraft[i].orbit.epoch <= at);
        let a = next.checked_sub(1).map_or(start, |k| &samples[k].spacecraft[i]);
        match samples.get(next) {
            Some(w) => between(impulses, i, next == 0, [a, &w.spacecraft[i]], at),
            None => Drawn::from(a),
        }
    });
    craft.collect()
}

/// Spacecraft `i` at `at`, or at `a` if that is later, between its consecutive samples `a` and `b`.
fn between(
    impulses: &[Impulse],
    i: usize,
    first: bool,
    [a, b]: [&SpacecraftState; 2],
    at: Epoch,
) -> Drawn {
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
    let from = impulses.partition_point(|(_, m)| m.epoch < t0);
    for (id, m) in impulses[from..].iter().take_while(|(_, m)| m.epoch <= t1) {
        // A sample is already burnt at its epoch, the plan's world is not.
        let inside = m.epoch > t0 || first;
        if id.0 as usize != i || !inside {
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
