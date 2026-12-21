//! Spacecraft subsystems beside the orbit: the substeps of one step (ADR 0050, "Amendment: the integration").
//!
//! The span is cut at its ends, the caller's cuts and the acts' times, and each piece is split into equal substeps
//! of at most 60 s (item 3). On a substep E and D are integrated by Simpson's rule and T by classic RK4 on the
//! rates of item 2, a quantity that starts on a bound held there. A level of item 4 going from above zero to zero
//! or below is bisected to adjacent f64 by [`apsis_core::propagator::roots`] on the same RK4; substeps restart there.
#![expect(clippy::float_cmp, reason = "held bounds and tied roots are bit-exact conditions")]

use crate::world::SpacecraftId;
use apsis_core::propagator::PropagationError;
use apsis_core::subsystem::{Failure, Quantity, SubsystemState, Subsystems};
use hifitime::Epoch;
use nalgebra::{Matrix3, Vector3};

/// What a subsystem state crossed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crossing {
    /// A quantity reached its capacity.
    Full(Quantity),
    /// A quantity reached zero.
    Empty(Quantity),
    /// The rule at this place in `Subsystems::rules` fired.
    Rule(u16),
}

/// One crossing of one spacecraft, and the mode after it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Change {
    /// The spacecraft.
    pub spacecraft: SpacecraftId,
    /// The segment epoch plus the crossing's time, to the ns at or below.
    pub epoch: Epoch,
    /// What was crossed.
    pub crossing: Crossing,
    /// The mode after the crossing.
    pub mode: u16,
}

/// What the environment gives the subsystems at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sky {
    /// The Sun from the spacecraft, m.
    pub sun: Vector3<f64>,
    /// The visible fraction of the Sun's disc.
    pub lit: f64,
    /// Columns R, T, N in the frame.
    pub rtn: Matrix3<f64>,
}

/// What the failures so far have left.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Health {
    /// The array's remaining fraction.
    pub array: f64,
    /// The battery's remaining fraction of capacity.
    pub battery: f64,
    /// Whether the transmitter works.
    pub transmitter: bool,
    /// Whether the thrusters work.
    pub thruster: bool,
}

impl Health {
    /// From full health, each failure applied in order.
    #[must_use]
    pub fn of(failures: &[Failure]) -> Self {
        let full = Self { array: 1.0, battery: 1.0, transmitter: true, thruster: true };
        failures.iter().fold(full, |h, &f| h.after(f))
    }

    fn after(self, failure: Failure) -> Self {
        match failure {
            Failure::Array(a) => Self { array: self.array * a, ..self },
            Failure::Battery(b) => Self { battery: self.battery * b, ..self },
            Failure::Transmitter => Self { transmitter: false, ..self },
            Failure::Thruster => Self { thruster: false, ..self },
        }
    }
}

/// The subsystems at the start of one substep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sub {
    /// Seconds since the segment epoch.
    pub t: f64,
    /// The state at `t`, after the acts there.
    pub z: SubsystemState,
    /// The health at `t`, after the acts there.
    pub health: Health,
    /// Whether a station is in contact through the substep.
    pub contact: bool,
}

/// One spacecraft's subsystems on one segment.
#[derive(Clone, Copy, Debug)]
pub struct Bus<'a> {
    /// The subsystems.
    pub config: &'a Subsystems,
    /// The spacecraft.
    pub id: SpacecraftId,
    /// The segment epoch.
    pub epoch: Epoch,
}

impl Bus<'_> {
    /// The state at `t` within the substep `sub` starts.
    pub fn at(
        &self,
        sub: &Sub,
        t: f64,
        mut sky: impl FnMut(f64) -> Result<Sky, PropagationError>,
    ) -> Result<SubsystemState, PropagationError> {
        if t == sub.t {
            return Ok(sub.z);
        }
        let (c, z, health) = (self.config, sub.z, sub.health);
        let mode = &c.modes[usize::from(z.mode)];
        let link =
            c.storage.as_ref().filter(|_| sub.contact && mode.transmit && health.transmitter);
        let (power, rate) = link.map_or((0.0, 0.0), |s| (s.power, s.rate));
        let (h, mid) = (t - sub.t, f64::midpoint(sub.t, t));
        // Item 1: the sky is read only by an array or a thermal node.
        let seen = c.array.is_some() || c.thermal.is_some();
        let dark = Sky { sun: Vector3::zeros(), lit: 0.0, rtn: Matrix3::zeros() };
        let mut read = |t| if seen { sky(t) } else { Ok(dark) };
        let s = [read(sub.t)?, read(mid)?, read(t)?];
        let simpson = |r: [f64; 3]| h / 6.0 * (r[0] + 4.0 * r[1] + r[2]);
        let energy = z.energy.zip(c.battery).map(|(e, b)| {
            let solar = s.map(|s| {
                c.array.map_or(0.0, |a| {
                    let n = mode.pointing.map_or_else(|| s.sun.normalize(), |p| s.rtn * p);
                    health.array * a.power(&n, &s.sun, s.lit)
                })
            });
            let r =
                solar.map(|p| hold(b.rate(p - mode.load - power), e, health.battery * b.capacity));
            e + simpson(r)
        });
        let data = z
            .data
            .zip(c.storage.as_ref())
            .map(|(d, st)| d + simpson([hold(mode.data - rate, d, st.capacity); 3]));
        let temperature = z.temperature.zip(c.thermal).map(|(t0, node)| {
            let f = |s: &Sky, t| node.rate(&s.sun, s.lit, mode.load + power, t);
            let k1 = f(&s[0], t0);
            let k2 = f(&s[1], t0 + h / 2.0 * k1);
            let k3 = f(&s[1], t0 + h / 2.0 * k2);
            let k4 = f(&s[2], t0 + h * k3);
            t0 + h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        });
        Ok(SubsystemState { energy, data, temperature, ..z })
    }
}

/// The rate `r` of a quantity `q` with capacity `cap`: held at zero or at the capacity (item 2).
fn hold(r: f64, q: f64, cap: f64) -> f64 {
    if q == 0.0 {
        r.max(0.0)
    } else if q == cap {
        r.min(0.0)
    } else {
        r
    }
}
