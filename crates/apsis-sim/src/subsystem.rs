//! Spacecraft subsystems beside the orbit: the substeps of one step (ADR 0050, "Amendment: the integration").
//!
//! The span is cut at its ends, the caller's cuts and the acts' times, and each piece is split into equal substeps
//! of at most 60 s (item 3). On a substep E and D are integrated by Simpson's rule and T by classic RK4 on the
//! rates of item 2, a quantity that starts on a bound held there. A level of item 4 going from above zero to zero
//! or below is bisected to adjacent f64 by [`apsis_core::propagator::roots`] on the same RK4; substeps restart there.
//! They also restart where E' has a kink, the array edge-on or no net power, and are finer in a penumbra (ADR 0050,
//! "Notes on the spread between tolerances").
#![expect(clippy::float_cmp, reason = "held bounds and tied roots are bit-exact conditions")]

use crate::run::{Plan, RunError, sky};
use crate::schedule::{Event, et};
use crate::world::{SpacecraftId, SpacecraftState};
use Crossing::{Empty, Full};
use apsis_core::attitude::Attitude;
use apsis_core::force::Segment;
use apsis_core::propagator::{EventFunction, PropagationError, roots};
use apsis_core::subsystem::Quantity::{self, Data, Energy, Temperature};
use apsis_core::subsystem::{Battery, Environment, Failure, SubsystemState, Subsystems};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Vector3, Vector6};

type Res<T> = Result<T, PropagationError>;

/// Longest substep, s (item 3).
const SUBSTEP: f64 = 60.0;

/// Fewest substeps of a piece whose middle is in a penumbra, where the light bends (ADR 0050's last notes).
const PENUMBRA: f64 = 8.0;

/// Item 4's bounds, in its order.
const BOUNDS: [Crossing; 4] = [Empty(Energy), Full(Energy), Empty(Data), Full(Data)];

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
    /// The Sun from the spacecraft, m, in the frame, or for an array with a `normal_body` in body axes.
    pub sun: Vector3<f64>,
    /// The visible fraction of the Sun's disc.
    pub lit: f64,
    /// Columns R, T, N in the frame.
    pub rtn: Matrix3<f64>,
}

impl Sky {
    /// With its Sun, in the frame, turned into the body axes of `a`.
    pub(crate) fn seen_from(self, a: &Attitude) -> Self {
        Self { sun: a.orientation.inverse_transform_vector(&self.sun), ..self }
    }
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
            // The controller's, not a subsystem's (ADR 0053).
            Failure::Wheel(_) | Failure::Couple(_) => self,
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

/// The changes of one [`Bus::advance`] and the epoch of its last rule mode change.
#[derive(Default)]
struct Log {
    changes: Vec<Change>,
    moved: Option<Epoch>,
}

impl Bus<'_> {
    /// Advances the last `Sub` to `to` (amendment items 1 to 5) and returns the changes on the way.
    ///
    /// # Panics
    /// If `subs` is empty.
    pub fn advance(
        &self,
        subs: &mut Vec<Sub>,
        to: f64,
        cuts: &[f64],
        acts: &[Event],
        mut sky: impl FnMut(f64) -> Result<Sky, PropagationError>,
        mut contact: impl FnMut(f64) -> Result<bool, PropagationError>,
    ) -> Result<Vec<Change>, RunError> {
        let mut sub = subs.pop().expect("`subs` holds the start");
        let acts = acts.iter().map(|e| ((e.epoch() - self.epoch).to_seconds(), e));
        let mut acts: Vec<_> = acts.filter(|&(u, _)| sub.t < u && u <= to).collect();
        acts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let ends = cuts.iter().chain(acts.iter().map(|a| &a.0)).copied().chain([to]);
        let mut ends: Vec<f64> = ends.filter(|&c| sub.t < c && c <= to).collect();
        ends.sort_by(f64::total_cmp);
        ends.dedup();
        let (mut acts, mut log) = (acts.into_iter().peekable(), Log::default());
        let mut read: Vec<(f64, Sky)> = vec![];
        for c1 in ends {
            // `Propagator`'s parts: the k-th of n equal substeps ends at from + k (c1 - from) / n.
            let (mut from, mut k, mut n) = (sub.t, 1.0, 1.0);
            while sub.t < c1 {
                read.retain(|r| r.0 >= sub.t);
                let mut sky = |t| reuse(&mut read, t, &mut sky);
                if k == 1.0 {
                    let lit = if self.seen() { sky(f64::midpoint(from, c1))?.lit } else { 0.0 };
                    let least = if lit > 0.0 && lit < 1.0 { PENUMBRA } else { 1.0 };
                    n = ((c1 - from) / SUBSTEP).ceil().max(least);
                }
                let end = if k == n { c1 } else { from + k * (c1 - from) / n };
                sub.contact = self.config.storage.is_some() && contact(f64::midpoint(sub.t, end))?;
                subs.push(sub);
                let cut;
                (sub, cut) = self.substep(&sub, end, &mut sky, &mut log)?;
                (from, k) = if cut { (sub.t, 1.0) } else { (from, k + 1.0) };
            }
            if acts.peek().is_none_or(|a| a.0 > c1) {
                continue;
            }
            let before: Vec<f64> =
                self.rules().map(|x| self.level(x, &sub.z, sub.health.battery)).collect();
            while let Some((_, e)) = acts.next_if(|a| a.0 <= c1) {
                match *e {
                    Event::Command(_, _, m) => sub.z.mode = m,
                    Event::Failure(_, _, f @ Failure::Battery(_)) => {
                        sub.health = sub.health.after(f);
                        let k = sub.health.battery;
                        let battery = sub.z.energy.zip(self.config.battery);
                        // Not `f64::min`, which drops a NaN E.
                        let clip = |e, full| if e > full { full } else { e };
                        sub.z.energy = battery.map(|(e, b)| clip(e, k * b.capacity));
                    }
                    Event::Failure(_, _, f) => sub.health = sub.health.after(f),
                    _ => {}
                }
            }
            let k = sub.health.battery;
            // Item 4: a rule, not a bound, also crosses at an act.
            for (x, g) in self.rules().zip(before) {
                if g > 0.0 && self.level(x, &sub.z, k) <= 0.0 {
                    self.cross(x, &mut sub.z, k, c1, &mut log)?;
                }
            }
        }
        subs.push(sub);
        Ok(log.changes)
    }

    /// The state at `t` within the substep `sub` starts, E cut to its bounds: levels are tested at the substeps'
    /// ends, so inside one E can pass a bound and come back. D cannot: its rate is constant in a substep.
    pub fn at(
        &self,
        sub: &Sub,
        t: f64,
        sky: impl FnMut(f64) -> Result<Sky, PropagationError>,
    ) -> Result<SubsystemState, PropagationError> {
        let z = self.integrate(sub, t, sky)?;
        let full = |b: Battery| sub.health.battery * b.capacity;
        let energy = z.energy.zip(self.config.battery).map(|(e, b)| e.clamp(0.0, full(b)));
        Ok(SubsystemState { energy, ..z })
    }

    /// RK4 to `t` from `sub` (item 3).
    fn integrate(
        &self,
        sub: &Sub,
        t: f64,
        mut sky: impl FnMut(f64) -> Res<Sky>,
    ) -> Res<SubsystemState> {
        if t == sub.t {
            return Ok(sub.z);
        }
        let (c, z) = (self.config, sub.z);
        let mode = &c.modes[usize::from(z.mode)];
        let (power, rate) = self.downlink(sub);
        let (h, mid) = (t - sub.t, f64::midpoint(sub.t, t));
        let dark = Sky { sun: Vector3::zeros(), lit: 0.0, rtn: Matrix3::zeros() };
        let mut read = |t| if self.seen() { sky(t) } else { Ok(dark) };
        let s = [read(sub.t)?, read(mid)?, read(t)?];
        let simpson = |r: [f64; 3]| h / 6.0 * (r[0] + 4.0 * r[1] + r[2]);
        let energy = z.energy.zip(c.battery);
        let energy = energy.map(|(e, b)| e + simpson(s.map(|s| self.stored(sub, &s, e, b))));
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

    /// Item 1: the sky is read only by an array or a thermal node.
    fn seen(&self) -> bool {
        self.config.array.is_some() || self.config.thermal.is_some()
    }

    /// The transmitter's power, W, and rate, bit/s, from `sub`: 0 unless it downlinks (item 2).
    fn downlink(&self, sub: &Sub) -> (f64, f64) {
        let c = self.config;
        let works =
            sub.contact && c.modes[usize::from(sub.z.mode)].transmit && sub.health.transmitter;
        c.storage.as_ref().filter(|_| works).map_or((0.0, 0.0), |s| (s.power, s.rate))
    }

    /// E' of the energy `e` in the battery `b`, W, under the sky `s` from `sub` (item 2).
    fn stored(&self, sub: &Sub, s: &Sky, e: f64, b: Battery) -> f64 {
        hold(b.rate(self.net(sub, s)[1]), e, sub.health.battery * b.capacity)
    }

    /// nu n . s, m, the net power `P_n`, W, and the array's, W, under the sky `s` from `sub` (item 2).
    fn net(&self, sub: &Sub, s: &Sky) -> [f64; 3] {
        let mode = &self.config.modes[usize::from(sub.z.mode)];
        let array = self.config.array.as_ref();
        let n = match (array.and_then(|a| a.normal_body), mode.pointing) {
            (Some(n), _) => n,
            (None, Some(p)) => s.rtn * p,
            (None, None) => s.sun.normalize(),
        };
        let solar = array.map_or(0.0, |a| sub.health.array * a.power(&n, &s.sun, s.lit));
        [s.lit * n.dot(&s.sun), solar - mode.load - self.downlink(sub).0, solar]
    }

    /// The first kink of E' from `sub` to `end`: where nu n . s or `P_n` changes sign between the skies RK4 reads.
    fn kink(&self, sub: &Sub, end: f64, sky: &mut impl FnMut(f64) -> Res<Sky>) -> Res<Option<f64>> {
        let mut found = Vec::new();
        if self.config.array.is_some() && self.config.battery.is_some() {
            let (a, b) = (sub.t, f64::midpoint(sub.t, end));
            for i in 0..2 {
                let mut g = |t| Ok(self.net(sub, &sky(t)?)[i]);
                let (ga, gb, gc) = (g(a)?, g(b)?, g(end)?);
                // The last pair: 0 at the middle. A 0 at an end is no change; the shadow's edges are cut already.
                let pairs = [(ga * gb, a, b), (gb * gc, b, end), (ga * gc, a, end)];
                if let Some((_, t0, t1)) = pairs.into_iter().find(|p| p.0 < 0.0) {
                    found.extend(roots(t0, t1, f64::INFINITY, g)?.into_iter().map(|r| r.0));
                }
            }
        }
        Ok(found.into_iter().min_by(f64::total_cmp))
    }

    /// One substep from `sub` to `end` (items 3, 4): the next `Sub` and whether it is before `end`, at the first
    /// crossing or else at a kink.
    fn substep(
        &self,
        sub: &Sub,
        end: f64,
        sky: &mut impl FnMut(f64) -> Res<Sky>,
        log: &mut Log,
    ) -> Result<(Sub, bool), RunError> {
        let k = sub.health.battery;
        let kink = self.kink(sub, end, sky)?;
        let end = kink.unwrap_or(end);
        let z1 = self.integrate(sub, end, &mut *sky)?;
        let mut found = Vec::new();
        for x in BOUNDS.into_iter().chain(self.rules()) {
            if self.level(x, &sub.z, k) > 0.0 && self.level(x, &z1, k) <= 0.0 {
                let g = |t| Ok(self.level(x, &self.integrate(sub, t, &mut *sky)?, k));
                found.extend(roots(sub.t, end, f64::INFINITY, g)?.into_iter().map(|r| (r.0, x)));
            }
        }
        let Some(t) = found.iter().map(|f| f.0).min_by(f64::total_cmp) else {
            return Ok((Sub { t: end, z: z1, ..*sub }, kink.is_some()));
        };
        let mut z = self.at(sub, t, &mut *sky)?;
        for &(_, x) in found.iter().filter(|f| f.0 == t) {
            self.cross(x, &mut z, k, t, log)?;
        }
        Ok((Sub { t, z, ..*sub }, true))
    }

    /// Whether a run may start from `sub`: within item 8's bounds at its health, and finite unless `resumed`, as a
    /// sky without a Sun gives NaN.
    pub(crate) fn holds(&self, sub: &Sub, resumed: bool) -> bool {
        let parts = [sub.z.energy, sub.z.data, sub.z.temperature];
        (resumed || parts.into_iter().flatten().all(f64::is_finite))
            && !BOUNDS.iter().any(|&x| self.level(x, &sub.z, sub.health.battery) < 0.0)
            && !sub.z.temperature.is_some_and(|t| t <= 0.0)
    }

    fn rules(&self) -> impl Iterator<Item = Crossing> + use<'_> {
        (0..=u16::MAX).zip(&self.config.rules).map(|(j, _)| Crossing::Rule(j))
    }

    /// Item 4's level of `x` at `z` with the battery fraction `k`, crossed from above zero to zero or below; NaN,
    /// which never crosses, for an absent part.
    fn level(&self, x: Crossing, z: &SubsystemState, k: f64) -> f64 {
        let c = self.config;
        match x {
            Empty(Energy) => z.energy,
            Full(Energy) => c.battery.zip(z.energy).map(|(b, e)| k * b.capacity - e),
            Empty(Data) => z.data,
            Full(Data) => c.storage.as_ref().zip(z.data).map(|(s, d)| s.capacity - d),
            Empty(Temperature) | Full(Temperature) => None,
            Crossing::Rule(j) => {
                let r = &c.rules[usize::from(j)];
                value(z, r.quantity).map(|q| if r.rising { r.level - q } else { q - r.level })
            }
        }
        .unwrap_or(f64::NAN)
    }

    /// Applies the crossing `x` at `t` to `z` and logs its change (item 4).
    fn cross(
        &self,
        x: Crossing,
        z: &mut SubsystemState,
        k: f64,
        t: f64,
        log: &mut Log,
    ) -> Result<(), RunError> {
        let (c, epoch) = (self.config, self.epoch + Duration::from_seconds(t));
        match x {
            Empty(Energy) => z.energy = Some(0.0),
            Full(Energy) => z.energy = c.battery.map(|b| k * b.capacity),
            Empty(Data) => z.data = Some(0.0),
            Full(Data) => z.data = c.storage.as_ref().map(|s| s.capacity),
            Crossing::Rule(j) => match c.rules[usize::from(j)].mode {
                Some(m) if m == z.mode => return Ok(()),
                Some(m) => {
                    if log.moved.replace(epoch) == Some(epoch) {
                        return Err(RunError::ModeLoop(self.id));
                    }
                    z.mode = m;
                }
                None => {}
            },
            Empty(Temperature) | Full(Temperature) => {}
        }
        log.changes.push(Change { spacecraft: self.id, epoch, crossing: x, mode: z.mode });
        Ok(())
    }
}

/// The power of a spacecraft's array and battery at one row, W; `None` for a part it lacks, NaN if the Sun is lost, and
/// both `None` for an array with a `normal_body` at a row without an attitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Power {
    /// From the array.
    pub array: Option<f64>,
    /// Into the battery, efficiencies included: the rate of its energy, 0 while held full or empty.
    pub battery: Option<f64>,
}

/// The power of `id` at its recorded row `s` of a run of `plan` in its environment `e`; `None` without subsystems or for
/// a mode the plan does not have.
#[must_use]
pub fn power(plan: &Plan, id: SpacecraftId, e: &Environment, s: &SpacecraftState) -> Option<Power> {
    let craft = plan.world.config().get(id.0 as usize)?;
    let (config, z) = craft.subsystems.as_ref().zip(s.subsystems)?;
    config.modes.get(usize::from(z.mode))?;
    let (epoch, y) = (s.orbit.epoch, s.orbit.to_vector());
    let failures = plan.schedule.events().iter().filter_map(|x| match *x {
        Event::Failure(i, u, f) if i == id && et(u) <= et(epoch) => Some(f),
        _ => None,
    });
    let segment = Segment {
        epoch,
        frame: s.orbit.frame,
        // Neither the Sun nor a station reads it.
        mass: craft.dry_mass,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    let health = Health::of(&failures.collect::<Vec<_>>());
    let sub = Sub { t: 0.0, z, health, contact: contact(e, &segment, 0.0, &y) };
    let (bus, mut sky) = (Bus { config, id, epoch }, sky(e, &segment, 0.0, &y));
    if fixed(config) {
        let Some(a) = &s.attitude else { return Some(Power { array: None, battery: None }) };
        sky = sky.seen_from(a);
    }
    let battery = z.energy.zip(config.battery).map(|(e, b)| bus.stored(&sub, &sky, e, b));
    Some(Power { array: config.array.map(|_| bus.net(&sub, &sky)[2]), battery })
}

/// Whether the array of `c` is fixed to the body.
pub(crate) fn fixed(c: &Subsystems) -> bool {
    c.array.as_ref().is_some_and(|a| a.normal_body.is_some())
}

/// Whether a station of `e` sees a craft at y = [r; v], `t` s past `s.epoch`.
pub(crate) fn contact(e: &Environment, s: &Segment, t: f64, y: &Vector6<f64>) -> bool {
    e.stations.iter().any(|g| g.value(s, t, y) >= 0.0)
}

/// `z`'s `q`, J, bit or K; `None` without its part.
pub(crate) fn value(z: &SubsystemState, q: Quantity) -> Option<f64> {
    match q {
        Energy => z.energy,
        Data => z.data,
        Temperature => z.temperature,
    }
}

/// Whether a plan from `start` may have the subsystems `c` with the commands and failures `acts`: amendment item 8
/// and the numbers the Decision's file refuses. [`Bus::holds`] checks their state.
pub(crate) fn valid<'e>(
    c: &Subsystems,
    start: Epoch,
    mut acts: impl Iterator<Item = &'e Event>,
) -> bool {
    let positive = |x: f64| x.is_finite() && x > 0.0;
    let least = |x: f64| x.is_finite() && x >= 0.0;
    let share = |x: f64| x > 0.0 && x <= 1.0;
    let left = |f: f64| (0.0..1.0).contains(&f);
    let mode = |m: u16| usize::from(m) < c.modes.len();
    let has = |q| match q {
        Energy => c.battery.is_some(),
        Data => c.storage.is_some(),
        Temperature => c.thermal.is_some(),
    };
    // Changes travel the gap between the falling and the rising rules that set a mode.
    let sets = |rising| c.rules.iter().filter(move |r| r.rising == rising && r.mode.is_some());
    let unit = |v: Vector3<f64>, within: f64| (v.norm() - 1.0).abs() <= within;
    // 1e-9: ADR 0053's body axes; 1e-12: item 8.
    c.array.is_none_or(|a| {
        positive(a.area) && share(a.efficiency) && a.normal_body.is_none_or(|n| unit(n, 1e-9))
    }) && c.battery.is_none_or(|b| positive(b.capacity) && share(b.charge) && share(b.discharge))
        && c.storage
            .as_ref()
            .is_none_or(|s| positive(s.capacity) && least(s.rate) && least(s.power))
        && c.thermal.is_none_or(|n| {
            [n.capacity, n.sun_area, n.area].into_iter().all(positive)
                && share(n.absorptance)
                && share(n.emissivity)
        })
        && c.modes
            .iter()
            .all(|m| least(m.load) && least(m.data) && m.pointing.is_none_or(|p| unit(p, 1e-12)))
        && c.rules.iter().all(|r| has(r.quantity) && least(r.level) && r.mode.is_none_or(mode))
        && sets(true).all(|a| sets(false).all(|b| a.quantity != b.quantity || a.level > b.level))
        && acts.all(|e| match *e {
            Event::Command(_, u, m) => mode(m) && u > start,
            Event::Failure(_, _, Failure::Array(f)) => c.array.is_some() && left(f),
            Event::Failure(_, _, Failure::Battery(f)) => c.battery.is_some() && left(f),
            Event::Failure(_, _, Failure::Transmitter) => c.storage.is_some(),
            _ => true,
        })
}

/// The rate `r` of a quantity `q` with capacity `cap`: held at zero or at the capacity (item 2).
/// Both apply when a failed battery makes the capacity 0. A NaN rate, of a lost Sun, is never held.
fn hold(r: f64, q: f64, cap: f64) -> f64 {
    if q == 0.0 && r < 0.0 || q == cap && r > 0.0 { 0.0 } else { r }
}

/// The sky at `t`, from those `read` if there. It costs more than the rest of a substep, and neighbours, kinks and
/// levels read the same times.
fn reuse(read: &mut Vec<(f64, Sky)>, t: f64, sky: &mut impl FnMut(f64) -> Res<Sky>) -> Res<Sky> {
    let same = |r: &&(f64, Sky)| {
        #[cfg(test)]
        tests::COMPARED.set(tests::COMPARED.get() + 1);
        r.0 == t
    };
    if let Some(r) = read.iter().rfind(same) {
        return Ok(r.1);
    }
    let s = sky(t)?;
    read.push((t, s));
    Ok(s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use apsis_core::subsystem::{Array, Mode, Rule, Storage};
    use std::cell::Cell;

    thread_local! {
        /// Comparisons of a time with those of the skies kept.
        pub(super) static COMPARED: Cell<usize> = const { Cell::new(0) };
    }

    const ARRAY: Array = Array { normal_body: None, area: 1.0, efficiency: 0.3 };

    // One mode of `load` W on `ARRAY` and a battery of 1e6 J.
    fn array_and_battery(load: f64, pointing: Option<Vector3<f64>>) -> Subsystems {
        let name = String::new();
        let modes = vec![Mode { name, load, data: 0.0, pointing, thrust: true, transmit: true }];
        let battery = Some(Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 });
        let (array, rules) = (Some(ARRAY), vec![]);
        Subsystems { array, battery, storage: None, thermal: None, modes, rules }
    }

    #[test]
    fn a_wheel_or_couple_failure_leaves_the_subsystems_healthy() {
        assert_eq!(Health::of(&[Failure::Wheel(0), Failure::Couple(0)]), Health::of(&[]));
    }

    #[test]
    fn a_long_step_reads_and_compares_skies_in_proportion_to_its_substeps() {
        // 6000 substeps of 60 s in sunlight, the battery full, without a kink: a sky at each end and middle, 12 001. A
        // substep looks up 9, 3 each for nu n . s, P_n and RK4, among at most 4 kept: its own and the piece's middle.
        let c = array_and_battery(100.0, None);
        let bus = Bus { config: &c, id: SpacecraftId(0), epoch: Epoch::from_et_seconds(0.0) };
        let z = SubsystemState { mode: 0, energy: Some(1e6), data: None, temperature: None };
        let mut subs = vec![Sub { t: 0.0, z, health: Health::of(&[]), contact: false }];
        let mut reads = 0;
        let sky = |_| {
            reads += 1;
            Ok(Sky { sun: Vector3::x() * 1.5e11, lit: 1.0, rtn: Matrix3::identity() })
        };
        COMPARED.set(0);
        bus.advance(&mut subs, 3.6e5, &[], &[], sky, |_| panic!("contact")).expect("advances");
        let compared = COMPARED.get();
        assert_eq!((subs.len(), reads), (6001, 12_001));
        assert!((6000..=6000 * 9 * 4).contains(&compared), "{compared}");
    }

    // Two modes of 100 W on a battery only, from `e0` J at t = 0 to 50 s; `sky` and `contact` panic if read.
    fn battery_only(e0: f64, acts: &[Event]) -> (Vec<Sub>, Result<Vec<Change>, RunError>) {
        let battery = Some(Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 });
        let (name, pointing, rules) = (String::new(), None, vec![]);
        let mode = Mode { name, load: 100.0, data: 0.0, pointing, thrust: true, transmit: true };
        let modes = vec![mode.clone(), mode];
        let c = Subsystems { array: None, battery, storage: None, thermal: None, modes, rules };
        let z = SubsystemState { mode: 0, energy: Some(e0), data: None, temperature: None };
        let mut subs = vec![Sub { t: 0.0, z, health: Health::of(&[]), contact: false }];
        let bus = Bus { config: &c, id: SpacecraftId(0), epoch: Epoch::from_et_seconds(0.0) };
        let changes =
            bus.advance(&mut subs, 50.0, &[], acts, |_| panic!("sky"), |_| panic!("contact"));
        (subs, changes)
    }

    #[test]
    fn sky_and_contact_are_not_read_without_the_parts_that_use_them() {
        // Item 1. E' = -100 / 0.8 = -125 W (item 2), E(50) = 493750 J; Simpson on a constant rate: 1e-9 J.
        let (subs, changes) = battery_only(5e5, &[]);
        assert_eq!(changes, Ok(vec![]));
        approx::assert_abs_diff_eq!(subs[1].z.energy.expect("energy"), 493750.0, epsilon = 1e-9);
    }

    /// The Sun from the spacecraft, 1.5e11 m, at t s.
    type Sun = fn(f64) -> [f64; 3];

    #[test]
    fn a_zero_without_a_change_of_sign_is_not_cut() {
        // One substep each, the load the array's power at the distance 1: the array edge-on at 20 s in the dark, nu n . s
        // = 0; edge-on at the middle alone and from behind; P_n = 0 exactly at the middle alone, below 0 on both sides,
        // and from 50 s to the end, below 0 before.
        let x = Vector3::x();
        let c = array_and_battery(ARRAY.power(&x, &(x * 1.5e11), 1.0), Some(x));
        let bus = Bus { config: &c, id: SpacecraftId(0), epoch: Epoch::from_et_seconds(0.0) };
        let z = SubsystemState { mode: 0, energy: Some(5e5), data: None, temperature: None };
        let rows: [(f64, Sun); 4] = [
            (0.0, |t| [20.0 - t, 1.0, 0.0]),
            (1.0, |t| [-(t - 30.0).abs(), 1.0, 0.0]),
            (1.0, |t| [1.0 + (t - 30.0).abs() / 100.0, 0.0, 0.0]),
            (1.0, |t| [1.0 + (50.0 - t).max(0.0) / 100.0, 0.0, 0.0]),
        ];
        for (lit, sun) in rows {
            let mut subs = vec![Sub { t: 0.0, z, health: Health::of(&[]), contact: false }];
            let sky =
                |t| Ok(Sky { sun: Vector3::from(sun(t)) * 1.5e11, lit, rtn: Matrix3::identity() });
            bus.advance(&mut subs, 60.0, &[], &[], sky, |_| panic!("contact")).expect("advances");
            assert_eq!(subs.iter().map(|s| s.t).collect::<Vec<_>>(), [0.0, 60.0]);
        }
    }

    #[test]
    fn an_act_at_the_start_does_not_apply() {
        // Item 1: acts with t_a < u <= `to` apply; a Command at u = t_a = 0 leaves mode 0 throughout.
        let (subs, _) =
            battery_only(5e5, &[Event::Command(SpacecraftId(0), Epoch::from_et_seconds(0.0), 1)]);
        assert_eq!(subs.iter().map(|s| s.z.mode).collect::<Vec<_>>(), [0, 0]);
    }

    #[test]
    fn a_nan_is_not_replaced_by_a_failed_capacity_or_held_at_zero() {
        // Decided for a lost Sun: a NaN is never replaced by a bound, here kC = 5e5 J.
        let failure = Failure::Battery(0.5);
        let act = Event::Failure(SpacecraftId(0), Epoch::from_et_seconds(20.0), failure);
        let (subs, _) = battery_only(f64::NAN, &[act]);
        assert!(subs.iter().all(|s| s.z.energy.is_some_and(f64::is_nan)));
        assert!(hold(f64::NAN, 0.0, 1e6).is_nan());
    }

    #[test]
    fn a_run_starts_on_a_bound_and_not_past_it_and_from_nan_only_resumed() {
        // Item 8: [0, kC], [0, C_D], T > 0, with C = 1e6 J and k = 0.5, so kC = 5e5 J, and C_D = 1e3 bit. Both on a
        // new start and resumed: [new, resumed].
        let c = Subsystems {
            array: None,
            battery: Some(Battery { capacity: 1e6, charge: 1.0, discharge: 1.0 }),
            storage: Some(Storage { capacity: 1e3, rate: 0.0, power: 0.0, stations: vec![] }),
            thermal: None,
            modes: vec![],
            rules: vec![],
        };
        let bus = Bus { config: &c, id: SpacecraftId(0), epoch: Epoch::from_et_seconds(0.0) };
        let holds = |q: [f64; 3]| {
            let [energy, data, temperature] = q.map(Some);
            let z = SubsystemState { mode: 0, energy, data, temperature };
            let health = Health::of(&[Failure::Battery(0.5)]);
            [false, true].map(|r| bus.holds(&Sub { t: 0.0, z, health, contact: false }, r))
        };
        assert_eq!([[0.0, 0.0, 1.0], [5e5, 1e3, 1.0]].map(holds), [[true; 2]; 2]);
        let nan = [[f64::NAN, 0.0, 1.0], [0.0, f64::NAN, 1.0], [0.0, 0.0, f64::NAN]];
        assert_eq!(nan.map(holds), [[false, true]; 3]);
        let past = [[-1.0, 0.0, 1.0], [5e5 + 1.0, 0.0, 1.0], [0.0, -1.0, 1.0], [0.0, 1001.0, 1.0]];
        assert_eq!(past.map(holds), [[false; 2]; 4]);
        assert_eq!([[0.0, 0.0, 0.0], [0.0, 0.0, -1.0]].map(holds), [[false; 2]; 2]);
    }

    #[test]
    fn a_body_normal_is_unit_within_1e_9() {
        // ADR 0053: a body axis off unit by 1e-9 is refused.
        let accepts = |norm: f64| {
            let normal_body = Some(Vector3::y() * norm);
            let array = Some(Array { normal_body, ..ARRAY });
            let c = Subsystems { array, ..array_and_battery(0.0, None) };
            valid(&c, Epoch::from_et_seconds(0.0), [].iter())
        };
        let norms = [1.0 + 5e-10, 1.0 - 5e-10, 1.0 + 2e-9, 1.0 - 2e-9];
        assert_eq!(norms.map(accepts), [true, true, false, false]);
    }

    #[test]
    fn an_infinite_capacity_and_a_rule_level_below_zero_or_not_finite_are_refused() {
        // Decision, the file's numbers: a capacity `> 0` and `>= 0: rest`, a rule's level among them; all finite.
        let modes = vec![Mode {
            name: String::new(),
            load: 0.0,
            data: 0.0,
            pointing: None,
            thrust: true,
            transmit: true,
        }];
        let accepts = |(capacity, level)| {
            let battery = Some(Battery { capacity, charge: 1.0, discharge: 1.0 });
            let name = String::new();
            let rules = vec![Rule { name, quantity: Energy, level, rising: false, mode: None }];
            let modes = modes.clone();
            let c = Subsystems { array: None, battery, storage: None, thermal: None, modes, rules };
            valid(&c, Epoch::from_et_seconds(0.0), [].iter())
        };
        let cases = [(1.0, 0.0), (1.0, -1.0), (1.0, f64::NAN), (1.0, f64::INFINITY)];
        assert_eq!(cases.map(accepts), [true, false, false, false]);
        assert!(!accepts((f64::INFINITY, 0.0)));
    }
}
