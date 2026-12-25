//! Mission constraints: margins, violations and their tally (ADR 0054).
//!
//! A [`Tally`] folds the pieces of one constraint's margin g, call by call, into [`Violation`]s and a least
//! margin (ADR 0054, "Amendment: the tally", items 3 to 6). A call's pieces tile its step; E(t) is the call's
//! segment epoch plus t s, floored to the nanosecond. The sign of a piece is the call's `negative` for its
//! first, flipped at each cut, and never read from `value`; a piece with `from == to` is skipped. The first
//! epoch is E(`from`) of the tally's first piece, or the fork a fresh tally counts from, where its run cuts the
//! call across it: a run open there has no start.
//! - [`Fold::Level`]: negative pieces in a row are one run, its worst the least `value`.
//! - [`Fold::Longest`]: a run longer than L violates from its start + L, worst L minus its length.
//! - [`Fold::Daily`]: a whole 86 400 s window with met time under L violates, worst that time minus L.
//!
//! Margins (ADR 0054): a band's min(q - min, max - q), with each piece's least; else by sign only.

use crate::optimise::Element;
use crate::schedule::et;
use crate::subsystem::value;
use crate::world::{SpacecraftId, SpacecraftState, WorldState};
use apsis_core::access::Access;
use apsis_core::elements::to_keplerian;
use apsis_core::event::Eclipse;
use apsis_core::force::Segment;
use apsis_core::propagator::{EventFunction, Piece, PropagationError, pieces};
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::{self, SubsystemState};
use hifitime::{Duration, Epoch};
use serde::{Deserialize, Serialize};
use std::cmp::max_by_key;

/// A level quantity of a spacecraft, in its unit.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub enum Level {
    /// |r| minus this radius, m, about the frame centre.
    Altitude(f64),
    /// An osculating element by `to_keplerian` with this mu, m3/s2.
    Element(Element, f64),
    /// Distance to another spacecraft, m.
    Range(SpacecraftId),
    /// A subsystem quantity: J, bit or K.
    Subsystem(subsystem::Quantity),
}

impl Level {
    /// Its value for the orbit `x`, for a range the other's `b`, and the subsystems `z`; `None` without what it reads,
    /// and for an element that is an angle, which has no band.
    fn value(&self, x: &State, b: Option<&State>, z: Option<&SubsystemState>) -> Option<f64> {
        Some(match *self {
            Self::Altitude(radius) => x.position.norm() - radius,
            Self::Element(Element::SemiMajorAxis, mu) => to_keplerian(x, mu).semi_major_axis,
            Self::Element(Element::Eccentricity, mu) => to_keplerian(x, mu).eccentricity,
            Self::Element(Element::Inclination, mu) => to_keplerian(x, mu).inclination,
            Self::Element(..) => return None,
            Self::Range(_) => (x.position - b?.position).norm(),
            Self::Subsystem(q) => value(z?, q)?,
        })
    }
}

/// What a constraint requires.
pub enum Limit {
    /// The level stays in [min, max].
    Band(Level, f64, f64),
    /// No stretch without access to any of the stations is longer than this, s.
    LongestGap(Vec<Access>, f64),
    /// No eclipse is longer than this, s.
    LongestEclipse(Eclipse, f64),
    /// Each whole 86 400 s window from the plan start has at least this much access, s.
    LeastContactPerDay(Vec<Access>, f64),
}

/// One limit on one spacecraft.
pub struct Constraint {
    /// The spacecraft whose margin is taken.
    pub spacecraft: SpacecraftId,
    /// What it requires.
    pub limit: Limit,
}

impl Constraint {
    /// Whether a run accepts it (ADR 0054, amendment item 8): its plan is `span` long, its spacecraft in `crafts`,
    /// whose subsystem states have the declared parts.
    pub(crate) fn valid(&self, span: Duration, crafts: &[SpacecraftState]) -> bool {
        let positive = |x: f64| x.is_finite() && x > 0.0;
        let band = |lo: f64, hi: f64| lo < hi && !(lo.is_infinite() && hi.is_infinite());
        let angle = |e| matches!(e, Element::Raan | Element::ArgPeriapsis | Element::TrueAnomaly);
        let (craft, own) = (|b: SpacecraftId| crafts.get(b.0 as usize), self.spacecraft);
        let frame = |b| craft(b).map(|s| s.orbit.frame);
        let ok = match self.limit {
            Limit::Band(Level::Altitude(r), lo, hi) => positive(r) && band(lo, hi),
            Limit::Band(Level::Element(e, mu), lo, hi) => !angle(e) && positive(mu) && band(lo, hi),
            Limit::Band(Level::Range(b), lo, hi) => {
                b != own && frame(b) == frame(own) && band(lo, hi)
            }
            Limit::Band(Level::Subsystem(q), lo, hi) => {
                let z = craft(own).and_then(|s| s.subsystems);
                z.is_some_and(|z| value(&z, q).is_some()) && band(lo, hi)
            }
            Limit::LongestGap(ref a, _) | Limit::LeastContactPerDay(ref a, _) if a.is_empty() => {
                false
            }
            Limit::LongestGap(_, l) | Limit::LongestEclipse(_, l) => positive(l),
            Limit::LeastContactPerDay(_, l) => positive(l) && l <= DAY.to_seconds() && span >= DAY,
        };
        ok && craft(own).is_some()
    }

    /// The other spacecraft of a range.
    pub(crate) fn range(&self) -> Option<SpacecraftId> {
        if let Limit::Band(Level::Range(b), ..) = self.limit { Some(b) } else { None }
    }

    /// g at `t` s past `s.epoch` for the state `x` there and, for a range, the other's `b`; NaN for a
    /// subsystem level, whose g the run takes from the substeps.
    pub(crate) fn margin(&self, s: &Segment, t: f64, x: &State, b: Option<&State>) -> f64 {
        match &self.limit {
            Limit::LongestGap(a, _) | Limit::LeastContactPerDay(a, _) => {
                a.iter().map(|a| a.value(s, t, &x.to_vector())).reduce(f64::max).unwrap_or(f64::NAN)
            }
            Limit::LongestEclipse(e, _) => e.value(s, t, &x.to_vector()),
            Limit::Band(level, min, max) => {
                level.value(x, b, None).map_or(f64::NAN, |q| band(q, *min, *max))
            }
        }
    }
}

/// The margin of `own`'s `level` in [`min`, `max`] at the recorded `world`, in the level's unit, negative outside;
/// `None` if the world lacks what the level reads. For a band that a run accepts.
#[must_use]
pub fn margin(
    level: &Level,
    min: f64,
    max: f64,
    own: SpacecraftId,
    world: &WorldState,
) -> Option<f64> {
    let craft = |id: SpacecraftId| world.spacecraft.get(id.0 as usize);
    let s = craft(own)?;
    let other = if let Level::Range(b) = *level { craft(b) } else { None };
    let q = level.value(&s.orbit, other.map(|o| &o.orbit), s.subsystems.as_ref())?;
    Some(band(q, min, max))
}

/// A band's g at `q`.
fn band(q: f64, min: f64, max: f64) -> f64 {
    (q - min).min(max - q)
}

/// One `pieces` call (ADR 0054, amendment item 3): constraint `place`'s pieces in s past `epoch`, until `end`.
pub(crate) struct Call {
    pub(crate) place: usize,
    pub(crate) epoch: Epoch,
    pub(crate) negative: bool,
    pub(crate) pieces: Vec<Piece>,
    pub(crate) end: Epoch,
}

impl Call {
    /// Constraint `k`'s call at `place` on [t0, t1] s past `epoch`, its margin `g`: 60 s parts for every margin.
    pub(crate) fn new(
        k: &Constraint,
        place: usize,
        epoch: Epoch,
        [t0, t1]: [f64; 2],
        mut g: impl FnMut(f64) -> Result<f64, PropagationError>,
    ) -> Result<Self, PropagationError> {
        let least = matches!(k.limit, Limit::Band(..));
        // A level can rest on a bound, which is met, but `pieces` cuts where g reaches 0 and not where it leaves it: a
        // band's g is lifted off 0, by a term that rounding drops from any |g| above 4e-292. Adding -0 changes nothing.
        let lift = if least { f64::MIN_POSITIVE } else { -0.0 };
        let mut g = |t| g(t).map(|g| g + lift);
        let mut pieces = pieces(t0, t1, 60.0, least, &mut g)?;
        let negative = if least { g(t0)? } else { pieces[0].value } < 0.0;
        for p in pieces.iter_mut().filter(|_| least) {
            p.value -= lift;
        }
        Ok(Self { place, epoch, negative, pieces, end: epoch + Duration::from_seconds(t1) })
    }
}

/// One stretch in which a constraint is not met.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Violation {
    /// The constraint's place in the slice given to the run.
    pub constraint: usize,
    /// `None`: open at the tally's first epoch.
    pub start: Option<Epoch>,
    /// `None`: open at the end.
    pub end: Option<Epoch>,
    /// The worst margin, in the constraint's unit; negative.
    pub worst: f64,
    /// Where `worst` is reached.
    pub at: Epoch,
}

/// How a tally folds pieces (ADR 0054, "Amendment: the tally").
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fold {
    /// A band: runs of negative pieces.
    Level,
    /// Negative runs longer than this, s.
    Longest(f64),
    /// Met time per 86 400 s window from this epoch under this, s.
    Daily(f64, Epoch),
}

/// ET seconds in a `Daily` window.
const DAY: Duration = Duration::from_seconds(86_400.0);

/// The state of one constraint between calls.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Tally {
    /// The first epoch: the fork, else known once a piece is folded.
    pub(crate) first: Option<Epoch>,
    /// The open run's start, and its least `value` with its epoch.
    open: Option<(Epoch, Option<(f64, Epoch)>)>,
    least: Option<(f64, Epoch)>,
    /// Met time so far in the window holding the next piece's E(`from`): calls tile the plan.
    contact: Duration,
}

impl Tally {
    /// An empty tally that counts from the fork `first`, or without one from its first piece.
    pub(crate) fn since(first: Option<Epoch>) -> Self {
        Self { first, ..Self::default() }
    }

    /// Folds one call's pieces and returns the violations they end.
    pub fn fold(
        &mut self,
        f: Fold,
        c: usize,
        epoch: Epoch,
        negative: bool,
        p: &[Piece],
    ) -> Vec<Violation> {
        let e = |t| epoch + Duration::from_seconds(t);
        let mut out = Vec::new();
        for (i, q) in p.iter().filter(|q| q.from < q.to).enumerate() {
            let first = *self.first.get_or_insert(e(q.from));
            // Seconds do not hold every nanosecond: a call cut at the first epoch begins there, not a few ns off.
            let cut = (first - epoch).to_seconds();
            let [from, to, at] = [q.from, q.to, q.at].map(|t| if t <= cut { first } else { e(t) });
            let met = negative == (i % 2 == 1);
            if met {
                out.extend(self.finish(f, c, from, Some(from)));
            } else {
                lower(&mut self.open.get_or_insert((from, None)).1, q.value, at);
            }
            if f == Fold::Level {
                lower(&mut self.least, q.value, at);
            }
            if let Fold::Daily(l, s) = f {
                let mut start = s + (from - s).floor(DAY);
                while et(to) >= et(start + DAY) {
                    let end = start + DAY;
                    if met {
                        self.contact += end - max_by_key(from, start, |&e| et(e));
                    }
                    if et(first) <= et(start) {
                        let m = self.contact.to_seconds() - l;
                        lower(&mut self.least, m, end);
                        out.extend((m < 0.0).then_some(Violation {
                            constraint: c,
                            start: Some(start),
                            end: Some(end),
                            worst: m,
                            at: end,
                        }));
                    }
                    (start, self.contact) = (end, Duration::ZERO);
                }
                if met {
                    self.contact += to - max_by_key(from, start, |&e| et(e));
                }
            }
        }
        out
    }

    /// Ends the tally at the plan's end and returns the violation still open.
    pub fn close(&mut self, f: Fold, c: usize, end: Epoch) -> Option<Violation> {
        self.finish(f, c, end, None)
    }

    /// The least margin so far and its epoch.
    #[must_use]
    pub fn least(&self) -> Option<(f64, Epoch)> {
        self.least
    }

    /// Ends the open run at `t`, reported as `end` (`None` at `close`), and returns its violation.
    fn finish(&mut self, f: Fold, c: usize, t: Epoch, end: Option<Epoch>) -> Option<Violation> {
        let (start, worst) = self.open.take()?;
        let shown = (Some(start) != self.first).then_some(start);
        let (start, worst, at) = match f {
            Fold::Level => worst.filter(|w| w.0 < 0.0).map(|(w, at)| (shown, w, at))?,
            Fold::Longest(l) => {
                let m = l - (t - start).to_seconds();
                lower(&mut self.least, m, t);
                (m < 0.0).then_some((shown.map(|s| s + Duration::from_seconds(l)), m, t))?
            }
            Fold::Daily(..) => return None,
        };
        Some(Violation { constraint: c, start, end, worst, at })
    }
}

/// Keeps the least value that is not NaN, with its epoch; a tie keeps the first.
fn lower(m: &mut Option<(f64, Epoch)>, value: f64, at: Epoch) {
    if !value.is_nan() && m.is_none_or(|(w, _)| value < w) {
        *m = Some((value, at));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_band_has_its_g_lifted() {
        // -0 is met, and only a g taken as it is keeps the sign bit.
        let gap = Constraint { spacecraft: SpacecraftId(0), limit: Limit::LongestGap(vec![], 1.0) };
        let epoch = Epoch::from_et_seconds(0.0);
        let call = Call::new(&gap, 0, epoch, [0.0, 60.0], |_| Ok(-0.0)).expect("reads");
        assert_eq!((call.negative, call.pieces.len()), (false, 1));
        assert_eq!(call.pieces[0].value.to_bits(), (-0.0_f64).to_bits());
    }

    /// Two ET epochs 1 ns apart, the earlier first, that `Epoch`'s own order ties (`tests/scales.rs`).
    fn tied() -> [Epoch; 2] {
        let start = Epoch::from_et_seconds(1e8);
        let [a, b] =
            [1_629_893_951.0, 1_629_893_952.0].map(|ns| start + Duration::from_nanoseconds(ns));
        assert!(a.cmp(&b).is_eq() && et(a) < et(b));
        [a, b]
    }

    /// Folds one piece of `seconds` from `from`, met or not, into `t`'s windows of at least `l` s from `start`.
    fn daily(
        t: &mut Tally,
        (l, start): (f64, Epoch),
        from: Epoch,
        seconds: f64,
        met: bool,
    ) -> Vec<Violation> {
        let piece = Piece { from: 0.0, to: seconds, at: 0.0, value: 0.0 };
        t.fold(Fold::Daily(l, start), 0, from, !met, &[piece])
    }

    #[test]
    fn a_daily_window_is_not_judged_a_nanosecond_before_its_end() {
        let [a, b] = tied();
        let (window, hundred) = ((1.0, b - DAY), Duration::from_seconds(100.0));
        let mut t = Tally::since(Some(b - DAY));
        assert_eq!(daily(&mut t, window, a - hundred, 100.0, false), []);
        let judged = daily(&mut t, window, a, 10.0, false);
        assert_eq!(judged.iter().map(|v| v.end).collect::<Vec<_>>(), [Some(b)]);
    }

    #[test]
    fn a_daily_window_a_nanosecond_before_the_first_epoch_is_not_judged() {
        let [a, b] = tied();
        assert_eq!(daily(&mut Tally::default(), (1.0, a), b, 86_500.0, false), []);
    }

    #[test]
    fn contact_a_nanosecond_into_a_daily_window_counts_from_there() {
        // From b, 1 ns into the window from a: 10 s of the 10 s to its end, and all but 1 ns of the whole window. 2e-11 s
        // is an ulp of 86 400 s.
        let [a, b] = tied();
        let window = (86_400.0, a - DAY);
        let before = || {
            let mut t = Tally::since(Some(a - DAY));
            daily(&mut t, window, a - DAY, 86_400.0, true);
            t
        };
        let mut t = before();
        daily(&mut t, window, b, 10.0, true);
        assert_eq!(t.contact, Duration::from_seconds(10.0));
        let judged = daily(&mut before(), window, b, 86_500.0, true);
        approx::assert_abs_diff_eq!(judged[0].worst, -1e-9, epsilon = 2e-11);
    }

    #[test]
    fn an_angle_has_no_margin() {
        // A run refuses a band on one (`Constraint::valid`): its value wraps.
        let (epoch, frame) = (Epoch::from_et_seconds(0.0), apsis_core::frame::FrameId::EARTH_J2000);
        let (position, velocity) = ([7e6, 0.0, 0.0].into(), [0.0, 5e3, 6e3].into());
        let x = State { epoch, frame, position, velocity };
        for angle in [Element::Raan, Element::ArgPeriapsis, Element::TrueAnomaly] {
            assert_eq!(Level::Element(angle, 3.986e14).value(&x, None, None), None);
        }
    }
}
