//! Mission constraints in the run (ADR 0054, "Amendment: the tally") against closed forms, in two-body worlds.

use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{EventFunction, Integrator, Method};
use apsis_core::{frame::FrameId, kepler, state::CartesianState as State, subsystem::Quantity};
use apsis_sim::constraint::{Constraint, Level, Limit, Tally, Violation};
use apsis_sim::optimise::Element;
use apsis_sim::run::{Detector, Plan, Run, RunCheckpoint, RunError, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Vector3, Vector6};
use std::f64::consts::PI;

const MU: f64 = 3.986004418e14;
const MOON: f64 = 4.902800066e12;
const R_MOON: f64 = 1.7374e6;
const DOP: Method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
/// The lunar orbit of ADR 0054: semi-major axis, m, and eccentricity; END is the run's length, s.
const A: f64 = 2.5e6;
const E: f64 = 0.2;
const END: f64 = 31_000.0;

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

/// `t` s after `start()` in TT, which an Earth-centred segment advances in; `et` for a Moon-centred one (ADR 0043).
fn at(t: f64) -> Epoch {
    Epoch::from_tt_duration(start().to_tt_duration() + Duration::from_seconds(t))
}

fn et(t: f64) -> Epoch {
    start() + Duration::from_seconds(t)
}

fn near(got: Option<Epoch>, want: Option<f64>, tol: f64, scale: fn(f64) -> Epoch) -> bool {
    got.zip(want).is_some_and(|(g, w)| (g - scale(w)).to_seconds().abs() < tol)
        || got.is_none() && want.is_none()
}

/// A circular orbit of radius `r` m about the centre, at angle `phi` from the node, inclination `i` rad.
fn circ(r: f64, phi: f64, i: f64) -> State {
    let ((s, c), (si, ci), v) = (phi.sin_cos(), i.sin_cos(), (MU / r).sqrt());
    let (position, velocity) =
        (Vector3::new(c, s * ci, s * si) * r, Vector3::new(-s, c * ci, c * si) * v);
    State { epoch: start(), frame: FrameId::EARTH_J2000, position, velocity }
}

fn plan(orbits: &[State], end: f64, method: Method, events: Vec<Event>) -> Plan {
    let integrator = Integrator { method, max_steps: 1_000_000 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let spacecraft = orbits.iter().map(|&orbit| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    let state = WorldState { spacecraft: spacecraft.collect() };
    let world = World::new(vec![config; orbits.len()].into(), state).expect("lengths");
    let end = start() + Duration::from_seconds(end);
    Plan { world, end, output: 60.0 * Unit::Second, schedule: Schedule::new(events) }
}

fn forces(n: usize, mu: f64) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu }) as Box<dyn ForceModel>]).collect()
}

fn band(spacecraft: u32, level: Level, min: f64, max: f64) -> Constraint {
    Constraint { spacecraft: SpacecraftId(spacecraft), limit: Limit::Band(level, min, max) }
}

/// Each constraint's least margin and its epoch.
type Least = Vec<Option<(f64, Epoch)>>;

#[derive(Debug, PartialEq)]
struct Call {
    sample: Option<WorldState>,
    events: Vec<StateEvent>,
    violations: Vec<Violation>,
    least: Least,
    cp: RunCheckpoint,
}

fn begin<'a>(
    p: &Plan,
    f: &'a [Vec<Box<dyn ForceModel>>],
    cs: &'a [Constraint],
    dets: &'a [Vec<Detector>],
    from: Option<RunCheckpoint>,
) -> Run<'a> {
    let run = match from {
        None => Run::new(p.clone(), f, dets, &[]),
        Some(cp) => Run::resume(p.clone(), f, dets, &[], cp),
    };
    let mut run = run.expect("valid plan");
    if !cs.is_empty() {
        run.constrain(cs).expect("valid constraints");
    }
    run
}

fn calls(mut run: Run) -> Vec<Call> {
    let mut out: Vec<Call> = vec![];
    while out.last().is_none_or(|c| c.sample.is_some()) {
        let sample = run.next_sample().expect("propagates").cloned();
        let (events, violations) = (run.events().to_vec(), run.violations().to_vec());
        out.push(Call { sample, events, violations, least: run.least(), cp: run.checkpoint() });
    }
    out
}

fn violations(calls: &[Call]) -> Vec<Violation> {
    calls.iter().flat_map(|c| c.violations.clone()).collect()
}

fn mean_motion() -> f64 {
    (MOON / A.powi(3)).sqrt()
}

fn period() -> f64 {
    2.0 * PI / mean_motion()
}

/// Seconds after perigee at which the altitude `alt` m is reached on the way out: Kepler's equation
/// M = E - e sin E at r = a (1 - e cos E) = R + alt.
fn since_perigee(alt: f64) -> f64 {
    let big_e = ((1.0 - (R_MOON + alt) / A) / E).acos();
    (big_e - E * big_e.sin()) / mean_motion()
}

/// The orbit at mean anomaly pi/2, so perigee passes are at (k - 1/4) T s.
fn lunar(method: Method, end: f64) -> Plan {
    let frame = FrameId { centre: 301, orientation: 1 };
    let (r, v) = (A * (1.0 - E), (MOON * (1.0 + E) / (A * (1.0 - E))).sqrt());
    let perigee =
        State { epoch: start(), frame, position: Vector3::x() * r, velocity: Vector3::y() * v };
    // `propagate` advances the epoch too; the plan starts at `start()`.
    let orbit = State { epoch: start(), ..kepler::propagate(&perigee, MOON, period() / 4.0) };
    plan(&[orbit], end, method, vec![])
}

fn perigee(k: f64) -> f64 {
    (k - 0.25) * period()
}

#[test]
fn altitude_band_matches_kepler() {
    // Band [500, 1000] km: below it within +-since_perigee(500 km) of a perigee, above it from since_perigee(1000 km) to
    // T minus that; worst rp - R - 500 km at perigee, 1000 km - (ra - R) at apogee. Ends 1e-6 s (ET: a Moon-centred
    // segment), worst 1e-5 m, its epoch 1e-2 s (ADR 0054).
    let (lo, hi, half) = (since_perigee(500e3), since_perigee(1000e3), period() / 2.0);
    let (rp, ra) = (A * (1.0 - E), A * (1.0 + E));
    let mut want = vec![];
    for k in 0..4 {
        let (p, a) = (perigee(f64::from(k)), perigee(f64::from(k)) + half);
        want.push((p - lo, p + lo, rp - R_MOON - 500e3, p));
        want.push((a - (half - hi), a + (half - hi), 1000e3 - (ra - R_MOON), a));
    }
    want.retain(|w| w.1 > 0.0 && w.0 < END);
    let (f, cs) = (forces(1, MOON), [band(0, Level::Altitude(R_MOON), 500e3, 1000e3)]);
    let got = violations(&calls(begin(&lunar(DOP, END), &f, &cs, &[], None)));
    assert_eq!(got.len(), want.len());
    for (g, &(s, e, worst, t)) in got.iter().zip(&want) {
        let end = (e < END).then_some(e);
        assert!(
            near(g.start, Some(s), 1e-6, et) && near(g.end, end, 1e-6, et),
            "{g:?} against {s}, {e}"
        );
        assert!(
            (g.worst - worst).abs() < 1e-5 && near(Some(g.at), Some(t), 1e-2, et),
            "{g:?} against {worst} at {t}"
        );
    }
}

#[test]
fn inclination_opens_at_burn() {
    // At the node, r = r x and v = v (0, cos i, sin i): dv along the orbit normal turns the velocity by atan(dv/v)
    // about x, so a circular orbit has i = i0 + atan(dv/v) from then on. After one revolution it is at the node again.
    let (r, i0, dv, deg) = (7e6_f64, 51.6_f64.to_radians(), 150.0, 1.0_f64.to_radians());
    let revolution = 2.0 * PI * (r.powi(3) / MU).sqrt();
    let burn = ImpulsiveManeuver {
        epoch: at(revolution),
        delta_v: [0.0, 0.0, dv].into(),
        axes: Axes::Rtn,
    };
    let events = vec![Event::Maneuver(SpacecraftId(0), burn)];
    let p = plan(&[circ(r, 0.0, i0)], 1.5 * revolution, DOP, events);
    // The band's top is i0 + 0.5 deg: the margin is that minus i0 + atan(dv/v), 1e-12 rad (ADR 0054).
    let cs = [band(0, Level::Element(Element::Inclination, MU), i0 - deg, i0 + deg / 2.0)];
    let got = violations(&calls(begin(&p, &forces(1, MU), &cs, &[], None)));
    let turn = (dv / (MU / r).sqrt()).atan();
    assert_eq!(got.len(), 1);
    assert!(
        (got[0].start.expect("opens") - burn.epoch).abs() <= Duration::from_nanoseconds(1.0),
        "{:?}",
        got[0]
    );
    assert_eq!(got[0].end, None);
    assert!((got[0].worst - (deg / 2.0 - turn)).abs() < 1e-12, "{:?}", got[0]);
}

#[test]
fn range_matches_circles() {
    // Coplanar circles r1 = 7000 km, r2 = 7500 km, the second 1 rad ahead: the angle between them is 1 - w t with
    // w = n1 - n2, and d^2 = r1^2 + r2^2 - 2 r1 r2 cos. Band [600, 14000] km: under 600 km for |angle - 2 pi m| < alpha
    // (worst (r2 - r1) - 600 km), over 14000 km for |angle - pi - 2 pi m| < pi - beta (worst 14000 - (r1 + r2) km),
    // alpha and beta the arccos of the law at the limits. Ends 1e-6 s and worst 1e-5 m (ADR 0054).
    let (r1, r2, min, max) = (7e6_f64, 7.5e6_f64, 600e3, 14e6);
    let w = (MU / r1.powi(3)).sqrt() - (MU / r2.powi(3)).sqrt();
    let angle = |d: f64| ((r1 * r1 + r2 * r2 - d * d) / (2.0 * r1 * r2)).acos();
    let (alpha, gamma) = (angle(min), PI - angle(max));
    let orbits = [circ(r1, 0.0, 0.0), circ(r2, 1.0, 0.0)];
    let cs = [band(0, Level::Range(SpacecraftId(1)), min, max)];
    let got = violations(&calls(begin(
        &plan(&orbits, 70_000.0, DOP, vec![]),
        &forces(2, MU),
        &cs,
        &[],
        None,
    )));
    let want =
        [(0.0, alpha, r2 - r1 - min), (PI, gamma, max - r1 - r2), (2.0 * PI, alpha, r2 - r1 - min)];
    assert_eq!(got.len(), 3);
    for (g, (centre, half, worst)) in got.iter().zip(want) {
        let t = |x: f64| Some((1.0 + centre + x) / w);
        assert!(
            near(g.start, t(-half), 1e-6, at) && near(g.end, t(half), 1e-6, at),
            "{g:?} about {centre}"
        );
        assert!((g.worst - worst).abs() < 1e-5, "{g:?} against {worst}");
    }
}

#[test]
fn a_range_forked_while_rising_takes_its_least_at_the_fork() {
    // The circles of `range_matches_circles`: closest, 500 km, at 1 / w = 9430 s, and under 600 km for 430 s each
    // side. Forked 200 s after it, the range only rises until the violation ends. The fork's own positions give the
    // margin there, 1e-5 m (ADR 0054); epochs may round 1e-6 s before the fork.
    let (r1, r2, min) = (7e6_f64, 7.5e6_f64, 600e3);
    let w = (MU / r1.powi(3)).sqrt() - (MU / r2.powi(3)).sqrt();
    let p = plan(&[circ(r1, 0.0, 0.0), circ(r2, 1.0, 0.0)], 11_000.0, DOP, vec![]);
    let (f, cs) = (forces(2, MU), [band(0, Level::Range(SpacecraftId(1)), min, f64::INFINITY)]);
    let mut run = begin(&p, &f, &[], &[], None);
    while run.origin().fork.is_none_or(|t| t < at(1.0 / w + 200.0)) {
        _ = run.next_sample().expect("propagates");
    }
    let point = run.origin().fork.expect("sampled");
    let [a, b] = [0, 1].map(|i| run.world().state().spacecraft[i].orbit.position);
    let want = (a - b).norm() - min;
    let mut branch = run.fork().expect("after a sample");
    branch.constrain(&cs);
    let out = calls(branch.start().expect("starts"));
    let (got, least) = (violations(&out), out.last().expect("calls").least[0].expect("judged"));
    assert!(got.len() == 1 && got[0].start.is_none(), "{got:?}");
    for (value, epoch) in [least, (got[0].worst, got[0].at)] {
        let after = (epoch - point).to_seconds() > -1e-6;
        assert!(after && (value - want).abs() < 1e-5, "{value} m at {epoch}, at the fork {want} m");
    }
}

struct Z;

impl EventFunction for Z {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[2]
    }
}

const KICK: f64 = 1800.5;

/// Two spacecraft, 12 000 s. The first, 2 % over circular speed, leaves the 450 to 560 km band at about 600 s (E = 0.65
/// rad); the range passes 25 000 km at about 1300 s (1.22 rad at 9.3e-4 rad/s). The kick at `KICK` is inside both.
fn busy() -> (Plan, Vec<Constraint>) {
    let kick =
        ImpulsiveManeuver { epoch: et(KICK), delta_v: [0.0, 100.0, 0.0].into(), axes: Axes::Rtn };
    let fast = circ(6.878e6, 0.0, 51.6_f64.to_radians());
    let orbits = [
        State { velocity: fast.velocity * 1.02, ..fast },
        circ(26.56e6, 0.0, 55.0_f64.to_radians()),
    ];
    let events = vec![Event::Maneuver(SpacecraftId(0), kick)];
    let (alt, range) = (Level::Altitude(6.378e6), Level::Range(SpacecraftId(1)));
    (
        plan(&orbits, 12_000.0, DOP, events),
        vec![band(0, alt, 450e3, 560e3), band(0, range, 0.0, 25e6)],
    )
}

#[test]
fn no_bit_changes() {
    let (p, cs) = busy();
    let (f, dets) = (forces(2, MU), vec![vec![Detector { id: 0, function: Box::new(Z) }], vec![]]);
    let (with, without) =
        (calls(begin(&p, &f, &cs, &dets, None)), calls(begin(&p, &f, &[], &dets, None)));
    assert!(violations(&with).len() >= 2 && with.iter().any(|c| !c.events.is_empty()));
    assert_eq!(with.last().expect("calls").cp.constraints.len(), 2);
    let kick = et(KICK);
    // After the kick the first spacecraft's perigee is 691.7 km, over the 560 km ceiling, so its altitude violation
    // (open since about 600 s) stays open to the end: end `None`. The range one ends at 5927 s. Each constraint has
    // exactly one violation starting before the kick and ending after it or never.
    for place in 0..2 {
        let across = |v: &&Violation| {
            v.constraint == place
                && v.start.is_some_and(|s| s < kick)
                && v.end.is_none_or(|e| e > kick)
        };
        assert_eq!(
            violations(&with).iter().filter(across).count(),
            1,
            "constraint {place} across the kick"
        );
    }
    let bare = |c: &Call| {
        (c.sample.clone(), c.events.clone(), RunCheckpoint { constraints: vec![], ..c.cp.clone() })
    };
    assert_eq!(
        with.iter().map(bare).collect::<Vec<_>>(),
        without.iter().map(bare).collect::<Vec<_>>()
    );
}

/// The violations and least margin each call delivered.
fn tail(c: &[Call]) -> Vec<(Vec<Violation>, Least)> {
    c.iter().map(|c| (c.violations.clone(), c.least.clone())).collect()
}

/// `busy`'s margin of `constraint` in `w`, m.
fn margin(w: &WorldState, constraint: usize) -> f64 {
    let [a, b] = [0, 1].map(|i| w.spacecraft[i].orbit.position);
    let bands = [(a.norm() - 6.378e6, 450e3, 560e3), ((a - b).norm(), 0.0, 25e6)];
    let (value, min, max) = bands[constraint];
    (value - min).min(max - value)
}

/// Checks a fork's violations against the calls `after` its `sample`; returns how many were open at the fork.
fn forked_after(sample: &WorldState, after: &[Call], forked: &[Violation]) -> usize {
    let point = sample.spacecraft[0].orbit.epoch;
    let mut whole = violations(after);
    whole.retain(|w| w.end.is_none_or(|e| e > point));
    assert_eq!(forked.len(), whole.len(), "fork at {point}");
    let mut opened = 0;
    for (g, w) in forked.iter().zip(&whole) {
        let why = format!("fork at {point}: {g:?} against {w:?}");
        if w.start.is_some_and(|s| s >= point) {
            assert_eq!(g, w, "{why}");
            continue;
        }
        assert_eq!((g.constraint, g.start, g.end), (w.constraint, None, w.end), "{why}");
        opened += 1;
        if w.at > point {
            let off = (g.at - w.at).to_seconds().abs();
            assert!((g.worst - w.worst).abs() < 1e-5 && off < 1e-2, "{why}");
        } else {
            // What is left is no worse than the whole, and at least as bad as every sample of it.
            let least = after
                .iter()
                .filter_map(|c| c.sample.as_ref())
                .filter(|s| g.end.is_none_or(|e| s.spacecraft[0].orbit.epoch <= e))
                .map(|s| margin(s, g.constraint))
                .fold(margin(sample, g.constraint), f64::min);
            assert!(g.at >= point && g.worst >= w.worst && g.worst <= least + 1e-5, "{why}");
        }
    }
    opened
}

#[test]
fn resume_at_every_sample() {
    // From the checkpoint after call j the calls j + 1 on equal the whole run's, violations and least. A fork there,
    // started with `constrain`, counts from the fork, the sample's epoch: it reports the whole run's violations to come
    // that end after it. One starting after the fork is kept bit for bit; one in force at it is open (`None`) and ends
    // as before. Its worst is the whole run's (1e-5 m, 1e-2 s, ADR 0054) if that is after the fork, else no lower than
    // it and no higher than any margin sampled from the fork to its end. At the plan's end: nothing.
    let (p, cs) = busy();
    let f = forces(2, MU);
    let full = calls(begin(&p, &f, &cs, &[], None));
    assert!(violations(&full).len() >= 3);
    let mut opened_before = 0;
    for (j, c) in full.iter().enumerate().take(full.len() - 1) {
        let resumed = calls(begin(&p, &f, &cs, &[], Some(c.cp.clone())));
        assert_eq!(tail(&resumed), tail(&full[j + 1..]), "resumed after call {j}");
        let mut branch =
            begin(&p, &f, &[], &[], Some(c.cp.clone())).fork().expect("after a sample");
        branch.constrain(&cs);
        let out = calls(branch.start().expect("starts"));
        let forked = violations(&out);
        if j + 2 == full.len() {
            let least = &out.last().expect("calls").least;
            let nothing = forked.is_empty() && least.iter().all(Option::is_none);
            assert!(nothing, "a fork at the plan's end: {forked:?}, least {least:?}");
            continue;
        }
        let sample = c.sample.as_ref().expect("sample");
        opened_before += forked_after(sample, &full[j + 1..], &forked);
    }
    assert!(opened_before > 0, "some fork must be inside a violation");
}

#[test]
fn least_is_none_until_a_piece_folds_then_the_least_margin() {
    // A floor 100 km under perigee is never violated: least 100 km at the first perigee, 3/4 T in (bounds as the band test).
    let floor = A * (1.0 - E) - R_MOON - 100e3;
    let cs = [band(0, Level::Altitude(R_MOON), floor, f64::INFINITY)];
    let (p, f) = (lunar(DOP, 0.75 * period() + 1500.0), forces(1, MOON));
    let run = begin(&p, &f, &cs, &[], None);
    assert_eq!(run.least(), [None]);
    let all = calls(run);
    assert!(violations(&all).is_empty() && all[0].least == [None]);
    let (value, epoch) = all.last().expect("calls").least[0].expect("pieces");
    assert!(
        (value - 100e3).abs() < 1e-5 && near(Some(epoch), Some(perigee(1.0)), 1e-2, et),
        "{value} at {epoch}"
    );
}

#[test]
fn violations_arrive_with_the_call_that_reaches_their_end_by_place_and_the_open_one_with_none() {
    // Floors of 501 and 500 km: perigee k ends at (k - 1/4) T + since_perigee(floor), 3.75 s apart in one call for k = 1
    // and 2, so place order differs from time order; k = 3 is open at the end. Rk4 steps of 20 s divide the 60 s output, so
    // the delivering point is ceil(end / 60) minutes, the first one at or past END for the open violations.
    let floors = [501e3, 500e3];
    let cs = floors.map(|lo| band(0, Level::Altitude(R_MOON), lo, f64::INFINITY));
    let f = forces(1, MOON);
    let run = begin(&lunar(Method::Rk4 { step: 20.0 }, END), &f, &cs, &[], None);
    let all = calls(run).into_iter().zip(0_u32..);
    let got: Vec<_> = all
        .flat_map(|(c, k)| {
            c.violations.into_iter().map(move |v| (f64::from(k) * 60.0, v.constraint, v.end))
        })
        .collect();
    let mut want = vec![];
    for k in 1..=3 {
        for (place, lo) in floors.iter().enumerate() {
            let end = perigee(f64::from(k)) + since_perigee(*lo);
            want.push(((end.min(END) / 60.0).ceil() * 60.0, place, (end < END).then_some(end)));
        }
    }
    want.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(&want) {
        assert!((g.0, g.1) == (w.0, w.1) && near(g.2, w.2, 1e-3, et), "{g:?} against {w:?}");
    }
}

#[test]
fn constrain_refuses_what_the_amendment_lists() {
    let other = FrameId { centre: 301, orientation: 1 };
    let orbits =
        [circ(7e6, 0.0, 0.0), circ(7.5e6, 1.0, 0.0), State { frame: other, ..circ(8e6, 2.0, 0.0) }];
    let (p, f) = (plan(&orbits, 3600.0, DOP, vec![]), forces(3, MU));
    let (alt, range) = (Level::Altitude(6.378e6), |b| Level::Range(SpacecraftId(b)));
    let (inc, nan, inf) = (|mu| Level::Element(Element::Inclination, mu), f64::NAN, f64::INFINITY);
    let refused = [
        ("unknown spacecraft", band(3, alt, 0.0, 1.0)),
        ("range to an unknown spacecraft", band(0, range(3), 0.0, 1.0)),
        ("range to itself", band(0, range(0), 0.0, 1.0)),
        ("range across frames", band(0, range(2), 0.0, 1.0)),
        ("min equals max", band(0, alt, 1.0, 1.0)),
        ("min over max", band(0, alt, 2.0, 1.0)),
        ("NaN min", band(0, alt, nan, 1.0)),
        ("NaN max", band(0, alt, 0.0, nan)),
        ("both infinite", band(0, alt, -inf, inf)),
        ("angle that is not i", band(0, Level::Element(Element::Raan, MU), 0.0, 1.0)),
        ("mu zero", band(0, inc(0.0), 0.0, 1.0)),
        ("mu negative", band(0, inc(-MU), 0.0, 1.0)),
        ("mu NaN", band(0, inc(nan), 0.0, 1.0)),
        ("mu infinite", band(0, inc(inf), 0.0, 1.0)),
        ("radius zero", band(0, Level::Altitude(0.0), 0.0, 1.0)),
        ("radius negative", band(0, Level::Altitude(-1.0), 0.0, 1.0)),
        ("radius NaN", band(0, Level::Altitude(nan), 0.0, 1.0)),
        ("radius infinite", band(0, Level::Altitude(inf), 0.0, 1.0)),
        ("subsystem", band(0, Level::Subsystem(Quantity::Energy), 0.0, 1.0)),
        (
            "no access",
            Constraint { spacecraft: SpacecraftId(0), limit: Limit::LongestGap(vec![], 60.0) },
        ),
    ];
    let accepted = [
        band(0, alt, 0.0, 1e9),
        band(0, range(1), 0.0, 1e9),
        band(0, inc(MU), 0.0, inf),
        band(1, alt, -inf, 0.0),
    ];
    let bad = [band(0, range(0), 0.0, 1.0)];
    let new = || Run::new(p.clone(), &f, &[], &[]).expect("valid plan");
    for (name, c) in &refused {
        assert_eq!(new().constrain(std::slice::from_ref(c)), Err(RunError::InvalidPlan), "{name}");
    }
    assert_eq!(new().constrain(&accepted), Ok(()), "the controls");
    let mut late = new();
    assert!(late.next_sample().expect("propagates").is_some());
    assert_eq!(late.constrain(&accepted), Err(RunError::InvalidPlan), "after a sample");
    let mut b = late.fork().expect("after a sample");
    b.constrain(&bad);
    assert_eq!(b.start().err(), Some(RunError::InvalidPlan), "a branch refuses at start");
    let mut b = late.fork().expect("after a sample");
    b.constrain(&accepted);
    assert!(b.start().is_ok());
    for (tallies, ok) in [(0, true), (4, true), (1, false), (3, false), (5, false)] {
        let cp =
            RunCheckpoint { constraints: vec![Tally::default(); tallies], ..late.checkpoint() };
        let mut resumed = Run::resume(p.clone(), &f, &[], &[], cp).expect("valid");
        assert_eq!(resumed.constrain(&accepted).is_ok(), ok, "{tallies} tallies for 4 constraints");
    }
}

#[test]
fn resume_keeps_tallies_when_steps_end_on_samples() {
    // Rk4 steps of 20 s divide the 60 s output, so every third sample is also a step end. Resumed with the checkpoint's
    // tallies, such a call ends exactly at the last delivery: it is delivered already, and folding it again (`end >=`
    // for `end >` in the drop) would repeat its pieces. Floor 500 km: the perigee violation ends between samples.
    let (f, cs) = (forces(1, MOON), [band(0, Level::Altitude(R_MOON), 500e3, f64::INFINITY)]);
    let p = lunar(Method::Rk4 { step: 20.0 }, 12_000.0);
    let full = calls(begin(&p, &f, &cs, &[], None));
    assert_eq!(violations(&full).len(), 1, "perigee at 8413 s");
    for (j, c) in full.iter().enumerate().take(full.len() - 1) {
        let resumed = calls(begin(&p, &f, &cs, &[], Some(c.cp.clone())));
        assert_eq!(tail(&resumed), tail(&full[j + 1..]), "resumed after call {j}");
    }
}

// A level resting on a bound: g = 0 is met, a rest starts or ends nothing, and a least of exactly 0 is 0.0. Every rest
// here is exact in f64 (bit-identical spacecraft, an equatorial orbit, a bound computed as the level computes it).

/// Two circular equatorial 7000 km orbits with bit-identical states, so their range is exactly 0. With a `turn`, both
/// maneuver at `KICK`, so both cut a step there and stay bit-identical up to it: the first by nothing, the second
/// turning its velocity `turn` rad out of the plane at the same speed, (T, N) = v (cos - 1, sin) in RTN.
fn twins(turn: Option<f64>, end: f64) -> Plan {
    let (r, v) = (7e6_f64, (MU / 7e6).sqrt());
    let kick = |id, turn: f64| {
        let delta_v = [0.0, v * (turn.cos() - 1.0), v * turn.sin()].into();
        let kick = ImpulsiveManeuver { epoch: at(KICK), delta_v, axes: Axes::Rtn };
        Event::Maneuver(SpacecraftId(id), kick)
    };
    let events = turn.map_or(vec![], |turn| vec![kick(0, 0.0), kick(1, turn)]);
    plan(&[circ(r, 0.0, 0.0); 2], end, DOP, events)
}

#[test]
fn a_range_resting_on_its_lower_bound_is_met_with_least_zero() {
    // Identical states and forces: d = 0 at every time, so g = min(d - 0, inf - d) = 0.
    let (p, f) = (twins(None, 6000.0), forces(2, MU));
    let cs = [band(0, Level::Range(SpacecraftId(1)), 0.0, f64::INFINITY)];
    let got = calls(begin(&p, &f, &cs, &[], None));
    assert_eq!(violations(&got), []);
    assert_eq!(got.last().expect("calls").least, [Some((0.0, start()))]);
}

#[test]
fn a_range_leaving_zero_is_violated_over_a_zero_ceiling_from_the_maneuver() {
    // Two circles of radius r through one point at angle theta: d = 2 r sin(theta / 2) |sin n (t - KICK)|. So d >= 0 is
    // met by a floor of 0, and a ceiling of 0 is violated from KICK (1 ns, a jump at an act), open at the end, worst
    // -2 r sin(theta / 2) a quarter period on (1e-5 m, its epoch 1e-2 s: ADR 0054).
    let (r, turn) = (7e6_f64, 0.01_f64);
    let quarter = PI / 2.0 * (r.powi(3) / MU).sqrt();
    let (p, f) = (twins(Some(turn), KICK + 1.6 * quarter), forces(2, MU));
    let range = Level::Range(SpacecraftId(1));
    let floor = calls(begin(&p, &f, &[band(0, range, 0.0, f64::INFINITY)], &[], None));
    assert_eq!(violations(&floor), []);
    assert_eq!(floor.last().expect("calls").least, [Some((0.0, start()))]);
    let ceiling = [band(0, range, f64::NEG_INFINITY, 0.0)];
    let got = violations(&calls(begin(&p, &f, &ceiling, &[], None)));
    assert_eq!(got.len(), 1, "{got:?}");
    assert!(near(got[0].start, Some(KICK), 1e-9, at) && got[0].end.is_none(), "{got:?}");
    let worst = -2.0 * r * (turn / 2.0).sin();
    assert!((got[0].worst - worst).abs() < 1e-5, "{got:?} against {worst}");
    assert!(near(Some(got[0].at), Some(KICK + quarter), 1e-2, at), "{got:?}");
}

/// A plan on a Moon orbit from `position` and `velocity`, and the altitude there as the level computes it: g = 0.
fn from_bound(position: Vector3<f64>, velocity: Vector3<f64>, end: f64) -> (Plan, f64) {
    let frame = FrameId { centre: 301, orientation: 1 };
    let orbit = State { epoch: start(), frame, position, velocity };
    (plan(&[orbit], end, DOP, vec![]), position.norm() - R_MOON)
}

#[test]
fn an_altitude_climbing_from_its_floor_is_met_with_least_zero() {
    // From periapsis r = a (1 - e cos E) only rises until apoapsis, and is above rp until the next periapsis.
    let (rp, vp) = (A * (1.0 - E), (MOON * (1.0 + E) / (A * (1.0 - E))).sqrt());
    let (p, floor) = from_bound(Vector3::x() * rp, Vector3::y() * vp, 0.75 * period());
    let (f, cs) = (forces(1, MOON), [band(0, Level::Altitude(R_MOON), floor, f64::INFINITY)]);
    let got = calls(begin(&p, &f, &cs, &[], None));
    assert_eq!(violations(&got), []);
    assert_eq!(got.last().expect("calls").least, [Some((0.0, start()))]);
}

#[test]
fn an_altitude_descending_from_its_floor_is_violated_from_the_start() {
    // At eccentric anomaly E' = -pi/2: r = a, position a (-e, -sqrt(1 - e^2)), velocity (a n, 0), inbound. Kepler:
    // M = E' - e sin E' = -(pi/2 - e), so periapsis is tau = (pi/2 - e) / n on and r = a again at 2 tau. Violated from
    // the first epoch (start `None`) to 2 tau (1e-6 s), worst rp - a = -a e (1e-5 m) at tau (1e-2 s): ADR 0054.
    let tau = (PI / 2.0 - E) / mean_motion();
    let position = Vector3::new(-E, -(1.0 - E * E).sqrt(), 0.0) * A;
    let (p, floor) = from_bound(position, Vector3::x() * A * mean_motion(), 3.0 * tau);
    let (f, cs) = (forces(1, MOON), [band(0, Level::Altitude(R_MOON), floor, f64::INFINITY)]);
    let got = violations(&calls(begin(&p, &f, &cs, &[], None)));
    assert_eq!(got.len(), 1, "{got:?}");
    assert!(got[0].start.is_none() && near(got[0].end, Some(2.0 * tau), 1e-6, et), "{got:?}");
    assert!((got[0].worst + A * E).abs() < 1e-5, "{got:?} against {}", -A * E);
    assert!(near(Some(got[0].at), Some(tau), 1e-2, et), "{got:?} against {tau}");
}

/// The inclination a normal maneuver at `KICK` leaves an equatorial circular 7000 km orbit off its plane by, rad, and
/// the maneuver: an impulse, or a 100 s burn of 250 N on 1000 kg.
fn normal(burn: bool) -> (f64, Event, f64) {
    let (r, id) = (7e6_f64, SpacecraftId(0));
    let v = (MU / r).sqrt();
    if !burn {
        // v gains dv along the orbit normal: the plane turns by atan(dv / v).
        let kick = ImpulsiveManeuver {
            epoch: at(KICK),
            delta_v: [0.0, 0.0, 150.0].into(),
            axes: Axes::Rtn,
        };
        return ((150.0 / v).atan(), Event::Maneuver(id, kick), 1e-9);
    }
    // Under a normal acceleration f the RTN triad turns at the constant (f / v, 0, n), so the normal runs a cone of
    // half angle beta = atan(f / (v n)) at W = |(f / v, n)|: after d s it is 2 asin(sin beta sin(W d / 2)) off. The
    // isp of 1e12 s burns 3e-9 kg. acos near +-1 reads 0 up to 1.5e-8 rad, which f / v passes in 4.5e-4 s: the start
    // is within 1e-3 s.
    let (f, n, d) = (0.25, v / r, 100.0);
    let thrust = Thrust { force: [0.0, 0.0, 250.0].into(), isp: 1e12, axes: Axes::Rtn };
    let burn = FiniteBurn { start: at(KICK), duration: d * Unit::Second, thrust };
    let beta = (f / (v * n)).atan();
    let off = 2.0 * (beta.sin() * ((f / v).hypot(n) * d / 2.0).sin()).asin();
    (off, Event::Burn(id, burn), 1e-3)
}

#[test]
fn an_inclination_resting_on_a_bound_is_violated_only_when_a_maneuver_takes_it_out() {
    // Equatorial: z = vz = 0, so h is along z and i is exactly 0 prograde and exactly pi retrograde until the
    // maneuver, which raises the one and lowers the other by `off`. Bound at the start's i on the side it moves to:
    // violated from the maneuver, open at the end, worst -off (1e-10 rad: the integrator's rtol 1e-13 and the burnt
    // mass, 3e-12 of 1000 kg). On the other side: met, least exactly 0.0 at the start.
    let (r, inf) = (7e6_f64, f64::INFINITY);
    let cases = [
        (1.0, 0.0, inf, false),
        (1.0, -inf, 0.0, true),
        (-1.0, -inf, PI, false),
        (-1.0, PI, inf, true),
    ];
    for burn in [false, true] {
        let (off, event, tol) = normal(burn);
        for (sense, lo, hi, out) in cases {
            let flat = circ(r, 0.0, 0.0);
            let orbit = State { velocity: flat.velocity * sense, ..flat };
            let p = plan(&[orbit], 4000.0, DOP, vec![event]);
            let cs = [band(0, Level::Element(Element::Inclination, MU), lo, hi)];
            let got = calls(begin(&p, &forces(1, MU), &cs, &[], None));
            let (found, why) = (violations(&got), format!("burn {burn} [{lo}, {hi}]"));
            if out {
                assert_eq!(found.len(), 1, "{why}: {found:?}");
                let v = found[0];
                assert!(near(v.start, Some(KICK), tol, at) && v.end.is_none(), "{why}: {v:?}");
                assert!((v.worst + off).abs() < 1e-10, "{why}: {v:?} against {off}");
            } else {
                assert_eq!(found, [], "{why}");
                assert_eq!(got.last().expect("calls").least, [Some((0.0, start()))], "{why}");
            }
        }
    }
}

#[test]
fn resume_and_fork_while_resting_give_the_unbroken_runs_violations_and_least() {
    // d = 0 at every time without a maneuver, and up to it with one: from each checkpoint the later calls, and a fork's
    // there (which copies the tallies), equal the whole run's bit for bit.
    let range = Level::Range(SpacecraftId(1));
    let cs = [band(0, range, 0.0, f64::INFINITY), band(0, range, f64::NEG_INFINITY, 0.0)];
    let f = forces(2, MU);
    for p in [twins(None, 6000.0), twins(Some(0.01), 4000.0)] {
        let full = calls(begin(&p, &f, &cs, &[], None));
        for (j, c) in full.iter().enumerate().take(full.len() - 1) {
            let resumed = || begin(&p, &f, &cs, &[], Some(c.cp.clone()));
            assert_eq!(tail(&calls(resumed())), tail(&full[j + 1..]), "resumed after call {j}");
            let fork = resumed().fork().expect("after a sample").start().expect("starts");
            assert_eq!(tail(&calls(fork)), tail(&full[j + 1..]), "forked after call {j}");
        }
    }
}
