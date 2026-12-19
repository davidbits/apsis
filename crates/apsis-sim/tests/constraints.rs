//! Mission constraints in the run (ADR 0054, "Amendment: the tally") against closed forms, in two-body worlds.

use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{frame::FrameId, kepler, state::CartesianState as State};
use apsis_sim::constraint::{Constraint, Level, Limit, Violation};
use apsis_sim::optimise::Element;
use apsis_sim::run::{Detector, Plan, Run, RunCheckpoint, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::Vector3;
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

/// The epoch `t` s of TT after `start()`: the run advances in TT (ADR 0043), which drifts 3e-10 from ET.
fn at(t: f64) -> Epoch {
    Epoch::from_tt_duration(start().to_tt_duration() + Duration::from_seconds(t))
}

fn near(got: Option<Epoch>, want: Option<f64>, tol: f64) -> bool {
    got.zip(want).is_some_and(|(g, w)| (g - at(w)).to_seconds().abs() < tol)
        || got.is_none() && want.is_none()
}

/// A circular orbit of radius `r` m about the centre, at angle `phi` from the node, inclination `i` rad.
fn circ(r: f64, phi: f64, i: f64) -> State {
    let ((s, c), (si, ci), v) = (phi.sin_cos(), i.sin_cos(), (MU / r).sqrt());
    let position = Vector3::new(c, s * ci, s * si) * r;
    State {
        epoch: start(),
        frame: FrameId::EARTH_J2000,
        position,
        velocity: Vector3::new(-s, c * ci, c * si) * v,
    }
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
    };
    let spacecraft = orbits.iter().map(|&orbit| SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems: None,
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

/// What one `next_sample` call returned and left.
#[derive(Debug, PartialEq)]
struct Call {
    sample: Option<WorldState>,
    events: Vec<StateEvent>,
    violations: Vec<Violation>,
    least: Vec<Option<(f64, Epoch)>>,
    cp: RunCheckpoint,
}

/// A run of `p`, from `from` if given, watching `cs` if any.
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

/// Every call up to the first `None`, which is included.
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
    plan(&[kepler::propagate(&perigee, MOON, period() / 4.0)], end, method, vec![])
}

fn perigee(k: f64) -> f64 {
    (k - 0.25) * period()
}

#[test]
fn altitude_band_matches_kepler() {
    // Band [500, 1000] km: below it within +-since_perigee(500 km) of a perigee, above it from since_perigee(1000 km)
    // to T minus that. Worst there: rp - R - 500 km at perigee, 1000 km - (ra - R) at apogee. Ends 1e-6 s, ADR 0054's
    // bound for roots; worst 1e-5 m and its epoch 1e-2 s (golden section to 1e-3 s).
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
        assert!(near(g.start, Some(s), 1e-6) && near(g.end, end, 1e-6), "{g:?} against {s}, {e}");
        assert!(
            (g.worst - worst).abs() < 1e-5 && near(Some(g.at), Some(t), 1e-2),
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
            near(g.start, t(-half), 1e-6) && near(g.end, t(half), 1e-6),
            "{g:?} about {centre}"
        );
        assert!((g.worst - worst).abs() < 1e-5, "{g:?} against {worst}");
    }
}
