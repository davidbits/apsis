//! A constraint's margin and a craft's power evaluated from a recorded row (ADR 0057, "Amendment: the run's files",
//! item 3) against closed forms, CSPICE `gfposc` passes and the runs that make the rows. The models are ADR 0050's
//! and ADR 0054's.

use approx::assert_abs_diff_eq;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::propagator::{Integrator, Method};
use apsis_core::state::CartesianState as State;
use apsis_core::subsystem::{Quantity, SubsystemState, Subsystems};
use apsis_sim::constraint::{self, Constraint, Level, Limit};
use apsis_sim::optimise::Element;
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch};

const EARTH: FrameId = FrameId::EARTH_J2000;
/// The start of the runs, ET s (`access_passes.csv`).
const T0: f64 = 802_048_000.0;
const ID: SpacecraftId = SpacecraftId(0);
const OTHER: SpacecraftId = SpacecraftId(1);

fn after(t: f64) -> Epoch {
    Epoch::from_et_seconds(T0) + Duration::from_seconds(t)
}

fn state(t: f64, frame: FrameId, position: [f64; 3], velocity: [f64; 3]) -> State {
    State { epoch: after(t), frame, position: position.into(), velocity: velocity.into() }
}

/// A recorded row of a craft: its orbit and, if it has subsystems, their state.
fn row(orbit: State, subsystems: Option<SubsystemState>) -> SpacecraftState {
    SpacecraftState {
        orbit,
        propellant_mass: 200.0,
        covariance: None,
        attitude: None,
        subsystems,
        control: None,
    }
}

/// A plan from `T0` for `end` s, sampled every `output` s, of one craft per row (DOP853 at rtol = atol = 1e-13).
fn plan(
    crafts: &[(Option<Subsystems>, SpacecraftState)],
    end: f64,
    output: f64,
    events: Vec<Event>,
) -> Plan {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 };
    let config = crafts.iter().map(|(subsystems, _)| SpacecraftConfig {
        name: "s".into(),
        dry_mass: 800.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: None,
        subsystems: subsystems.clone(),
        control: None,
    });
    let spacecraft = crafts.iter().map(|c| c.1).collect();
    let world = World::new(config.collect(), WorldState { spacecraft });
    Plan {
        world: world.expect("parts match their states"),
        end: after(end),
        output: Duration::from_seconds(output),
        schedule: Schedule::new(events),
    }
}

fn point_mass(mu: f64) -> Vec<Vec<Box<dyn ForceModel>>> {
    vec![vec![Box::new(PointMass { mu })]]
}

fn energy(joules: f64) -> SubsystemState {
    SubsystemState { mode: 0, energy: Some(joules), data: None, temperature: None }
}

/// Craft 0 far from the origin and craft 1 with its position `r` m and its velocity `v` m/s.
fn world(r: [f64; 3], v: [f64; 3], z: Option<SubsystemState>) -> WorldState {
    let other = state(0.0, EARTH, [2e7, 0.0, 0.0], [0.0, 4e3, 0.0]);
    let own = state(0.0, EARTH, r, v);
    WorldState { spacecraft: vec![row(other, None), row(own, z)] }
}

/// The margin of craft 1 in bands about its level's value `q`: inside, on and outside each bound, and one-sided.
fn check_bands(level: Level, world: &WorldState, q: f64, d: f64, tolerance: f64) {
    let cases = [
        (q - 2.0 * d, q + 3.0 * d, 2.0 * d),
        (q - 3.0 * d, q + 2.0 * d, 2.0 * d),
        (q, q + d, 0.0),
        (q - d, q, 0.0),
        (q + d, q + 3.0 * d, -d),
        (q - 3.0 * d, q - d, -d),
        (f64::NEG_INFINITY, q + d, d),
        (f64::NEG_INFINITY, q - d, -d),
        (q - d, f64::INFINITY, d),
        (q + d, f64::INFINITY, -d),
    ];
    for (min, max, expected) in cases {
        let got = constraint::margin(&level, min, max, OTHER, world).expect("a value");
        assert!((got - expected).abs() <= tolerance, "{level:?} [{min}, {max}]: {got}, {expected}");
    }
}

#[test]
fn altitude_margin_is_the_distance_to_the_nearer_bound() {
    // |r| = 1.4e6 |(3, 4, 0)| = 7e6 m, exact in f64; above 6e6 m: q = 1e6 m, and every difference is exact.
    let w = world([4.2e6, 5.6e6, 0.0], [0.0, 0.0, 7.5e3], None);
    check_bands(Level::Altitude(6e6), &w, 1e6, 1e5, 0.0);
}

#[test]
fn element_margins_are_of_the_osculating_orbit() {
    // At perigee, r = rp on x and v normal to it, v^2 = mu (1 + e) / rp, tilted by i about x: a = rp / (1 - e) =
    // 7e6 / 0.9 = 7 777 777.777... m, e = 0.1, i = pi / 6. Rounding: a few ulps of a (1e-9 m), e and i (1e-16).
    let (mu, rp, ecc) = (3.986_004_418e14_f64, 7e6, 0.1);
    let speed = (mu * (1.0 + ecc) / rp).sqrt();
    let (sin, cos) = std::f64::consts::FRAC_PI_6.sin_cos();
    let w = world([rp, 0.0, 0.0], [0.0, speed * cos, speed * sin], None);
    let level = |element| Level::Element(element, mu);
    check_bands(level(Element::SemiMajorAxis), &w, 7e7 / 9.0, 1e3, 1e-6);
    check_bands(level(Element::Eccentricity), &w, ecc, 0.01, 1e-12);
    check_bands(level(Element::Inclination), &w, std::f64::consts::FRAC_PI_6, 0.01, 1e-12);
}

#[test]
fn range_margin_is_of_the_distance_to_the_named_craft() {
    // Craft 1 less craft 0 at (2e7, 0, 0) is (3, 4, 12) km: 13 km, exact in f64.
    let w = world([2.0003e7, 4e3, 1.2e4], [0.0, 4e3, 0.0], None);
    check_bands(Level::Range(ID), &w, 1.3e4, 100.0, 0.0);
}

#[test]
fn subsystem_margins_are_of_the_rows_stored_quantities() {
    let z =
        SubsystemState { mode: 0, energy: Some(5e5), data: Some(2e6), temperature: Some(290.0) };
    let w = world([7e6, 0.0, 0.0], [0.0, 7.5e3, 0.0], Some(z));
    check_bands(Level::Subsystem(Quantity::Energy), &w, 5e5, 1e3, 0.0);
    check_bands(Level::Subsystem(Quantity::Data), &w, 2e6, 1e3, 0.0);
    check_bands(Level::Subsystem(Quantity::Temperature), &w, 290.0, 5.0, 0.0);
}

#[test]
fn a_margin_of_what_the_world_lacks_is_none() {
    // Craft 0 has no subsystems, craft 1 a battery only; there is no craft 2.
    let w = world([7e6, 0.0, 0.0], [0.0, 7.5e3, 0.0], Some(energy(5e5)));
    let (mu, absent) = (3.986_004_418e14, SpacecraftId(2));
    let stored = Level::Subsystem;
    let cases = [
        (Level::Altitude(6.4e6), absent),
        (Level::Element(Element::Eccentricity, mu), absent),
        (Level::Range(ID), absent),
        (Level::Range(absent), OTHER),
        (stored(Quantity::Energy), absent),
        (stored(Quantity::Energy), ID),
        (stored(Quantity::Data), OTHER),
        (stored(Quantity::Temperature), OTHER),
    ];
    for (level, own) in cases {
        assert_eq!(constraint::margin(&level, 0.0, 1.0, own, &w), None, "{level:?} of {own:?}");
    }
}

#[test]
fn a_runs_rows_are_below_their_band_bound_exactly_during_its_violation() {
    // Two-body, a = rp / 0.9, e = 0.1, from perigee. Altitude above 6.4e6 m at most 1e6 m: |r| passes 7.4e6 m at
    // cos E = (1 - r / a) / e, t = (E - e sin E) sqrt(a^3 / mu) = 1060.6087 s, and is above it until past the end at
    // 3000 s (apogee 3413 s). Rows every 60 s: 1020 s is before, 1080 s after. 1e-3 s: the integrator's 1e-13.
    let mu = 3.986_004_418e14_f64;
    let speed = (mu * 1.1 / 7e6).sqrt();
    let orbit = state(0.0, EARTH, [7e6, 0.0, 0.0], [0.0, speed, 0.0]);
    let p = plan(&[(None, row(orbit, None))], 3000.0, 60.0, vec![]);
    let (level, min, max) = (Level::Altitude(6.4e6), 0.0, 1e6);
    let constraints = [Constraint { spacecraft: ID, limit: Limit::Band(level, min, max) }];
    let forces = point_mass(mu);
    let mut run = Run::new(p, &forces, &[], &[]).expect("valid plan");
    run.constrain(&constraints).expect("valid constraint");
    let (mut margins, mut violations) = (vec![], vec![]);
    loop {
        let sample = run.next_sample().expect("propagates").cloned();
        violations.extend(run.violations().to_vec());
        let Some(world) = sample else { break };
        let got = constraint::margin(&level, min, max, ID, &world).expect("a value");
        margins.push((world.spacecraft[0].orbit.epoch, got));
    }
    assert_eq!(violations.len(), 1);
    let start = violations[0].start.expect("starts inside the run");
    assert_abs_diff_eq!((start - after(0.0)).to_seconds(), 1_060.608_7, epsilon = 1e-3);
    assert_eq!((margins.len(), violations[0].end), (51, None));
    for (k, &(epoch, got)) in margins.iter().enumerate() {
        assert_eq!(got < 0.0, epoch > start, "row {k}: {got}");
        assert!(got.abs() > 0.0, "row {k}: {got}");
    }
}
