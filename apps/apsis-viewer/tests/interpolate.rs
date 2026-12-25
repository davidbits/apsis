//! `world_at` between the samples of a 60 s run against the same run drained every second, which is the same
//! trajectory (ADR 0011).

use approx::assert_relative_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::maneuver::{Axes, FiniteBurn, G0, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::subsystem::{Environment, Failure, SubsystemState};
use apsis_core::{frame::FrameId, state::CartesianState};
use apsis_io::scenario;
use apsis_sim::run::{Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use apsis_viewer::interpolate::{Drawn, Impulse, applied, world_at};
use apsis_viewer::source::decided;
use hifitime::{Epoch, Unit};
use nalgebra::{Matrix3, Matrix6, UnitQuaternion, Vector3, Vector6};
use std::{iter::from_fn, path::Path};

const MU: f64 = 3.986004418e14;
const LEO: f64 = 6.878e6;
const DRY: f64 = 800.0;
const PROP: f64 = 200.0;
/// The coarse output, s.
const H: f64 = 60.0;
/// Dense output against itself at another time is off by truncation: 1.2e-5 m and 1.5e-7 m/s measured by
/// `apsis-sim/tests/run.rs` (DOP853, 1e-13).
const NOISE: [f64; 2] = [1e-4, 1e-6];
/// Rounding of one state: an ulp is 1e-9 m at 7e6 m and 1e-12 m/s at 8e3 m/s.
const ROUNDING: [f64; 2] = [1e-8, 1e-11];
/// Bound on |r''''|, m/s^4: a Kepler orbit has mu^2 / r^5 (1 + O(e)); 1.2 covers e and the burns here, with a
/// perigee above 6850 km.
fn snap() -> f64 {
    1.2 * MU * MU / 6.85e6_f64.powi(5)
}

/// Cubic Hermite error for |r''''| <= `m4`: h^4 / 384 m4 in position, sqrt(3) / 216 h^3 m4 in velocity
/// (Birkhoff and de Boor).
fn smooth(m4: f64) -> [f64; 2] {
    [m4 * H.powi(4) / 384.0 + NOISE[0], m4 * 3.0_f64.sqrt() / 216.0 * H.powi(3) + NOISE[1]]
}

/// An impulse dv taken out as dv (t - tb) leaves the gravity gradient's answer to it, G dv (t - tb)^3 / 6 with
/// |G| = 2 mu / r^3: a jump J in r''', whose Hermite error over every tb and t is at most J h^3 / 192 and
/// 0.01616 J h^2 (the maximum of the Hermite basis applied to (t - tb)+^3 / 6).
fn impulsive(dv: f64) -> [f64; 2] {
    let (jump, s) = (2.0 * MU / 6.85e6_f64.powi(3) * dv, smooth(snap()));
    [s[0] + jump * H.powi(3) / 192.0, s[1] + 0.01616 * jump * H * H]
}

fn at(t: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + t * Unit::Second
}

/// 5 deg/s about an axis off the body's: 300 deg between samples, so a slerp of the two ends turns the wrong way.
fn spin() -> Attitude {
    let orientation = UnitQuaternion::from_scaled_axis(Vector3::new(0.2, -0.4, 0.7));
    Attitude { orientation, rate: Vector3::new(1.0, 1.2, 1.24).normalize() * 5.0_f64.to_radians() }
}

/// One craft per `(radius, spinning)`: 1.005 times circular speed at 51.6 deg. Equal moments of inertia keep
/// the body rate constant.
fn plan(crafts: &[(f64, bool)], end: f64, events: Vec<Event>) -> Plan {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 1_000_000 };
    let inertia =
        MassProperties::new(Matrix3::identity() * 100.0, Matrix3::zeros()).expect("valid");
    let config = crafts.iter().map(|&(_, spins)| SpacecraftConfig {
        name: "s".into(),
        dry_mass: DRY,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: spins.then_some(inertia),
        subsystems: None,
        control: None,
        vehicle: None,
    });
    let spacecraft = crafts.iter().map(|&(r, spins)| {
        let (v, i) = (1.005 * (MU / r).sqrt(), 51.6_f64.to_radians());
        let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
        let position = Vector3::x() * r;
        SpacecraftState {
            orbit: CartesianState {
                epoch: at(0.0),
                frame: FrameId::EARTH_J2000,
                position,
                velocity,
            },
            propellant_mass: PROP,
            covariance: None,
            attitude: spins.then(spin),
            subsystems: None,
            control: None,
            phase: Phase::Free,
        }
    });
    let state = WorldState { spacecraft: spacecraft.collect() };
    Plan {
        world: World::new(config.collect::<Vec<_>>().into(), state).expect("paired"),
        end: at(end),
        output: 60 * Unit::Second,
        schedule: Schedule::new(events),
    }
}

fn impulse(id: u32, t: f64, axes: Axes, dv: [f64; 3]) -> Event {
    let maneuver = ImpulsiveManeuver { epoch: at(t), delta_v: dv.into(), axes };
    Event::Maneuver(SpacecraftId(id), maneuver)
}

fn drain(
    plan: Plan,
    forces: &[Vec<Box<dyn ForceModel>>],
    environment: &[Environment],
) -> Vec<WorldState> {
    let mut run = Run::with_subsystems(plan, forces, &[], &[], environment, None).expect("valid");
    from_fn(|| run.next_sample().expect("propagates").cloned()).collect()
}

/// The impulses of `plan`, whose spacecraft have no subsystems, so that all are applied.
fn every(plan: &Plan) -> Vec<Impulse> {
    applied(&decided(plan, &[]), true)
}

/// The samples `world_at` is given (after the start) and the truth at every second from the start.
fn runs(plan: &Plan) -> (Vec<WorldState>, Vec<WorldState>) {
    let forces: Vec<Vec<Box<dyn ForceModel>>> = (plan.world.config().iter())
        .map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>])
        .collect();
    let fine = Plan { output: 1 * Unit::Second, ..plan.clone() };
    (drain(plan.clone(), &forces, &[]).split_off(1), drain(fine, &forces, &[]))
}

fn close(got: &Drawn, want: &SpacecraftState, tolerance: [f64; 2], what: &str) {
    let dr = (got.position - want.orbit.position).norm();
    let dv = (got.velocity - want.orbit.velocity).norm();
    assert!(dr <= tolerance[0] && dv <= tolerance[1], "{what}: {dr} m, {dv} m/s");
}

/// `got` against the engine's `want`: position and velocity within `tolerance`, m and m/s; the rest of a craft
/// without a burn, covariance or subsystems is exact, its attitude to the integrator's 1e-13 a step, under 1e-9 rad.
fn near(got: &Drawn, want: &SpacecraftState, tolerance: [f64; 2], what: &str) {
    close(got, want, tolerance, what);
    assert_eq!(got.attitude.is_some(), want.attitude.is_some(), "{what}");
    if let Some((q, a)) = got.attitude.zip(want.attitude) {
        let angle = q.angle_to(&a.orientation);
        assert!(angle <= 1e-9, "{what}: {angle} rad");
    }
    assert_eq!((got.covariance, got.subsystems), (None, None), "{what}");
}

/// Every craft at every second of `plan`, within `tolerance(craft, interval)`; propellant is constant.
fn follows(plan: &Plan, tolerance: impl Fn(usize, u32) -> [f64; 2]) {
    let (samples, truth) = runs(plan);
    for (t, world) in (0_u32..).zip(&truth) {
        let drawn = world_at(plan, &every(plan), &samples, at(t.into()));
        assert_eq!(drawn.len(), world.spacecraft.len());
        for (i, (got, want)) in drawn.iter().zip(&world.spacecraft).enumerate() {
            near(got, want, tolerance(i, t / 60), &format!("craft {i} at {t} s"));
            // Rounding of a linear blend of two equal 200 kg: a few ulp, under 4 eps = 9e-16 relative.
            assert_relative_eq!(got.propellant, want.propellant_mass, max_relative = 1e-14);
        }
    }
}

/// [`follows`] for one craft whose impulses, of `dv` m/s in all, are inside interval `k`.
fn follows_burns(spins: bool, events: Vec<Event>, k: u32, dv: f64) {
    let plan = plan(&[(LEO, spins)], 1200.0, events);
    follows(&plan, |_, i| if i == k { impulsive(dv) } else { smooth(snap()) });
}

#[test]
fn coasting_is_within_the_hermite_bound() {
    follows(&plan(&[(LEO, false)], 1200.0, vec![]), |_, _| smooth(snap()));
}

#[test]
fn an_impulse_inside_an_interval_is_taken_out_and_added_back() {
    // Without the removal the error is dv h / 8, 84 m.
    let burn = impulse(0, 637.5, Axes::Rtn, [3.0, 10.0, -4.0]);
    follows_burns(false, vec![burn], 10, 11.2);
}

#[test]
fn an_impulse_on_a_sample_is_taken_out_of_the_interval_before_it_only() {
    // At the burn's epoch the sample is already burnt, so nothing is left over: the coasting bound everywhere.
    let burn = impulse(0, 600.0, Axes::Inertial, [3.0, 10.0, -4.0]);
    follows(&plan(&[(LEO, false)], 1200.0, vec![burn]), |_, _| smooth(snap()));
}

#[test]
fn an_impulse_in_the_first_interval_starts_from_the_plans_world() {
    // Body axes, on a spinning craft: the delta-v turns with the attitude at the burn. At the plan start the
    // plan's world is not yet burnt, unlike a later interval's first sample.
    for t in [0.0, 23.5] {
        let burn = impulse(0, t, Axes::Body, [3.0, 10.0, -4.0]);
        follows_burns(true, vec![burn], 0, 11.2);
    }
}

#[test]
fn two_impulses_in_one_interval_are_both_taken_out() {
    let first = impulse(0, 610.5, Axes::Inertial, [3.0, 10.0, -4.0]);
    let second = impulse(0, 645.5, Axes::Rtn, [-2.0, -6.0, 3.0]);
    follows_burns(false, vec![first, second], 10, 11.2 + 7.0);
}

#[test]
fn a_finite_burn_is_within_the_bound_of_its_thrust_jumps() {
    let thrust = Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn };
    let burn = FiniteBurn { start: at(630.5), duration: 300 * Unit::Second, thrust };
    let plan = plan(&[(LEO, false)], 1200.0, vec![Event::Burn(SpacecraftId(0), burn)]);
    let (samples, truth) = runs(&plan);
    let flow = thrust.force.norm() / (thrust.isp * G0);
    let acceleration = thrust.force.norm() / (DRY + PROP - flow * 300.0);
    for (t, world) in (0_u32..).zip(&truth) {
        let (got, want) =
            (world_at(&plan, &every(&plan), &samples, at(t.into())), &world.spacecraft[0]);
        // Under thrust r'''' also has the RTN turn of the force and the gravity gradient on it, 3 n^2 a.
        // The start (k = 10) and stop (k = 15) jump r'' by a: the Hermite error over every tb and t of
        // a (t - tb)+^2 / 2 is at most 0.01616 a h^2 and a h / 12.
        let k = t / 60;
        let n2 = MU / LEO.powi(3);
        let powered = (10..=15).contains(&k);
        let mut tolerance = smooth(snap() + if powered { 3.0 * n2 * acceleration } else { 0.0 });
        // The engine's burnt mass is flow dt, with dt and the stop to the nanosecond: 1.4e-10 kg at this flow,
        // and rounding of 200 kg is 3e-14 kg; 1e-9 kg covers both. A propellant kink inside an interval adds at
        // most flow h / 4 when linear.
        let mut kink = 1e-9;
        if k == 10 || k == 15 {
            tolerance[0] += 0.01616 * acceleration * H * H;
            tolerance[1] += acceleration * H / 12.0;
            kink += flow * H / 4.0;
        }
        near(&got[0], want, tolerance, &format!("at {t} s"));
        let off = (got[0].propellant - want.propellant_mass).abs();
        assert!(off <= kink, "at {t} s: {off} kg");
    }
}

#[test]
fn at_is_clamped_to_the_plan_start_and_the_last_sample() {
    // Burns in the first and last intervals: an unclamped add-back would grow past either end.
    let burns = [23.5, 577.5].map(|t| impulse(0, t, Axes::Inertial, [3.0, 10.0, -4.0]));
    let plan = plan(&[(LEO, true)], 600.0, burns.into());
    let (samples, truth) = runs(&plan);
    for (t, want) in [(-100.0, &truth[0]), (700.0, &truth[600])] {
        let got = world_at(&plan, &every(&plan), &samples, at(t));
        near(&got[0], &want.spacecraft[0], ROUNDING, &format!("at {t} s"));
    }
    // Five samples of a plan that ends at 600 s: the last sample, not the plan's end, is the limit.
    let got = world_at(&plan, &every(&plan), &samples[..5], at(700.0));
    near(&got[0], &truth[300].spacecraft[0], ROUNDING, "past five samples");
}

#[test]
fn two_spacecraft_come_back_in_id_order() {
    // Only the second burns; the higher orbit has a smaller snap and gradient, so the LEO bounds hold.
    let burn = impulse(1, 637.5, Axes::Rtn, [3.0, 10.0, -4.0]);
    let plan = plan(&[(LEO, false), (7.5e6, false)], 1200.0, vec![burn]);
    follows(&plan, |i, k| if i == 1 && k == 10 { impulsive(11.2) } else { smooth(snap()) });
}

#[test]
fn a_constant_spins_attitude_is_exact() {
    let plan = plan(&[(LEO, true)], 600.0, vec![]);
    follows(&plan, |_, _| smooth(snap()));
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn the_mode_steps_at_the_later_sample_and_levels_and_covariance_are_linear() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/leo-power.toml");
    let mut s = scenario::load(&path).expect("loads");
    let sigma = Vector6::new(100.0, 100.0, 100.0, 0.1, 0.1, 0.1);
    let p0 = Covariance::new(&Matrix6::from_diagonal(&sigma.component_mul(&sigma))).expect("valid");
    s.plan.world.spacecraft_mut(SpacecraftId(0)).expect("one craft").covariance = Some(p0);
    let samples = drain(s.plan.clone(), &s.forces, &s.environment).split_off(1);
    let second = Plan { output: 1 * Unit::Second, ..s.plan.clone() };
    let truth = drain(second, &s.forces, &s.environment);
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let mut held = 0;
    for (t, world) in truth.iter().enumerate() {
        let drawn = world_at(&s.plan, &[], &samples, start + Unit::Second * t as f64);
        // The fine run's states at the two coarse samples around t.
        let [a, b] = [t / 60 * 60, (t / 60 * 60 + 60).min(truth.len() - 1)];
        let (a, b) = (truth[a].spacecraft[0], truth[b].spacecraft[0]);
        let u = (t % 60) as f64 / H;
        // Rounding of one linear blend.
        let lerp = |x: f64, y: f64| x + (y - x) * u;
        let got: SubsystemState = drawn[0].subsystems.expect("subsystems");
        let [za, zb] = [a, b].map(|s| s.subsystems.expect("subsystems"));
        assert_eq!(got.mode, za.mode, "at {t} s");
        held += u32::from(world.spacecraft[0].subsystems.expect("subsystems").mode != got.mode);
        for (got, x, y) in [
            (got.energy, za.energy, zb.energy),
            (got.data, za.data, zb.data),
            (got.temperature, za.temperature, zb.temperature),
        ] {
            let (got, x, y) = (got.expect("level"), x.expect("level"), y.expect("level"));
            assert_relative_eq!(got, lerp(x, y), max_relative = 1e-12);
        }
        let [pa, pb] = [a, b].map(|s| s.covariance.expect("covariance").matrix());
        let want = pa.zip_map(&pb, lerp);
        let got = drawn[0].covariance.expect("covariance");
        assert!((got - want).norm() <= 1e-12 * want.norm(), "covariance at {t} s");
    }
    // The run changes mode between samples, so the step is seen.
    assert!(held > 0);
}

/// `leo-power` with `act` at its epoch and then an RTN impulse at 637.5 s, which the run must skip in `mode`:
/// with no velocity step the coasting bound holds.
fn skips(act: impl Fn(Epoch) -> Event, mode: u16) {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/leo-power.toml");
    let mut s = scenario::load(&path).expect("loads");
    let start = s.plan.world.state().spacecraft[0].orbit.epoch;
    let maneuver = ImpulsiveManeuver {
        epoch: start + 637.5 * Unit::Second,
        delta_v: [3.0, 10.0, -4.0].into(),
        axes: Axes::Rtn,
    };
    s.plan.end = start + 1200 * Unit::Second;
    s.plan.schedule = Schedule::new(vec![
        act(start + 610.5 * Unit::Second),
        Event::Maneuver(SpacecraftId(0), maneuver),
    ]);
    let run = Run::with_subsystems(s.plan.clone(), &s.forces, &[], &[], &s.environment, None);
    let (mut run, mut samples, mut outcomes) = (run.expect("valid"), vec![], vec![]);
    while let Some(world) = run.next_sample().expect("propagates").cloned() {
        samples.push(world);
        outcomes.extend_from_slice(run.outcomes());
    }
    samples.remove(0);
    let impulses = applied(&decided(&s.plan, &outcomes), false);
    let second = Plan { output: 1 * Unit::Second, ..s.plan.clone() };
    let truth = drain(second, &s.forces, &s.environment);
    // Skipped: applied, the 10 m/s along track would change the orbit's energy by v dv = 7.6e4 J/kg; the
    // integration at 1e-12 keeps its 3e7 J/kg to far better than 1 J/kg.
    let mu = s.mu.expect("an Earth GM");
    let energy = |t: usize| {
        let orbit = truth[t].spacecraft[0].orbit;
        orbit.velocity.norm_squared() / 2.0 - mu / orbit.position.norm()
    };
    assert!((energy(638) - energy(637)).abs() < 1.0);
    assert_eq!(truth[638].spacecraft[0].subsystems.expect("subsystems").mode, mode);
    for (t, world) in truth.iter().enumerate() {
        let drawn = world_at(&s.plan, &impulses, &samples, start + Unit::Second * t as f64);
        close(&drawn[0], &world.spacecraft[0], smooth(snap()), &format!("at {t} s"));
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn an_impulse_after_a_thruster_failure_in_its_interval_is_not_taken_out() {
    skips(|t| Event::Failure(SpacecraftId(0), t, Failure::Thruster), 0);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn an_impulse_after_a_thruster_failure_in_an_earlier_interval_is_not_taken_out() {
    // At 550.5 s: a sample lies between the failure and the impulse, and carries no health.
    skips(|t| Event::Failure(SpacecraftId(0), t - 60 * Unit::Second, Failure::Thruster), 0);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc, gm_de440, pck00011"]
fn an_impulse_after_a_command_to_a_mode_without_thrust_is_not_taken_out() {
    // Mode 1, `safe`, has `thrust = false`.
    skips(|t| Event::Command(SpacecraftId(0), t, 1), 1);
}

#[test]
fn a_single_sample_is_the_plans_world() {
    let mut plan =
        plan(&[(LEO, true)], 600.0, vec![impulse(0, 10.0, Axes::Inertial, [0.0, 10.0, 0.0])]);
    let want = plan.world.state().spacecraft[0];
    for t in [-10.0, 0.0, 100.0] {
        let got = world_at(&plan, &every(&plan), &[], at(t));
        assert_eq!(got.len(), 1);
        near(&got[0], &want, ROUNDING, &format!("at {t} s"));
        // No blend between two samples: the world's 200 kg to rounding, a few ulp, under 4 eps = 9e-16.
        assert_relative_eq!(got[0].propellant, PROP, max_relative = 1e-14);
    }
    // The world's covariance comes through too.
    let p0 = Covariance::new(&Matrix6::identity()).expect("valid");
    plan.world.spacecraft_mut(SpacecraftId(0)).expect("one craft").covariance = Some(p0);
    assert_eq!(
        world_at(&plan, &every(&plan), &[], at(0.0))[0].covariance,
        Some(Matrix6::identity())
    );
}
