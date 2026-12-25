//! Branches, campaigns and twins of a craft with an attitude controller (ADR 0053, "Amendment: the loop", item 3).
//!
//! Every expected run is one the loop already gives: the uninterrupted run, the run without the control, or a run
//! resumed from a checkpoint written by hand ([`by_hand`]). Every comparison of runs is of bits.
//!
//! Assumed, where the ADR does not say:
//! - The `Held` in force at t0 counts a sample taken at t0, as [`Run::held`] reads it there.
//! - A changed branch starts a new segment at t0, as `Run::new` would: step lengths from zero.
//! - A campaign restarts every controlled craft with `stream` = k, also one with no variation and one whose stream is
//!   k already, and a variation of that craft keeps it.
//! - A refused change leaves the provenance unchanged.

use approx::assert_abs_diff_eq;
use apsis_core::attitude::{Attitude, MassProperties};
use apsis_core::control::{Control, ControlState, Couple, Dump, Law, Sensors, Target, Wheel};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::estimate::{Covariance, EstimatedState, Provenance};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, FiniteBurn, G0, Thrust, rtn_to_inertial};
use apsis_core::propagator::{Checkpoint, Integrator, Method, RawAttitude};
use apsis_core::state::CartesianState;
use apsis_core::subsystem::{Environment, Sunlight};
use apsis_sim::branch::{Branch, BranchError, predict};
use apsis_sim::campaign::{Campaign, Outcome, Scale, Variation, record, summarize};
use apsis_sim::random::Draws;
use apsis_sim::run::{Held, Plan, Run, RunError};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::twin::{Input, Twin};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Matrix3, Matrix6, Rotation3, UnitQuaternion, Vector3, Vector6};
use std::num::NonZeroUsize;
use std::{env, iter::from_fn, path::Path, sync::Arc, sync::atomic::AtomicBool};

const MU: f64 = 3.986004418e14;
const ID: SpacecraftId = SpacecraftId(0);
/// Samples taken before each fork of [`noisy`] at its 1.7 s output: t0 = 1.7 s, between two of the 0.5 s samples,
/// and 8.5 s, on sample 17.
const FORKS: [(&str, usize); 2] = [("between two samples", 2), ("on a sample", 6)];

type Craft = (SpacecraftConfig, SpacecraftState);
type Forces = Vec<Vec<Box<dyn ForceModel>>>;
type Change = fn(&mut SpacecraftConfig);

fn environments(n: usize) -> Vec<Environment> {
    let var = |d: &str| {
        env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate")
    };
    let (gm, pck) = (var("GM_DE440"), var("PCK00011"));
    let e = Ephemeris::load(&[], Path::new(&gm), Path::new(&pck)).expect("kernels load");
    let e = Arc::new(e);
    let sun = || Sunlight::new(e.clone(), 10).expect("radius");
    (0..n).map(|_| Environment { sunlight: sun(), stations: vec![] }).collect()
}

fn forces(n: usize) -> Forces {
    (0..n).map(|_| vec![Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>]).collect()
}

/// `s` seconds after the start.
fn at(s: f64) -> Epoch {
    Epoch::from_et_seconds(1e8) + Duration::from_seconds(s)
}

/// 6878 km, 1.005 circular at 51.6 deg, about the Sun-centred J2000 axes: no time scale, no shadow.
fn orbit() -> CartesianState {
    let (r, i) = (6878e3, 51.6_f64.to_radians());
    let velocity = 1.005 * (MU / r).sqrt() * Vector3::new(0.0, i.cos(), i.sin());
    let frame = FrameId { centre: 10, orientation: 1 };
    CartesianState { epoch: at(0.0), frame, position: Vector3::x() * r, velocity }
}

fn inertia() -> Matrix3<f64> {
    Matrix3::new(100.0, 3.0, -2.0, 3.0, 150.0, 4.0, -2.0, 4.0, 200.0)
}

/// Wheels on x, y and z.
fn wheels() -> Vec<Wheel> {
    let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
    axes.map(|axis| Wheel { axis, inertia: 0.05, torque: 0.2, speed: 628.0 }).to_vec()
}

/// Couples of 1 N m about x, -x, y, -y, z and -z.
fn couples() -> Vec<Couple> {
    let (x, y, z) = (Vector3::x(), Vector3::y(), Vector3::z());
    let pairs = [(y, z), (z, y), (z, x), (x, z), (x, y), (y, x)];
    pairs
        .map(|(position, f)| Couple { position, force: f / 2.0, isp: 200.0, min_on: 0.02 })
        .to_vec()
}

fn regulator(bandwidth: f64) -> Law {
    Law::Regulator { bandwidth, damping: 0.7 }
}

/// The regulator on `target` every `period_ms`, without noise or actuators.
fn control(period_ms: i64, target: Target) -> Control {
    Control {
        period: Unit::Millisecond * period_ms,
        law: regulator(0.05),
        target,
        sensors: Sensors { attitude: 0.0, rate: 0.0, bias: Vector3::zeros(), seed: 7, stream: 1 },
        wheels: vec![],
        couples: vec![],
        dump: None,
    }
}

/// A craft at rest at `orientation`, its wheels at `momentum` and 1 kg in the couples' tank.
fn craft(control: Control, orientation: UnitQuaternion<f64>, momentum: [f64; 6]) -> Craft {
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 1_000_000 };
    let config = SpacecraftConfig {
        name: "s".into(),
        dry_mass: 700.0,
        drag: None,
        radiation: None,
        integrator,
        mass_properties: Some(MassProperties::new(inertia(), Matrix3::zeros()).expect("physical")),
        subsystems: None,
        control: Some(control),
        vehicle: None,
    };
    let state = SpacecraftState {
        orbit: orbit(),
        propellant_mass: 50.0,
        covariance: None,
        attitude: Some(Attitude { orientation, rate: Vector3::zeros() }),
        subsystems: None,
        control: Some(ControlState { momentum, propellant: 1.0, dumping: false }),
        phase: Phase::Free,
    };
    (config, state)
}

/// Every actuator, noisy sensors (stream 1) and momentum dumping, every 0.5 s on the RTN axes, 0.54 rad off them.
fn noisy() -> Craft {
    let mut c = Control {
        wheels: wheels(),
        couples: couples(),
        ..control(500, Target::Rtn(UnitQuaternion::identity()))
    };
    (c.sensors.attitude, c.sensors.rate) = (1e-5, 1e-6);
    c.dump = Some(Dump { above: 0.12, below: 0.05, gain: 0.05 });
    let off = UnitQuaternion::from_scaled_axis(Vector3::new(0.3, -0.2, 0.4));
    let rtn = rtn_to_inertial(&orbit()).expect("a plane");
    let rtn = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(rtn));
    craft(c, rtn * off, [5.0, -2.5, 2.5, 0.0, 0.0, 0.0])
}

fn plan((config, state): Craft, output: Duration, events: Vec<Event>) -> Plan {
    let world = World::new([config].into(), WorldState { spacecraft: vec![state] });
    let world = world.expect("parts match");
    Plan { world, end: at(30.0), output, schedule: Schedule::new(events) }
}

/// [`noisy`] sampled every 1.7 s.
fn noisy_plan(events: Vec<Event>) -> Plan {
    plan(noisy(), Unit::Millisecond * 1700, events)
}

/// A burn on the body's axes after both forks, so the attitude, and with it the noise, moves the orbit.
fn burn() -> Vec<Event> {
    let thrust = Thrust { force: [1.0, 2.0, 30.0].into(), isp: 300.0, axes: Axes::Body };
    let burn = FiniteBurn { start: at(17.3), duration: Unit::Second * 8, thrust };
    vec![Event::Burn(ID, burn)]
}

/// The run of `p` after `n` samples.
fn live<'a>(p: &Plan, f: &'a Forces, e: &'a [Environment], n: usize) -> Run<'a> {
    let mut run = Run::with_subsystems(p.clone(), f, &[], &[], e, None).expect("valid plan");
    (0..n).for_each(|_| _ = run.next_sample().expect("propagates"));
    run
}

fn fork<'a>(run: &Run<'a>) -> Branch<'a> {
    run.fork().expect("a sample was delivered")
}

/// The next sample with the hold in force at it.
fn sample(run: &mut Run) -> Option<(SpacecraftState, Option<Held>)> {
    let s = run.next_sample().expect("propagates")?.spacecraft[0];
    Some((s, run.held(ID).copied()))
}

/// Every sample still to come with the holds of craft 0 and 1, then the final world.
fn drain(mut run: Run) -> Vec<String> {
    let mut all: Vec<_> = from_fn(|| {
        let w = run.next_sample().expect("propagates")?.clone();
        Some(format!("{:?}", (w, [0, 1].map(|i| run.held(SpacecraftId(i)).copied()))))
    })
    .collect();
    all.push(format!("{:?}", run.finish().expect("propagates").state()));
    all
}

fn rest(b: Branch) -> Vec<String> {
    drain(b.start().expect("valid branch"))
}

/// `p` sampled every 100 ms, so that the next sample is inside the hold in force at either t0.
fn fine(p: &Plan) -> Plan {
    Plan { output: Unit::Millisecond * 100, ..p.clone() }
}

fn since_start(run: &Run) -> Duration {
    run.world().state().spacecraft[0].orbit.epoch - at(0.0)
}

/// What item 3 asks of a change at `live`'s last sample, t0, as a resumed run: a new segment there under `id`'s new
/// `config`, from the state there moved by `by` (m, m/s), with the hold in force there kept. `p` may have another output
/// interval, one that t0 is a sample of.
fn by_hand<'a>(
    p: &Plan,
    live: &Run,
    (id, config): (SpacecraftId, SpacecraftConfig),
    by: &Vector6<f64>,
    f: &'a Forces,
    e: &'a [Environment],
) -> Run<'a> {
    let mut cut = live.checkpoint();
    let i = id.0 as usize;
    let s = &mut cut.world.spacecraft[i];
    s.orbit.position += by.fixed_rows::<3>(0);
    s.orbit.velocity += by.fixed_rows::<3>(3);
    let since = since_start(live).total_nanoseconds() / p.output.total_nanoseconds();
    cut.next_sample = u64::try_from(since).expect("after the start") + 1;
    let track = &mut cut.spacecraft[i];
    track.segment = Segment {
        epoch: s.orbit.epoch,
        mass: config.dry_mass + s.propellant_mass,
        inertia: config.mass_properties.map(|m| m.at(s.propellant_mass)),
        ..track.segment
    };
    let attitude =
        s.attitude.map(|a| RawAttitude { q: a.orientation.into_inner(), rate: a.rate, h: 0.0 });
    track.step_start = Checkpoint { t: 0.0, y: s.orbit.to_vector(), h: 0.0, phi: None, attitude };
    track.propellant = s.propellant_mass;
    track.control = live.held(id).copied();
    let mut configs = p.world.config().to_vec();
    configs[i] = config;
    let world = World::new(configs.into(), p.world.state().clone()).expect("parts match");
    let p = Plan { world, ..p.clone() };
    Run::with_subsystems(p, f, &[], &[], e, Some(cut)).expect("valid checkpoint")
}

fn config(p: &Plan) -> SpacecraftConfig {
    p.world.config()[0].clone()
}

fn controller(c: &mut SpacecraftConfig) -> &mut Control {
    c.control.as_mut().expect("controlled")
}

/// `c` with the noise's stream `k`.
fn streamed(mut c: SpacecraftConfig, k: u64) -> SpacecraftConfig {
    controller(&mut c).sensors.stream = k;
    c
}

fn displacement() -> Vector6<f64> {
    Vector6::new(1000.0, -2000.0, 500.0, 3.0, -4.0, 5.0)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn an_unchanged_fork_is_the_run_bit_for_bit() {
    let (f, e) = (forces(1), environments(1));
    // At rest 0.1 rad about z, the regulator's first pulse on -z lasts 2 x 0.05^2 x 200 sin 0.05 = 0.049979169 s.
    let pulse = Unit::Nanosecond * 49_979_169;
    let thrusters = Control {
        couples: couples(),
        ..control(1000, Target::Inertial(UnitQuaternion::identity()))
    };
    let about_z = UnitQuaternion::from_scaled_axis(Vector3::z() * 0.1);
    let mut pulsed = plan(craft(thrusters, about_z, [0.0; 6]), pulse, vec![]);
    pulsed.end = at(5.0);
    let noisy = noisy_plan(burn());
    let cases = FORKS.map(|(case, n)| (case, &noisy, n));
    for (case, p, n) in cases.into_iter().chain([("at a pulse's end", &pulsed, 2)]) {
        let run = live(p, &f, &e, n);
        if p.output == pulse {
            let held = run.held(ID).expect("holds");
            assert_eq!(
                (since_start(&run), held.next, held.command.on[5]),
                (pulse, 1, 0.049_979_169)
            );
        }
        let branch = fork(&run);
        assert_eq!(rest(branch), drain(run), "{case}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_displaced_branch_starts_from_the_displaced_state_with_the_hold_kept() {
    let (f, e) = (forces(1), environments(1));
    let p = noisy_plan(burn());
    let fine = fine(&p);
    for (case, n) in FORKS {
        let run = live(&p, &f, &e, n);
        let mut branch = fork(&run);
        branch.set_output(fine.output).expect("t0 is a sample of it");
        branch.displace(ID, &displacement()).expect("displaced");
        let first = sample(&mut branch.clone().start().expect("starts")).expect("sample").1;
        assert_eq!(first.as_ref(), run.held(ID), "{case}: the hold is not retaken");
        let expected = by_hand(&fine, &run, (ID, config(&p)), &displacement(), &f, &e);
        assert_eq!(rest(branch), drain(expected), "{case}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_displaced_controlled_craft_has_the_orbit_and_covariance_of_the_uncontrolled_one() {
    // No body axes: the control changes no bit of the orbit or of Phi, and the displaced branch of a craft without
    // one is today's.
    let (f, e) = (forces(1), environments(1));
    let (mut config, mut state) = noisy();
    state.covariance = Covariance::new(&(Matrix6::identity() * 1e4)).ok();
    let controlled = plan((config.clone(), state), Unit::Millisecond * 1700, vec![]);
    (config.control, state.control) = (None, None);
    let bare = plan((config, state), controlled.output, vec![]);
    for (case, n) in FORKS {
        let orbits = |p: &Plan| {
            let mut branch = fork(&live(p, &f, &e, n));
            branch.displace(ID, &displacement()).expect("displaced");
            let mut run = branch.start().expect("starts");
            from_fn(|| sample(&mut run).map(|(s, _)| format!("{:?}", (s.orbit, s.covariance))))
                .collect::<Vec<_>>()
        };
        assert_eq!(orbits(&controlled), orbits(&bare), "{case}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_configured_control_applies_from_t0_with_the_hold_kept() {
    let (f, e) = (forces(1), environments(1));
    let p = noisy_plan(burn());
    let fine = fine(&p);
    let changes: [(&str, Change); 4] = [
        ("gain", |c| controller(c).law = regulator(0.2)),
        ("target", |c| controller(c).target = Target::Inertial(UnitQuaternion::identity())),
        // Under the 0.2 N m the run starts with and what the 0.54 rad asks.
        ("wheel limit", |c| controller(c).wheels.iter_mut().for_each(|w| w.torque = 0.01)),
        ("noise sigma", |c| {
            let sensors = &mut controller(c).sensors;
            (sensors.attitude, sensors.rate) = (1e-3, 1e-4);
        }),
    ];
    for (case, n) in FORKS {
        let run = live(&p, &f, &e, n);
        let zero = Vector6::zeros();
        let unchanged = drain(by_hand(&fine, &run, (ID, config(&p)), &zero, &f, &e));
        for (what, change) in changes {
            let mut new = config(&p);
            change(&mut new);
            let mut branch = fork(&run);
            branch.set_output(fine.output).expect("t0 is a sample of it");
            branch.configure(ID, new.clone(), 50.0).expect(what);
            let first = sample(&mut branch.clone().start().expect("starts")).expect("sample").1;
            assert_eq!(first.as_ref(), run.held(ID), "{what}, {case}: the hold is kept");
            let got = rest(branch);
            assert_eq!(
                got,
                drain(by_hand(&fine, &run, (ID, new), &zero, &f, &e)),
                "{what}, {case}"
            );
            assert_ne!(got, unchanged, "{what}, {case}: taken");
        }
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn configure_refuses_a_control_added() {
    let (f, e) = (forces(1), environments(1));
    let (mut config, mut state) = noisy();
    let control = config.control.take();
    state.control = None;
    let p = plan((config.clone(), state), Unit::Millisecond * 1700, vec![]);
    let run = live(&p, &f, &e, 2);
    let mut branch = fork(&run);
    let added = SpacecraftConfig { control, ..config };
    assert_eq!(branch.configure(ID, added, 50.0), Err(BranchError::Spacecraft));
    assert_eq!(branch.provenance().until, None);
    assert_eq!(rest(branch), drain(run));
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn configure_refuses_a_changed_loop_and_leaves_the_branch_unchanged() {
    let (f, e) = (forces(1), environments(1));
    let p = noisy_plan(burn());
    let run = live(&p, &f, &e, 2);
    // Else a `configure` that refuses every controlled craft would pass.
    assert_eq!(fork(&run).configure(ID, config(&p), 50.0), Ok(()));
    let untouched = rest(fork(&run));
    let changes: [(&str, Change); 6] = [
        ("control dropped", |c| c.control = None),
        ("period", |c| controller(c).period = Unit::Millisecond * 250),
        ("wheel added", |c| {
            let w = controller(c).wheels[0];
            controller(c).wheels.push(w);
        }),
        ("wheel removed", |c| controller(c).wheels.truncate(2)),
        ("couple added", |c| {
            let j = controller(c).couples[0];
            controller(c).couples.push(j);
        }),
        ("couple removed", |c| controller(c).couples.truncate(5)),
    ];
    for (what, change) in changes {
        let mut new = config(&p);
        change(&mut new);
        let mut branch = fork(&run);
        assert_eq!(branch.configure(ID, new, 50.0), Err(BranchError::Spacecraft), "{what}");
        assert_eq!(branch.provenance().until, None, "{what}");
        assert_eq!(rest(branch), untouched, "{what}");
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn campaign_branch_k_is_the_run_configured_with_stream_k() {
    // The craft's own stream is 1, so branch 1 restarts with the stream it had.
    let (f, e) = (forces(1), environments(1));
    let p = noisy_plan(burn());
    let fine = fine(&p);
    let campaign = Campaign { seed: 9, variations: vec![] };
    for (case, n) in FORKS {
        let run = live(&p, &f, &e, n);
        let mut base = fork(&run);
        base.set_output(fine.output).expect("t0 is a sample of it");
        let branches = [0, 1, 2].map(|k| {
            let mut b = base.clone();
            let drawn = campaign.apply(k, &p.schedule, run.world(), &mut b);
            assert_eq!(drawn, Ok(vec![]));
            let got = rest(b);
            let mut configured = base.clone();
            configured.configure(ID, streamed(config(&p), k), 50.0).expect("same loop");
            assert_eq!(got, rest(configured), "branch {k}, {case}");
            let zero = Vector6::zeros();
            let expected = by_hand(&fine, &run, (ID, streamed(config(&p), k)), &zero, &f, &e);
            assert_eq!(got, drain(expected), "branch {k}, {case}");
            got
        });
        // The first output is inside the hold taken before the fork, with the past's noise; the streams part at the
        // next sample.
        for (a, b) in [(0, 1), (0, 2), (1, 2)] {
            assert_eq!(branches[a][0], branches[b][0], "{a} and {b}, {case}");
            assert_ne!(branches[a], branches[b], "{a} and {b}, {case}");
        }
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_campaign_sets_the_stream_of_a_controlled_craft_at_id_1() {
    let (f, e) = (forces(2), environments(2));
    let (config, state) = noisy();
    let bare = SpacecraftConfig { control: None, ..config.clone() };
    let spacecraft = vec![SpacecraftState { control: None, ..state }, state];
    let world = World::new([bare, config].into(), WorldState { spacecraft }).expect("parts match");
    let p = Plan { world, ..noisy_plan(vec![]) };
    let (id, campaign) = (SpacecraftId(1), Campaign { seed: 9, variations: vec![] });
    for (case, n) in FORKS {
        let run = live(&p, &f, &e, n);
        for k in [0, 2] {
            let mut b = fork(&run);
            campaign.apply(k, &p.schedule, run.world(), &mut b).expect("applies");
            let new = streamed(p.world.config()[1].clone(), k);
            let expected = by_hand(&p, &run, (id, new), &Vector6::zeros(), &f, &e);
            assert_eq!(rest(b), drain(expected), "branch {k}, {case}");
        }
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_campaigns_variations_of_a_controlled_craft_keep_its_stream() {
    let (f, e) = (forces(1), environments(1));
    let p = noisy_plan(burn());
    let spread = Matrix6::from_diagonal(&Vector6::new(1e4, 1e4, 1e4, 1.0, 1.0, 1.0));
    let variations = vec![
        Variation::State(ID, Covariance::new(&spread).expect("positive definite")),
        Variation::Scale(ID, Scale::DryMass, 0.05),
    ];
    let campaign = Campaign { seed: 9, variations };
    for (case, n) in FORKS {
        let run = live(&p, &f, &e, n);
        for k in [0, 2] {
            let mut b = fork(&run);
            let drawn = campaign.apply(k, &p.schedule, run.world(), &mut b).expect("applies");
            let mut new = streamed(config(&p), k);
            new.dry_mass *= drawn[6];
            let by = Vector6::from_column_slice(&drawn[..6]);
            let expected = by_hand(&p, &run, (ID, new), &by, &f, &e);
            assert_eq!(rest(b), drain(expected), "branch {k}, {case}");
        }
    }
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_controlled_campaign_is_the_same_on_1_and_8_threads() {
    let (f, e) = (forces(1), environments(1));
    let p = noisy_plan(burn());
    let run = live(&p, &f, &e, 2);
    let (base, world) = (fork(&run), run.world().clone());
    let (campaign, cancel) = (Campaign { seed: 9, variations: vec![] }, AtomicBool::new(false));
    let outcomes = |threads| {
        let branch = |k: usize| {
            let mut b = base.clone();
            campaign.apply(k as u64, &p.schedule, &world, &mut b)?;
            Ok(b)
        };
        let threads = NonZeroUsize::new(threads).expect("positive");
        let done = predict(threads, 8, &cancel, branch, |_, run| record(run, &[]));
        let done = done.into_iter().collect::<Result<Vec<_>, RunError>>().expect("all run");
        done.into_iter().map(|outputs| Outcome { inputs: vec![], outputs }).collect::<Vec<_>>()
    };
    let (one, eight) = (outcomes(1), outcomes(8));
    assert_eq!(format!("{eight:?}"), format!("{one:?}"));
    let summary = summarize(&one, 1);
    assert_eq!(format!("{:?}", summarize(&eight, 1)), format!("{summary:?}"));
    // The burn on the body's axes carries each branch's noise into its end velocity.
    assert!(summary.columns[3..6].iter().all(|c| c.sd > 0.0), "{summary:?}");
}

/// A twin of `craft`'s plan, sampled every 1.7 s, updated at 10.3 s, off the 0.5 s grid, to an estimate 10 m from its
/// own orbit there. Returns it and the world the new plan must start from: the old one cut there, estimate in place.
fn updated<'a>(craft: Craft, f: &'a Forces, e: &'a [Environment]) -> (Twin<'a>, WorldState) {
    let p = plan(craft, Unit::Millisecond * 1700, vec![]);
    let mut twin = Twin::new(p.clone(), f, &[], &[], &[]).with_environment(e);
    let cut = Plan { end: at(10.3), ..p };
    let mut world = live(&cut, f, e, 0).finish().expect("propagates").state().clone();
    let s = &mut world.spacecraft[0];
    s.orbit.position.x += 10.0;
    s.covariance = Covariance::new(&Matrix6::identity()).ok();
    let estimate = EstimatedState {
        state: s.orbit,
        covariance: s.covariance.expect("positive definite"),
        provenance: Provenance::Given,
    };
    twin.apply(&Input::Estimate(ID, estimate)).expect("accepted");
    (twin, world)
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_twins_update_restarts_the_sample_grid_and_the_noise_and_keeps_the_momenta() {
    // "Limits": at the restart k is 0, the grid takes the estimate's phase and the noise begins again. A damper on a
    // noisy rate alone: u = g J' w_m = 0.1 (I - 0.05) (w + sigma z_4..6), z of sample 0.
    let (f, e) = (forces(1), environments(1));
    let mut c = Control {
        law: Law::Damper { gain: 0.1 },
        wheels: wheels(),
        ..control(500, Target::Inertial(UnitQuaternion::identity()))
    };
    c.sensors.rate = 1e-3;
    let momentum = [5.0, -2.5, 2.5, 0.0, 0.0, 0.0];
    let (twin, world) = updated(craft(c, UnitQuaternion::identity(), momentum), &f, &e);
    assert_eq!(twin.plan().world.state(), &world);
    let mut run = live(twin.plan(), &f, &e, 0);
    let (s, held) = sample(&mut run).expect("the sample at the restart");
    let held = held.expect("holds");
    let at_restart = world.spacecraft[0].control.expect("controlled");
    assert_ne!(at_restart.momentum, momentum);
    assert_eq!((held.next, held.state), (1, at_restart));
    let z = Draws::sensor(7, 1, ID, 0);
    let w_m = s.attitude.expect("attitude").rate + 1e-3 * Vector3::from_column_slice(&z[3..]);
    let torque = Vector3::from_column_slice(&held.command.torque[..3]);
    // 1e-12 N m: ADR 0053's bound on the law (`control_law.rs`), far above the rounding of 0.02 N m.
    assert_abs_diff_eq!(
        torque,
        0.1 * (inertia() - Matrix3::identity() * 0.05) * w_m,
        epsilon = 1e-12
    );
    // The loop runs on: samples every 0.5 s from 10.3 s.
    for n in 1..=10_u64 {
        let next = sample(&mut run).expect("sample").1.expect("holds").next;
        assert_eq!(next, n * 1700 / 500 + 1, "output {n}");
    }
    assert_eq!(
        rest(twin.fork().expect("plan runs")),
        drain(live(twin.plan(), &f, &e, 1)),
        "a prediction of the updated twin"
    );
}

#[test]
#[ignore = "dataset: gm_de440, pck00011"]
fn a_twins_update_keeps_the_thruster_propellant_and_the_dumping() {
    let (f, e) = (forces(1), environments(1));
    let (twin, world) = updated(noisy(), &f, &e);
    assert_eq!(twin.plan().world.state(), &world);
    let before = world.spacecraft[0];
    let z = before.control.expect("controlled");
    // Between `below` and `above`: only the carried flag keeps the dumping on.
    let speeds = Vector3::from_column_slice(&z.momentum[..3]) / 0.05
        - before.attitude.expect("attitude").rate;
    let rho = speeds.amax() / 628.0;
    assert!(z.dumping && rho > 0.05 && rho < 0.12 && z.propellant < 1.0, "{rho} {z:?}");
    let (s, held) = sample(&mut live(twin.plan(), &f, &e, 0)).expect("the sample at the restart");
    let used = held.expect("holds").command.on.iter().sum::<f64>() / (200.0 * G0);
    let got = s.control.expect("controlled");
    assert!(used > 0.0 && got.dumping, "{used}");
    // 1e-12 kg is item 4's bound on the propellant.
    assert_abs_diff_eq!(got.propellant, z.propellant - used, epsilon = 1e-12);
}
