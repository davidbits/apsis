//! Line of sight between spacecraft (ADR 0033) against CSPICE `gfoclt` (`data/sight.py`) and the Moon's closed form.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass};
use apsis_core::frame::FrameId;
use apsis_core::maneuver::{Axes, ImpulsiveManeuver};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::{sight::LineOfSight, state::CartesianState as State};
use apsis_sim::run::{PairDetector, Plan, Run, RunCheckpoint, RunError, StateEvent};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::Vector3;
use std::{env, f64::consts::PI, fmt::Debug, path::Path, sync::Arc};

const ET0: f64 = 795_700_800.0;
const MARGIN: f64 = 100_000.0;
/// ADR 0033's bound on an event epoch, s: position error over tangent-height rate (8.9e-6 m of ADR 0026 over the
/// 20 m/s `sight.py` asserts: 4.5e-7 s), one ulp of ET seconds (1.2e-7 s) and the epoch's 1 ns truncation.
const TOL: f64 = 1e-6;
/// The state of an event against the reference's, m: 11 times that 8.9e-6 m.
const POSITION_TOL: f64 = 1e-4;

fn ephemeris() -> Arc<Ephemeris> {
    let var = |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: use the gate");
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(var);
    let kernels = [Path::new(&spk), Path::new(&bpc)];
    Arc::new(Ephemeris::load(&kernels, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

/// Data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<&str>> {
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(|l| l.split(',').collect()).collect()
}

fn numbers<const N: usize>(fields: &[&str]) -> [f64; N] {
    fields.iter().map(|v| v.parse().expect("number")).collect::<Vec<_>>().try_into().expect("N")
}

/// (sight acquired, s after `ET0`, the first spacecraft's state) of each event of `case`, in time order.
fn reference(case: &str) -> Vec<(bool, f64, [f64; 6])> {
    let all = rows(include_str!("data/sight.csv"));
    let mine = all.iter().filter(|r| r[0] == case);
    mine.map(|r| (r[1] == "acquired", r[2].parse().expect("number"), numbers(&r[4..]))).collect()
}

fn state(frame: FrameId, y: [f64; 6]) -> State {
    let v = |r: std::ops::Range<usize>| Vector3::from_column_slice(&y[r]);
    State { epoch: Epoch::from_et_seconds(ET0), frame, position: v(0..3), velocity: v(3..6) }
}

fn earth_pair(second: &str) -> [State; 2] {
    let states = rows(include_str!("data/sight_states.csv"));
    ["leo", second].map(|n| {
        let row = states.iter().find(|r| r[0] == n).expect("spacecraft");
        state(FrameId::EARTH_J2000, numbers(&row[1..]))
    })
}

/// 60 s output, DOP853 at rtol = atol = 1e-13 (ADR 0026), ending `end` after the orbits' epoch.
fn plan(orbits: &[State], end: Duration) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    #[rustfmt::skip]
    let one = SpacecraftConfig { name: "s".into(), dry_mass: 800.0, drag: None, radiation: None, integrator, mass_properties: None, subsystems: None, control: None, vehicle: None, };
    let config: Arc<[_]> = orbits.iter().map(|_| one.clone()).collect();
    let spacecraft = (orbits.iter()).map(|&orbit| SpacecraftState {
        orbit,
        propellant_mass: 0.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    });
    Plan {
        #[rustfmt::skip]
        world: World::new(config, WorldState { spacecraft: spacecraft.collect() }).expect("lengths"),
        end: orbits[0].epoch + end,
        output: 60.0 * Unit::Second,
        schedule: Schedule::new(vec![]),
    }
}

fn forces(n: usize, mu: f64) -> Vec<Vec<Box<dyn ForceModel>>> {
    (0..n).map(|_| vec![Box::new(PointMass { mu }) as Box<dyn ForceModel>]).collect()
}

fn pair(e: &Arc<Ephemeris>, body: i32, ids: [u32; 2]) -> PairDetector {
    let function = LineOfSight::new(e.clone(), body, MARGIN).expect("radii known");
    PairDetector { id: 0, pair: ids.map(SpacecraftId), function }
}

/// The samples and events of each call up to the first `None`; the checkpoints before the first and after each.
type Driven = (Vec<(Option<WorldState>, Vec<StateEvent>)>, Vec<RunCheckpoint>);

fn drive(p: &Plan, mu: f64, pairs: &[PairDetector], from: Option<RunCheckpoint>) -> Driven {
    let f = forces(p.world.state().spacecraft.len(), mu);
    let mut run = match from {
        None => Run::new(p.clone(), &f, &[], pairs),
        Some(cp) => Run::resume(p.clone(), &f, &[], pairs, cp),
    }
    .expect("valid plan");
    let (mut calls, mut checkpoints) = (vec![], vec![run.checkpoint()]);
    while calls.last().is_none_or(|c: &(Option<_>, _)| c.0.is_some()) {
        calls.push((run.next_sample().expect("propagates").cloned(), run.events().to_vec()));
        checkpoints.push(run.checkpoint());
    }
    (calls, checkpoints)
}

/// `{:?}` prints the shortest text that parses back to the same bits, and keeps the sign of zero.
fn bits(x: &(impl Debug + ?Sized)) -> String {
    format!("{x:?}")
}

fn events(d: Driven) -> Vec<StateEvent> {
    d.0.into_iter().flat_map(|c| c.1).collect()
}

/// Every event is spacecraft 0's, with spacecraft 1 as `other`, in `want`'s order and direction, within [`TOL`].
fn assert_events(got: &[StateEvent], start: Epoch, want: &[(bool, f64)]) {
    assert_eq!(got.len(), want.len(), "got {got:?}, want {want:?}");
    for (g, (acquired, t)) in got.iter().zip(want) {
        let found = (g.state.epoch - start).to_seconds();
        let who = (g.spacecraft, g.other, g.detector, g.rising);
        assert_eq!(who, (SpacecraftId(0), Some(SpacecraftId(1)), 0, *acquired), "at {t}");
        assert!((found - t).abs() < TOL, "found {found}, reference {t}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn leo_pairs_lose_and_regain_sight_at_the_gfoclt_epochs_with_the_firsts_state() {
    let e = ephemeris();
    let mu = e.gm(399).expect("GM");
    for (case, second) in [("leo_polar", "polar"), ("leo_geo", "geo")] {
        let p = plan(&earth_pair(second), 24 * Unit::Hour);
        let got = events(drive(&p, mu, &[pair(&e, 399, [0, 1])], None));
        let want = reference(case);
        let times: Vec<_> = want.iter().map(|w| (w.0, w.1)).collect();
        assert_events(&got, p.world.state().spacecraft[0].orbit.epoch, &times);
        for (g, (_, t, y)) in got.iter().zip(&want) {
            // Two-body motion of the reference's state to the event's epoch, off the root by under 1e-6 s.
            let dt = (g.state.epoch - Epoch::from_et_seconds(ET0)).to_seconds() - t;
            let at = Vector3::from_column_slice(&y[..3]) + Vector3::from_column_slice(&y[3..]) * dt;
            assert_eq!(g.state.frame, FrameId::EARTH_J2000);
            assert!((g.state.position - at).norm() < POSITION_TOL, "{case} at {t}: {g:?}");
        }
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_zero_maneuver_on_either_spacecraft_moves_no_leo_polar_event() {
    let e = ephemeris();
    let mu = e.gm(399).expect("GM");
    let mut p = plan(&earth_pair("polar"), 24 * Unit::Hour);
    // 5000.5 s after the start is no sample (60 s) and before the first event (17063.9 s): the maneuvered
    // track's segment starts there, 5000.5 s after the other's.
    let epoch = p.world.state().spacecraft[0].orbit.epoch + 5000.5 * Unit::Second;
    let maneuver = ImpulsiveManeuver { epoch, delta_v: Vector3::zeros(), axes: Axes::Inertial };
    let want: Vec<_> = reference("leo_polar").iter().map(|w| (w.0, w.1)).collect();
    for id in [0, 1] {
        p.schedule = Schedule::new(vec![Event::Maneuver(SpacecraftId(id), maneuver)]);
        let got = events(drive(&p, mu, &[pair(&e, 399, [0, 1])], None));
        assert_events(&got, p.world.state().spacecraft[0].orbit.epoch, &want);
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn two_circular_orbits_about_the_moon_lose_and_regain_sight_at_the_closed_form_epochs() {
    let (e, end, d0) = (ephemeris(), 40_000.0, 1.0);
    let mu = e.gm(301).expect("GM");
    let (r, sphere) = ([2e6, 3e6], 1_737_400.0 + MARGIN); // the Moon's pck00011 radius, m
    let orbit = |r: f64, at: f64| {
        let (v, frame) = ((mu / r).sqrt(), FrameId { centre: 301, orientation: 1 });
        state(frame, [r * at.cos(), r * at.sin(), 0.0, -v * at.sin(), v * at.cos(), 0.0])
    };
    // The tangent point T of the sight line on the sphere of radius R lies between the two, and the right triangle
    // (centre, T, spacecraft i) gives the angle at the centre acos(R / r_i). Sight is blocked while the angle between
    // them, in (-pi, pi], is beyond crit = acos(R / r_0) + acos(R / r_1) (equal radii: cos(dtheta / 2) = R / r).
    // Spacecraft 1 starts d0 ahead and falls behind by (w_0 - w_1) t, so dtheta = d0 - dw t passes -crit (lost, at
    // t = (d0 + crit + 2 pi k) / dw) and +crit (acquired, at (d0 - crit + 2 pi k) / dw). The tangent height moves 211 m/s.
    let crit = (sphere / r[0]).acos() + (sphere / r[1]).acos();
    let dw = (mu / r[0].powi(3)).sqrt() - (mu / r[1].powi(3)).sqrt();
    let turn = |k: i32| 2.0 * PI * f64::from(k);
    let lost = (0..5).map(|k| (false, (d0 + crit + turn(k)) / dw));
    let mut want: Vec<_> = lost.chain((1..5).map(|k| (true, (d0 - crit + turn(k)) / dw))).collect();
    want.retain(|w| w.1 < end);
    want.sort_by(|a, b| a.1.total_cmp(&b.1));
    let p = plan(&[orbit(r[0], 0.0), orbit(r[1], d0)], end * Unit::Second);
    let got = events(drive(&p, mu, &[pair(&e, 301, [0, 1])], None));
    assert_events(&got, p.world.state().spacecraft[0].orbit.epoch, &want);
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_pair_changes_no_sample_or_checkpoint_and_every_resume_reports_the_rest_bit_for_bit() {
    let e = ephemeris();
    let mu = e.gm(399).expect("GM");
    let p = plan(&earth_pair("polar"), 24 * Unit::Hour);
    let pairs = [pair(&e, 399, [0, 1])];
    let (with, without) = (drive(&p, mu, &pairs, None), drive(&p, mu, &[], None));
    assert_eq!(with.0.iter().map(|c| c.1.len()).sum::<usize>(), reference("leo_polar").len());
    let samples = |d: &Driven| d.0.iter().map(|c| bits(&c.0)).collect::<Vec<_>>();
    assert_eq!(samples(&with), samples(&without));
    assert_eq!(bits(&with.1), bits(&without.1));
    // Every tenth checkpoint and each next to an event: resuming from all 1442 would take a thousand day-long runs.
    let n = with.0.len();
    let next_to =
        |i: usize| with.0[i.saturating_sub(1)..=i.min(n - 1)].iter().any(|c| !c.1.is_empty());
    for i in (0..n).filter(|&i| i % 10 == 0 || next_to(i)) {
        let rest = drive(&p, mu, &pairs, Some(with.1[i].clone()));
        assert_eq!(bits(&rest.0), bits(&with.0[i..]), "calls from checkpoint {i}");
        assert_eq!(bits(&rest.1), bits(&with.1[i..]), "checkpoints from {i}");
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn a_pair_naming_an_unknown_spacecraft_or_one_spacecraft_twice_is_refused() {
    let e = ephemeris();
    let (p, f) = (plan(&earth_pair("polar"), 3600.0 * Unit::Second), forces(2, 3.986e14));
    let refused = |ids| Run::new(p.clone(), &f, &[], &[pair(&e, 399, ids)]).err();
    assert_eq!(refused([0, 1]), None);
    for ids in [[0, 2], [2, 0], [1, 1]] {
        assert_eq!(refused(ids), Some(RunError::InvalidPlan), "{ids:?}");
    }
}
