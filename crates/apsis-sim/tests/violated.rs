//! `record`'s margin and violation-start columns (ADR 0054) against Kepler and the run's own reports.
use apsis_core::state::CartesianState as State;
use apsis_core::{access::*, ephemeris::Ephemeris, force::*, frame::*, maneuver::*, propagator::*};
use apsis_sim::{
    campaign::*,
    constraint::*,
    optimise::Element,
    run::*,
    schedule::{Event, Schedule},
    world::*,
};
use hifitime::{Duration, Epoch, Unit};
use nalgebra::{Vector3, Vector6};
use std::{env, f64::consts::PI, path::Path, sync::Arc, sync::LazyLock};

/// Moon mu, m3/s2, and radius, m; the ADR's orbit (a, m, and e); the nominal braking, m/s.
const MOON: f64 = 4.902800066e12;
const R_MOON: f64 = 1.7374e6;
const A: f64 = 2.5e6;
const E: f64 = 0.2;
const DV: f64 = 17.6;
const SC: SpacecraftId = SpacecraftId(0);
static FORCES: LazyLock<Vec<Vec<Box<dyn ForceModel>>>> =
    LazyLock::new(|| vec![vec![Box::new(PointMass { mu: MOON })]]);

fn start() -> Epoch {
    Epoch::from_et_seconds(802_048_000.0)
}

fn period(a: f64) -> f64 {
    2.0 * PI * (a.powi(3) / MOON).sqrt()
}

/// Apolune speed, m/s.
fn va() -> f64 {
    (MOON * (1.0 - E) / (A * (1.0 + E))).sqrt()
}

fn plan_of(position: Vector3<f64>, velocity: Vector3<f64>, end: f64, events: Vec<Event>) -> Plan {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    #[rustfmt::skip]
    let config = SpacecraftConfig { name: "s".into(), dry_mass: 800.0, integrator,
        drag: None, radiation: None, mass_properties: None, subsystems: None, control: None, vehicle: None, };
    let frame = FrameId { centre: 301, orientation: 1 };
    let orbit = State { epoch: start(), frame, position, velocity };
    #[rustfmt::skip]
    let craft = SpacecraftState { orbit, propellant_mass: 200.0,
        covariance: None, attitude: None, subsystems: None, control: None, phase: Phase::Free, };
    let world = World::new([config].into(), WorldState { spacecraft: vec![craft] });
    let (end, output) = (start() + Duration::from_seconds(end), 60.0 * Unit::Second);
    Plan { world: world.expect("lengths"), end, output, schedule: Schedule::new(events) }
}

/// From apolune, braking by `DV` one period later.
fn lunar(end: f64) -> Plan {
    let epoch = start() + Duration::from_seconds(period(A));
    let kick = ImpulsiveManeuver { epoch, delta_v: [0.0, -DV, 0.0].into(), axes: Axes::Rtn };
    let apolune = Vector3::x() * -A * (1.0 + E);
    plan_of(apolune, Vector3::y() * -va(), end, vec![Event::Maneuver(SC, kick)])
}

fn band(level: Level, min: f64, max: f64) -> Constraint {
    Constraint { spacecraft: SC, limit: Limit::Band(level, min, max) }
}

fn floor(alt: f64) -> Constraint {
    band(Level::Altitude(R_MOON), alt, f64::INFINITY)
}

/// The semi-major axis, m, and eccentricity after braking by `dv` at apolune, by vis-viva.
fn braked(dv: f64) -> (f64, f64) {
    let ra = A * (1.0 + E);
    let a = 1.0 / (2.0 / ra - (va() - dv).powi(2) / MOON);
    (a, ra / a - 1.0)
}

/// After braking by `dv` at apolune, by vis-viva and Kepler's equation: the perilune altitude, m, and the
/// time from `start()` at which the altitude falls to `alt`, s.
fn kepler(dv: f64, alt: f64) -> (f64, f64) {
    let (a, e) = braked(dv);
    let big_e = ((1.0 - (R_MOON + alt) / a) / e).acos();
    let after = (PI - big_e + e * big_e.sin()) * period(a) / (2.0 * PI);
    (2.0 * a - A * (1.0 + E) - R_MOON, period(A) + after)
}

/// The lunar run to `end` s after `samples` samples.
fn live(end: f64, samples: usize, detectors: &[Vec<Detector>]) -> Run<'_> {
    let mut run = Run::new(lunar(end), &FORCES, detectors, &[]).expect("valid plan");
    (0..samples).for_each(|_| _ = run.next_sample().expect("propagates"));
    run
}

/// Branch k of a `sigma` braking campaign, forked from `live`'s last sample, under `cs`, and its factor.
fn branch<'a>(sigma: f64, k: u64, live: &Run<'a>, cs: &'a [Constraint]) -> (f64, Run<'a>) {
    let c = Campaign { seed: 2026, variations: vec![Variation::Magnitude(0, sigma)] };
    let (plan, mut b) = (lunar(1.0), live.fork().expect("after a sample"));
    let inputs = c.apply(k, &plan.schedule, &plan.world, &mut b).expect("accepted");
    b.constrain(cs);
    (inputs[0], b.start().expect("valid branch"))
}

fn constrained<'a>(mut run: Run<'a>, cs: &'a [Constraint]) -> Vec<f64> {
    run.constrain(cs).expect("valid");
    record(run, &[]).expect("propagates")
}

fn bits(x: &[f64]) -> Vec<u64> {
    x.iter().map(|v| v.to_bits()).collect()
}

#[test]
fn margin_and_start_match_kepler() {
    // 1e-5 m of altitude and 1e-6 s an edge (ADR 0054). Forked at the second sample, 60 s, so times count from there;
    // a fresh run's count from the plan start. The floor of 200 km is over every drawn perilune and under the first.
    let (alt, end) = (200e3, 1.6 * period(A));
    let cs = [floor(alt)];
    let base = live(end, 2, &[]);
    let check = |got: Vec<f64>, factor: f64, from: f64| {
        let (perilune, crossing) = kepler(DV * factor, alt);
        assert!(perilune < alt && got.len() == 9, "{factor}: {got:?}");
        assert!((got[7] - (perilune - alt)).abs() < 1e-5, "{got:?} against {}", perilune - alt);
        assert!((got[8] - (crossing - from)).abs() < 1e-6, "{got:?} against {}", crossing - from);
    };
    for k in 0..3 {
        let (factor, run) = branch(0.1, k, &base, &cs);
        check(record(run, &[]).expect("propagates"), factor, 60.0);
    }
    check(constrained(live(end, 0, &[]), &cs), 1.0, 0.0);
}

struct Y;

impl EventFunction for Y {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[1]
    }
}

#[test]
#[ignore = "dataset: de440s, earth_bpc"]
fn appended_pairs_equal_the_runs_own_least_and_violations() {
    // 1.2 days: one contact window, and many breaks of the floor, so only the first may be taken.
    let var = |d: &str| env::var(format!("APSIS_DATASET_{d}")).expect("run through the gate");
    let (spk, bpc, gm, pck) = (var("DE440S"), var("EARTH_BPC"), var("GM_DE440"), var("PCK00011"));
    let paths = [Path::new(&spk), Path::new(&bpc)];
    let loaded = Ephemeris::load(&paths, Path::new(&gm), Path::new(&pck));
    let ephemeris = Arc::new(loaded.expect("kernels load"));
    let [latitude, longitude] = [45.0_f64, 7.5].map(f64::to_radians);
    let location = Geodetic { latitude, longitude, height: 300.0 };
    let station = Station { location, mask: vec![(0.0, 0.0)], availability: None };
    let access = || vec![Access::new(ephemeris.clone(), station.clone())];
    let limits =
        [Limit::LongestGap(access(), 600.0), Limit::LeastContactPerDay(access(), 80_000.0)];
    let mut cs = vec![floor(200e3)];
    cs.extend(limits.map(|limit| Constraint { spacecraft: SC, limit }));
    let detectors = vec![vec![Detector { id: 1, function: Box::new(Y) }]];
    let base = live(103_680.0, 1, &detectors);
    for k in 0..3 {
        let got = record(branch(0.1, k, &base, &cs).1, &[(SC, 1)]).expect("propagates");
        let (mut run, mut found, mut more) = (branch(0.1, k, &base, &cs).1, vec![], true);
        while more {
            more = run.next_sample().expect("propagates").is_some();
            found.extend_from_slice(run.violations());
        }
        assert!(found.iter().filter(|v| v.constraint == 0).count() > 1, "{found:?}");
        let pairs = run.least().into_iter().enumerate().flat_map(|(place, least)| {
            let first = found.iter().find(|v| v.constraint == place).expect("each is violated");
            let after = first.start.map_or(0.0, |s| (s - start()).to_seconds());
            [least.expect("judged").0, after]
        });
        assert!(got.len() == 14 && got[7].is_finite(), "the event column comes first: {got:?}");
        assert_eq!(bits(&got[8..]), bits(&pairs.collect::<Vec<_>>()), "branch {k}");
    }
}

#[test]
fn start_is_zero_at_the_plan_start_and_nan_without_a_violation_or_a_margin() {
    // At apolune the altitude is under a 1300 km floor and never under 0 m: least, the braked perilune's, 1e-5 m.
    // A radial fall has h = 0, so no inclination: every margin is NaN and `least` is None.
    let cs = [floor(1300e3), floor(0.0)];
    let got = constrained(live(1.6 * period(A), 0, &[]), &cs);
    let perilune = kepler(DV, 0.0).0;
    assert!((got[7] - (perilune - 1300e3)).abs() < 1e-5 && got[8] == 0.0, "{got:?}");
    assert!((got[9] - perilune).abs() < 1e-5 && got[10].is_nan(), "{got:?}");
    let radial = plan_of(Vector3::x() * 3e6, Vector3::x() * 100.0, 600.0, vec![]);
    let cs = [band(Level::Element(Element::Inclination, MOON), 0.1, 0.2)];
    let got = constrained(Run::new(radial, &FORCES, &[], &[]).expect("valid plan"), &cs);
    assert!(got.len() == 9 && got[7].is_nan() && got[8].is_nan(), "{got:?}");
}

#[test]
fn campaign_counts_violations() {
    // The floor is the nominal braking's perilune, so exactly the factors over 1 break it. Wilson by ADR 0039's
    // formula, z = 1.959963985; 1e-12 relative: rounding.
    let cs = [floor(kepler(DV, 0.0).0)];
    let base = live(1.6 * period(A), 1, &[]);
    let one = |k| {
        let (factor, run) = branch(0.2, k, &base, &cs);
        Outcome { inputs: vec![factor], outputs: record(run, &[]).expect("propagates") }
    };
    let all: Vec<_> = (0..200).map(one).collect();
    let count = all.iter().filter(|o| o.inputs[0] > 1.0).count();
    assert!(count > 0 && count < 200, "{count}");
    let column = &summarize(&all, 1).columns[8];
    let (n, z) = (200.0, 1.959963985_f64);
    let p = f64::from(u32::try_from(count).expect("small")) / n;
    let half = z * (p * (1.0 - p) / n + z * z / (4.0 * n * n)).sqrt();
    let wilson = |h: f64| (p + z * z / (2.0 * n) + h) / (1.0 + z * z / n);
    for (got, want) in column.fraction.iter().zip([p, wilson(-half), wilson(half)]) {
        assert!((got - want).abs() <= 1e-12 * want, "{:?} against {want}", column.fraction);
    }
    // The same seed again: the same outcomes, bit for bit.
    for (k, first) in (0..8).zip(&all) {
        assert_eq!(bits(&one(k).outputs), bits(&first.outputs), "branch {k}");
    }
}

#[test]
fn a_run_without_constraints_records_only_state_and_propellant() {
    let base = live(1.6 * period(A), 2, &[]);
    let got = record(branch(0.1, 0, &base, &[]).1, &[]).expect("propagates");
    let end = branch(0.1, 0, &base, &[]).1.finish().expect("propagates").state().spacecraft[0];
    let mut want = end.orbit.to_vector().as_slice().to_vec();
    want.push(end.propellant_mass);
    assert_eq!(bits(&got), bits(&want), "{got:?} against {want:?}");
}

/// The altitude, m, `t` s from `start()` and after the braking by `dv`, by Kepler's equation (Newton; e < 0.3).
fn altitude_at(dv: f64, t: f64) -> f64 {
    let (a, e) = braked(dv);
    let mean = 2.0 * PI * (t - period(A)) / period(a) - PI;
    let step = |x: f64, _| x - (x - e * x.sin() - mean) / (1.0 - e * x.cos());
    a * (1.0 - e * (0..20).fold(mean, step).cos()) - R_MOON
}

/// The nominal run to `end` s under `cs`, sampled every 60 s up to the first sample at or after `t` s.
fn watched(end: f64, t: f64, cs: &[Constraint]) -> Run<'_> {
    let mut run = live(end, 0, &[]);
    run.constrain(cs).expect("valid");
    while run.origin().fork.is_none_or(|f| (f - start()).to_seconds() < t) {
        _ = run.next_sample().expect("propagates");
    }
    run
}

/// The braking factor, the fork (s) and the record of a draw on a fork of `nominal`, which is not given
/// constraints again.
fn drawn(nominal: &Run<'_>) -> (f64, f64, Vec<f64>) {
    let c = Campaign { seed: 2026, variations: vec![Variation::Magnitude(0, 0.1)] };
    let (plan, mut b) = (lunar(1.0), nominal.fork().expect("after a sample"));
    let inputs = c.apply(0, &plan.schedule, &plan.world, &mut b).expect("accepted");
    let fork = (nominal.origin().fork.expect("sampled") - start()).to_seconds();
    (inputs[0], fork, record(b.start().expect("valid branch"), &[]).expect("propagates"))
}

#[test]
fn a_draw_counts_margin_and_start_from_its_fork() {
    // The nominal is under 1000 km from about 0.2 to 0.8 periods, down to 263 km. Forked at 0.9, the branch ends at
    // 1.3, still falling: its least is at the end, above 263 km. 1e-5 m and 1e-6 s (ADR 0054).
    let (alt, end) = (1000e3, 1.3 * period(A));
    let cs = [floor(alt)];
    let (factor, fork, got) = drawn(&watched(end, 0.9 * period(A), &cs));
    let margin = altitude_at(DV * factor, end) - alt;
    let after = kepler(DV * factor, alt).1 - fork;
    assert_eq!(got.len(), 9, "{got:?}");
    assert!((got[7] - margin).abs() < 1e-5, "margin {} m, from the fork {margin} m", got[7]);
    assert!((got[8] - after).abs() < 1e-6, "start {} s, from the fork {after} s", got[8]);
}

#[test]
fn a_draw_forked_inside_a_violation_starts_at_zero() {
    // At the first sample under a 300 km floor, where the step the fork retakes begins above it.
    let (alt, t) = (300e3, period(A));
    let cs = [floor(alt)];
    let (_, fork, got) = drawn(&watched(1.3 * t, kepler(0.0, alt).1 - t, &cs));
    assert!(got[8] == 0.0, "forked at {fork} s inside the violation: start {} s", got[8]);
}

/// The altitude of the fork's state, m.
fn altitude_of(run: &Run<'_>) -> f64 {
    run.world().state().spacecraft[0].orbit.position.norm() - R_MOON
}

#[test]
fn a_draw_forked_while_rising_inside_a_violation_takes_its_least_at_the_fork() {
    // Forked at 0.55 periods, past the perilune and under the floor. To the end, 1.1 periods, the altitude only rises
    // to the apolune and is still over 1200 km after it, so the least over (fork, end] is the fork's, 1e-5 m.
    let (alt, t) = (1000e3, period(A));
    let cs = [floor(alt)];
    let nominal = watched(1.1 * t, 0.55 * t, &cs);
    let (_, fork, got) = drawn(&nominal);
    let want = altitude_of(&nominal) - alt;
    assert!((got[7] - want).abs() < 1e-5, "margin {} m, at the fork ({fork} s) {want} m", got[7]);
    assert!(got[8] == 0.0, "start {} s", got[8]);
}

#[test]
fn a_fork_constrained_again_inside_a_violation_counts_from_the_fork() {
    // As above without a draw. Epochs may round 1e-6 s (ADR 0054's edges) before the fork.
    let (alt, t) = (1000e3, period(A));
    let cs = [floor(alt)];
    let nominal = watched(1.1 * t, 0.55 * t, &cs);
    let (fork, want) = (nominal.origin().fork.expect("sampled"), altitude_of(&nominal) - alt);
    let mut b = nominal.fork().expect("after a sample");
    b.constrain(&cs);
    let (mut run, mut found) = (b.start().expect("valid branch"), vec![]);
    while run.next_sample().expect("propagates").is_some() {
        found.extend_from_slice(run.violations());
    }
    found.extend_from_slice(run.violations());
    let (margin, at) = run.least()[0].expect("judged");
    assert!((margin - want).abs() < 1e-5, "least {margin} m, at the fork {want} m");
    assert!(found.first().is_some_and(|v| v.start.is_none()), "{found:?} from {fork}");
    let epochs = found.iter().flat_map(|v| [v.start, v.end, Some(v.at)]).flatten();
    for epoch in epochs.chain([at]) {
        assert!((epoch - fork).to_seconds() > -1e-6, "{epoch} before the fork {fork}");
    }
}

#[test]
fn a_resumed_run_without_constraints_has_no_margins_and_keeps_the_tallies() {
    let end = 1.3 * period(A);
    let cs = [floor(1000e3), floor(0.0)];
    let cp = watched(end, 0.9 * period(A), &cs).checkpoint();
    let detectors = vec![vec![Detector { id: 1, function: Box::new(Y) }]];
    let resume = || Run::resume(lunar(end), &FORCES, &detectors, &[], cp.clone()).expect("valid");
    assert!(resume().least().is_empty(), "least {:?} without constraints", resume().least());
    assert_eq!(resume().checkpoint(), cp);
    // The next y = 0 is the apolune at one period, where the braking leaves the position; 1e-6 s (ADR 0054's edges).
    let apolune = period(A) - (cp.world.spacecraft[0].orbit.epoch - start()).to_seconds();
    let got = record(resume(), &[(SC, 1)]).expect("propagates");
    let last = resume().finish().expect("propagates").state().spacecraft[0];
    let mut want = last.orbit.to_vector().as_slice().to_vec();
    want.push(last.propellant_mass);
    let same = got.len() == 8 && bits(&got[..7]) == bits(&want);
    assert!(same, "{got:?} against {want:?} and an event");
    assert!((got[7] - apolune).abs() < 1e-6, "event at {} s, apolune at {apolune} s", got[7]);
}

#[test]
fn a_resumed_run_given_its_constraints_again_has_the_unbroken_runs_least() {
    // At 1.3 periods the altitude is still over the first perilune's: both leasts are from before the checkpoint.
    let end = 1.3 * period(A);
    let cs = [floor(1000e3), floor(0.0)];
    let cp = watched(end, 0.9 * period(A), &cs).checkpoint();
    let mut resumed = Run::resume(lunar(end), &FORCES, &[], &[], cp).expect("valid");
    resumed.constrain(&cs).expect("valid");
    let drain = |mut run: Run<'_>| {
        while run.next_sample().expect("propagates").is_some() {}
        run.least().into_iter().map(|l| l.map(|(m, at)| (m.to_bits(), at))).collect::<Vec<_>>()
    };
    let (got, want) = (drain(resumed), drain(watched(end, 0.0, &cs)));
    assert!(want.len() == 2 && got == want, "{got:?} against {want:?}");
}

#[test]
fn a_resumed_run_takes_the_margin_from_the_whole_run_and_the_start_from_the_resume() {
    // The violation ended at 0.8 periods and the next begins at 1.2: none is reported after the resume, while the
    // margin is still the unbraked perilune's, 1e-5 m (ADR 0054). A documented limit of `record`.
    let (alt, end) = (1000e3, 1.1 * period(A));
    let cs = [floor(alt)];
    let cp = watched(end, 0.9 * period(A), &cs).checkpoint();
    let resumed = Run::resume(lunar(end), &FORCES, &[], &[], cp).expect("valid");
    let got = constrained(resumed, &cs);
    let margin = kepler(0.0, alt).0 - alt;
    assert!(margin < 0.0 && (got[7] - margin).abs() < 1e-5, "{got:?} against {margin}");
    assert!(got[8].is_nan(), "{got:?}");
}
