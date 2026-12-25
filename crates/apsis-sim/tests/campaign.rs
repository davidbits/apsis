//! Campaign sampling and recording (ADR 0039).
use apsis_core::atmosphere::DragArea;
use apsis_core::estimate::Covariance;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver as Impulse, Thrust};
use apsis_core::propagator::{EventFunction, Integrator, Method};
use apsis_core::radiation::RadiationArea;
use apsis_core::{frame::FrameId, state::CartesianState as State};
use apsis_sim::branch::{Branch, BranchError};
use apsis_sim::campaign::{Campaign, Scale, Variation as V, record};
use apsis_sim::random::Draws;
use apsis_sim::run::{Detector, Plan, Run};
use apsis_sim::schedule::{
    Event,
    Event::{Ascent, Burn, Command, Failure, Maneuver},
    Schedule,
};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use hifitime::{Epoch, Unit};
use nalgebra::{Cholesky, Matrix6, Vector3, Vector6};
use std::sync::LazyLock;
const MU: f64 = 3.986004418e14;
const MIN: Unit = Unit::Minute;
const SEED: u64 = 2026;
const SC0: SpacecraftId = SpacecraftId(0);

type Forces = Vec<Vec<Box<dyn ForceModel>>>;
type Hand = fn(&mut Branch<'static>, &[f64]);

fn start() -> Epoch {
    Epoch::from_et_seconds(1e8)
}

fn orbit(r: f64, deg: f64) -> State {
    let (v, i) = ((MU / r).sqrt(), deg.to_radians());
    let velocity = Vector3::new(0.0, v * i.cos(), v * i.sin());
    State { epoch: start(), frame: FrameId::EARTH_J2000, position: Vector3::x() * r, velocity }
}

fn config(drag: Option<DragArea>, radiation: Option<RadiationArea>) -> SpacecraftConfig {
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 1_000_000 };
    SpacecraftConfig {
        name: "s".into(),
        dry_mass: 2.0,
        drag,
        radiation,
        integrator,
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    }
}

fn nominal() -> Vec<Event> {
    let thrust = Thrust { force: [0.05, 0.01, 0.0].into(), isp: 300.0, axes: Axes::Rtn };
    let at = |minutes: i64| start() + minutes * MIN;
    let m = |id, minutes| {
        let m = Impulse { epoch: at(minutes), delta_v: [1.0, 5.0, -4.0].into(), axes: Axes::Rtn };
        Maneuver(SpacecraftId(id), m)
    };
    let b = |id, minutes| {
        Burn(SpacecraftId(id), FiniteBurn { start: at(minutes), duration: 10 * MIN, thrust })
    };
    vec![m(1, 20), m(0, 40), b(1, 60), b(0, 80)]
}

fn plan_of(orbits: &[State], configs: Vec<SpacecraftConfig>, minutes: i64, e: Vec<Event>) -> Plan {
    let state = |&orbit| SpacecraftState {
        orbit,
        propellant_mass: 1.0,
        covariance: None,
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let spacecraft = orbits.iter().map(state).collect();
    let world = World::new(configs.into(), WorldState { spacecraft }).expect("lengths");
    Plan { world, end: start() + minutes * MIN, output: 10 * MIN, schedule: Schedule::new(e) }
}

fn plan() -> Plan {
    let drag = DragArea { coefficient: 2.2, area: 10.0 };
    let srp = RadiationArea { coefficient: 1.3, area: 10.0 };
    let configs = vec![config(Some(drag), Some(srp)), config(None, None)];
    plan_of(&[orbit(6.878e6, 51.6), orbit(26.56e6, 55.0)], configs, 360, nominal())
}

struct Probe;

impl ForceModel for Probe {
    fn accelerate(&self, s: &Segment, _: f64, _: &Vector6<f64>, a: &mut Vector3<f64>) {
        let (drag, srp) = (s.drag.expect("drag"), s.radiation.expect("radiation"));
        a.x += 1e-7 * (drag.coefficient + 2.0 * srp.coefficient) / s.mass;
    }
}

fn forces() -> &'static Forces {
    static FORCES: LazyLock<Forces> = LazyLock::new(|| {
        let point = || Box::new(PointMass { mu: MU }) as Box<dyn ForceModel>;
        vec![vec![point(), Box::new(Probe)], vec![point()]]
    });
    &FORCES
}

fn fork_of(plan: Plan, forces: &Forces) -> Branch<'_> {
    let mut run = Run::new(plan, forces, &[], &[]).expect("valid plan");
    run.next_sample().expect("propagates");
    run.fork().expect("after a sample")
}

fn applied(c: &Campaign, k: u64) -> (Branch<'static>, Result<Vec<f64>, BranchError>) {
    let (plan, mut b) = (plan(), fork_of(plan(), forces()));
    let inputs = c.apply(k, &plan.schedule, &plan.world, &mut b);
    (b, inputs)
}

fn rest(b: Branch<'_>) -> (Vec<WorldState>, WorldState) {
    let mut run = b.start().expect("valid branch");
    let samples = std::iter::from_fn(|| run.next_sample().expect("propagates").cloned());
    (samples.collect(), run.finish().expect("propagates").state().clone())
}

fn drawn(c: &Campaign, k: u64) -> Vec<f64> {
    let mut d = Draws::branch(c.seed, k);
    let l = |p: &Covariance| Cholesky::new(p.matrix()).expect("positive definite");
    let mut input = |v: &V| match v {
        V::State(_, p) => d.multivariate(&Vector6::zeros(), &l(p)).as_slice().to_vec(),
        V::Scale(_, _, s) | V::Magnitude(_, s) => vec![libm::exp(s * d.normal())],
        V::Pointing(_, s) => {
            let z = [d.normal(), d.normal()];
            vec![s * z[0], s * z[1]]
        }
        V::Start(_, s) => vec![s * d.normal()],
    };
    c.variations.iter().flat_map(&mut input).collect()
}

fn cov() -> Covariance {
    let p = Matrix6::from_fn(|i, j| if i == j { 1e3 } else { 1e2 });
    Covariance::new(&p).expect("symmetric, positive definite")
}

fn mixed() -> Vec<V> {
    let cd = V::Scale(SC0, Scale::Cd, 0.1);
    vec![V::Start(3, 5.0), cd, V::State(SC0, cov()), V::Pointing(1, 0.05), V::Magnitude(0, 0.2)]
}

#[test]
fn inputs_are_the_draws_in_declared_order() {
    let c = Campaign { seed: SEED, variations: mixed() };
    for k in [0, 7] {
        let got = applied(&c, k).1.expect("accepted");
        assert_eq!((got.len(), got), (11, drawn(&c, k)), "branch {k}");
    }
}

#[test]
fn appending_a_variation_keeps_earlier_inputs_and_reordering_changes_them() {
    let base = Campaign { seed: SEED, variations: mixed() };
    let (mut more, mut swapped) = (base.clone(), base.clone());
    more.variations.push(V::Scale(SC0, Scale::Cr, 0.1));
    swapped.variations.swap(0, 1);
    for k in [0, 7] {
        let [before, after, other] =
            [&base, &more, &swapped].map(|c| applied(c, k).1.expect("accepted"));
        assert_eq!((after.len(), &after[..11]), (12, &before[..]), "appended at {k}");
        assert_eq!((&other, other != before), (&drawn(&swapped, k), true), "reordered at {k}");
    }
}

fn edit(b: &mut Branch<'_>, f: impl FnOnce(&mut SpacecraftConfig, &mut f64)) {
    let w = plan().world;
    let (mut c, mut propellant) = (w.config()[0].clone(), w.state().spacecraft[0].propellant_mass);
    f(&mut c, &mut propellant);
    b.configure(SC0, c, propellant).expect("same areas");
}

fn replace(b: &mut Branch<'_>, i: usize, f: impl FnOnce(Event) -> Event) {
    b.cancel(&nominal()[i]).expect("scheduled");
    b.schedule(f(nominal()[i])).expect("inside the span");
}

fn assert_hand(v: V, k: u64, hand: impl FnOnce(&mut Branch<'static>, &[f64])) {
    let (b, inputs) = applied(&Campaign { seed: SEED, variations: vec![v] }, k);
    let mut by_hand = fork_of(plan(), forces());
    hand(&mut by_hand, &inputs.expect("accepted"));
    let got = rest(b);
    assert_eq!(got, rest(by_hand), "{v:?}");
    assert_ne!(got, rest(fork_of(plan(), forces())), "{v:?} changes the run");
}

#[test]
fn each_variation_equals_the_hand_made_branch() {
    let sc = |s| V::Scale(SC0, s, 0.1);
    let cases: [(V, Hand); 6] = [
        (V::State(SC0, cov()), |b, x| b.displace(SC0, &Vector6::from_column_slice(x)).expect("ok")),
        (sc(Scale::Cd), |b, x| edit(b, |c, _| c.drag.as_mut().expect("").coefficient *= x[0])),
        (sc(Scale::Cr), |b, x| edit(b, |c, _| c.radiation.as_mut().expect("").coefficient *= x[0])),
        (sc(Scale::DryMass), |b, x| edit(b, |c, _| c.dry_mass *= x[0])),
        (sc(Scale::Propellant), |b, x| edit(b, |_, p| *p *= x[0])),
        (V::Start(3, 5.0), |b, x| {
            replace(b, 3, |old| match old {
                Burn(id, u) => {
                    let start = u.start + (x[0] * 1e9).round() * Unit::Nanosecond;
                    Burn(id, FiniteBurn { start, ..u })
                }
                Maneuver(..) | Command(..) | Failure(..) | Ascent(..) => {
                    unreachable!("event 3 is a burn")
                }
            });
        }),
    ];
    for (variation, hand) in cases {
        assert_hand(variation, 0, hand);
    }
}

fn pointed(d: Vector3<f64>, k: u64) -> ([f64; 2], Vector3<f64>) {
    let at_rest = State { velocity: Vector3::zeros(), ..orbit(7e6, 0.0) };
    let m = Impulse { epoch: start() + 10 * MIN, delta_v: d, axes: Axes::Inertial };
    let plan = plan_of(&[at_rest], vec![config(None, None)], 20, vec![Maneuver(SC0, m)]);
    let forces: Forces = vec![vec![]];
    let mut b = fork_of(plan.clone(), &forces);
    let c = Campaign { seed: SEED, variations: vec![V::Pointing(0, 0.3)] };
    let inputs = c.apply(k, &plan.schedule, &plan.world, &mut b).expect("accepted");
    ([inputs[0], inputs[1]], rest(b).1.spacecraft[0].orbit.velocity)
}

/// ADR 0039's construction of the turned vector.
fn turned(d: Vector3<f64>, [a, b]: [f64; 2]) -> Vector3<f64> {
    let e = (0..3).min_by(|&i, &j| d[i].abs().total_cmp(&d[j].abs())).expect("three axes");
    let u1 = d.cross(&Vector3::ith(e, 1.0)).normalize();
    let u2 = d.cross(&u1).normalize();
    let t = a.hypot(b);
    d.norm() * (libm::cos(t) * d.normalize() + libm::sin(t) * (a * u1 + b * u2).normalize())
}

#[test]
fn pointing_turns_the_vector_by_the_adr_construction_keeping_its_length() {
    // 1e-15 relative: a few ulp of cos, sin and the cross products; 1e-12 rad: the same through atan2.
    let cases = [(3.0, 0.0, 0.0), (0.0, 0.0, -2.0), (1.5, -2.5, 0.7), (0.5, 0.5, 0.5)];
    for (n, (x, y, z)) in cases.into_iter().enumerate() {
        let d = Vector3::new(x, y, z);
        let (ab, got) = pointed(d, n as u64);
        let angle = d.cross(&got).norm().atan2(d.dot(&got));
        assert!((got.norm() - d.norm()).abs() <= 1e-15 * d.norm(), "length of case {n}");
        assert!((angle - ab[0].hypot(ab[1])).abs() <= 1e-12, "angle of case {n}");
        assert!((got - turned(d, ab)).norm() <= 1e-15 * d.norm(), "direction of case {n}");
    }
}

#[test]
fn magnitude_changes_the_event_at_its_global_index_and_no_other() {
    for i in 0..nominal().len() {
        assert_hand(V::Magnitude(i, 0.2), 1, |b, x| {
            replace(b, i, |old| match old {
                Maneuver(id, m) => Maneuver(id, Impulse { delta_v: m.delta_v * x[0], ..m }),
                Burn(id, u) => {
                    let thrust = Thrust { force: u.thrust.force * x[0], ..u.thrust };
                    Burn(id, FiniteBurn { thrust, ..u })
                }
                e @ (Command(..) | Failure(..) | Ascent(..)) => e,
            });
        });
    }
}

#[test]
fn refusals_are_the_branch_errors_and_leave_the_branch_unchanged() {
    // Burn 3 starts 4800 s after t0 and the plan ends 16800 s later: sigma 1e6 s leaves the span either way.
    let (cd, far) = (V::Scale(SC0, Scale::Cd, 0.1), V::Start(3, 1e6));
    // Start of burn 3 shifted by exactly `shift` s: the branch k has the sign of its first draw z, and
    // sigma = |shift / z| (positive) gives sigma z = shift to within 1e-12 s, which rounds to the exact ns.
    let by = |shift: f64| {
        let k = (0..64).find(|&k| (Draws::branch(SEED, k).normal() < 0.0) == (shift < 0.0));
        let k = k.expect("a draw of that sign");
        (k, V::Start(3, (shift / Draws::branch(SEED, k).normal()).abs()))
    };
    // The fork epoch, 1 s before it, 1 us past the plan's end (16800 s after the burn's start).
    let [fork, before, past] = [-4800.0, -4801.0, 16800.000001].map(by);
    let cases = [
        (fork.0, vec![fork.1], BranchError::Outside),
        (before.0, vec![before.1], BranchError::Outside),
        (past.0, vec![past.1], BranchError::Outside),
        (0, vec![far], BranchError::Outside),
        (0, vec![far, cd], BranchError::Outside),
        (0, vec![V::Magnitude(4, 0.1)], BranchError::NoSuchEvent),
        (0, vec![V::Start(0, 5.0)], BranchError::NoSuchEvent),
        (0, vec![V::Scale(SpacecraftId(1), Scale::Cd, 0.1)], BranchError::Spacecraft),
    ];
    let unchanged = rest(fork_of(plan(), forces()));
    for (n, (k, variations, error)) in cases.into_iter().enumerate() {
        let (b, result) = applied(&Campaign { seed: SEED, variations }, k);
        assert_eq!(result, Err(error), "case {n}");
        assert_eq!(rest(b), unchanged, "case {n}");
    }
}

struct Level(f64);

impl EventFunction for Level {
    fn value(&self, _: &Segment, _: f64, y: &Vector6<f64>) -> f64 {
        y[2] - self.0
    }
}

/// `record` against a hand drain whose times count from `from`; also the epoch of the first sample.
fn check<'a>(
    make: impl Fn() -> Run<'a>,
    from: Epoch,
    ids: &[(SpacecraftId, u32)],
) -> (Vec<f64>, Option<Epoch>) {
    let got = record(make(), ids).expect("propagates");
    let (mut run, mut found, mut more, mut first) = (make(), vec![], true, None);
    while more {
        let sample = run.next_sample().expect("propagates").map(|w| w.spacecraft[0].orbit.epoch);
        more = sample.is_some();
        first = first.or(sample);
        found.extend(run.events().iter().map(|e| (e.spacecraft, e.detector, e.state.epoch)));
    }
    let mut want = vec![];
    for s in &run.finish().expect("propagates").state().spacecraft {
        want.extend(s.orbit.to_vector().iter().chain([&s.propellant_mass]));
    }
    want.extend(ids.iter().map(|&(s, d)| {
        let seconds = |e: &(_, _, Epoch)| (e.2 - from).to_seconds();
        found.iter().find(|e| (e.0, e.1) == (s, d)).map_or(f64::NAN, seconds)
    }));
    let same = |a: &f64, b: &f64| a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan());
    assert!(got.len() == 18 && got.iter().zip(&want).all(|(a, b)| same(a, b)), "{got:?} {want:?}");
    assert!(got[16].is_nan() && got[17].is_nan(), "detector 2 never fires");
    (got, first)
}

#[test]
fn record_returns_end_states_propellant_and_first_event_times_equal_to_a_hand_drain() {
    let (r, orbits) = (7e6_f64, [orbit(7e6, 51.6), orbit(7e6, 63.4)]);
    let plan = plan_of(&orbits, vec![config(None, None); 2], 180, vec![nominal()[3]]);
    let forces: Forces = (0..2).map(|_| vec![Box::new(PointMass { mu: MU }) as _]).collect();
    // Detector 1 fires on both spacecraft, detector 2 (z > -1e9 m always) never.
    let level = |(id, l)| Detector { id, function: Box::new(Level(l)) };
    let detectors: Vec<Vec<Detector>> =
        (0..2).map(|_| [(1, 1e6), (2, -1e9)].map(level).into()).collect();
    let new = || Run::new(plan.clone(), &forces, &detectors, &[]).expect("valid plan");
    let ids = [(SC0, 1), (SpacecraftId(1), 1), (SC0, 2), (SpacecraftId(1), 2)];
    let (fresh, first) = check(new, start(), &ids);
    assert_eq!(first, Some(start()), "a fresh run's first sample is the plan's start");
    let mut live = new();
    (0..4).for_each(|_| _ = live.next_sample().expect("propagates"));
    let forked = || live.fork().expect("after a sample").start().expect("valid branch");
    let fork_epoch = start() + 30 * MIN;
    assert_eq!(
        live.origin().fork,
        Some(fork_epoch),
        "the fork epoch is the live run's last sample"
    );
    let (branch, first) = check(forked, fork_epoch, &ids);
    assert_eq!(
        first,
        Some(fork_epoch + 10 * MIN),
        "the branch's first drained sample is one step on"
    );
    // Circular orbit z = r sin(i) sin(n t) crosses 1e6 m rising at asin(1e6 / (r sin i)) / n, falling at pi / n less that.
    let n = (MU / r.powi(3)).sqrt();
    let t = (1e6 / (r * 63.4_f64.to_radians().sin())).asin() / n;
    let next = std::f64::consts::PI / n - t - 1800.0;
    for (got, want) in [(fresh[15], t), (branch[15], next)] {
        assert!((got - want).abs() <= 1e-6 * want, "first crossing {got} s for {want} s");
    }
}
