//! State-event location (ADR 0011) against roots known exactly and Kepler's-equation times (Vallado 4e, section 2.2).

use apsis_core::elements::{KeplerianElements, to_cartesian};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::propagator::{EventFunction, Integrator, Method, PropagationError, Propagator};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::Vector6;
use std::f64::consts::{PI, TAU};

const MU: f64 = 3.986004418e14;
const A: f64 = 7e6;
const FRAME: FrameId = FrameId { centre: 10, orientation: 1 };
const DOP853: Method = Method::Dop853 { rtol: 1e-14, atol: 1e-14 };
const RK4_10: Method = Method::Rk4 { step: 10.0 };
/// Dop853 at rtol = atol = 1e-14 misses the Kepler apsis and crossing times by at most 4.3e-10 s over these
/// 3 periods at a = 7000 km (measured on the model, T-0047 validation); ten times that. The error is the
/// integrator's and grows with time. ADR 0002's 6.4e-10 s is for the first periapsis of another orbit.
const TOL: f64 = 4.3e-9;
/// A located time and whether `g` rises there.
type Events = Vec<(f64, bool)>;
/// Step end time and located events, per accepted step.
type Steps = Vec<(f64, Events)>;

struct Of<F>(F);

impl<F: Fn(f64, &Vector6<f64>) -> f64 + Send + Sync> EventFunction for Of<F> {
    fn value(&self, _: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        self.0(t, y)
    }
}

/// A function, not `Of(..)`, so the closure infers its higher-ranked signature.
fn of<F: Fn(f64, &Vector6<f64>) -> f64 + Send + Sync>(f: F) -> Of<F> {
    Of(f)
}

fn r_dot_v(_: f64, y: &Vector6<f64>) -> f64 {
    y.fixed_rows::<3>(0).dot(&y.fixed_rows::<3>(3))
}

fn forces() -> Vec<Box<dyn ForceModel>> {
    vec![Box::new(PointMass { mu: MU })]
}

fn integrator(method: Method) -> Integrator {
    Integrator { method, max_steps: 100000 }
}

fn orbit(e: f64, nu: f64) -> CartesianState {
    let k = KeplerianElements {
        semi_major_axis: A,
        eccentricity: e,
        inclination: 0.5,
        raan: 0.5,
        arg_periapsis: 1.0,
        true_anomaly: nu,
    };
    to_cartesian(&k, MU, Epoch::from_et_seconds(1e8), FRAME)
}

fn period() -> f64 {
    TAU * (A.powi(3) / MU).sqrt()
}

fn restored<'a>(
    s: &CartesianState,
    f: &'a [Box<dyn ForceModel>],
    i: &Integrator,
    dt: f64,
    n: usize,
) -> Propagator<'a> {
    let mut p = Propagator::new(s, 1.0, None, f, i, dt).expect("valid");
    for _ in 0..n {
        p.step().expect("valid");
    }
    let segment = Segment {
        epoch: s.epoch,
        frame: s.frame,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    };
    Propagator::restore(segment, f, i, dt, p.checkpoint()).expect("valid")
}

fn walk(p: &mut Propagator<'_>, g: &dyn EventFunction) -> Steps {
    let (mut steps, mut done) = (Steps::new(), false);
    while !done {
        done = p.step().expect("valid");
        steps.push((p.checkpoint().t, p.locate(g).expect("valid")));
    }
    steps
}

fn walk_orbit(s: &CartesianState, method: Method, dt: f64, g: &dyn EventFunction) -> Steps {
    walk(&mut Propagator::new(s, 1.0, None, &forces(), &integrator(method), dt).expect("valid"), g)
}

fn found(steps: &Steps) -> Events {
    steps.iter().flat_map(|s| s.1.iter().copied()).collect()
}

fn times(events: &Events) -> Vec<f64> {
    events.iter().map(|e| e.0).collect()
}

/// Seconds after `nu0` at which M reaches each of `anomalies`, those in `(0, dt]`, ascending. Vallado 4e,
/// section 2.2: E = 2 atan2(sqrt(1-e) sin(nu/2), sqrt(1+e) cos(nu/2)), M = E - e sin E, t = M / n. The
/// reference error is a few ulp of times below 2e4 s and of M below 20 rad, under 1e-11 s, far below the tolerances.
fn times_at(e: f64, nu0: f64, dt: f64, anomalies: impl Iterator<Item = f64>) -> Vec<f64> {
    let big_e =
        2.0 * ((1.0 - e).sqrt() * (nu0 / 2.0).sin()).atan2((1.0 + e).sqrt() * (nu0 / 2.0).cos());
    let (n, m0) = ((MU / A.powi(3)).sqrt(), big_e - e * big_e.sin());
    let mut t: Vec<f64> =
        anomalies.map(|m| (m - m0) / n).filter(|t| (0.0..=dt).contains(t)).collect();
    t.sort_by(f64::total_cmp);
    t
}

fn assert_times(got: &[f64], want: &[f64], tol: f64) {
    assert_eq!(got.len(), want.len(), "got {got:?}, want {want:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() < tol, "located {g}, Kepler {w}, tolerance {tol}");
    }
}

#[test]
fn exact_root_of_a_function_of_time_is_returned_exactly() {
    let s = orbit(0.1, 0.0);
    let dopri5 = Method::Dopri5 { rtol: 1e-12, atol: 1e-12 };
    for method in [Method::Rk4 { step: 30.0 }, dopri5, DOP853] {
        for c in [0.001, 17.3, 123.456, 1000.7, 1234.5678, 2999.9] {
            for (dt, c) in [(3000.0, c), (-3000.0, -c)] {
                let steps = walk_orbit(&s, method, dt, &of(|t, _| t - c));
                assert_eq!(found(&steps), [(c, dt > 0.0)], "{method:?} c = {c}");
                assert!(steps.iter().all(|st| st.0.total_cmp(&c).is_ne()), "c on a step end");
            }
        }
    }
}

#[test]
fn root_on_a_step_end_is_reported_by_that_step_only() {
    let s = orbit(0.1, 0.0);
    for method in [Method::Rk4 { step: 30.0 }, DOP853] {
        let walked = walk_orbit(&s, method, 3000.0, &of(|_, _| 1.0));
        let ends: Vec<f64> = walked.iter().map(|st| st.0).collect();
        for c in [ends[2], ends[ends.len() - 1]] {
            let at = |t: f64| if t.total_cmp(&c).is_eq() { vec![(c, true)] } else { vec![] };
            let want: Steps = ends.iter().map(|&t| (t, at(t))).collect();
            let got = walk_orbit(&s, method, 3000.0, &of(|t, _| t - c));
            assert_eq!(got, want, "{method:?} c = {c}");
        }
    }
}

#[test]
fn apsides_over_three_periods_match_keplers_equation_and_are_perpendicular() {
    let (e, nu0, dt) = (0.1, 1.0, 3.0 * period());
    let (s, f) = (orbit(e, nu0), forces());
    let mut p = Propagator::new(&s, 1.0, None, &f, &integrator(DOP853), dt).unwrap();
    let (mut got, mut done) = (Vec::new(), false);
    while !done {
        done = p.step().unwrap();
        for (t, rising) in p.locate(&of(r_dot_v)).unwrap() {
            // r.v rises through zero at periapsis; the first apsis is an apoapsis.
            assert_eq!(rising, got.len() % 2 == 1);
            let y = p.interpolate(t).unwrap();
            let (r, v) = (y.fixed_rows::<3>(0), y.fixed_rows::<3>(3));
            // d(r.v)/dt / (|r||v|) is at most 1.2e-4 /s at e = 0.1; times TOL = 4.3e-9 s is 5.2e-13; ten times that.
            assert!(r.dot(&v).abs() / (r.norm() * v.norm()) < 5.2e-12);
            got.push(t);
        }
    }
    // M = k pi: apoapsis for odd k, periapsis for even; M0 is in (0, pi), so k = 1 is first and k = 6 last.
    let want = times_at(e, nu0, dt, (1..=7).map(|k| PI * f64::from(k)));
    assert_eq!(want.len(), 6);
    assert_times(&got, &want, TOL);
}

#[test]
fn radius_crossings_match_keplers_equation_for_dop853_and_rk4() {
    let (e, nu0, dt, radius) = (0.3, 1.0, 2.0 * period(), 6.5e6);
    // r = a (1 - e cos E) crosses `radius` upward at E = Ec + 2 pi k and downward at E = 2 pi k - Ec.
    let ec = ((1.0 - radius / A) / e).acos();
    let mc = ec - e * ec.sin();
    let anomalies = (0..5).flat_map(|k| [mc + TAU * f64::from(k), TAU * f64::from(k + 1) - mc]);
    let want = times_at(e, nu0, dt, anomalies);
    assert_eq!(want.len(), 4);
    let g = of(|_, y| y.fixed_rows::<3>(0).norm() - radius);
    let s = orbit(e, nu0);
    // The first crossing (M = 1.04 > M0 = 0.56) is upward: r grows with M between periapsis and apoapsis.
    let check = |method, tol| {
        let events = found(&walk_orbit(&s, method, dt, &g));
        assert_times(&times(&events), &want, tol);
        assert_eq!(events.iter().map(|e| e.1).collect::<Vec<_>>(), [true, false, true, false]);
    };
    check(DOP853, TOL);
    // ADR 0011 measured Rk4 h = 10 s on a LEO (n h = 1.1e-2, here 1.08e-2) at most 0.41 m off over 24 h. A
    // crossing's time error is the radial error over the radial speed there: sqrt(mu a) / r e sin E with
    // cos E = (1 - r/a) / e = 0.238, sin E = 0.971, r = 6.5e6 m: 2.37 km/s. So 0.41 / 2.37e3 = 1.7e-4 s; ten
    // times that. ADR 0002's 0.42 m is not scaled: over 2e6 steps it is rounding, not truncation. ADR 0011's
    // orbit is circular with a burn, this one has e = 0.3, so truncation may be larger: if the model run
    // misses by a small factor, widen by that measured, stated factor, never to seconds.
    check(RK4_10, 1.7e-3);
}

#[test]
fn no_sign_change_means_no_event() {
    let s = orbit(0.1, 0.0);
    let run = |dt, g: &dyn EventFunction| found(&walk_orbit(&s, RK4_10, dt, g));
    assert_eq!(run(100.0, &of(|_, _| 1.0)), [], "constant");
    assert_eq!(run(10.0, &of(|t, _| t)), [], "g0 zero, g1 positive");
    assert_eq!(run(10.0, &of(|t, _| -t)), [], "g0 zero, g1 negative");
    assert_eq!(run(10.0, &of(|t, _| t * (t - 10.0))), [], "g0 zero, g1 zero");
    assert_eq!(run(10.0, &of(|t, _| if t > 5.0 { f64::NAN } else { -1.0 })), [], "NaN g1");
    assert_eq!(run(10.0, &of(|t, _| if t < 5.0 { f64::NAN } else { 1.0 })), [], "NaN g0");
    assert_eq!(run(20.0, &of(|t, _| (t - 12.0) * (t - 17.0))), [], "two crossings");
    // Three crossings in the second step: one is returned, and only an upward one (12 or 17) can be the far side.
    let got = run(20.0, &of(|t, _| (t - 12.0) * (t - 14.0) * (t - 17.0)));
    assert!(got == [(12.0, true)] || got == [(17.0, true)], "{got:?}");
}

#[test]
fn locate_outside_a_step_is_an_error() {
    let (s, f, g) = (orbit(0.1, 0.0), forces(), of(|t, _| t - 5.0));
    let i = integrator(Method::Rk4 { step: 30.0 });
    let fresh = Propagator::new(&s, 1.0, None, &f, &i, 3000.0);
    assert_eq!(fresh.unwrap().locate(&g), Err(PropagationError::OutsideStep));
    assert_eq!(restored(&s, &f, &i, 3000.0, 5).locate(&g), Err(PropagationError::OutsideStep));
    let mut empty = Propagator::new(&s, 1.0, None, &f, &i, 0.0).unwrap();
    assert_eq!(empty.locate(&g), Err(PropagationError::OutsideStep));
    assert!(empty.step().unwrap());
    assert_eq!(empty.locate(&g), Err(PropagationError::OutsideStep));
}

fn apsis_run() -> (CartesianState, Vec<Box<dyn ForceModel>>, f64) {
    (orbit(0.1, 1.0), forces(), 3.0 * period())
}

#[test]
fn located_times_are_bit_identical_on_a_rerun() {
    let (s, _, dt) = apsis_run();
    let run = || walk_orbit(&s, DOP853, dt, &of(r_dot_v));
    assert_eq!(run(), run());
}

#[test]
fn located_times_are_bit_identical_after_a_restore() {
    let (s, f, dt) = apsis_run();
    let (i, g) = (integrator(DOP853), of(r_dot_v));
    let steps = walk_orbit(&s, DOP853, dt, &g);
    assert_eq!(walk(&mut restored(&s, &f, &i, dt, 5), &g), steps[5..]);
}

#[test]
fn locating_leaves_the_trajectory_unchanged() {
    let (s, f, dt) = apsis_run();
    let i = integrator(DOP853);
    let mut located = Propagator::new(&s, 1.0, None, &f, &i, dt).unwrap();
    walk(&mut located, &of(r_dot_v));
    let mut plain = Propagator::new(&s, 1.0, None, &f, &i, dt).unwrap();
    while !plain.step().unwrap() {}
    assert_eq!(located.state(), plain.state());
}

struct Every<F>(F, f64);

impl<F: Fn(f64, &Vector6<f64>) -> f64 + Send + Sync> EventFunction for Every<F> {
    fn value(&self, _: &Segment, t: f64, y: &Vector6<f64>) -> f64 {
        self.0(t, y)
    }

    fn max_check(&self) -> f64 {
        self.1
    }
}

fn every<F: Fn(f64, &Vector6<f64>) -> f64 + Send + Sync>(f: F, max_check: f64) -> Every<F> {
    Every(f, max_check)
}

fn first_step(dt: f64, g: &dyn EventFunction) -> Events {
    let (i, f) = (integrator(Method::Rk4 { step: 100.0 }), forces());
    let mut p = Propagator::new(&orbit(0.1, 0.0), 1.0, None, &f, &i, dt).expect("valid");
    p.step().expect("valid");
    p.locate(g).expect("valid")
}

fn at_roots(dt: f64, roots: &[f64], max_check: f64) -> Events {
    first_step(dt, &every(|t, _| roots.iter().map(|r| t - r).product(), max_check))
}

#[test]
fn max_check_finds_the_first_of_several_roots_exactly() {
    for (dt, roots, want) in [(100.0, &[23.0, 53.0][..], 23.0), (-100.0, &[-53.0, -23.0], -23.0)] {
        assert_eq!(at_roots(dt, roots, 10.0)[..1], [(want, false)], "{roots:?}");
    }
    assert_eq!(at_roots(100.0, &[23.0, 53.0, 83.0], 10.0)[..1], [(23.0, true)]);
}

#[test]
fn a_max_check_that_is_not_positive_and_finite_is_the_default() {
    for c in [f64::NAN, 0.0, -1.0, f64::INFINITY] {
        assert_eq!(at_roots(100.0, &[23.0, 53.0], c), [], "two roots, {c}");
    }
    for c in [10.0, f64::NAN, 0.0, -1.0, f64::INFINITY] {
        assert_eq!(at_roots(100.0, &[37.3], c), [(37.3, true)], "one root, {c}");
    }
}

#[test]
fn a_root_on_an_interior_sample_is_returned_as_that_time() {
    assert_eq!(first_step(100.0, &every(|t, _| t - 30.0, 10.0)), [(30.0, true)]);
}

#[test]
fn a_nan_at_an_interior_sample_voids_only_the_parts_touching_it() {
    // The root 25 lies in [20, 30], which ends at the NaN; only 45 can be found, and 15 before it.
    let nan_at_30 = |roots: &'static [f64]| {
        let g = move |t: f64, _: &Vector6<f64>| {
            let g: f64 = roots.iter().map(|r| t - r).product();
            if t.total_cmp(&30.0).is_eq() { f64::NAN } else { g }
        };
        first_step(100.0, &every(g, 10.0))
    };
    assert_eq!(nan_at_30(&[25.0, 45.0]), [(45.0, true)]);
    assert_eq!(nan_at_30(&[15.0, 25.0, 45.0]), [(15.0, true), (45.0, true)]);
}

#[test]
fn every_sign_change_in_a_step_is_located_in_time_order_with_its_direction() {
    for (dt, roots, want) in [
        (100.0, [23.0, 53.0, 83.0], [(23.0, true), (53.0, false), (83.0, true)]),
        (-100.0, [-83.0, -53.0, -23.0], [(-23.0, false), (-53.0, true), (-83.0, false)]),
    ] {
        assert_eq!(at_roots(dt, &roots, 10.0), want, "{roots:?}");
    }
}

#[test]
fn a_part_with_two_roots_reports_none_and_a_later_part_is_still_found() {
    assert_eq!(at_roots(100.0, &[12.0, 17.0, 45.0], 10.0), [(45.0, true)]);
}

#[test]
fn a_part_starting_at_a_zero_reports_nothing_and_no_root_is_reported_twice() {
    assert_eq!(at_roots(100.0, &[30.0, 60.0], 10.0), [(30.0, false), (60.0, true)]);
}

#[test]
fn locating_several_roots_leaves_the_trajectory_unchanged() {
    let (s, f, i) = (orbit(0.1, 0.0), forces(), integrator(Method::Rk4 { step: 100.0 }));
    let mut located = Propagator::new(&s, 1.0, None, &f, &i, 300.0).unwrap();
    let g = every(|t, _| (t - 23.0) * (t - 53.0) * (t - 83.0), 10.0);
    assert_eq!(found(&walk(&mut located, &g)).len(), 3);
    let mut plain = Propagator::new(&s, 1.0, None, &f, &i, 300.0).unwrap();
    while !plain.step().unwrap() {}
    assert_eq!(located.state(), plain.state());
}

#[test]
fn max_check_finds_a_crossing_pair_inside_one_600_s_step() {
    let (e, delta_c) = (0.3_f64, 0.08_f64);
    // r = a (1 - e cos E) is `radius` at E = pi -+ delta_c, 193 s apart around apoapsis; the start E0 = pi -
    // 0.25 is 301 s before it. M = E - e sin E. Inverse of Vallado 4e, section 2.2, for nu0.
    let half = (PI - 0.25) / 2.0;
    let nu0 = 2.0 * ((1.0 + e).sqrt() * half.sin()).atan2((1.0 - e).sqrt() * half.cos());
    let (radius, dm) = (A * (1.0 + e * delta_c.cos()), delta_c + e * delta_c.sin());
    let want = times_at(e, nu0, 600.0, [PI - dm, PI + dm].into_iter());
    let s = orbit(e, nu0);
    let run = |max_check| {
        let g = every(move |_, y| y.fixed_rows::<3>(0).norm() - radius, max_check);
        found(&walk_orbit(&s, Method::Rk4 { step: 600.0 }, 600.0, &g))
    };
    assert_eq!(run(f64::INFINITY), []);
    // Cubic Hermite dense output errs h^4 / 384 max|y''''| ~ r (w h)^4 / 384 = 425 m (w h = 0.37 at apoapsis),
    // over the radial speed 139 m/s: 3 s (2.1 s measured);
    // RK4's step error is far smaller. Ten s is a sixth of the 60 s sampling.
    let events = run(60.0);
    assert_times(&times(&events), &want, 10.0);
    assert_eq!(events.iter().map(|e| e.1).collect::<Vec<_>>(), [true, false]);
}

#[test]
fn locating_with_max_check_leaves_the_trajectory_unchanged() {
    let (s, f, dt) = apsis_run();
    let i = integrator(DOP853);
    let mut located = Propagator::new(&s, 1.0, None, &f, &i, dt).unwrap();
    walk(&mut located, &every(r_dot_v, 60.0));
    let mut plain = Propagator::new(&s, 1.0, None, &f, &i, dt).unwrap();
    while !plain.step().unwrap() {}
    assert_eq!(located.state(), plain.state());
}

#[test]
fn the_part_count_uses_the_step_length_not_its_end_time() {
    let (i, f) = (integrator(Method::Rk4 { step: 100.0 }), forces());
    for (max_check, want) in [(100.0, vec![]), (10.0, vec![(120.0, false), (180.0, true)])] {
        let mut p = Propagator::new(&orbit(0.1, 0.0), 1.0, None, &f, &i, 200.0).expect("valid");
        p.step().expect("valid");
        p.step().expect("valid");
        let g = every(|t, _| (t - 120.0) * (t - 180.0), max_check);
        assert_eq!(p.locate(&g).expect("valid"), want, "max_check {max_check}");
    }
}
