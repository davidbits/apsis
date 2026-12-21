//! `apsis_sim::subsystem` against ADR 0050, "Amendment: the integration", items 1 to 5. Pure core, driven by hand:
//! the Sun at 1 au along (0.6, 0.8, 0), `lit` and `contact` closures of t. Bounds (item 9): epochs 1e-6 s, E 1e-6 J,
//! T 1e-6 K a day, `T_eq` 1e-9 K; roots bisected to adjacent f64 (the Decision) should give 1e-12 s and 1e-9 J.

#![expect(
    clippy::float_cmp,
    reason = "held bounds, `Sub::t` and the epoch's act are exact (items 3, 4)"
)]

use approx::assert_abs_diff_eq;
use apsis_core::propagator::PropagationError;
use apsis_core::radiation::SOLAR_LUMINOSITY;
use apsis_core::subsystem::{
    Array, Battery, Failure, Mode, Quantity, Rule, Storage, SubsystemState, Subsystems, Thermal,
};
use apsis_sim::run::RunError;
use apsis_sim::schedule::Event;
use apsis_sim::subsystem::{Bus, Change, Crossing, Health, Sky, Sub};
use apsis_sim::world::SpacecraftId;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Vector3};
use std::f64::consts::PI;

const AU: f64 = 149_597_870_700.0;
const SIGMA: f64 = 5.670374419e-8; // CODATA 2018, exact
const ID: SpacecraftId = SpacecraftId(7);
const ROOT: f64 = 1e-6; // s, item 9
const E_TOL: f64 = 1e-6; // J, item 9
const D_TOL: f64 = 1e-3; // bit: a few sums of 1e7 bit terms (ulp 2e-9) with a 1e5 margin
const T_TOL: f64 = 1e-6; // K over a day, item 9
const NODE: Thermal =
    Thermal { capacity: 2000.0, absorptance: 0.3, emissivity: 0.8, sun_area: 1.0, area: 1.5 };
const MODE: Mode = Mode {
    name: String::new(),
    load: 0.0,
    data: 0.0,
    pointing: None,
    thrust: true,
    transmit: true,
};
// An array (A eta = 0.6 m^2) and a battery (kC 1e6 J, charge 0.9, discharge 0.8).
const BASE: Subsystems = Subsystems {
    array: Some(Array { area: 2.0, efficiency: 0.3 }),
    battery: Some(Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 }),
    storage: None,
    thermal: None,
    modes: Vec::new(),
    rules: Vec::new(),
};

type Lit = fn(f64) -> f64;
type Contact = fn(f64) -> bool;
const LIT1: Lit = |_| 1.0;
const LIT0: Lit = |_| 0.0;
const RAMP: Lit = |t| (1.0 - (t - 100.0) / 200.0).clamp(0.0, 1.0); // 1 until 100 s, 0 at 300 s
const DRIFT: Lit = |t| 1.0 - t / 1000.0;
const NEVER: Contact = |_| false;
const ALWAYS: Contact = |_| true;
const FROM100: Contact = |t| t >= 100.0;
// E' (W) for a net power P_n above 0: 0.9 P_n; below 0: P_n / 0.8 (item 2).
const UP: fn(f64) -> f64 = |net| 0.9 * net;
const DOWN: fn(f64) -> f64 = |net| net / 0.8;

// Array power facing the lit Sun at 1 au, W: eta A L / (4 pi au^2).
fn pa() -> f64 {
    0.6 * flux()
}

fn flux() -> f64 {
    SOLAR_LUMINOSITY / (4.0 * PI * AU * AU)
}

// E', W, in a load of 1000 W facing the lit Sun: (pa - 1000) / 0.8, about -229, below 0.
fn fall() -> f64 {
    DOWN(pa() - 1000.0)
}

fn epoch() -> Epoch {
    Epoch::from_et_seconds(8e8) + Duration::from_truncated_nanoseconds(123)
}

fn at_s(t: f64) -> Epoch {
    epoch() + Duration::from_seconds(t)
}

// The Sun along (0.6, 0.8, 0); R, T, N are (0, 1, 0), (-1, 0, 0), (0, 0, 1).
fn sky(lit: f64) -> Sky {
    let rtn = Matrix3::from_columns(&[Vector3::y(), -Vector3::x(), Vector3::z()]);
    Sky { sun: Vector3::new(0.6, 0.8, 0.0) * AU, lit, rtn }
}

// BASE with one mode per load, W.
fn config(loads: &[f64]) -> Subsystems {
    let modes = loads.iter().map(|&load| Mode { load, ..MODE }).collect();
    Subsystems { modes, ..BASE }
}

// Storage of 6e6 bit with a downlink of `rate` bit/s at 30 W.
fn storage(c: &mut Subsystems, rate: f64) {
    c.storage = Some(Storage { capacity: 6e6, rate, power: 30.0, stations: vec![] });
}

fn rule(level: f64, rising: bool, mode: Option<u16>) -> Rule {
    Rule { name: "r".into(), quantity: Quantity::Energy, level, rising, mode }
}

fn z(mode: u16, energy: f64) -> SubsystemState {
    SubsystemState { mode, energy: Some(energy), data: None, temperature: None }
}

// Mode 0 with 5e5 J and `data` bit.
fn with_data(data: f64) -> SubsystemState {
    SubsystemState { data: Some(data), ..z(0, 5e5) }
}

fn start(z: SubsystemState) -> Sub {
    Sub { t: 0.0, z, health: Health::of(&[]), contact: false }
}

fn cmd(t: f64, mode: u16) -> Event {
    Event::Command(ID, at_s(t), mode)
}

fn fail(t: f64, f: Failure) -> Event {
    Event::Failure(ID, at_s(t), f)
}

fn bus(c: &Subsystems) -> Bus<'_> {
    Bus { config: c, id: ID, epoch: epoch() }
}

fn sky_at(lit: Lit) -> impl Fn(f64) -> Result<Sky, PropagationError> {
    move |t| Ok(sky(lit(t)))
}

fn contact_at(contact: Contact) -> impl Fn(f64) -> Result<bool, PropagationError> {
    move |t| Ok(contact(t))
}

// The arguments of one `advance` from t = 0.
#[derive(Clone, Copy)]
struct Go<'a> {
    to: f64,
    cuts: &'a [f64],
    acts: &'a [Event],
    lit: Lit,
    contact: Contact,
}

const GO: Go = Go { to: 0.0, cuts: &[], acts: &[], lit: LIT1, contact: NEVER };
type Out = (Vec<Sub>, Vec<Change>);

fn try_go(c: &Subsystems, z: SubsystemState, g: Go) -> Result<Out, RunError> {
    let mut subs = vec![start(z)];
    let changes =
        bus(c).advance(&mut subs, g.to, g.cuts, g.acts, sky_at(g.lit), contact_at(g.contact))?;
    Ok((subs, changes))
}

fn go(c: &Subsystems, z: SubsystemState, g: Go) -> Out {
    try_go(c, z, g).expect("advance")
}

fn energy(s: &Sub) -> f64 {
    s.z.energy.expect("energy")
}

fn data(s: &Sub) -> f64 {
    s.z.data.expect("data")
}

// Every sub's `pick` against the closed form `f` of its time within `tol`; a sub within ROOT of a crossing in `xs`
// starts at the root, so it is compared at the closed-form epoch.
fn check(subs: &[Sub], pick: fn(&Sub) -> f64, f: impl Fn(f64) -> f64, xs: &[f64], tol: f64) {
    for s in subs {
        let t = xs.iter().copied().find(|x| (x - s.t).abs() < ROOT).unwrap_or(s.t);
        assert_abs_diff_eq!(pick(s), f(t), epsilon = tol);
    }
}

// The subs after the crossing `x` hold `value` exactly: a bound sets its quantity to the bound (item 4).
fn held(subs: &[Sub], pick: fn(&Sub) -> f64, x: f64, value: f64) {
    let after: Vec<_> = subs.iter().filter(|s| s.t > x + ROOT).collect();
    assert!(after.len() > 1 && after.iter().all(|s| pick(s) == value), "{after:?}");
}

// Crossings, modes after and epochs (seconds after the segment epoch, within ROOT) of the changes.
fn assert_changes(got: &[Change], want: &[(Crossing, u16, f64)]) {
    assert_eq!(got.len(), want.len(), "{got:?}");
    for (c, &(crossing, mode, t)) in got.iter().zip(want) {
        assert_eq!((c.spacecraft, c.crossing, c.mode), (ID, crossing, mode));
        assert_abs_diff_eq!((c.epoch - epoch()).to_seconds(), t, epsilon = ROOT);
    }
}

#[test]
fn battery_charges_linearly_to_full_then_holds() {
    // Item 2: P_n = pa - 100 > 0, E' = 0.9 P_n; E = 2e5 + E' t until kC = 1e6 at t_f = 8e5 / E' (about 1240 s).
    let rate = UP(pa() - 100.0);
    let tf = 8e5 / rate;
    let (subs, changes) = go(&config(&[100.0]), z(0, 2e5), Go { to: tf + 400.0, ..GO });
    check(&subs, energy, |t| (2e5 + rate * t).min(1e6), &[tf], E_TOL);
    held(&subs, energy, tf, 1e6);
    assert_changes(&changes, &[(Crossing::Full(Quantity::Energy), 0, tf)]);
}

#[test]
fn battery_discharges_by_the_discharge_efficiency_to_empty_then_holds() {
    // Item 2: P_n = pa - 1000 < 0, E' = fall(); E = 5e4 + E' t reaches 0 at t_e = 5e4 / -E' (about 218 s).
    let te = 5e4 / -fall();
    let (subs, changes) = go(&config(&[1000.0]), z(0, 5e4), Go { to: te + 300.0, ..GO });
    check(&subs, energy, |t| (5e4 + fall() * t).max(0.0), &[te], E_TOL);
    held(&subs, energy, te, 0.0);
    assert_changes(&changes, &[(Crossing::Empty(Quantity::Energy), 0, te)]);
}

#[test]
fn eclipse_inside_the_span_follows_both_slopes() {
    // Item 2, load pa / 2, lit 1 until 100 s then linear to 0 at 300 s (continuous, as a shadow edge is; the cuts
    // 100, 200, 300 carry it). P_n = pa (lit - 1/2), so E' is linear on each piece, Simpson is exact, and E is the
    // trapezoid sum over the knots (t, E'): 0.9 pa/2 at 0 and 100; 0 at 200 (lit 1/2); -pa/1.6 at 300 and 500.
    let (r0, r1) = (UP(pa() / 2.0), DOWN(-pa() / 2.0));
    let knots = [(0.0, r0), (100.0, r0), (200.0, 0.0), (300.0, r1), (500.0, r1)];
    let integral = |t: f64| -> f64 {
        let piece = |w: &[(f64, f64)]| {
            let ((a, ra), (b, rb)) = (w[0], w[1]);
            let u = t.clamp(a, b);
            (ra + ra + (rb - ra) * (u - a) / (b - a)) / 2.0 * (u - a)
        };
        knots.windows(2).map(piece).sum()
    };
    let g = Go { to: 500.0, cuts: &[100.0, 200.0, 300.0], lit: RAMP, ..GO };
    let (subs, changes) = go(&config(&[pa() / 2.0]), z(0, 5e5), g);
    check(&subs, energy, |t| 5e5 + integral(t), &[], E_TOL);
    assert_eq!(changes, []);
}

#[test]
fn array_pointing_none_faces_the_sun_and_rtn_gives_the_cosine() {
    // Item 2: n = s/|s| = (0.6, 0.8, 0) for None; else n = R p = p_r (0,1,0) + p_t (-1,0,0) + p_n (0,0,1) and
    // cos = n . s/|s|. 100 s at load 0: E = 5e5 + 0.9 pa cos 100 (cos < 0 gives no power).
    let rows = [
        (None, 1.0),
        (Some(Vector3::new(0.8, -0.6, 0.0)), 1.0), // n = (0.6, 0.8, 0)
        (Some(Vector3::new(0.0, -1.0, 0.0)), 0.6), // n = (1, 0, 0)
        (Some(Vector3::new(0.6, 0.0, 0.8)), 0.48), // n = (0, 0.6, 0.8)
        (Some(Vector3::new(0.0, 1.0, 0.0)), 0.0),  // n = (-1, 0, 0): cos -0.6
        (Some(Vector3::new(0.0, 0.0, 1.0)), 0.0),  // n = (0, 0, 1): cos 0
    ];
    for (pointing, cos) in rows {
        let mut c = config(&[0.0]);
        c.modes[0].pointing = pointing;
        let (subs, _) = go(&c, z(0, 5e5), Go { to: 100.0, ..GO });
        assert_abs_diff_eq!(
            energy(&subs[subs.len() - 1]),
            5e5 + UP(pa()) * cos * 100.0,
            epsilon = E_TOL
        );
    }
}

// Only a node, `load` W, at `t` K.
fn node(load: f64, t: f64) -> (Subsystems, SubsystemState) {
    let c = Subsystems { array: None, battery: None, thermal: Some(NODE), ..config(&[load]) };
    (c, SubsystemState { energy: None, temperature: Some(t), ..z(0, 0.0) })
}

#[test]
fn unlit_node_cools_as_the_closed_form_of_t_prime_minus_k_t4_over_a_day() {
    // Item 2, lit 0, load 0: T' = -k T^4, k = eps sigma A_r / (m c) = 0.8 sigma 1.5 / 2000 (3.4e-11), T0 = 300 K:
    // T(t) = (T0^-3 + 3 k t)^(-1/3), 48 K after a day. RK4: expect 1e-9 K (ADR: 1.6e-9 measured); bound 1e-6.
    let k = 0.8 * SIGMA * 1.5 / 2000.0;
    let (c, z0) = node(0.0, 300.0);
    let (subs, _) = go(&c, z0, Go { to: 86_400.0, lit: LIT0, ..GO });
    assert_eq!(subs.len(), 1441); // item 3: ceil(86400 / 60) substeps and the end
    check(
        &subs,
        |s| s.z.temperature.unwrap(),
        |t| (300f64.powi(-3) + 3.0 * k * t).powf(-1.0 / 3.0),
        &[],
        T_TOL,
    );
}

#[test]
fn lit_node_settles_to_the_equilibrium_temperature() {
    // Item 2: T' = 0 at alpha A_s S + load = eps sigma A_r T^4: T_eq = ((0.3 S + 50) / (0.8 sigma 1.5))^(1/4), about
    // 286 K. The time constant m c / (4 eps sigma A_r T^3) is about 314 s: 20000 s is 64 of them, so e^-64 is gone.
    let t_eq = ((0.3 * flux() + 50.0) / (0.8 * SIGMA * 1.5)).powf(0.25);
    let (c, z0) = node(50.0, 250.0);
    let (subs, _) = go(&c, z0, Go { to: 20_000.0, ..GO });
    assert_abs_diff_eq!(subs[subs.len() - 1].z.temperature.unwrap(), t_eq, epsilon = 1e-9);
}
