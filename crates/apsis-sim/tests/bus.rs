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

// Mode 0 produces 2e4 bit/s; a downlink of 1e5 bit/s in contact.
fn downlink() -> Subsystems {
    let mut c = config(&[0.0]);
    c.modes[0].data = 2e4;
    storage(&mut c, 1e5);
    c
}

#[test]
fn storage_fills_at_the_mode_data_rate_to_full() {
    // Item 2 without contact: D' = 2e4, D = 2e4 t until C_D = 6e6 at t = 300.
    let (subs, changes) = go(&downlink(), with_data(0.0), Go { to: 500.0, ..GO });
    check(&subs, data, |t| (2e4 * t).min(6e6), &[300.0], D_TOL);
    held(&subs, data, 300.0, 6e6);
    assert_changes(&changes, &[(Crossing::Full(Quantity::Data), 0, 300.0)]);
}

#[test]
fn storage_drains_by_the_downlink_rate_in_contact_to_empty() {
    // Item 2, D0 = 1e6, contact from 100 s (a cut): D = 1e6 + 2e4 t to 3e6 at 100, then D' = 2e4 - 1e5 = -8e4:
    // empty at 100 + 3e6 / 8e4 = 137.5 s. `Sub::contact` is the contact at the substep's mid (item 1).
    let f = |t: f64| if t <= 100.0 { 1e6 + 2e4 * t } else { (3e6 - 8e4 * (t - 100.0)).max(0.0) };
    let g = Go { to: 300.0, cuts: &[100.0], contact: FROM100, ..GO };
    let (subs, changes) = go(&downlink(), with_data(1e6), g);
    check(&subs, data, f, &[137.5], D_TOL);
    held(&subs, data, 137.5, 0.0);
    assert!(subs[..subs.len() - 1].iter().all(|s| s.contact == (s.t >= 100.0)), "{subs:?}");
    assert_changes(&changes, &[(Crossing::Empty(Quantity::Data), 0, 137.5)]);
}

#[test]
fn storage_does_not_drain_without_contact_or_with_transmit_false() {
    // Item 2: x = 1 iff contact and transmit: D' = 2e4 otherwise, so D = 1e6 + 2e4 t, 5e6 < C_D at 200 s.
    for (transmit, contact) in [(true, NEVER), (false, ALWAYS)] {
        let mut c = downlink();
        c.modes[0].transmit = transmit;
        let (subs, changes) = go(&c, with_data(1e6), Go { to: 200.0, contact, ..GO });
        check(&subs, data, |t| 1e6 + 2e4 * t, &[], D_TOL);
        assert_eq!(changes, []);
    }
}

#[test]
fn transmitter_power_is_drawn_from_the_battery_only_while_downlinking() {
    // Item 2: P_n = pa - 100 - x 30. Rows: contact from 100 s (E' = 0.9 (pa - 130) after); contact with transmit
    // false; transmit true without contact (E' = 0.9 (pa - 100) throughout).
    let r0 = UP(pa() - 100.0);
    let rows = [(true, FROM100, UP(pa() - 130.0)), (false, ALWAYS, r0), (true, NEVER, r0)];
    for (transmit, contact, r1) in rows {
        let mut c = config(&[100.0]);
        c.modes[0].transmit = transmit;
        storage(&mut c, 1e3);
        let (subs, _) = go(&c, with_data(5e6), Go { to: 300.0, cuts: &[100.0], contact, ..GO });
        check(&subs, energy, |t| 5e5 + r0 * t.min(100.0) + r1 * (t - 100.0).max(0.0), &[], E_TOL);
    }
}

#[test]
fn substeps_start_at_each_cut_act_and_equal_parts_of_at_most_60_s() {
    // Item 3: cuts 90 and 150 (any order; 0, 400, 500 are not inside (0, 400)) and the act at 200 cut [0, 400]:
    // [0, 90]: ceil(1.5) = 2 of 45; [90, 150]: ceil(1.0) = 1; [150, 200]: 1; [200, 400]: ceil(3.33) = 4 of 50; then `to`.
    let g = Go { to: 400.0, cuts: &[150.0, 90.0, 0.0, 400.0, 500.0], acts: &[cmd(200.0, 1)], ..GO };
    let (subs, _) = go(&config(&[100.0, 100.0]), z(0, 5e5), g);
    let ts: Vec<f64> = subs.iter().map(|s| s.t).collect();
    assert_eq!(ts, [0.0, 45.0, 90.0, 150.0, 200.0, 250.0, 300.0, 350.0, 400.0]);
    assert!(
        subs.iter().all(|s| s.z.mode == u16::from(s.t >= 200.0)),
        "the act is in z at its start"
    );
}

// All four parts: mode 0 with 300 W and 2e4 bit/s, a downlink of 1e4 bit/s; z at 5e5 J, 1e6 bit, 290 K.
fn full() -> (Subsystems, SubsystemState) {
    let mut c = config(&[300.0]);
    c.modes[0].data = 2e4;
    c.thermal = Some(NODE);
    storage(&mut c, 1e4);
    (c, SubsystemState { temperature: Some(290.0), ..with_data(1e6) })
}

#[test]
fn at_a_substeps_own_time_is_its_z_and_inside_it_equals_advance_stopped_there() {
    // Item 1: `at` is `sub.z` at `sub.t`, else RK4 to t, which the substep to t is: bit for bit. Lit falls by t /
    // 1000, contact from 100 s (a cut, so no substep straddles it).
    let (c, z0) = full();
    let (subs, _) =
        go(&c, z0, Go { to: 350.0, cuts: &[100.0], lit: DRIFT, contact: FROM100, ..GO });
    for w in subs.windows(2) {
        assert_eq!(bus(&c).at(&w[0], w[0].t, sky_at(DRIFT)).unwrap(), w[0].z);
        let t = w[0].t + (w[1].t - w[0].t) / 4.0;
        let mut stopped = vec![w[0]];
        bus(&c).advance(&mut stopped, t, &[], &[], sky_at(DRIFT), contact_at(FROM100)).unwrap();
        assert_eq!(bus(&c).at(&w[0], t, sky_at(DRIFT)).unwrap(), stopped[1].z);
    }
}

#[test]
fn two_calls_split_at_a_cut_equal_one_call_bit_for_bit() {
    // Item 3 "bitwise": Commands at 120 and 300, a cut at 170, and a rule crossing 4.5e5 J near 218 s (E(170) =
    // 4.61e5 falling at 229 W) in the second call: the same `Sub`s and changes.
    let mut c = config(&[1000.0, 600.0, 1000.0]);
    c.thermal = Some(NODE);
    c.rules = vec![rule(4.5e5, false, Some(1))];
    let z0 = SubsystemState { temperature: Some(290.0), ..z(0, 5e5) };
    let g =
        Go { to: 400.0, cuts: &[170.0], acts: &[cmd(120.0, 2), cmd(300.0, 0)], lit: DRIFT, ..GO };
    let (one, changes) = go(&c, z0, g);
    assert_ne!(changes, []);
    let mut two = vec![start(z0)];
    let advance = |subs: &mut Vec<Sub>, to| {
        bus(&c).advance(subs, to, g.cuts, g.acts, sky_at(DRIFT), contact_at(NEVER)).unwrap()
    };
    let mut split = advance(&mut two, 170.0);
    split.extend(advance(&mut two, 400.0));
    assert_eq!((two, split), (one, changes));
}

// Modes 0 (load 1000 W, E' = fall()) and 1 (load 0, charging at 0.9 pa), with `rules`.
fn falling(rules: Vec<Rule>) -> Subsystems {
    Subsystems { rules, ..config(&[1000.0, 0.0]) }
}

#[test]
fn falling_rule_fires_at_its_closed_form_epoch_and_enters_its_mode() {
    // Item 4: 4e5 = 5e5 + fall() t at t1 (about 436 s); mode 1 then charges: E = 4e5 + 0.9 pa (t - t1).
    let t1 = -1e5 / fall();
    let c = falling(vec![rule(4e5, false, Some(1))]);
    let (subs, changes) = go(&c, z(0, 5e5), Go { to: t1 + 30.0, ..GO });
    let f = |t| if t <= t1 { 5e5 + fall() * t } else { 4e5 + UP(pa()) * (t - t1) };
    check(&subs, energy, f, &[t1], E_TOL);
    assert!(subs.iter().all(|s| s.z.mode == u16::from(s.t >= t1 - ROOT)));
    assert_changes(&changes, &[(Crossing::Rule(0), 1, t1)]);
}

#[test]
fn rising_rule_fires_at_its_closed_form_epoch_and_enters_its_mode() {
    // Item 4: mode 1 charges at 0.9 pa (735 W) from 4.2e5: 4.5e5 at t2 = 3e4 / E'; mode 0 then falls at fall().
    let t2 = 3e4 / UP(pa());
    let c = falling(vec![rule(4.5e5, true, Some(0))]);
    let (subs, changes) = go(&c, z(1, 4.2e5), Go { to: t2 + 30.0, ..GO });
    let f = |t| if t <= t2 { 4.2e5 + UP(pa()) * t } else { 4.5e5 + fall() * (t - t2) };
    check(&subs, energy, f, &[t2], E_TOL);
    assert!(subs.iter().all(|s| s.z.mode == u16::from(s.t < t2 - ROOT)));
    assert_changes(&changes, &[(Crossing::Rule(0), 0, t2)]);
}

#[test]
fn rule_whose_mode_is_current_changes_nothing() {
    // Item 4: falling through 4e5 into the current mode 0 is nothing: no change, E falls on at fall().
    let (subs, changes) =
        go(&falling(vec![rule(4e5, false, Some(0))]), z(0, 5e5), Go { to: 600.0, ..GO });
    check(&subs, energy, |t| 5e5 + fall() * t, &[], E_TOL);
    assert_eq!(changes, []);
    assert!(subs.iter().all(|s| s.z.mode == 0));
}

#[test]
fn rule_with_no_mode_is_reported_and_changes_no_mode() {
    // Item 4: reported at t1 = 1e5 / -fall() with the current mode 0 after it; E falls on at fall().
    let t1 = -1e5 / fall();
    let (subs, changes) =
        go(&falling(vec![rule(4e5, false, None)]), z(0, 5e5), Go { to: t1 + 100.0, ..GO });
    check(&subs, energy, |t| 5e5 + fall() * t, &[], E_TOL);
    assert!(subs.iter().all(|s| s.z.mode == 0));
    assert_changes(&changes, &[(Crossing::Rule(0), 0, t1)]);
}

#[test]
fn a_bound_held_stays_through_the_substep_and_leaves_when_the_rate_turns() {
    // Item 2: at 0 with E' < 0 (mode 0) the rate is max(r, 0) = 0; at kC with E' > 0 (mode 1) min(r, 0) = 0. The
    // Command at 100 s turns the rate: E = bound exactly before, bound + E' (t - 100) after, and no change (item 4
    // crosses only from above 0 at t_k).
    for (e0, mode, other, rate) in [(0.0, 0, 1, UP(pa())), (1e6, 1, 0, fall())] {
        let g = Go { to: 300.0, acts: &[cmd(100.0, other)], ..GO };
        let (subs, changes) = go(&config(&[1000.0, 0.0]), z(mode, e0), g);
        assert!(subs.iter().filter(|s| s.t <= 100.0).all(|s| energy(s) == e0), "{subs:?}");
        check(&subs, energy, |t| e0 + rate * (t - 100.0).max(0.0), &[], E_TOL);
        assert_eq!(changes, []);
    }
}

#[test]
fn command_sets_the_mode_at_its_epoch_and_the_rates_change_from_there() {
    // Item 5 and 1, loads 100, 400: a Command at u = 0 = t_a is not applied (t_a < u); mode 1 from 120 s with E' =
    // 0.9 (pa - 100) before and 0.9 (pa - 400) after; mode 0 again at u = `to` = 300 (u <= to applies).
    let g = Go { to: 300.0, acts: &[cmd(0.0, 1), cmd(120.0, 1), cmd(300.0, 0)], ..GO };
    let (subs, _) = go(&config(&[100.0, 400.0]), z(0, 2e5), g);
    let (r0, r1) = (UP(pa() - 100.0), UP(pa() - 400.0));
    check(&subs, energy, |t| 2e5 + r0 * t.min(120.0) + r1 * (t - 120.0).max(0.0), &[], E_TOL);
    assert!(subs.iter().all(|s| s.z.mode == u16::from(s.t >= 120.0 && s.t < 300.0)));
}

#[test]
fn array_failure_scales_the_power_from_its_epoch() {
    // Item 5: f = 0.5 at 100 s: E' = 0.9 (pa - 100) before, 0.9 (pa / 2 - 100) after; health.array 1, then 0.5.
    let (r0, r1) = (UP(pa() - 100.0), UP(pa() / 2.0 - 100.0));
    let g = Go { to: 300.0, acts: &[fail(100.0, Failure::Array(0.5))], ..GO };
    let (subs, _) = go(&config(&[100.0]), z(0, 2e5), g);
    check(&subs, energy, |t| 2e5 + r0 * t.min(100.0) + r1 * (t - 100.0).max(0.0), &[], E_TOL);
    assert!(subs.iter().all(|s| s.health.array == if s.t >= 100.0 { 0.5 } else { 1.0 }));
}

#[test]
fn battery_failure_scales_the_capacity_and_clips_energy_without_full() {
    // Item 5: E = 9e5 + 645 t is 9.645e5 at 100 s; k = 0.5 clips it to kC = 5e5 and E' > 0 holds it there. Item 4: the
    // rule falling through 6e5 fires at the act's own epoch (above before, below after); a bound does not: no Full.
    let mut c = config(&[100.0, 0.0]);
    c.rules = vec![rule(6e5, false, Some(1))];
    let g = Go { to: 300.0, acts: &[fail(100.0, Failure::Battery(0.5))], ..GO };
    let (subs, changes) = go(&c, z(0, 9e5), g);
    let after = subs.iter().filter(|s| s.t >= 100.0);
    assert!(after.clone().all(|s| energy(s) == 5e5 && s.health.battery == 0.5), "{subs:?}");
    assert_eq!(changes.len(), 1);
    assert_eq!(
        (changes[0].crossing, changes[0].mode, changes[0].epoch),
        (Crossing::Rule(0), 1, at_s(100.0))
    );
}

#[test]
fn transmitter_failure_stops_the_downlink() {
    // Item 5: contact throughout, downlink 1e4: D = 5e6 - 1e4 t to 4.8e6 at 20 s, then constant; E' = 0.9 (pa - 130)
    // to 20 s, 0.9 (pa - 100) after (no power drawn); health.transmitter false.
    let mut c = config(&[100.0]);
    storage(&mut c, 1e4);
    let g = Go { to: 100.0, acts: &[fail(20.0, Failure::Transmitter)], contact: ALWAYS, ..GO };
    let (subs, _) = go(&c, with_data(5e6), g);
    check(&subs, data, |t| 5e6 - 1e4 * t.min(20.0), &[], D_TOL);
    let (r0, r1) = (UP(pa() - 130.0), UP(pa() - 100.0));
    check(&subs, energy, |t| 5e5 + r0 * t.min(20.0) + r1 * (t - 20.0).max(0.0), &[], E_TOL);
    assert!(subs.iter().all(|s| s.health.transmitter == (s.t < 20.0)));
}

#[test]
fn thruster_failure_changes_only_the_thruster_health() {
    // Item 5: z follows the unfailed E = 2e5 + 0.9 (pa - 100) t in mode 0; health is full but the thruster from 100 s.
    let g = Go { to: 300.0, acts: &[fail(100.0, Failure::Thruster)], ..GO };
    let (subs, changes) = go(&config(&[100.0]), z(0, 2e5), g);
    check(&subs, energy, |t| 2e5 + UP(pa() - 100.0) * t, &[], E_TOL);
    let health = |thruster| Health { array: 1.0, battery: 1.0, transmitter: true, thruster };
    assert!(subs.iter().all(|s| s.z.mode == 0 && s.health == health(s.t < 100.0)));
    assert_eq!(changes, []);
}

#[test]
fn health_composes_the_failures_in_order_from_full() {
    // Item 1: from f = k = 1, working; Array(a): f *= a; Battery(b): k *= b; the others clear their flag.
    let health = |array, battery, working| Health {
        array,
        battery,
        transmitter: working,
        thruster: working,
    };
    assert_eq!(Health::of(&[]), health(1.0, 1.0, true));
    let all = [
        Failure::Array(0.5),
        Failure::Battery(0.2),
        Failure::Array(0.5),
        Failure::Transmitter,
        Failure::Thruster,
    ];
    assert_eq!(Health::of(&all), health(0.25, 0.2, false));
}

#[test]
fn a_change_at_t_star_comes_before_an_act_at_the_same_epoch() {
    // Item 5: E(200) = 5e5 + 200 fall(); the rule falling through that level + 1e-6 J (the E bound) fires 1e-6 / 229
    // = 4 ns before the Command at 200 s. Rule(0) enters mode 1 first, then the Command sets mode 2 (the same load),
    // which the subs from 200 s show. Act first would end in mode 1.
    let mut c = falling(vec![rule(5e5 + 200.0 * fall() + 1e-6, false, Some(1))]);
    c.modes.push(c.modes[0].clone());
    let (subs, changes) = go(&c, z(0, 5e5), Go { to: 300.0, acts: &[cmd(200.0, 2)], ..GO });
    assert_changes(&changes, &[(Crossing::Rule(0), 1, 200.0)]);
    assert!(changes[0].epoch <= at_s(200.0));
    assert!(subs.iter().filter(|s| s.t >= 200.0).all(|s| s.z.mode == 2), "{subs:?}");
}

#[test]
fn two_rule_mode_changes_at_one_epoch_are_a_mode_loop_but_not_a_nanosecond_apart() {
    // Item 4: two falling rules on one level fire at one t*: ModeLoop(id). Levels 2 ns of fall() apart (2e-9 s *
    // 229 W = 4.6e-7 J) cross 2 ns apart: two changes, no error. Modes 1 and 2 fall as mode 0 does.
    let mut c = falling(vec![]);
    c.modes = vec![c.modes[0].clone(); 3];
    let mut run = |level2: f64| {
        c.rules = vec![rule(4e5, false, Some(1)), rule(level2, false, Some(2))];
        try_go(&c, z(0, 5e5), Go { to: 600.0, ..GO })
    };
    assert!(matches!(run(4e5), Err(RunError::ModeLoop(id)) if id == ID));
    let (_, changes) = run(4e5 + 2e-9 * fall()).unwrap();
    let got: Vec<_> = changes.iter().map(|c| (c.crossing, c.mode)).collect();
    assert_eq!(got, [(Crossing::Rule(0), 1), (Crossing::Rule(1), 2)]);
    assert!(changes[0].epoch < changes[1].epoch);
}

#[test]
#[expect(clippy::cast_possible_truncation, reason = "nanoseconds of a time under a day")]
fn change_epoch_is_the_segment_epoch_plus_t_floored_to_the_ns() {
    // Item 4: t* = 2000/3 s = 666.666666666... s, so t* ns has the fraction .67: floored, not rounded. The restart at
    // t* is the sub with mode 1 (the mode after the crossing), whose `t` is the root.
    let c = falling(vec![rule(5e5 - fall().abs() * 2000.0 / 3.0, false, Some(1))]);
    let (subs, changes) = go(&c, z(0, 5e5), Go { to: 800.0, ..GO });
    let t = subs.iter().find(|s| s.z.mode == 1).unwrap().t;
    assert_abs_diff_eq!(t, 2000.0 / 3.0, epsilon = ROOT);
    let want = epoch() + Duration::from_truncated_nanoseconds((t * 1e9).floor() as i64);
    assert_eq!(changes.len(), 1);
    let c = changes[0];
    assert_eq!((c.spacecraft, c.crossing, c.mode, c.epoch), (ID, Crossing::Rule(0), 1, want));
}
