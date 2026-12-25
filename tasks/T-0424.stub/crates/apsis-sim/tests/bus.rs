//! `apsis_sim::subsystem` against ADR 0050, "Amendment: the integration", items 1 to 5, and the cuts at the kinks of
//! E' of its last section. Pure core, driven by hand: the Sun at 1 au along (0.6, 0.8, 0) unless a sky says otherwise,
//! `lit` and `contact` closures of t. Bounds (item 9): epochs 1e-6 s, E 1e-6 J, T 1e-6 K a day, `T_eq` 1e-9 K; roots
//! bisected to adjacent f64 (the Decision) should give 1e-12 s and 1e-9 J.
#![expect(clippy::float_cmp, reason = "held bounds and `Sub::t` are exact")]
use Failure as F;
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
const T_TOL: f64 = 4e-9; // K, 7.5 times the RK4 error derived in the cooling test; item 9 allows 1e-6
// eps sigma A_r / C of the node (2e4 J/K, a few-kg spacecraft panel; time constant 1 / (4 K T^3) = 2720 s at 300 K).
const K: f64 = 0.8 * SIGMA * 1.5 / 2e4;
const NODE: Thermal =
    Thermal { capacity: 2e4, absorptance: 0.3, emissivity: 0.8, sun_area: 1.0, area: 1.5 };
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
    array: Some(Array { normal_body: None, area: 2.0, efficiency: 0.3 }),
    battery: Some(Battery { capacity: 1e6, charge: 0.9, discharge: 0.8 }),
    storage: None,
    thermal: None,
    modes: Vec::new(),
    rules: Vec::new(),
};
type Lit = fn(f64) -> f64;
type Contact = fn(f64) -> bool;
const LIT1: Lit = |_| 1.0;
const ZERO: Lit = |_| 0.0;
const FADE: Lit = |t| 1.0 - t / 60.0; // lit 1 to 0 over one substep
const RISE: Lit = |t| t / 60.0; // lit 0 to 1 over one substep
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

fn try_go(c: &Subsystems, z: SubsystemState, g: Go) -> Result<(Vec<Sub>, Vec<Change>), RunError> {
    let mut subs = vec![start(z)];
    let changes =
        bus(c).advance(&mut subs, g.to, g.cuts, g.acts, sky_at(g.lit), contact_at(g.contact))?;
    Ok((subs, changes))
}
fn go(c: &Subsystems, z: SubsystemState, g: Go) -> (Vec<Sub>, Vec<Change>) {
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
fn battery_charges_to_full_and_discharges_to_empty_then_holds() {
    // Item 2: load 100: P_n = pa - 100 > 0, E' = 0.9 P_n, E = 2e5 + E' t to kC = 1e6 at 8e5 / E' (about 1240 s).
    // Load 1000: P_n < 0, E' = fall(), E = 5e4 + E' t to 0 at 5e4 / -E' (about 218 s).
    let rows = [
        (100.0, 2e5, UP(pa() - 100.0), Crossing::Full(Quantity::Energy), 1e6),
        (1000.0, 5e4, fall(), Crossing::Empty(Quantity::Energy), 0.0),
    ];
    for (load, e0, rate, crossing, bound) in rows {
        let tx = (bound - e0) / rate;
        let (subs, changes) = go(&config(&[load]), z(0, e0), Go { to: tx + 300.0, ..GO });
        check(&subs, energy, |t| (e0 + rate * t).clamp(0.0, 1e6), &[tx], E_TOL);
        held(&subs, energy, tx, bound);
        assert_changes(&changes, &[(crossing, 0, tx)]);
    }
}

#[test]
fn eclipse_inside_the_span_follows_both_slopes() {
    // Item 2, load pa / 2, lit 1 to 100 s, linear to 0 at 300 s (continuous, as an edge is; cuts 100, 200, 300). P_n =
    // pa (lit - 1/2): E' is linear per piece, Simpson exact, E the trapezoid sum over knots (t, E'): 0.9 pa/2 to 100;
    // 0 at 200; -pa/1.6 from 300.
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
    ];
    for (pointing, cos) in rows {
        let mut c = config(&[0.0]);
        c.modes[0].pointing = pointing;
        let (subs, _) = go(&c, z(0, 5e5), Go { to: 100.0, ..GO });
        let want = 5e5 + UP(pa()) * cos * 100.0;
        assert_abs_diff_eq!(energy(subs.last().unwrap()), want, epsilon = E_TOL);
    }
}

// Only a node, `load` W, at `t` K.
fn node(load: f64, t: f64) -> (Subsystems, SubsystemState) {
    let c = Subsystems { array: None, battery: None, thermal: Some(NODE), ..config(&[load]) };
    (c, SubsystemState { energy: None, temperature: Some(t), ..z(0, 0.0) })
}

#[test]
fn unlit_node_cools_as_the_closed_form_of_t_prime_minus_k_t4_over_a_day() {
    // Item 2, lit 0, load 0: T' = -K T^4, K = 3.4e-12, T0 = 300 K: T(t) = (T0^-3 + 3 K t)^(-1/3), 103 K after a day.
    // RK4 error at h = 60 s (the ADR's substep): one step's local error is T h'^5 / 24 with h' = K T^3 h = 5.5e-3
    // (the h^5 coefficient of the exact minus the RK4 series for T' = -K T^4, 1/24 checked at h' -> 0; the next term
    // adds about 77 h', so 1.4 times at this h'). With a = K T0^3 h and u = 1 + 3 K T0^3 t the global error solves
    // e' = -4 K T^3 e + local / h and is e = T0 a^4 (1 - u^-3) u^(-4/3) / 216: at most T0 a^4 (0.41) / 216 = 5.3e-10 K
    // (u^3 = 13/4, t = 1740 s), and 1.4 times that, 7.5e-10 K, with the next term. Bound 4e-9 K = 7.5 times the
    // leading peak at every sub, and 2 orders under the 1e-6 K of item 9 (which holds only for a node this slow).
    let (c, z0) = node(0.0, 300.0);
    let (subs, _) = go(&c, z0, Go { to: 86_400.0, lit: ZERO, ..GO });
    assert_eq!(subs.len(), 1441); // item 3: ceil(86400 / 60) substeps and the end
    let f = |t: f64| (300f64.powi(-3) + 3.0 * K * t).powf(-1.0 / 3.0);
    check(&subs, |s| s.z.temperature.unwrap(), f, &[], T_TOL);
}

#[test]
fn lit_node_settles_to_the_equilibrium_temperature() {
    // Item 2: T' = 0 at alpha A_s S + load = eps sigma A_r T^4: T_eq = ((0.3 S + 50) / (0.8 sigma 1.5))^(1/4), about
    // 286 K. RK4 keeps the fixed point T' = 0 exactly (the stages equal f = 0 there), so the error is the decay left:
    // time constant C / (4 eps sigma A_r T^3) = 3140 s at 286 K, per step e^-0.019 as RK4 (R(z) = e^-z to z^5);
    // 100000 s is 32 of them: 36 K * e^-32 = 5e-13 K, against the 1e-9 K bound.
    let t_eq = ((0.3 * flux() + 50.0) / (0.8 * SIGMA * 1.5)).powf(0.25);
    let (c, z0) = node(50.0, 250.0);
    let (subs, _) = go(&c, z0, Go { to: 100_000.0, ..GO });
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
    assert!(subs[..subs.len() - 1].iter().all(|s| s.contact == (s.t >= 100.0)));
    assert_changes(&changes, &[(Crossing::Empty(Quantity::Data), 0, 137.5)]);
}

#[test]
fn downlink_and_its_power_happen_only_in_contact_with_a_transmitting_mode() {
    // Item 2: x = 1 iff contact and transmit. Mode: load 100 W, 2e4 bit/s; downlink 1e3 bit/s at 30 W. Rows: contact
    // from 100 s (x = 1 after: D' = 2e4 - 1e3, E' = 0.9 (pa - 130)); contact, transmit false; no contact (x = 0
    // throughout: D' = 2e4, E' = 0.9 (pa - 100)). D0 = 1e6, E0 = 5e5, 200 s (D stays below C_D = 6e6).
    let r0 = UP(pa() - 100.0);
    let rows =
        [(true, FROM100, 1.0, UP(pa() - 130.0)), (false, ALWAYS, 0.0, r0), (true, NEVER, 0.0, r0)];
    for (transmit, contact, x, r1) in rows {
        let mut c = config(&[100.0]);
        (c.modes[0].data, c.modes[0].transmit) = (2e4, transmit);
        storage(&mut c, 1e3);
        let (subs, _) = go(&c, with_data(1e6), Go { to: 200.0, cuts: &[100.0], contact, ..GO });
        check(&subs, data, |t| 1e6 + 2e4 * t - x * 1e3 * (t - 100.0).max(0.0), &[], D_TOL);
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
    assert!(subs.iter().all(|s| s.z.mode == u16::from(s.t >= 200.0)));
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
    // Item 1: `at` is `sub.z` at `sub.t`, else RK4 to t, which the substep to t is: bit for bit. n . s / |s| falls
    // from 0.9 to 0.55 in sunlight (no kink, and no penumbra, where a shorter span takes other substeps), contact from
    // 100 s (a cut, so no substep straddles it).
    let (mut c, z0) = full();
    c.modes[0].pointing = Some(Vector3::x());
    let ramp = |t: f64| -> Result<Sky, PropagationError> { Ok(seen(0.9 - t / 1000.0)) };
    let mut subs = vec![start(z0)];
    bus(&c).advance(&mut subs, 350.0, &[100.0], &[], ramp, contact_at(FROM100)).unwrap();
    for w in subs.windows(2) {
        assert_eq!(bus(&c).at(&w[0], w[0].t, ramp).unwrap(), w[0].z);
        let t = w[0].t + (w[1].t - w[0].t) / 4.0;
        let mut stopped = vec![w[0]];
        bus(&c).advance(&mut stopped, t, &[], &[], ramp, contact_at(FROM100)).unwrap();
        assert_eq!(bus(&c).at(&w[0], t, ramp).unwrap(), stopped[1].z);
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
fn rules_fire_at_their_closed_form_epochs_and_enter_their_modes() {
    // Item 4: falling: 4e5 = 5e5 + fall() t at t1 (about 436 s), mode 1 then charges at 0.9 pa. Rising: mode 1
    // charges from 4.2e5, 4.5e5 at t2 = 3e4 / 0.9 pa (about 41 s), mode 0 then falls at fall().
    let (t1, up) = (-1e5 / fall(), UP(pa()));
    let t2 = 3e4 / up;
    let rows = [
        (z(0, 5e5), rule(4e5, false, Some(1)), t1, [5e5, 4e5], [fall(), up], [0, 1]),
        (z(1, 4.2e5), rule(4.5e5, true, Some(0)), t2, [4.2e5, 4.5e5], [up, fall()], [1, 0]),
    ];
    for (z0, r, tx, [e0, e1], [r0, r1], [m0, m1]) in rows {
        let (subs, changes) = go(&falling(vec![r]), z0, Go { to: tx + 30.0, ..GO });
        let f = |t| if t <= tx { e0 + r0 * t } else { e1 + r1 * (t - tx) };
        check(&subs, energy, f, &[tx], E_TOL);
        assert!(subs.iter().all(|s| s.z.mode == if s.t < tx - ROOT { m0 } else { m1 }));
        assert_changes(&changes, &[(Crossing::Rule(0), m1, tx)]);
    }
}

#[test]
fn rule_with_the_current_mode_does_nothing_and_with_no_mode_is_only_reported() {
    // Item 4: falling through 4e5 at t1 = 1e5 / -fall() into the current mode 0 is nothing (no change); with no mode
    // it is reported, the current mode 0 after it. Either way the mode stays 0 and E falls on at fall().
    let t1 = -1e5 / fall();
    for (mode, want) in [(Some(0), vec![]), (None, vec![(Crossing::Rule(0), 0, t1)])] {
        let (subs, changes) =
            go(&falling(vec![rule(4e5, false, mode)]), z(0, 5e5), Go { to: t1 + 100.0, ..GO });
        check(&subs, energy, |t| 5e5 + fall() * t, &[], E_TOL);
        assert!(subs.iter().all(|s| s.z.mode == 0));
        assert_changes(&changes, &want);
    }
}

#[test]
fn a_bound_held_stays_through_the_substep_and_leaves_when_the_rate_turns() {
    // Item 2: at 0 with E' < 0 (mode 0) the rate is max(r, 0) = 0; at kC with E' > 0 (mode 1) min(r, 0) = 0. The
    // Command at 100 s turns the rate: E = bound exactly before, bound + E' (t - 100) after, and no change (item 4
    // crosses only from above 0 at t_k).
    for (e0, mode, other, rate) in [(0.0, 0, 1, UP(pa())), (1e6, 1, 0, fall())] {
        let g = Go { to: 300.0, acts: &[cmd(100.0, other)], ..GO };
        let (subs, changes) = go(&config(&[1000.0, 0.0]), z(mode, e0), g);
        assert!(subs.iter().filter(|s| s.t <= 100.0).all(|s| energy(s) == e0));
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
    let held = subs.iter().filter(|s| s.t >= 100.0);
    assert!(held.into_iter().all(|s| energy(s) == 5e5 && s.health.battery == 0.5));
    assert_changes(&changes, &[(Crossing::Rule(0), 1, 100.0)]);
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
    let h = |array, battery, ok| Health { array, battery, transmitter: ok, thruster: ok };
    assert_eq!(Health::of(&[]), h(1.0, 1.0, true));
    let all = [F::Array(0.5), F::Battery(0.2), F::Array(0.5), F::Transmitter, F::Thruster];
    assert_eq!(Health::of(&all), h(0.25, 0.2, false));
}

#[test]
fn a_rule_crossing_just_before_a_command_fires_first_and_the_command_sets_the_final_mode() {
    // Item 5. E(200) = 5e5 + 200 fall(); the rule falling through that level + 1e-6 J (the E bound) fires 1e-6 / 229
    // = 4 ns before the Command at 200 s: Rule(0) enters mode 1, then the Command sets mode 2 (same load), so the
    // subs from 200 s are in mode 2. All three modes load 1000 W, so E keeps falling below the level after the
    // crossing and the falling rule cannot fire again (it needs E above the level at a substep's start). This does not make an exact tie: t* < u always floors one ns below u, so no f64
    // case separates "change first at one E(t)" from t* <= u. It catches an implementation that applies an act before
    // the levels of the substep ending at it: that one ends in mode 1 (act, then the rule).
    let rules = vec![rule(5e5 + 200.0 * fall() + 1e-6, false, Some(1))];
    let c = Subsystems { rules, ..config(&[1000.0; 3]) };
    let (subs, changes) = go(&c, z(0, 5e5), Go { to: 300.0, acts: &[cmd(200.0, 2)], ..GO });
    assert_changes(&changes, &[(Crossing::Rule(0), 1, 200.0)]);
    assert!(changes[0].epoch <= at_s(200.0));
    assert!(subs.iter().filter(|s| s.t >= 200.0).all(|s| s.z.mode == 2));
}

#[test]
fn rules_on_data_and_temperature_fire_at_their_closed_form_epochs() {
    // Item 4's quantity lookup. Data rising: mode 0 makes 2e4 bit/s from 0, 3e6 bit at 150 s; mode 1 makes none.
    // Temperature falling: the unlit node of the cooling test (lit 0, load 0), 200 K at t with 200^-3 = 300^-3 + 3 K t,
    // t = (200^-3 - 300^-3) / 3K (about 8620 s). Each enters mode 1 at its epoch. The root is of the RK4 solution,
    // off the closed form by the cooling test's error there: T0 a^4 (1 - u^-3) u^(-4/3) / 216 with u = 3.38 is 2.5e-10
    // K (3.5e-10 with the next term), over |T'| = K T^4 = 5.4e-3 K/s: 6.4e-8 s, under the 1e-6 s bound.
    let t_temp = (200f64.powi(-3) - 300f64.powi(-3)) / (3.0 * K);
    let on = |quantity, level, rising| Rule { quantity, ..rule(level, rising, Some(1)) };
    let mut data_c = config(&[0.0, 0.0]);
    data_c.modes[0].data = 2e4;
    storage(&mut data_c, 1e5);
    data_c.rules = vec![on(Quantity::Data, 3e6, true)];
    let (mut temp_c, temp_z) = node(0.0, 300.0);
    temp_c.modes.push(temp_c.modes[0].clone());
    temp_c.rules = vec![on(Quantity::Temperature, 200.0, false)];
    for (c, z0, tx, lit) in [(data_c, with_data(0.0), 150.0, LIT1), (temp_c, temp_z, t_temp, ZERO)]
    {
        let (subs, changes) = go(&c, z0, Go { to: tx + 100.0, lit, ..GO });
        assert!(subs.iter().all(|s| s.z.mode == u16::from(s.t >= tx - ROOT)));
        assert_changes(&changes, &[(Crossing::Rule(0), 1, tx)]);
    }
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

#[test]
fn transmitter_heat_enters_the_thermal_balance_while_downlinking() {
    // Item 2: T' = Thermal::rate(s, nu, load + x P_tx, T), x = 1 with storage, contact, transmit. Settles at T' = 0:
    // T_eq = ((0.3 S + 50 + 30) / (0.8 sigma 1.5))^(1/4) = 291.06 K, against 286.48 K for the load alone and 281.68 K
    // were x P_tx subtracted. 100000 s is 32 time constants (the lit-node test), so the decay left is 1e-12 K; 1e-9 K.
    let (mut c, mut z0) = node(50.0, 250.0);
    storage(&mut c, 1.0); // 1 bit/s from 6e6 bit never empties in the run
    z0.data = Some(6e6);
    let (subs, _) = go(&c, z0, Go { to: 100_000.0, contact: ALWAYS, ..GO });
    let t_eq = ((0.3 * flux() + 50.0 + 30.0) / (0.8 * SIGMA * 1.5)).powf(0.25);
    assert_abs_diff_eq!(subs[subs.len() - 1].z.temperature.unwrap(), t_eq, epsilon = 1e-9);
}

#[test]
fn a_rule_crosses_at_an_act_from_above_the_level_to_at_or_below_it_not_from_the_level() {
    // Item 4: crosses at u if q - level > 0 before the acts and <= 0 after. Mode 0 charges (load 100): E = 9e5 +
    // 645 t is 9.645e5 at 100 s, Battery(0.5) clips it to kC = 5e5. Row 1: level 6e5, above after (fires). Row 2: level
    // 5e5, E after equals it: <= 0 counts (fires). Row 3: E starts at kC = 1e6 and is held there (set, not integrated: bit for bit),
    // level 1e6: E before equals the level, q - level = 0 is not > 0 (strict: no change, as nothing crossed), and after the clip it is
    // below. Fired: Rule(0) at the act's epoch exactly, mode 1 after it (not a substep root, E has not moved).
    let rows = [(9e5, 6e5, true), (9e5, 5e5, true), (1e6, 1e6, false)];
    for (e0, level, fires) in rows {
        let c = Subsystems { rules: vec![rule(level, false, Some(1))], ..config(&[100.0, 0.0]) };
        let g = Go { to: 300.0, acts: &[fail(100.0, Failure::Battery(0.5))], ..GO };
        let (subs, changes) = go(&c, z(0, e0), g);
        let got: Vec<_> = changes.iter().map(|c| (c.crossing, c.mode, c.epoch)).collect();
        let want = [(Crossing::Rule(0), 1, at_s(100.0))];
        assert_eq!(got, if fires { &want[..] } else { &[] });
        assert!(subs.iter().all(|s| s.z.mode == u16::from(fires && s.t >= 100.0)));
    }
}

#[test]
fn a_level_dipped_under_and_back_inside_a_substep_is_a_crossing() {
    // P_n = pa t / 60 - 100 turns at a = 6000 / pa = 7.3 s, where the substep is cut: E(a) = E0 - 62.5 a = E0 - 459 J,
    // under the level E0 - 100 J (rule with no mode, reported only). E - E0 = -125 t + pa t^2 / 96 = -100 at the
    // smaller root t1 = 0.85 s. E(60) = E0 - 62.5 a + 0.45 (pa - 100) (60 - a) is above the level again. Dark (lit 0):
    // E' = -125 W, one change at 100 / 125 = 0.8 s, and not again (E stays below).
    let c = Subsystems { rules: vec![rule(4.999e5, false, None)], ..config(&[100.0]) };
    let (subs, changes) = go(&c, z(0, 5e5), Go { to: 60.0, lit: RISE, ..GO });
    let (a, b) = (6000.0 / pa(), pa() / 96.0);
    let t1 = (125.0 - (125f64.powi(2) - 400.0 * b).sqrt()) / (2.0 * b);
    let end = 5e5 - 62.5 * a + 0.45 * (pa() - 100.0) * (60.0 - a);
    assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), end, epsilon = E_TOL);
    assert_changes(&changes, &[(Crossing::Rule(0), 0, t1)]);
    let (_, changes) = go(&c, z(0, 5e5), Go { to: 120.0, lit: ZERO, ..GO });
    assert_changes(&changes, &[(Crossing::Rule(0), 0, 0.8)]);
}

#[test]
fn a_level_at_zero_at_the_substeps_start_is_no_crossing_and_its_return_is() {
    // Rule falling through E0 = 5e5 J, no mode: q - level = 0 at the start is not a crossing (item 4 needs > 0). P_n =
    // pa (1 - t / 60) - 600 turns at a = 60 (1 - 600 / pa) = 15.9 s: E rises by 0.45 (pa - 600) a, then loses
    // 1.25 pa (t - a)^2 / 120, back at E0 at t = a + sqrt(43.2 (pa - 600) a / pa) = 29.4 s: one change, there. E(60) =
    // E0 + 0.45 (pa - 600) a - 375 (60 - a).
    let c = Subsystems { rules: vec![rule(5e5, false, None)], ..config(&[600.0]) };
    let (subs, changes) = go(&c, z(0, 5e5), Go { to: 60.0, lit: FADE, ..GO });
    let a = 60.0 * (1.0 - 600.0 / pa());
    let up = 0.45 * (pa() - 600.0) * a;
    assert_abs_diff_eq!(
        energy(&subs[subs.len() - 1]),
        5e5 + up - 375.0 * (60.0 - a),
        epsilon = E_TOL
    );
    let back = a + (up * 96.0 / pa()).sqrt();
    assert_changes(&changes, &[(Crossing::Rule(0), 0, back)]);
}

#[test]
fn a_battery_failure_to_zero_holds_energy_at_zero_whatever_the_net_power() {
    // Items 2 and 5: Battery(0.0) is valid (b in [0, 1)): k = 0, kC = 0, E = min(E, 0) = 0 at u = 100 s, and the Decision
    // requires 0 <= E <= kC = 0. Both bounds hold at once: at 0 the rate is max(r, 0), at kC = 0 it is min(r, 0), so
    // it is 0 for either sign. Rows: load 100 (P_n = pa - 100 > 0, E' = 645 W, would fill) and load 1000 (E' < 0,
    // would drain). Every sub from 100 s to 400 s (substeps of 50 s, a cut at 250 s) has E == 0 exactly and health.battery
    // 0; the clip is no Full or Empty (item 4: a bound does not cross at an act) and no rule exists: no change at all.
    for load in [100.0, 1000.0] {
        let g = Go { to: 400.0, cuts: &[250.0], acts: &[fail(100.0, Failure::Battery(0.0))], ..GO };
        let (subs, changes) = go(&config(&[load]), z(0, 2e5), g);
        let after: Vec<_> = subs.iter().filter(|s| s.t >= 100.0).collect();
        assert!(after.len() > 6);
        assert!(after.iter().all(|s| energy(s) == 0.0 && s.health.battery == 0.0), "{after:?}");
        assert_eq!(changes, []);
    }
}

#[test]
fn a_level_below_zero_at_the_substeps_start_landing_on_exactly_zero_is_no_crossing() {
    // Item 4: crosses only from > 0 at t_k. Rising rule through 4e5 J, no mode: level - E = -7500 at the start (E0 =
    // 407500 J), 0.0 at the end. Load 100 W, lit 0: P_n = -100 W, E' = -100 / 0.8 = -125 W (exact in f64: the quotient
    // lies within half an ulp of 125), one substep [0, 60]: E(60) = E0 + 10 (-125 + 4 (-125) - 125) = E0 - 7500 = 4e5
    // (item 3's Simpson, 60 / 6 = 10, all exact). <= 0 at the end is true but > 0 at the start is not: no change; a gate
    // with `||` instead of `&&` would report one. E(60) == 4e5 is asserted exactly so the case cannot drift off 0.0.
    let c = Subsystems { rules: vec![rule(4e5, true, None)], ..config(&[100.0]) };
    let (subs, changes) = go(&c, z(0, 407_500.0), Go { to: 60.0, lit: ZERO, ..GO });
    assert_eq!(energy(&subs[subs.len() - 1]), 4e5);
    assert_eq!(changes, []);
}

#[test]
fn a_lost_sun_gives_nan_even_at_a_bound() {
    // Decided: a NaN rate is never held. The sky is NaN from 100 s in its Sun or its lit fraction (a lost `rtn` is not
    // tested: `Array::power` takes `NaN.max(0.0)` = 0 W). Substeps of 60 s: the Subs from 120 s hold NaN, those at 0 and
    // 60 s are finite, for E0 = 0, between and kC = 1e6 J (`hold` would turn NaN into 0 there) and for T.
    let mut c = config(&[100.0]);
    c.thermal = Some(NODE);
    for kind in 0..2 {
        let lost = move |t: f64| -> Result<Sky, PropagationError> {
            let s = sky(1.0);
            Ok(match (t < 100.0, kind) {
                (true, _) => s,
                (_, 0) => Sky { sun: Vector3::repeat(f64::NAN), ..s },
                _ => Sky { lit: f64::NAN, ..s },
            })
        };
        for e0 in [0.0, 5e5, 1e6] {
            let z =
                SubsystemState { mode: 0, energy: Some(e0), data: None, temperature: Some(300.0) };
            let mut subs = vec![start(z)];
            bus(&c).advance(&mut subs, 300.0, &[], &[], lost, contact_at(NEVER)).expect("advances");
            for s in &subs {
                let nan = (s.z.energy.expect("E").is_nan(), s.z.temperature.expect("T").is_nan());
                assert_eq!(nan, (s.t >= 120.0, s.t >= 120.0), "kind {kind}, E0 {e0}, t {}", s.t);
            }
        }
    }
}

// Lit only from 10 to 20 s, and dark only then: seen by a read inside [0, 30], by none of 0, 30 and 60 s.
const PULSE: Lit = |t| if (10.0..20.0).contains(&t) { 1.0 } else { 0.0 };
const GAP: Lit = |t| 1.0 - PULSE(t);

#[test]
fn at_clamps_the_energy_and_a_crossing_there_starts_the_next_substep_at_the_bound() {
    // `at` returns E in [0, kC] (decided), and the state at a crossing is `at`'s. The substep [0, 60] reads 0, 30 and
    // 60 s only, so the array never turns there and is not cut. GAP from 4000 J: Simpson to 30 s reads dark at 15 s,
    // 4000 + 5 (2 up - 2000) = -2250 J, cut to 0. PULSE from kC - 100 J: 5 (-1000 + 4 up) = +2500 J, cut to kC, with up
    // = 0.9 (pa - 400) = 375 W and dark -500 W. A data rule (1e3 bit/s from 0, 3e4 bit at 30 s) restarts the substeps
    // there: the Sub holds the bound exactly; then [30, 60] is lit (GAP: E = 30 up) or dark (PULSE: kC - 15000 J).
    let mut c = config(&[400.0, 400.0]);
    c.modes[0].data = 1e3;
    storage(&mut c, 1e5);
    c.rules = vec![Rule { quantity: Quantity::Data, ..rule(3e4, true, Some(1)) }];
    let up = UP(pa() - 400.0);
    for (lit, e0, bound, end) in
        [(GAP, 4000.0, 0.0, 30.0 * up), (PULSE, 1e6 - 100.0, 1e6, 1e6 - 15_000.0)]
    {
        let z0 = SubsystemState { data: Some(0.0), ..z(0, e0) };
        let (subs, changes) = go(&c, z0, Go { to: 60.0, lit, ..GO });
        let at = bus(&c).at(&subs[0], 30.0, sky_at(lit)).expect("reads the sky");
        assert_eq!(at.energy, Some(bound), "E0 {e0}");
        assert_changes(&changes, &[(Crossing::Rule(0), 1, 30.0)]);
        assert_eq!(subs.len(), 3, "restart at the crossing");
        assert_eq!(energy(&subs[1]), bound, "E at the crossing, E0 {e0}");
        assert_abs_diff_eq!(energy(&subs[2]), end, epsilon = E_TOL);
    }
}

#[test]
fn a_bound_passed_and_left_again_inside_a_substep_is_reported() {
    // Load 400 W, data rule as above but at 3e4 bit, mode 1 with the same load. P_n = pa nu - 400 turns where nu = 400
    // / pa. FADE from kC - 100 J: a = 60 (1 - 400 / pa) = 30.6 s; E - E0 = 0.9 ((pa - 400) t - pa t^2 / 120) is +100 J
    // at tx = 0.27 s (Full), then held to a, and E(60) = kC - 250 (60 - a). RISE from 4000 J: a = 24000 / pa = 29.4 s;
    // E - E0 = -500 t + pa t^2 / 96 is -4000 J at tx = 9.6 s (Empty), held to a, E(60) = 0.45 (pa - 400) (60 - a).
    let mut c = config(&[400.0, 400.0]);
    c.modes[0].data = 1e3;
    storage(&mut c, 1e5);
    c.rules = vec![Rule { quantity: Quantity::Data, ..rule(3e4, true, Some(1)) }];
    let root = |a: f64, b: f64, k: f64| (b - (b * b - 4.0 * a * k).sqrt()) / (2.0 * a);
    let full = root(0.9 * pa() / 120.0, 0.9 * (pa() - 400.0), 100.0);
    let empty = root(pa() / 96.0, 500.0, 4000.0);
    let (a, b) = (60.0 * (1.0 - 400.0 / pa()), 24_000.0 / pa());
    let rows = [
        (FADE, 1e6 - 100.0, Crossing::Full(Quantity::Energy), full, 1e6 - 250.0 * (60.0 - a)),
        (
            RISE,
            4000.0,
            Crossing::Empty(Quantity::Energy),
            empty,
            0.45 * (pa() - 400.0) * (60.0 - b),
        ),
    ];
    for (lit, e0, bound, tx, end) in rows {
        let z0 = SubsystemState { data: Some(0.0), ..z(0, e0) };
        let (subs, changes) = go(&c, z0, Go { to: 60.0, lit, ..GO });
        assert_changes(&changes, &[(bound, 0, tx), (Crossing::Rule(0), 1, 30.0)]);
        assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), end, epsilon = E_TOL);
    }
}

// The Sun at 1 au, lit, with cos `c` to the x axis, which is R with `rtn` the identity.
fn seen(c: f64) -> Sky {
    let sun = Vector3::new(c, (1.0 - c * c).sqrt(), 0.0) * AU;
    Sky { sun, lit: 1.0, rtn: Matrix3::identity() }
}

// `advance` from `from` to `to` under the sky `s`, with contact throughout.
fn under(c: &Subsystems, from: Sub, to: f64, s: impl Fn(f64) -> Sky) -> (Vec<Sub>, Vec<Change>) {
    let mut subs = vec![from];
    let sky = |t| Ok(s(t));
    let changes =
        bus(c).advance(&mut subs, to, &[], &[], sky, contact_at(ALWAYS)).expect("advance");
    (subs, changes)
}

#[test]
fn an_array_turning_edge_on_is_integrated_up_to_the_kink_wherever_it_falls() {
    // ADR 0050, "Notes on the spread between tolerances". Array of P = 1140 W along R, n . s / |s| = sin(w (a - t))
    // (falling) or sin(w (t - a)) (rising), w = 1.1e-3 rad/s; load L = 203.272 W > P_a, eta_d = 0.84470. E = E0 + (A -
    // L t) / eta_d, A the array's energy: P (cos(w (a - min(t, a))) - cos(w a)) / w falling, P (1 - cos(w max(t - a,
    // 0))) / w rising. The first row is the worked substep: -12571.6 J at 54.748 s (uncut Simpson: -12727.3 J).
    // Tolerance: after the cut a piece of h <= 60 s has Simpson error h^5 P w^4 sin(w t) / (2880 eta_d) <= 7e-5 J
    // (sin <= 0.132 up to 120 s), at most two such pieces: 2e-4 J.
    const P: f64 = 1140.0;
    const W: f64 = 1.1e-3;
    const L: f64 = 203.272;
    let mut c = config(&[L]);
    c.array = Some(Array { normal_body: None, area: P / flux(), efficiency: 1.0 });
    c.battery = Some(Battery { capacity: 1e6, charge: 0.9, discharge: 0.844_70 });
    c.modes[0].pointing = Some(Vector3::x());
    let offsets = [0.5, 10.0, 28.506, 30.0, 45.0, 59.5, 60.0].map(|a| (a, 120.0));
    for (a, to) in [(28.506, 54.748)].into_iter().chain(offsets) {
        for rising in [false, true] {
            let sign = if rising { -1.0 } else { 1.0 };
            let sky = |t: f64| seen((sign * W * (a - t)).sin());
            let array = |t: f64| {
                let (from, past) = (W * (a - t.min(a)), W * (t - a).max(0.0));
                let lit = if rising { 1.0 - past.cos() } else { from.cos() - (W * a).cos() };
                P * lit / W
            };
            let want = |t: f64| 5e5 + (array(t) - L * t) / 0.844_70;
            let (subs, changes) = under(&c, start(z(0, 5e5)), to, sky);
            assert_eq!(changes, [], "a {a}");
            assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), want(to), epsilon = 2e-4);
            // `at` gives the state `advance` passes through, on both sides of the kink.
            for t in [a / 2.0, a, f64::midpoint(a, to), to] {
                let sub = subs.iter().rfind(|s| s.t <= t).expect("the start");
                let got = bus(&c).at(sub, t, |t| Ok(sky(t))).expect("reads the sky");
                assert_abs_diff_eq!(got.energy.expect("E"), want(t), epsilon = 2e-4);
            }
        }
    }
}

#[test]
fn net_power_through_zero_is_integrated_in_two_pieces() {
    // n . s / |s| = 0.5 + m (t - a) and a draw of half of f pa, so P_n = g (t - a), g = f pa m: E(60) = E0 + g (k2 (60
    // - a)^2 - k1 a^2) / 2 with k = 1.25 where P_n < 0 and 0.9 where it is above. P_n is linear on each piece, so
    // Simpson is exact once cut: E_TOL (uncut it is also exact at a = 20 and 40 s, which are left out). Rows: a, m, the
    // downlink's 30 W in the draw, the array fraction f.
    let rows = [
        (15.0, 0.005, false, 1.0),
        (15.0, -0.005, false, 1.0),
        (30.0, 0.005, false, 1.0),
        (50.0, -0.005, false, 1.0),
        (10.0, 0.005, true, 1.0),
        (45.0, -0.005, false, 0.5),
    ];
    for (a, m, downlink, f) in rows {
        let tx = if downlink { 30.0 } else { 0.0 };
        let mut c = config(&[0.5 * f * pa() - tx]);
        c.modes[0].pointing = Some(Vector3::x());
        if downlink {
            storage(&mut c, 1.0);
        }
        let from = Sub { health: Health::of(&[F::Array(f)]), ..start(with_data(6e6)) };
        let (subs, changes) = under(&c, from, 60.0, |t| seen(0.5 + m * (t - a)));
        let (g, b) = (f * pa() * m, 60.0 - a);
        let (k1, k2) = if m > 0.0 { (1.25, 0.9) } else { (0.9, 1.25) };
        let want = 5e5 + g * (k2 * b * b - k1 * a * a) / 2.0;
        assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), want, epsilon = E_TOL);
        assert_eq!(changes, [], "a {a}, m {m}");
    }
}

#[test]
fn a_penumbra_piece_takes_at_least_eight_substeps() {
    // nu = t / d over [0, d], d under and over 60 s, facing the Sun. Load 0: E = E0 + 0.45 pa d. Load pa / 2, P_n
    // through 0 at d / 2: E = E0 + pa d / 8 (0.9 - 1.25). Both exact once cut: E_TOL. No substep is longer than d / 8.
    for d in [40.0, 200.0] {
        for (load, gain) in [(0.0, 0.45 * pa() * d), (pa() / 2.0, -0.35 * pa() * d / 8.0)] {
            let (subs, changes) = under(&config(&[load]), start(z(0, 5e5)), d, |t| sky(t / d));
            assert!(subs.windows(2).all(|w| w[1].t - w[0].t <= d / 8.0 + 1e-9), "{d}: {subs:?}");
            assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), 5e5 + gain, epsilon = E_TOL);
            assert_eq!(changes, []);
        }
    }
}

#[test]
fn a_curved_penumbra_is_within_the_error_of_eight_substeps() {
    // nu = (t / d)^1.5, load 0: the integral of nu is 0.4 d. Simpson's error on the first of 8 substeps of h = d / 8 is
    // h^2.5 / d^1.5 ((4 0.5^1.5 + 1) / 6 - 2 / 5) = 0.00237 h^2.5 / d^1.5, and h^5 nu'''' / 2880 on the others adds
    // under 0.0002 of the same unit: 0.0027 bounds the sum, times 0.9 pa for E (0.44 J and 2.2 J; one substep of 40 s
    // errs by 70 J). A node that does not radiate (the core takes eps = 0) has T = T0 + alpha A_s S / (m c) times it.
    for d in [40.0, 200.0] {
        let mut c = config(&[0.0]);
        c.thermal = Some(Thermal { emissivity: 0.0, ..NODE });
        let z0 = SubsystemState { temperature: Some(290.0), ..z(0, 5e5) };
        let (subs, _) = under(&c, start(z0), d, |t| sky((t / d).powf(1.5)));
        let (last, off) = (subs[subs.len() - 1], 0.0027 * (d / 8.0f64).powf(2.5) / d.powf(1.5));
        let heat = 0.3 * flux() / 2e4;
        assert_abs_diff_eq!(energy(&last), 5e5 + 0.36 * pa() * d, epsilon = 0.9 * pa() * off);
        let t = last.z.temperature.expect("T");
        assert_abs_diff_eq!(t, 290.0 + 0.4 * heat * d, epsilon = heat * off);
    }
}

#[test]
fn a_crossing_in_the_substep_of_a_kink_is_at_its_closed_form_epoch() {
    // Falling: n . s / |s| = 0.01 (25 - t), load 400 W > P_a: E - E0 = 1.25 (g (25 u - u^2 / 2) - 400 t), u = min(t,
    // 25), g = pa / 100. Rising: n . s / |s| = 0.03 (t - 30), load 100 W: P_n turns at b = 30 + 100 / g, g = 0.03 pa; E
    // - E0 = -125 t to 30, then + 1.25 (g u^2 / 2 - 100 u) to b, then + 0.45 g (t - b)^2. Each row puts one level at
    // E(tx): before and after the kink, Empty, a dip under a level left again inside the substep, and Full. The cuts
    // report nothing, so the one change is at tx (ROOT); E(60) is held at a bound, else on the closed form (E_TOL).
    let g = pa() / 100.0;
    let fall = |t: f64| {
        let u = t.min(25.0);
        1.25 * (g * (25.0 * u - u * u / 2.0) - 400.0 * t)
    };
    let rise = |t: f64| {
        let (g, b) = (3.0 * g, 30.0 + 100.0 / (3.0 * g));
        let u = (t.min(b) - 30.0).max(0.0);
        -125.0 * t.min(30.0)
            + 1.25 * (g * u * u / 2.0 - 100.0 * u)
            + 0.45 * g * (t - b).max(0.0).powi(2)
    };
    let falling: (f64, f64, f64, &dyn Fn(f64) -> f64) = (-0.01, 25.0, 400.0, &fall);
    let rising: (f64, f64, f64, &dyn Fn(f64) -> f64) = (0.03, 30.0, 100.0, &rise);
    let level = (Crossing::Rule(0), None);
    let rows = [
        (falling, level, 15.0),
        (falling, level, 45.0),
        (falling, (Crossing::Empty(Quantity::Energy), Some(0.0)), 45.0),
        (rising, level, 32.0),
        (rising, (Crossing::Full(Quantity::Energy), Some(1e6)), 55.0),
    ];
    for ((m, a, load, de), (crossing, bound), tx) in rows {
        let e0 = bound.map_or(5e5, |b| b - de(tx));
        let mut c = config(&[load]);
        c.modes[0].pointing = Some(Vector3::x());
        if bound.is_none() {
            c.rules = vec![rule(e0 + de(tx), false, None)];
        }
        let (subs, changes) = under(&c, start(z(0, e0)), 60.0, |t| seen(m * (t - a)));
        assert_changes(&changes, &[(crossing, 0, tx)]);
        let end = bound.unwrap_or(e0 + de(60.0));
        assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), end, epsilon = E_TOL);
    }
    // A rule before the kink enters a 500 W mode: the kink is still cut in the restarted substeps.
    let mut c = config(&[400.0, 500.0]);
    c.modes.iter_mut().for_each(|m| m.pointing = Some(Vector3::x()));
    c.rules = vec![rule(5e5 + fall(15.0), false, Some(1))];
    let (subs, changes) = under(&c, start(z(0, 5e5)), 60.0, |t| seen(0.01 * (25.0 - t)));
    assert_changes(&changes, &[(Crossing::Rule(0), 1, 15.0)]);
    let end = 5e5 + fall(15.0) + 1.25 * (g * 50.0 - 500.0 * 45.0);
    assert_abs_diff_eq!(energy(&subs[subs.len() - 1]), end, epsilon = E_TOL);
}

#[test]
fn smooth_substeps_are_not_cut() {
    // Item 3: with no sign change of nu n . s or P_n and no penumbra the substeps are the equal parts, each one RK4
    // step from its start (`at` gives the next Sub's bits). Rows: P_n = pa (0.6 + 0.3 sin(t / 100)) - 100 > 0, and an
    // array edge-on throughout with no load, where nu n . s and P_n are 0 and never change sign: E stays E0 exactly.
    for (load, amplitude, mean) in [(100.0, 0.3, 0.6), (0.0, 0.0, 0.0)] {
        let mut c = config(&[load]);
        c.modes[0].pointing = Some(Vector3::x());
        let sky = |t: f64| seen(mean + amplitude * (t / 100.0).sin());
        let (subs, _) = under(&c, start(z(0, 5e5)), 300.0, sky);
        let times: Vec<f64> = subs.iter().map(|s| s.t).collect();
        assert_eq!(times, [0.0, 60.0, 120.0, 180.0, 240.0, 300.0]);
        for w in subs.windows(2) {
            assert_eq!(bus(&c).at(&w[0], w[1].t, |t| Ok(sky(t))).expect("reads"), w[1].z);
        }
        assert!(load > 0.0 || subs.iter().all(|s| energy(s) == 5e5));
    }
}
