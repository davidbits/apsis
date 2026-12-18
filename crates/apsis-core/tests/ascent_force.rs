//! The ascent force and the impact root (ADR 0051, "Amendment: the force"), by hand and against NESC check case 17,
//! SIM 4 (`data/ascent_nesc_sim4.py`). They need the Earth kernels: ignored without the datasets.
use approx::assert_abs_diff_eq;
use apsis_core::ascent::{Aero, Ascent, Firing, Flight, Impact, Steering, Vehicle};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, Segment};
use apsis_core::frame::{FrameId, Geodetic};
use apsis_core::propagator::EventFunction;
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Vector3, Vector6};
use std::sync::{Arc, LazyLock};
use std::{env, path::Path};

type V3 = Vector3<f64>;
const NESC: &str = include_str!("data/ascent_nesc_sim4.csv");
const ET0: f64 = 802051200.0; // 2025-06-01T12:00 TDB, s past J2000 ET
const OUTSIDE: f64 = 4002609669.1825094 + 86400.0; // a day past the Earth orientation kernel's end
/// Products of exact inputs (1e-15) and `geodetic`'s height (1e-7 m: 2e-14 rad).
const TOL: f64 = 1e-12;

static EPHEMERIS: LazyLock<Arc<Ephemeris>> = LazyLock::new(|| {
    let [spk, bpc, gm, pck] = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011"].map(|n| {
        env::var(format!("APSIS_DATASET_{n}")).expect("dataset unset: run through the gate")
    });
    let paths = [Path::new(&spk), Path::new(&bpc)];
    Arc::new(Ephemeris::load(&paths, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
});

/// ET exactly, to a nanosecond: `Epoch::from_et_seconds` can land 60 ns off.
fn epoch(et: f64) -> Epoch {
    Epoch::from_et_duration(Duration::from_seconds(et.trunc()) + Duration::from_seconds(et.fract()))
}

fn firing(thrust: f64, slope: f64, exit_area: f64) -> Firing {
    Firing { thrust, slope, isp: 300.0, exit_area }
}

fn segment(et: f64, mass: f64, firing: Option<Firing>) -> Segment {
    let flight = Some(Flight { firing, steering: 0, aero: 0 });
    Segment {
        epoch: epoch(et),
        frame: FrameId::EARTH_J2000,
        mass,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight,
    }
}

fn pitch(knots: &[(f64, f64)]) -> Steering {
    Steering::Pitch(knots.iter().map(|&(t, deg)| (t, deg.to_radians())).collect())
}

fn flat(drag: f64) -> Aero {
    Aero { area: 7.0, mach: vec![0.0], alpha: vec![0.0], drag: vec![drag], lift: vec![] }
}

fn ascent(az: f64, steering: Steering, aero: Aero) -> Ascent {
    Ascent::new(
        Arc::clone(&EPHEMERIS),
        Vehicle {
            liftoff: epoch(ET0),
            azimuth: az.to_radians(),
            steering: vec![steering],
            aero: vec![aero],
        },
    )
}

/// ITRF93 position at 30 deg N, 60 deg E, WGS 84, `h` m high.
fn site(h: f64) -> V3 {
    Geodetic { latitude: 30f64.to_radians(), longitude: 60f64.to_radians(), height: h }.itrf93()
}

/// Up and east there, ITRF93: U = (cos phi cos lambda, cos phi sin lambda, sin phi), E = (-sin lambda, cos lambda, 0),
/// phi = 30 deg, lambda = 60 deg. A geocentric latitude is 2.9e-3 rad off: a million times TOL.
fn local() -> (V3, V3) {
    let s3 = 3f64.sqrt();
    (V3::new(s3 / 4.0, 0.75, 0.5), V3::new(-s3 / 2.0, 0.5, 0.0))
}

/// The J2000 state at `t` s into `s` at ITRF93 position `r` and velocity `v` relative to the Earth, and J2000 to ITRF93.
fn state(s: &Segment, t: f64, r: V3, v: V3) -> (Vector6<f64>, Matrix3<f64>) {
    let at = s.epoch + Duration::from_seconds(t);
    let (m, w) = EPHEMERIS.rotation(FrameId::EARTH_ITRF93.orientation, at).expect("in kernel");
    let (r, v) = (m.transpose() * r, m.transpose() * v);
    let v = v + w.cross(&r);
    (Vector6::new(r.x, r.y, r.z, v.x, v.y, v.z), m)
}

fn fly(force: &Ascent, s: &Segment, t: f64, r: V3, v: V3) -> (V3, Matrix3<f64>) {
    let (y, m) = state(s, t, r, v);
    let mut a = V3::zeros();
    force.accelerate(s, t, &y, &mut a);
    (a, m)
}

fn close(got: V3, want: V3, tol: f64) {
    assert!((got - want).norm() <= tol * want.norm(), "{got:?} against {want:?}");
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn no_flight_adds_nothing() {
    // Outside the kernel an orientation lookup would give NaN: none is made.
    let s = Segment { flight: None, ..segment(OUTSIDE, 1e3, None) };
    let (mut a, y) = (V3::new(1.0, -2.0, 3.0), Vector6::new(7e6, 0.0, 0.0, 0.0, 7e3, 0.0));
    ascent(90.0, pitch(&[(0.0, 90.0)]), flat(0.2)).accelerate(&s, 0.0, &y, &mut a);
    assert_eq!(a.map(f64::to_bits), V3::new(1.0, -2.0, 3.0).map(f64::to_bits));
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn overexpanded_thrust_is_zero() {
    // At the pad p = 101325 Pa: p A_e = 50662.5 N against 4e4 + 100 * 5 = 40500 N, F < 0 clamped to 0; C_D = 0.
    let s = segment(ET0, 1e5, Some(firing(4e4, 100.0, 0.5)));
    let force = ascent(90.0, pitch(&[(0.0, 90.0)]), flat(0.0));
    assert_eq!(fly(&force, &s, 5.0, site(0.0), V3::zeros()).0, V3::zeros());
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn nan_without_the_earth_orientation() {
    // Outside the kernel, and a steering or aero index the vehicle lacks (air moves past).
    let force = ascent(90.0, pitch(&[(0.0, 90.0)]), flat(0.2));
    for (et, steering, aero) in [(OUTSIDE, 0, 0), (ET0, 1, 0), (ET0, 0, 1)] {
        let flight = Some(Flight { firing: Some(firing(1e5, 0.0, 0.0)), steering, aero });
        let s = Segment { flight, ..segment(et, 1e3, None) };
        let (mut a, y) = (V3::zeros(), Vector6::new(6.4e6, 0.0, 0.0, 0.0, 500.0, 0.0));
        force.accelerate(&s, 0.0, &y, &mut a);
        assert!(a.iter().all(|c| c.is_nan()), "{et} {steering} {aero}: {a:?}");
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn vacuum_thrust_follows_pitch_and_azimuth() {
    // 200 km: p = 0. t = 10 s: F = 2e6 + 1e5 * 10 = 3e6 N, consumed (2e6 * 10 + 1e5 * 50) / (300 G0) = 8497.63510815
    // kg, m = 491502.364891851 kg. tau = 10 s: theta = 90 + (30 - 90) 10 / 20 = 60 deg, A = 30 deg: x = cos 60 (cos 30 N
    // + sin 30 E) + sin 60 U = (sqrt 3 / 4) N + E / 4 + (sqrt 3 / 2) U = (3/8 - 3 sqrt 3 / 16, 3 sqrt 3 / 8 - 1/16, 3/8
    // + sqrt 3 / 4), N = (-1/4, -sqrt 3 / 4, sqrt 3 / 2).
    let s = segment(ET0, 5e5, Some(firing(2e6, 1e5, 0.5)));
    let force = ascent(30.0, pitch(&[(0.0, 90.0), (20.0, 30.0)]), flat(0.2));
    let s3 = 3f64.sqrt();
    let x = V3::new(0.375 - 3.0 * s3 / 16.0, 3.0 * s3 / 8.0 - 0.0625, 0.375 + s3 / 4.0);
    let (a, m) = fly(&force, &s, 10.0, site(200e3), V3::new(0.0, 3e3, 7e3));
    close(a, m.transpose() * x * (3e6 / 491502.364891851), TOL);
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn pitch_reads_et_seconds_since_liftoff() {
    // The epoch is 5 s past liftoff, knots (0, 90), (10, 50), (20, 30) deg, A = 90 deg: x = cos theta E + sin theta U.
    // t = 3 s: tau = 8, theta = 90 - 40 * 0.8 = 58 deg; t = 20 s: tau = 25, held at 30 deg.
    let s = segment(ET0 + 5.0, 1e3, Some(firing(1e5, 0.0, 0.0)));
    let force = ascent(90.0, pitch(&[(0.0, 90.0), (10.0, 50.0), (20.0, 30.0)]), flat(0.2));
    let (up, east) = local();
    for (t, theta) in [(3.0, 58f64.to_radians()), (20.0, 30f64.to_radians())] {
        let (a, m) = fly(&force, &s, t, site(200e3), V3::new(0.0, 3e3, 7e3));
        close(a / a.norm(), m.transpose() * (theta.cos() * east + theta.sin() * up), TOL);
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn pad_at_rest_thrusts_less_sea_level_pressure() {
    // 1.7e7 - 101325 * 0.5 = 16949337.5 N straight up (theta 90 deg) over 1e6 kg; v_rel = 0: no drag.
    let s = segment(ET0, 1e6, Some(firing(1.7e7, 0.0, 0.5)));
    let force = ascent(90.0, pitch(&[(0.0, 90.0)]), flat(0.2));
    let (a, m) = fly(&force, &s, 0.0, site(0.0), V3::zeros());
    close(a, m.transpose() * local().0 * 16.9493375, TOL);
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn nesc_sim4_aero_body_forces() {
    // Body x is the thrust axis (cos theta E + sin theta U), z points down in the pitch plane (sin theta E - cos theta U)
    // at zero roll; the rows are on the equator: U = (cos lon, sin lon, 0). With f = -D u + L n, X = f . x = -D cos alpha
    // + L sin alpha, Z = f . z. 1e-3: SIM 4's air is 3.7e-4 off US76 (ADR 0051); at 80 s the air has ended: both are 0.
    let alpha = (0..6).map(|i| f64::from(2 * i).to_radians()).collect();
    let (drag, lift) = ([0.21, 0.23, 0.25, 0.31, 0.38, 0.48], [0.0, 0.24, 0.49, 0.73, 1.0, 1.6]);
    let aero = Aero { alpha, drag: drag.to_vec(), lift: lift.to_vec(), ..flat(0.0) };
    for r in NESC.lines().filter(|l| !l.starts_with('#')).skip(1) {
        let r: Vec<f64> = r.split(',').map(|v| v.parse().expect("number")).collect();
        let (m, theta, lon) = (3.14e5 - 4815.33 * r[0], r[7].to_radians(), r[2].atan2(r[1]));
        let force = ascent(90.0, pitch(&[(0.0, r[7]), (1e3, r[7])]), aero.clone());
        let (p, v) = (V3::from_row_slice(&r[1..4]), V3::from_row_slice(&r[4..7]));
        let (a, rot) = fly(&force, &segment(ET0, m, None), 0.0, p, v);
        let (up, east) = (V3::new(lon.cos(), lon.sin(), 0.0), V3::new(-lon.sin(), lon.cos(), 0.0));
        let f = rot * a * m;
        let (x, z) = (theta.cos() * east + theta.sin() * up, theta.sin() * east - theta.cos() * up);
        close(V3::new(f.dot(&x), f.dot(&z), 0.0), V3::new(r[8], r[9], 0.0), 1e-3);
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn gravity_turn_along_v_rel_or_up_at_rest() {
    // 200 km, F = 1e6 N over 2000 kg: 500 m/s^2 along v_rel / |v_rel|, and along the vertical at v_rel = 0.
    let s = segment(ET0, 2e3, Some(firing(1e6, 0.0, 0.0)));
    let force = ascent(90.0, Steering::GravityTurn, flat(0.2));
    let moving = V3::new(1e3, -2e3, 3e3);
    for (v, want) in [(moving, moving / moving.norm()), (V3::zeros(), local().0)] {
        let (a, m) = fly(&force, &s, 0.0, site(200e3), v);
        close(a, m.transpose() * want * 500.0, TOL);
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn supersonic_drag_and_lift() {
    // 10 km (H = 9984.29343877 m, T = 223.252092648 K, p = 26499.8981393 Pa): rho = p M0 / (R* T) = 0.413510428899 kg/m^3
    // (US76), q = rho 600^2 / 2 = 74431.8772018 Pa, S = 7 m^2. The air moves along E, the axis is cos theta E + sin theta U:
    // alpha = theta, n = U. Table alpha 0, 10, 180 deg: C_D 0.21, 0.48, 0.9; C_L 0, 1.6, 1.6. theta 5: C_D 0.345, C_L 0.8, D =
    // 179752.983 N along -E, L = 416818.512 N along U. theta 180: C_D 0.9, C_L 1.6 but sin pi = 1.2e-16 is under the
    // 1e-12 threshold of n: no lift, D = 468920.826 N. 1e-10: 1e-7 m of height over a scale height of 8.4 km is 1.2e-11 of rho.
    let alpha = [0.0, 10.0, 180.0].map(f64::to_radians).to_vec();
    let aero = Aero { alpha, drag: vec![0.21, 0.48, 0.9], lift: vec![0.0, 1.6, 1.6], ..flat(0.0) };
    let (up, east) = local();
    for (theta, d, l) in [(5.0, 179752.983442329, 416818.512330038), (180.0, 468920.826371293, 0.0)]
    {
        let force = ascent(90.0, pitch(&[(0.0, theta), (1.0, theta)]), aero.clone());
        let (a, m) = fly(&force, &segment(ET0, 1e4, None), 0.0, site(10e3), 600.0 * east);
        close(a, m.transpose() * (l * up - d * east) / 1e4, 1e-10);
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn impact_is_the_wgs84_height() {
    // 1e-6 m: the geodetic height is good to 1e-7 m.
    let (impact, s) = (Impact::new(Arc::clone(&EPHEMERIS)), segment(ET0, 1e3, None));
    for h in [-1000.0, 0.0, 10e3, 123456.789] {
        let y = state(&s, 100.0, site(h), V3::zeros()).0;
        assert_abs_diff_eq!(impact.value(&s, 100.0, &y), h, epsilon = 1e-6);
    }
    let y = state(&s, 0.0, site(0.0), V3::zeros()).0;
    for (s, t) in [(Segment { epoch: epoch(OUTSIDE), ..s }, 0.0), (s, f64::NAN), (s, f64::INFINITY)]
    {
        assert!(impact.value(&s, t, &y).is_nan(), "{t}");
    }
    assert_eq!(impact.max_check(), 60.0);
}
