//! Solar radiation pressure (ADR 0028) against Orekit 13.1.9 and the closed form; data from `data/radiation_reference.py`.

use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, Segment, ThirdBody};
use apsis_core::maneuver::{Axes, Thrust};
use apsis_core::propagator::{
    Checkpoint, EventFunction, Integrator, Method, PropagationError, Propagator, propagate,
};
use apsis_core::radiation::{RadiationArea, SOLAR_LUMINOSITY, SolarRadiation};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use serde::de::value::MapDeserializer;
use serde::{Deserialize, Serialize};
use std::{env, f64::consts::PI, fs, path::Path, sync::Arc};

const C: f64 = 299_792_458.0;
const AU: f64 = 149_597_870_700.0;
/// The spacecraft of the reference data: Cr, m^2 facing the Sun, kg.
const AREA: RadiationArea = RadiationArea { coefficient: 1.5, area: 20.0 };
const MASS: f64 = 1000.0;
const SUN: FrameId = FrameId { centre: 10, orientation: 1 };
const EARTH: FrameId = FrameId::EARTH_J2000;
const J2000: f64 = 802051200.0;

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

fn ephemeris() -> Arc<Ephemeris> {
    let [spk, gm, pck] = ["DE440S", "GM_DE440", "PCK00011"].map(var);
    let kernels = Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), Path::new(&pck));
    Arc::new(kernels.expect("kernels load"))
}

fn force() -> SolarRadiation {
    SolarRadiation::new(ephemeris()).expect("radii known")
}

fn et(seconds: f64) -> Epoch {
    Epoch::from_et_seconds(seconds)
}

fn segment(epoch: f64, frame: FrameId, mass: f64) -> Segment {
    Segment {
        epoch: et(epoch),
        frame,
        mass,
        thrust: None,
        drag: None,
        radiation: Some(AREA),
        inertia: None,
        flight: None,
    }
}

/// The acceleration `f` adds to `start` at `y` (position and a velocity of no effect), at `t` s after `s.epoch`.
fn accelerate(
    f: &SolarRadiation,
    s: &Segment,
    t: f64,
    y: [f64; 3],
    start: Vector3<f64>,
) -> Vector3<f64> {
    let mut a = start;
    f.accelerate(s, t, &Vector6::new(y[0], y[1], y[2], 1.0e3, 2.0e3, 3.0e3), &mut a);
    a
}

/// Data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<&str>> {
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(|l| l.split(',').collect()).collect()
}

fn numbers(fields: &[&str]) -> Vec<f64> {
    fields.iter().map(|f| f.parse().expect("number")).collect()
}

fn relative(got: &Vector3<f64>, want: &Vector3<f64>) -> f64 {
    (got - want).norm() / want.norm()
}

/// The pressure at 1 au, N/m^2, from the definition L / (4 pi c au^2).
fn pressure_at_one_au() -> f64 {
    SOLAR_LUMINOSITY / (4.0 * PI * C * AU * AU)
}

#[test]
fn the_nominal_solar_luminosity_is_the_iau_2015_b3_value() {
    assert_eq!(SOLAR_LUMINOSITY, 3.828e26);
}

#[test]
#[ignore = "dataset: de440s"]
fn pressure_at_one_au_is_4_5404_micropascals() {
    let unit = Segment {
        radiation: Some(RadiationArea { coefficient: 1.0, area: 1.0 }),
        ..segment(J2000, SUN, 1.0)
    };
    let a = accelerate(&force(), &unit, 0.0, [AU, 0.0, 0.0], Vector3::zeros());
    // ADR 0028 quotes five digits: half a unit of the last one, 5e-11 of 4.5404e-6, is 1.1e-5 relative.
    assert!((a.x / 4.5404e-6 - 1.0).abs() < 1.1e-5, "{a:?}");
}

#[test]
#[ignore = "dataset: de440s"]
fn in_full_light_the_acceleration_is_pressure_cr_a_over_m_directed_from_the_sun() {
    let f = force();
    let s = segment(J2000, SUN, MASS);
    let unit = |v: [f64; 3]| Vector3::from(v).normalize();
    for direction in [[0.36, 0.48, 0.8], [-0.3, 0.8, 0.5], [0.0, -1.0, 1.0]].map(unit) {
        // 1 au is the definition; 0.5, 1.5 and 5 au test the 1/d^2 law: the acceleration times d^2 is constant.
        for au in [0.5, 1.0, 1.5, 5.0] {
            let want =
                direction * (pressure_at_one_au() * AREA.coefficient * AREA.area / MASS / au / au);
            let got = accelerate(&f, &s, 0.0, (direction * au * AU).into(), Vector3::zeros());
            // The result carries about ten roundings (constant, product, division, norm, cube, quotient), each at
            // most 1.1e-16 relative, plus the same in `want`: 2e-15 is 20 of them; a 1/d or 1/d^3 law is 1e-1 off.
            assert!(
                relative(&got, &want) < 2e-15,
                "{direction:?} {au} au: {got:?} against {want:?}"
            );
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn the_acceleration_scales_exactly_as_cr_a_over_m() {
    let r = [AU, 2e10, -3e10];
    let (f, base) = (force(), segment(J2000, SUN, MASS));
    let base = accelerate(&f, &base, 0.0, r, Vector3::zeros());
    let double = |area, mass| {
        let s = Segment { radiation: Some(area), ..segment(J2000, SUN, mass) };
        accelerate(&f, &s, 0.0, r, Vector3::zeros())
    };
    // Powers of two scale a product of roundings exactly: any other dependence on Cr, A or m is off by far more.
    let cases = [
        (RadiationArea { coefficient: 3.0, ..AREA }, MASS),
        (RadiationArea { area: 40.0, ..AREA }, MASS),
        (AREA, MASS / 2.0),
    ];
    for (area, mass) in cases {
        assert_eq!(double(area, mass), base * 2.0, "{area:?}, {mass} kg");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn the_mass_is_the_segments_mass_at_the_time_of_the_burn() {
    let thrust = Thrust { force: Vector3::new(400.0, 0.0, 0.0), isp: 300.0, axes: Axes::Inertial };
    let burning = Segment { thrust: Some(thrust), ..segment(J2000, SUN, MASS) };
    let t = 100.0;
    // `mass_at` is 1000 kg less 400 / (300 g0) kg/s for 100 s; the coasting segment of that mass has no other difference.
    let coasting = segment(J2000, SUN, burning.mass_at(t));
    let (f, r) = (force(), [AU, 2e10, -3e10]);
    assert_eq!(
        accelerate(&f, &burning, t, r, Vector3::zeros()),
        accelerate(&f, &coasting, 0.0, r, Vector3::zeros())
    );
    assert!(burning.mass_at(t) < MASS - 13.0);
    assert_ne!(
        accelerate(&f, &burning, 0.0, r, Vector3::zeros()),
        accelerate(&f, &burning, t, r, Vector3::zeros())
    );
}

#[test]
#[ignore = "dataset: de440s"]
fn the_acceleration_is_added_in_light_and_nothing_is_added_in_the_umbra() {
    let f = force();
    let s = segment(795700869.185603, EARTH, MASS);
    let start = Vector3::new(1.0, 2.0, 3.0);
    // Two LEO states of the fixture: `leo_light_a` in light and `leo_umbra` in the Earth's umbra.
    let rows = rows(include_str!("data/radiation_accel.csv"));
    for (name, lit) in [("leo_light_a", true), ("leo_umbra", false)] {
        let y: [f64; 3] =
            numbers(&rows.iter().find(|r| r[0] == name).expect("row")[3..6]).try_into().unwrap();
        let (alone, added) =
            (accelerate(&f, &s, 0.0, y, Vector3::zeros()), accelerate(&f, &s, 0.0, y, start));
        assert_eq!(alone.norm() > 0.0, lit, "{name}");
        // One rounding of the sum, at most the epsilon of its largest component.
        assert!(
            (added - (start + alone)).norm() <= f64::EPSILON * added.norm(),
            "{name}: {added:?}"
        );
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn outside_the_ephemeris_or_at_a_non_finite_time_the_acceleration_is_nan() {
    let f = force();
    // 1e10 s after J2000 is the year 2317; de440s ends in 2150.
    for (epoch, t) in [(1e10, 0.0), (J2000, f64::NAN), (J2000, f64::INFINITY)] {
        let a = accelerate(
            &f,
            &segment(epoch, EARTH, MASS),
            t,
            [7e6, 0.0, 0.0],
            Vector3::new(1.0, 2.0, 3.0),
        );
        assert!(a.iter().all(|x| x.is_nan()), "epoch {epoch}, t {t}: {a:?}");
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn an_ephemeris_without_the_suns_radius_is_no_radius_10() {
    // A planetary constants kernel with the Earth's radii only.
    let pck = Path::new(env!("CARGO_TARGET_TMPDIR")).join("radiation_earth_only.tpc");
    fs::write(
        &pck,
        "KPL/PCK\n\\begindata\nBODY399_RADII = ( 6378.1366 6378.1366 6356.7519 )\n\\begintext\n",
    )
    .unwrap();
    let (spk, gm) = (var("DE440S"), var("GM_DE440"));
    let e = Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), &pck).expect("kernels load");
    assert!(matches!(SolarRadiation::new(Arc::new(e)), Err(EphemerisError::NoRadius(10))));
}

#[test]
fn radiation_area_reads_its_two_field_names_and_serialises() {
    fn serialises<T: Serialize>(_: &T) {}
    let from = |fields: [(&str, f64); 2]| {
        RadiationArea::deserialize(MapDeserializer::<_, serde::de::value::Error>::new(
            fields.into_iter(),
        ))
    };
    let area = from([("coefficient", 1.5), ("area", 20.0)]).expect("reads");
    assert_eq!(area, AREA);
    serialises(&area);
    assert!(from([("cr", 1.5), ("area", 20.0)]).is_err());
    assert!(from([("coefficient", 1.5), ("area_m2", 20.0)]).is_err());
}

/// Orekit's acceleration at every state of `radiation_accel.csv`, with the fixture row's lighting ratio. Bounds:
/// 1e-13 relative in light (measured 3.3e-14 at most, 7.9e-15 in March; ADR 0028's prototype 8.0e-15), 1e-9 of
/// the unshadowed acceleration in penumbra (measured 3.1e-10 at most), exactly zero in the umbra. Penumbra is
/// not relative to the shadowed acceleration: Orekit's acos-form overlap area carries about 3e-10 in the lit
/// fraction against a 40-digit lens area, so a state at 0.1 light differs by 3.1e-9 relative (0.5: 3.9e-10).
#[test]
#[ignore = "dataset: de440s"]
fn accelerations_match_orekit_in_light_penumbra_and_umbra_about_the_earth_the_moon_and_the_sun() {
    let f = force();
    let (mut lit, mut partly, mut dark, mut moon, mut sun) = (0, 0, 0, 0, 0);
    for row in rows(include_str!("data/radiation_accel.csv")) {
        let centre: i32 = row[1].parse().expect("NAIF id");
        let [seconds, x, y, z, _, _, _, ax, ay, az, ratio] = numbers(&row[2..])[..] else {
            panic!("columns")
        };
        // The epoch is set 3600 s before the case's, so the offset `t` is exercised.
        let s = segment(seconds - 3600.0, FrameId { centre, orientation: 1 }, MASS);
        let got = accelerate(&f, &s, 3600.0, [x, y, z], Vector3::zeros());
        let want = Vector3::new(ax, ay, az);
        let at = format!("{}: {got:?} against {want:?}", row[0]);
        match ratio {
            1.0 => {
                lit += 1;
                assert!(relative(&got, &want) < 1e-13, "{at}");
            }
            0.0 => {
                dark += 1;
                assert_eq!((got, want), (Vector3::zeros(), Vector3::zeros()), "{at}");
            }
            _ => {
                partly += 1;
                assert!((got - want).norm() < 1e-9 * want.norm() / ratio, "{at}");
            }
        }
        moon += usize::from(centre == 301);
        sun += usize::from(centre == 10);
    }
    assert!(
        lit + partly + dark >= 12 && partly >= 4 && dark >= 2 && moon >= 3 && sun >= 1,
        "{lit} {partly} {dark} {moon} {sun}"
    );
}

const LEO: [f64; 6] = [6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389];
const ECLIPSE_EPOCH: f64 = 795700800.0;

#[test]
#[ignore = "dataset: de440s"]
fn the_lit_fraction_leaves_one_and_reaches_zero_at_the_eclipse_events() {
    let e = ephemeris();
    let f = force();
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })];
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-13, atol: 1e-13 }, max_steps: 100_000 };
    let start = CartesianState {
        epoch: et(ECLIPSE_EPOCH),
        frame: EARTH,
        position: Vector3::from_row_slice(&LEO[..3]),
        velocity: Vector3::from_row_slice(&LEO[3..]),
    };
    let s = segment(ECLIPSE_EPOCH, EARTH, MASS);
    let k = SOLAR_LUMINOSITY / (4.0 * PI * C) * AREA.coefficient * AREA.area / MASS;
    // The lit fraction from the acceleration: |a| |d|^2 / k, with the geometric Sun for d, whose distance from the
    // spacecraft differs from the apparent one's by at most |r| 1e-4 rad / 1 au, 5e-9 relative.
    let nu = |t: f64, y: &Vector6<f64>| {
        let sun = e.state(10, EARTH, et(ECLIPSE_EPOCH + t)).expect("covered").position;
        let r = y.fixed_rows::<3>(0).into_owned();
        accelerate(&f, &s, t, r.into(), Vector3::zeros()).norm() * (r - sun).norm_squared() / k
    };
    let shadows =
        [Shadow::Umbra, Shadow::Penumbra].map(|w| Eclipse::new(e.clone(), 399, w).expect("radius"));
    let mut p = Propagator::new(&start, MASS, None, &forces, &integrator, 86400.0).expect("valid");
    let mut edges = 0;
    while !p.step().expect("valid") {
        for (g, umbra) in shadows.iter().zip([true, false]) {
            for (t, exit) in p.locate(g).expect("valid") {
                let y = p.interpolate(t).expect("inside the step");
                // A state a second along the velocity from the root, one side in the shadow, the other out of it.
                let side = |dt: f64| {
                    let mut m = y;
                    (0..3).for_each(|i| m[i] += y[3 + i] * dt);
                    nu(t + dt, &m)
                };
                let (outside, inside) =
                    if exit { (side(1.0), side(-1.0)) } else { (side(-1.0), side(1.0)) };
                if umbra {
                    // Reaches 0 at the root, exactly 0 in the shadow, and is covered by a sliver outside it.
                    assert!(
                        nu(t, &y) < 1e-6 && inside == 0.0 && outside > 1e-3,
                        "umbra {t}: {} {inside} {outside}",
                        nu(t, &y)
                    );
                } else {
                    assert!(
                        (1.0 - nu(t, &y)).abs() < 1e-6
                            && (1.0 - outside).abs() < 1e-7
                            && inside < 1.0 - 1e-3,
                        "penumbra {t}: {} {inside} {outside}",
                        nu(t, &y)
                    );
                }
                edges += 1;
            }
        }
    }
    assert_eq!(edges, 60);
}

/// Propagates `rows`' first state through every row's time under `forces` with `SRP`, returning the largest
/// position and velocity differences from the rows, and the end-state differences with `plain` forces.
fn arc(csv: &str, bodies: &[i32], rtol: f64) -> (f64, f64, f64) {
    let e = ephemeris();
    let reference: Vec<Vec<f64>> = rows(csv).iter().map(|r| numbers(r)).collect();
    let state = |row: &[f64]| CartesianState {
        epoch: et(row[0]),
        frame: EARTH,
        position: Vector3::from_row_slice(&row[1..4]),
        velocity: Vector3::from_row_slice(&row[4..7]),
    };
    let mut forces: Vec<Box<dyn ForceModel>> =
        vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })];
    forces.extend(
        bodies
            .iter()
            .map(|&b| Box::new(ThirdBody::new(e.clone(), b).expect("GM")) as Box<dyn ForceModel>),
    );
    let plain = forces.len();
    forces.push(Box::new(SolarRadiation::new(e).expect("radii")));
    let integrator =
        Integrator { method: Method::Dop853 { rtol, atol: rtol }, max_steps: 1_000_000 };
    let (start, last) = (state(&reference[0]), reference.last().expect("rows"));
    let end = last[0] - reference[0][0];
    let segment = Segment { epoch: start.epoch, ..segment(0.0, start.frame, MASS) };
    let at = Checkpoint { t: 0.0, y: start.to_vector(), h: 0.0, phi: None, attitude: None };
    let mut p = Propagator::restore(segment, &forces, &integrator, end, at).expect("valid");
    let (mut next, mut worst) = (0, (0.0_f64, 0.0_f64));
    while next < reference.len() {
        let done = p.step().expect("valid");
        while next < reference.len()
            && (reference[next][0] - reference[0][0] <= p.checkpoint().t || done)
        {
            let y = p.interpolate(reference[next][0] - reference[0][0]).expect("inside the step");
            let want = state(&reference[next]).to_vector();
            worst = (
                worst.0.max((y - want).fixed_rows::<3>(0).norm()),
                worst.1.max((y - want).fixed_rows::<3>(3).norm()),
            );
            next += 1;
        }
    }
    let without = propagate(&start, MASS, None, &forces[..plain], &integrator, end).expect("valid");
    (worst.0, worst.1, (without.position - state(last).position).norm())
}

#[test]
#[ignore = "dataset: de440s"]
fn three_days_of_geo_with_the_sun_the_moon_and_radiation_match_orekit() {
    let (position, velocity, effect) =
        arc(include_str!("data/radiation_geo.csv"), &[10, 301], 1e-13);
    // ADR 0028's bounds, with a step ended on each of the 12 shadow edges.
    assert!(position < 1e-4 && velocity < 1e-8, "{position} m, {velocity} m/s");
    assert!(effect > 2e3, "radiation moved the satellite {effect} m");
}

#[test]
#[ignore = "dataset: de440s"]
fn a_day_of_leo_with_about_fifteen_eclipses_matches_orekit() {
    let (position, velocity, effect) = arc(include_str!("data/radiation_leo.csv"), &[], 1e-13);
    // ADR 0028's bounds, a step ended on each of the 60 shadow edges; the fixture itself holds 1.9 mm of
    // Orekit's own error (its tolerance of 1e-9 m).
    assert!(position < 5e-3 && velocity < 5e-6, "{position} m, {velocity} m/s");
    assert!(effect > 10.0, "radiation moved the satellite {effect} m");
}

#[test]
#[ignore = "dataset: de440s"]
fn the_edges_are_eclipses_penumbra_and_umbra_values_and_nan_about_the_sun() {
    let (e, f) = (ephemeris(), force());
    assert_eq!(f.edges().len(), 2);
    // ADR 0028: 60 s, so every shadow pass of at least that long is seen inside a step.
    assert!(f.edges().iter().all(|g| g.max_check().to_bits() == 60.0_f64.to_bits()));
    // The states of the acceleration fixture: light, penumbra and umbra about the Earth and the Moon, and the Sun.
    for row in rows(include_str!("data/radiation_accel.csv")) {
        let centre: i32 = row[1].parse().expect("NAIF id");
        let [seconds, x, y, z] = numbers(&row[2..6])[..] else { panic!("columns") };
        let s = segment(seconds - 3600.0, FrameId { centre, orientation: 1 }, MASS);
        let y = Vector6::new(x, y, z, 1.0e3, 2.0e3, 3.0e3);
        for (edge, shadow) in f.edges().iter().zip([Shadow::Penumbra, Shadow::Umbra]) {
            let got = edge.value(&s, 3600.0, &y);
            if centre == 10 {
                assert!(got.is_nan(), "{} {shadow:?}: {got}", row[0]);
            } else {
                let eclipse = Eclipse::new(e.clone(), centre, shadow).expect("radius");
                assert_eq!(got, eclipse.value(&s, 3600.0, &y), "{} {shadow:?}", row[0]);
            }
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_segment_without_a_radiation_area_fails_the_propagation_instead_of_panicking() {
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(force())];
    let start = CartesianState {
        epoch: et(J2000),
        frame: SUN,
        position: Vector3::new(AU, 0.0, 0.0),
        velocity: Vector3::new(0.0, 3e4, 0.0),
    };
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-9, atol: 1e-9 }, max_steps: 1000 };
    let got = propagate(&start, MASS, None, &forces, &integrator, 60.0);
    assert_eq!(got, Err(PropagationError::StepSizeUnderflow));
}
