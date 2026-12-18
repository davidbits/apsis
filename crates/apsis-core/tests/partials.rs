//! Force partials (ADR 0036) against 40-digit mpmath derivatives and closed forms; data from `data/partials_reference.py`.

use apsis_core::atmosphere::{Drag, DragArea, Exponential};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment, ThirdBody, difference};
use apsis_core::frame::FrameId;
use apsis_core::gravity::{GravityField, Harmonics};
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use hifitime::{Duration, Epoch};
use nalgebra::{Matrix3, Matrix3x6, Vector3, Vector6};
use std::{env, fs::File, io::BufReader, path::Path, sync::Arc};

type Cases = Vec<(Matrix3x6<f64>, Matrix3<f64>)>;
const MU: f64 = 3.986004418e14; // the mu of `partials_reference.py`
const LEO: [f64; 6] = [6778137.0, 1.0e5, -2.0e5, 100.0, 7668.0, 50.0];
const AREA: RadiationArea = RadiationArea { coefficient: 1.5, area: 20.0 };
const DRAG: DragArea = DragArea { coefficient: 2.2, area: 10.0 };

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

fn ephemeris() -> Arc<Ephemeris> {
    let [spk, gm, pck, bpc] = ["DE440S", "GM_DE440", "PCK00011", "EARTH_BPC"].map(var);
    let paths = [Path::new(&spk), Path::new(&bpc)];
    Arc::new(Ephemeris::load(&paths, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

fn egm2008(n: usize) -> Harmonics {
    let file = BufReader::new(File::open(var("EGM2008")).expect("opens"));
    Harmonics::read_gfc(file, n, n).expect("reads")
}

fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().expect("number")).collect();
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(line).collect()
}

/// 2025-06-01T12:00:00 TDB, inside the Earth BPC, 500 kg, with the areas of `DRAG` and `AREA`.
fn earth() -> Segment {
    let epoch = Epoch::from_et_seconds(802051200.0);
    Segment {
        epoch,
        frame: FrameId::EARTH_J2000,
        mass: 500.0,
        thrust: None,
        drag: Some(DRAG),
        radiation: Some(AREA),
        inertia: None,
        flight: None,
    }
}

fn jacobian(f: &dyn ForceModel, s: &Segment, t: f64, y: &Vector6<f64>) -> Matrix3x6<f64> {
    let mut jac = Matrix3x6::zeros();
    f.partials(s, t, y, &mut jac);
    jac
}

fn differenced(f: &impl ForceModel, s: &Segment, y: &Vector6<f64>, v: bool) -> Matrix3x6<f64> {
    let mut jac = Matrix3x6::zeros();
    difference(f, s, 0.0, y, v, &mut jac);
    jac
}

fn block(jac: &Matrix3x6<f64>, col: usize) -> Matrix3<f64> {
    jac.fixed_columns::<3>(col).into()
}

/// Each `got` has da/dr within `tol` of the largest entry of its `want`, and exactly zero da/dv.
fn assert_cases(cases: Cases, tol: f64) {
    for (got, want) in cases {
        let error = (block(&got, 0) - want).amax() / want.amax();
        assert!(error <= tol, "{error:e} against {tol:e}\n{got}\n{want}");
        assert_eq!(block(&got, 3), Matrix3::zeros());
    }
}

fn point_mass_cases() -> Vec<(Vector6<f64>, Matrix3<f64>)> {
    let case = |r: Vec<f64>| (Vector6::from_row_slice(&r[..6]), Matrix3::from_row_slice(&r[6..]));
    rows(include_str!("data/partials_point_mass.csv")).into_iter().map(case).collect()
}

/// The field's `partials` at the fixture's points, with the reference: the body-fixed Hessian G rotated to J2000
/// as R^T G R, R from the ephemeris at the segment epoch.
fn field_cases(n: usize) -> Cases {
    let (e, s) = (ephemeris(), earth());
    let field = GravityField::new(Arc::new(egm2008(n)), e.clone(), 3000);
    let (rot, _) = e.rotation(3000, s.epoch).expect("covered");
    let csv = match n {
        4 => include_str!("data/partials_gravity_4x4.csv"),
        _ => include_str!("data/partials_gravity_20x20.csv"),
    };
    let case = |r: Vec<f64>| {
        let p = rot.transpose() * Vector3::from_row_slice(&r[..3]);
        let y = Vector6::new(p.x, p.y, p.z, 0.0, 0.0, 0.0);
        let want = rot.transpose() * Matrix3::from_row_slice(&r[3..]) * rot;
        (jacobian(&field, &s, 0.0, &y), want)
    };
    rows(csv).into_iter().map(case).collect()
}

/// Sun and Moon on a GEO state, 3600 s in: the closed form (mu / d^3)(3 u u^T - I), d from the body to the spacecraft.
fn third_body_cases() -> Cases {
    let (e, s, t) = (ephemeris(), earth(), 3600.0);
    let y = Vector6::new(4.2164137e7, 1.0e6, -2.0e6, 0.0, 3075.0, 0.0);
    let case = |body| {
        let sky = e.state(body, s.frame, s.epoch + Duration::from_seconds(t)).expect("covered");
        let d = y.fixed_rows::<3>(0) - sky.position;
        let u = d.normalize();
        let k = e.gm(body).expect("GM") / d.norm().powi(3);
        let third = ThirdBody::new(e.clone(), body).expect("GM known");
        (jacobian(&third, &s, t, &y), (u * u.transpose() * 3.0 - Matrix3::identity()) * k)
    };
    [10, 301].map(case).to_vec()
}

#[test]
fn point_mass_partials_match_mpmath_and_have_no_velocity_block() {
    let f = |(y, want)| (jacobian(&PointMass { mu: MU }, &earth(), 0.0, &y), want);
    // Analytic, a few roundings of 1e-16 of the entry's size, and the reference's 40 digits: 1e-14 is 100 of them.
    assert_cases(point_mass_cases().into_iter().map(f).collect(), 1e-14);
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn third_body_partials_match_the_closed_form_and_have_no_velocity_block() {
    // The same expression to a few roundings, d = p - r losing a few more: 1e-13.
    assert_cases(third_body_cases(), 1e-13);
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn field_partials_match_mpmath_and_have_no_velocity_block() {
    // Central differences at h = 6.1e-6 |r|: truncation 2.3e-10 of the largest entry, measured against these
    // fixtures in exact arithmetic, plus the acceleration's 4e-15 rounding over 2 h: 4e-10. 1e-8 is the ADR's.
    assert_cases([4, 20].into_iter().flat_map(field_cases).collect(), 1e-8);
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn traces_of_da_dr_are_zero_for_point_mass_third_body_and_field() {
    // Laplace. Analytic: three entries of the largest's size with roundings of 1e-16: 1e-14. The field is differenced: 1e-8.
    let point_mass = point_mass_cases()
        .into_iter()
        .map(|(y, _)| (jacobian(&PointMass { mu: MU }, &earth(), 0.0, &y), 1e-14));
    let field = field_cases(20).into_iter().chain(field_cases(4)).map(|(got, _)| (got, 1e-8));
    let third = third_body_cases().into_iter().map(|(got, _)| (got, 1e-14));
    for (got, tol) in point_mass.chain(third).chain(field) {
        let got = block(&got, 0);
        assert!(got.trace().abs() <= tol * got.amax(), "{}", got.trace());
    }
}

#[test]
fn difference_matches_the_point_mass_matrix_and_skips_velocity_columns_when_asked() {
    for (y, want) in point_mass_cases() {
        let full = differenced(&PointMass { mu: MU }, &earth(), &y, true);
        // Truncation (h/r)^2 and rounding eps r / h are each 4e-11 of the largest entry: 1e-9.
        assert_cases(vec![(full, want)], 1e-9);
        let mut rest = Matrix3x6::zeros();
        rest.fixed_columns_mut::<3>(3).fill(7.0);
        difference(&PointMass { mu: MU }, &earth(), 0.0, &y, false, &mut rest);
        assert_eq!(block(&rest, 0), block(&full, 0));
        assert_eq!(block(&rest, 3), Matrix3::repeat(7.0));
    }
}

#[test]
#[ignore = "datasets: de440s, gm_de440, pck00011, earth_bpc"]
fn radiation_in_full_light_differences_position_only_and_drag_keeps_the_default() {
    let e = ephemeris();
    let sun = Segment { frame: FrameId { centre: 10, orientation: 1 }, ..earth() };
    let y = Vector6::new(1.5e11, 2.0e10, -3.0e10, 1e3, 2e3, 3e3);
    let srp = SolarRadiation::new(e.clone()).expect("radii known");
    let got = jacobian(&srp, &sun, 0.0, &y);
    assert_eq!(got, differenced(&srp, &sun, &y, false));
    assert!(block(&got, 0).amax() > 0.0);
    assert_eq!(block(&got, 3), Matrix3::zeros());

    let (drag, y) = (Drag::new(Arc::new(Exponential), e), LEO.into());
    let got = jacobian(&drag, &earth(), 0.0, &y);
    assert_eq!(got, differenced(&drag, &earth(), &y, true));
    // Drag opposes the velocity: da/dv has trace -k (3 |v| + |v|) < 0.
    assert!(block(&got, 3).trace() < 0.0, "{}", block(&got, 3));
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn partials_add_to_the_jacobian_they_are_given() {
    let e = ephemeris();
    let forces: Vec<Box<dyn ForceModel>> = vec![
        Box::new(PointMass { mu: MU }),
        Box::new(ThirdBody::new(e.clone(), 301).expect("GM known")),
        Box::new(GravityField::new(Arc::new(egm2008(4)), e.clone(), 3000)),
        Box::new(SolarRadiation::new(e.clone()).expect("radii known")),
        Box::new(Drag::new(Arc::new(Exponential), e)),
    ];
    for f in &forces {
        let from_zeros = jacobian(f.as_ref(), &earth(), 0.0, &LEO.into());
        let mut from_ones = Matrix3x6::repeat(1.0);
        f.partials(&earth(), 0.0, &LEO.into(), &mut from_ones);
        for (&got, &part) in from_ones.iter().zip(from_zeros.iter()) {
            // One ulp of a sum in [0.5, 2) is at most eps times it; the parts are about 1e-6.
            assert!((got - (part + 1.0)).abs() <= f64::EPSILON * (part + 1.0), "{part:e}: {got}");
        }
    }
}
