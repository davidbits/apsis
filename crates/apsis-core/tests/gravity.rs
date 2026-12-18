//! Earth gravity field (ADR 0025) against Orekit and mpmath; data from `data/gravity_reference_*.py`.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::gravity::{GravityError, GravityField, Harmonics};
use apsis_core::propagator::{Integrator, Method, propagate};
use apsis_core::state::CartesianState;
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::{env, f64::consts::PI, fs::File, io::BufReader, path::Path, sync::Arc};

const START: f64 = 802051200.0; // 2025-06-01T12:00:00 TDB, inside the Earth BPC
const GM: f64 = 0.3986004415e15;
const RADIUS: f64 = 0.63781363e7;
const C20: f64 = -0.484165143790815e-03;
const HEADER: &str = "product_type gravity_field\nearth_gravity_constant 0.3986004415E+15\n\
    radius 0.63781363E+07\nmax_degree 3\nnorm fully_normalized\nend_of_head ====\n";
/// EGM2008 C20 with the real `1.0d0` exponent form; the other records are made up and large, so that a field
/// that reads past `order` or `degree` is far from the closed form.
const RECORDS: &str = "gfc 0 0 1.0d0 0.0d0 0.0d0 0.0d0\n\
    gfc 2 0 -0.484165143790815e-03 0.0e+00 0.0 0.0\ngfc 2 1 0.5e-6 0.3e-6 0.0 0.0\n\
    gfc 2 2 0.243938357328313e-05 -0.140027370385934e-05 0.0 0.0\ngfc 3 0 0.957161207093473e-06 0.0 0.0 0.0\n";

fn inline(degree: usize, order: usize) -> Harmonics {
    Harmonics::read_gfc(format!("{HEADER}{RECORDS}").as_bytes(), degree, order).expect("reads")
}

fn read_err(text: &str, degree: usize, order: usize) -> GravityError {
    Harmonics::read_gfc(text.as_bytes(), degree, order).expect_err("rejected")
}

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

fn egm2008(degree: usize, order: usize) -> Harmonics {
    let file = BufReader::new(File::open(var("EGM2008")).expect("opens"));
    Harmonics::read_gfc(file, degree, order).expect("reads")
}

fn ephemeris() -> Arc<Ephemeris> {
    let [spk, gm, pck, bpc] = ["DE440S", "GM_DE440", "PCK00011", "EARTH_BPC"].map(var);
    let kernels =
        Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck));
    Arc::new(kernels.expect("kernels load"))
}

/// Rows of a reference CSV: comment lines and the column header dropped.
fn rows(csv: &str) -> Vec<Vec<f64>> {
    let line = |l: &str| l.split(',').map(|v| v.parse().expect("number")).collect();
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(line).collect()
}

fn relative(got: &Vector3<f64>, want: &Vector3<f64>) -> f64 {
    (got - want).norm() / want.norm()
}

#[test]
fn degree_2_order_0_matches_the_closed_form_j2_acceleration() {
    let h = inline(2, 0);
    assert_eq!((h.gm, h.radius), (GM, RADIUS));
    let j2 = -5.0_f64.sqrt() * C20;
    let points: [(f64, f64, f64); 8] = [
        (0.0, 0.0, 7e6),
        (0.0, 0.0, -6.9e6),
        (7e6, 0.0, 0.0),
        (0.0, -6.8e6, 0.0),
        (3.1e6, -2.2e6, 5e6),
        (-4e6, 1e6, -5.5e6),
        (6.5e6, 1e6, 1e5),
        (-2e7, 3e7, 1e7),
    ];
    for (x, y, z) in points {
        let (r, k) = (Vector3::new(x, y, z), 5.0 * z * z / (x * x + y * y + z * z));
        let want = r.component_mul(&Vector3::new(1.0 - k, 1.0 - k, 3.0 - k))
            * (-1.5 * j2 * GM * RADIUS.powi(2) / r.norm().powi(5));
        // ADR 0025 measured 8.1e-16 against mpmath at degree 2; 2e-15 is its bound.
        let rel = (h.acceleration(&r) - want).norm() / want.norm();
        assert!(rel < 2e-15, "{r:?}: {rel}");
    }
}

#[test]
fn read_gfc_rejects_a_missing_or_unusable_header_key() {
    for key in ["earth_gravity_constant", "radius", "max_degree", "norm"] {
        let text = HEADER.lines().filter(|l| !l.starts_with(key)).collect::<Vec<_>>().join("\n");
        let err = read_err(&format!("{text}\n{RECORDS}"), 2, 0);
        assert!(matches!(err, GravityError::Header(k) if k == key), "missing {key}: {err:?}");
    }
    let unnormalized = HEADER.replace("fully_normalized", "unnormalized");
    let err = read_err(&format!("{unnormalized}{RECORDS}"), 2, 0);
    assert!(matches!(err, GravityError::Header("norm")), "{err:?}");
}

#[test]
fn read_gfc_reports_the_line_of_a_malformed_record() {
    for bad in ["gfc 2 1 0.5e-6 abc 0.0 0.0", "gfc 2 1 0.5e-6", "gfc 2 x 0.5e-6 0.3e-6 0.0 0.0"] {
        let text = format!("{HEADER}{}", RECORDS.replace("gfc 2 1 0.5e-6 0.3e-6 0.0 0.0", bad));
        let line = text.lines().position(|l| l == bad).expect("present") + 1;
        let err = read_err(&text, 2, 2);
        assert!(matches!(err, GravityError::Record(n) if n == line), "{bad}: {err:?}, line {line}");
    }
}

/// Records must be strictly increasing in (degree, order). A record above `degree` ends reading, so disorder
/// after it is not seen (see the stop test below). Each case is the order of `RECORDS` lines, with the position in
/// that order of the first record that is not after its predecessor.
#[test]
fn read_gfc_rejects_records_not_in_increasing_degree_and_order() {
    let records: Vec<_> = RECORDS.lines().collect();
    let cases = [
        ("lower degree", vec![0, 1, 2, 4, 3], 4),
        ("same degree, lower order", vec![0, 1, 3, 2, 4], 3),
        ("repeated", vec![0, 1, 2, 2, 4], 3),
    ];
    for (what, order, bad) in cases {
        let body = order.iter().map(|&i| records[i]).collect::<Vec<_>>().join("\n");
        let err = read_err(&format!("{HEADER}{body}\n"), 3, 0);
        let line = HEADER.lines().count() + bad + 1;
        assert!(
            matches!(err, GravityError::Record(n) if n == line),
            "{what}: {err:?}, line {line}"
        );
    }
    let r = Vector3::new(5e6, 2e6, 4e6);
    assert!(
        inline(3, 0).acceleration(&r) != inline(2, 0).acceleration(&r),
        "the sorted text reads degree 3"
    );
}

#[test]
fn read_gfc_rejects_a_truncation_outside_the_file_with_the_three_values() {
    for (degree, order) in [(1, 0), (2, 3), (4, 0)] {
        let err = read_err(&format!("{HEADER}{RECORDS}"), degree, order);
        assert!(
            matches!(err, GravityError::Truncation { degree: d, order: o, max: 3 } if (d, o) == (degree, order)),
            "{err:?}"
        );
    }
}

#[test]
fn read_gfc_stops_at_the_first_record_above_degree() {
    let text = format!("{HEADER}{RECORDS}gfc 3 1 not a record\n");
    let stopped = Harmonics::read_gfc(text.as_bytes(), 2, 2).expect("later records are not read");
    assert_eq!(stopped, inline(2, 2));
    assert!(matches!(read_err(&text, 3, 1), GravityError::Record(_)));
}

/// Checks `csv` against `h`, which is the degree and order of the file: the result is finite everywhere, within
/// `tol` of mpmath's at all 20 points and of Orekit's at the 16 where it is not NaN, relative to the norm of the
/// reference. Orekit is NaN exactly where x = y = 0.
fn assert_matches(csv: &str, h: &Harmonics, tol: f64) {
    let (mut compared, data) = (0, rows(csv));
    assert_eq!(data.len(), 20);
    for r in &data {
        let p = Vector3::from_row_slice(&r[..3]);
        let got = h.acceleration(&p);
        assert!(got.iter().all(|c| c.is_finite()), "{p:?}: {got:?}");
        let (mp, orekit) = (Vector3::from_row_slice(&r[3..6]), Vector3::from_row_slice(&r[6..9]));
        assert!(relative(&got, &mp) < tol, "mpmath at {p:?}: {}", relative(&got, &mp));
        assert_eq!(orekit[0].is_nan(), p.x == 0.0 && p.y == 0.0, "{p:?}");
        if !orekit[0].is_nan() {
            compared += 1;
            assert!(relative(&got, &orekit) < tol, "Orekit at {p:?}: {}", relative(&got, &orekit));
        }
    }
    assert_eq!(compared, 16);
}

/// Tolerances are ADR 0025's bounds, each 2.4 to 2.7 times the largest difference it measured from Orekit and
/// mpmath: 4 x 0 and 4 x 4 7.6e-16 and 8.1e-16 (2e-15); 20 x 20 1.5e-15 and 1.2e-15 (4e-15); 70 x 70 4.1e-15 and
/// 4.2e-15 (1e-14). The two references differ from each other by at most 5.9e-16, 8.1e-16, 8.9e-16 and 1.0e-15
/// (the generators assert 2e-15).
#[test]
#[ignore = "dataset: egm2008"]
fn egm2008_4x0_matches_orekit_and_mpmath() {
    assert_matches(include_str!("data/gravity_4x0.csv"), &egm2008(4, 0), 2e-15);
}

#[test]
#[ignore = "dataset: egm2008"]
fn egm2008_4x4_matches_orekit_and_mpmath() {
    assert_matches(include_str!("data/gravity_4x4.csv"), &egm2008(4, 4), 2e-15);
}

#[test]
#[ignore = "dataset: egm2008"]
fn egm2008_20x20_matches_orekit_and_mpmath() {
    assert_matches(include_str!("data/gravity_20x20.csv"), &egm2008(20, 20), 4e-15);
}

#[test]
#[ignore = "dataset: egm2008"]
fn egm2008_70x70_matches_orekit_and_mpmath() {
    assert_matches(include_str!("data/gravity_70x70.csv"), &egm2008(70, 70), 1e-14);
}

#[test]
#[ignore = "dataset: egm2008"]
fn order_0_differs_from_order_4_off_the_axis_and_in_z_only_on_it() {
    let (zonal, full) = (egm2008(4, 0), egm2008(4, 4));
    for r in rows(include_str!("data/gravity_4x4.csv")) {
        let p = Vector3::from_row_slice(&r[..3]);
        let (a0, a4) = (zonal.acceleration(&p), full.acceleration(&p));
        if p.x == 0.0 && p.y == 0.0 {
            // The m = 1 terms (C31 is 2e-6) leave a horizontal pull at the pole, 5.8e-4 to 5.7e-3 of the total
            // in the fixture (1e-4 bound), and no vertical one: z agrees to rounding (1e-15, ADR 0025's 8e-16).
            assert!((a0.z - a4.z).abs() < 1e-15 * a4.z.abs(), "{p:?}");
            assert_eq!((a0.x, a0.y), (0.0, 0.0), "{p:?}");
            assert!(a4.xy().norm() > 1e-4 * a4.norm(), "{p:?}");
        } else {
            // The tesseral terms move the pull by 1.6e-3 to 1.9e-2 of it in the fixture: 1e-3 bound.
            assert!(relative(&a0, &a4) > 1e-3, "{p:?}: {}", relative(&a0, &a4));
        }
    }
}

#[test]
#[ignore = "dataset: egm2008"]
fn order_0_has_no_component_around_the_z_axis() {
    let h = egm2008(4, 0);
    for r in rows(include_str!("data/gravity_4x0.csv")) {
        let p = Vector3::from_row_slice(&r[..3]);
        let a = h.acceleration(&p);
        // Exactly 0 in theory; each component carries up to 1e-15 of |a| (ADR 0025: 8.1e-16 at 4 x 4), so
        // x a_y - y a_x is bounded by 2e-15 |a| hypot(x, y) times a margin of 2.
        let bound = 4e-15 * a.norm() * p.xy().norm();
        assert!((p.x * a.y - p.y * a.x).abs() <= bound, "{p:?}");
    }
}

fn segment(epoch: f64) -> Segment {
    Segment {
        epoch: Epoch::from_et_seconds(epoch),
        frame: FrameId::EARTH_J2000,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn the_field_adds_the_body_fixed_acceleration_rotated_back_to_j2000() {
    let e = ephemeris();
    let (h, r) = (Arc::new(inline(2, 2)), Vector3::new(5.2e6, -3.9e6, 2.8e6));
    let field = GravityField::new(h.clone(), e.clone(), 3000);
    for t in [0.0, 5000.0, 86400.0] {
        let (rot, _) = e.rotation(3000, Epoch::from_et_seconds(START + t)).expect("covered");
        let want = rot.transpose() * h.acceleration(&(rot * r));
        let before = Vector3::new(1e-3, -2e-3, 3e-3);
        let (mut a, mut sum, y) =
            (Vector3::zeros(), before, Vector6::new(r.x, r.y, r.z, 0.0, 0.0, 0.0));
        field.accelerate(&segment(START), t, &y, &mut a);
        field.accelerate(&segment(START), t, &y, &mut sum);
        // A 3 x 3 product of a few ulps, 1e-16 each: 1e-14 of |a| leaves a factor 100. Adding to 3.7e-3 m/s^2
        // of other terms loses their ratio to |a| in ulps more, hence 1e-12. The Earth turns 30 degrees in two
        // hours, so R in place of R^T is off by order 1.
        assert!(relative(&a, &want) < 1e-14, "t {t}: {a:?}, {want:?}");
        assert!(relative(&(sum - before), &want) < 1e-12, "t {t}: added {:?}", sum - before);
    }
}

#[test]
#[ignore = "dataset: earth_bpc"]
fn the_field_adds_nan_for_a_non_finite_time_and_outside_the_earth_kernel() {
    let field = GravityField::new(Arc::new(inline(2, 2)), ephemeris(), 3000);
    let y = Vector6::new(7e6, 1e5, 2e5, 0.0, 7000.0, 0.0);
    // 1e10 s past J2000 is the year 2317; the BPC ends in 2126.
    for (epoch, t) in [(START, f64::NAN), (START, f64::INFINITY), (1e10, 0.0)] {
        let mut a = Vector3::new(1.0, 2.0, 3.0);
        field.accelerate(&segment(epoch), t, &y, &mut a);
        assert!(a.iter().all(|c| c.is_nan()), "epoch {epoch}, t {t}: {a:?}");
    }
}

/// First-order J2 theory (Vallado 5e, eq. 9-41): dOmega/dt = -1.5 n J2 (R/p)^2 cos i, over 24 h on a circular
/// 51.6 degree orbit: 4.7 degrees. The node is osculating, from h = r x v at the start (exactly 0 by
/// construction) and the end. In general the theory neglects the osculating-against-mean semi-major axis (0.5 %),
/// the short-period term of Omega (1.1 %) and second order in J2 (0.5 %), but those are properties of the orbit,
/// not of the implementation: an independent RK4 of the closed-form J2 acceleration (pole on z, step 5 s, same
/// osculating node) on this very orbit differs from the theory by 1.2e-5, so they cancel here to that level.
/// The run adds what the RK4 lacks: the pole moves about 1 arcsec in 24 h (precession and nutation) while the
/// node is measured about the start pole, 4.8e-6 rad of 0.082 rad = 6e-5. 2e-4 is 16 times the 1.2e-5 and
/// 2.8 times the sum with the pole drift. A wrong sign, factor, cos i or `R` for `R^T` is off by 10 % or more.
#[test]
#[ignore = "dataset: earth_bpc"]
fn j2_regresses_the_node_at_the_first_order_rate_over_24_hours() {
    let e = ephemeris();
    let (rot, _) = e.rotation(3000, Epoch::from_et_seconds(START)).expect("covered");
    // Axes: the Earth's pole (third row of the J2000 to ITRF93 rotation), X on the pole's equator, Y completes.
    let pole: Vector3<f64> = rot.row(2).transpose();
    let x0 = (Vector3::x() - pole * pole.x).normalize();
    let y0 = pole.cross(&x0);
    let (a, i, mu) = (6.9e6, 51.6_f64.to_radians(), e.gm(399).expect("GM"));
    let vc = (mu / a).sqrt();
    let state = CartesianState {
        epoch: Epoch::from_et_seconds(START),
        frame: FrameId::EARTH_J2000,
        position: x0 * a,
        velocity: (y0 * i.cos() + pole * i.sin()) * vc,
    };
    let forces: Vec<Box<dyn ForceModel>> = vec![
        Box::new(PointMass { mu }),
        Box::new(GravityField::new(Arc::new(inline(2, 0)), e.clone(), 3000)),
    ];
    let integrator =
        Integrator { method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 }, max_steps: 100000 };
    let end = propagate(&state, 1.0, None, &forces, &integrator, 86400.0).expect("valid");
    let node = pole.cross(&end.position.cross(&end.velocity));
    let got = node.dot(&y0).atan2(node.dot(&x0));
    let want = -1.5
        * (mu / a.powi(3)).sqrt()
        * (-5.0_f64.sqrt() * C20)
        * (RADIUS / a).powi(2)
        * i.cos()
        * 86400.0;
    assert!(got < -4.0 * PI / 180.0, "regression {got} rad");
    assert!((got - want).abs() < 2e-4 * want.abs(), "got {got}, first-order theory {want}");
}
