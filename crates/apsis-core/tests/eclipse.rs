//! Eclipse detection (ADR 0018) against CSPICE `gfoclt` and mpmath; data from `data/eclipse_reference.py`.

use apsis_core::ephemeris::{Ephemeris, EphemerisError};
use apsis_core::event::{Discs, Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::propagator::{EventFunction, Integrator, Method, Propagator};
use apsis_core::{frame::FrameId, state::CartesianState};
use hifitime::Epoch;
use nalgebra::{Vector3, Vector6};
use std::{env, path::Path, sync::Arc};

const EPOCH: f64 = 795700800.0;
const EARTH: FrameId = FrameId { centre: 399, orientation: 1 };
const LEO: [f64; 6] = [6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389];
const GEO: [f64; 6] = [42164169.6, 0.0, 0.0, 0.0, 3074.6600761238974, 0.0];
/// The reference is trusted to 1e-5 s (ADR 0018: `gfstol` 1e-9 s, SPK 6e-7 m, apparent Sun 0.12 mm, 1.4e-10 rad
/// against s(t - tau)). The prototype differed from it by at most 3.9e-7 s (LEO) and 4.4e-6 s (GEO), inside that,
/// so a smaller bound would test the reference. The errors to catch are 0.08 s (geometric Sun) and 0.133 s (LT).
const TOL: f64 = 1e-5;

fn ephemeris() -> Arc<Ephemeris> {
    let var =
        |d| env::var(format!("APSIS_DATASET_{d}")).expect("dataset unset: run through the gate");
    let [spk, gm, pck] = ["DE440S", "GM_DE440", "PCK00011"].map(var);
    let kernels = Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), Path::new(&pck));
    Arc::new(kernels.expect("kernels load"))
}

fn eclipse(e: &Arc<Ephemeris>, shadow: Shadow) -> Eclipse {
    Eclipse::new(e.clone(), 399, shadow).expect("radius known")
}

fn segment(epoch: f64, frame: FrameId) -> Segment {
    Segment {
        epoch: Epoch::from_et_seconds(epoch),
        frame,
        mass: 1.0,
        thrust: None,
        drag: None,
        radiation: None,
        inertia: None,
        flight: None,
    }
}

/// Data rows of a reference CSV: comment and column-header lines dropped.
fn rows(csv: &str) -> Vec<Vec<&str>> {
    csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(|l| l.split(',').collect()).collect()
}

/// Fixture times, s after `EPOCH`, of the entries and exits of `shadow` for `case` and `sun`, in time order,
/// with whether it is an exit: the shadow function falls into the shadow and rises out of it.
fn fixture(case: &str, sun: &str, shadow: &str) -> Vec<(f64, bool)> {
    let all = rows(include_str!("data/eclipse_events.csv"));
    let rows: Vec<_> = all.iter().filter(|r| r[..3] == [case, sun, shadow]).collect();
    assert!(rows.iter().enumerate().all(|(i, r)| r[3] == ["entry", "exit"][i % 2]));
    rows.iter().map(|r| (r[4].parse().expect("number"), r[3] == "exit")).collect()
}

/// Calls `f` after every accepted step of 24 h of point-mass Earth gravity from `y` at `epoch`.
fn walk(e: &Ephemeris, y: [f64; 6], epoch: f64, mut f: impl FnMut(&mut Propagator<'_>)) {
    let forces: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })];
    let method = Method::Dop853 { rtol: 1e-13, atol: 1e-13 };
    let integrator = Integrator { method, max_steps: 100000 };
    let s = CartesianState {
        epoch: Epoch::from_et_seconds(epoch),
        frame: EARTH,
        position: Vector3::new(y[0], y[1], y[2]),
        velocity: Vector3::new(y[3], y[4], y[5]),
    };
    let mut p = Propagator::new(&s, 1.0, None, &forces, &integrator, 86400.0).expect("valid");
    while !p.step().expect("valid") {
        f(&mut p);
    }
}

/// The umbra and penumbra times located after every accepted step, and the longest step. Each step holds at
/// most one sign change of either function (passes of 2137 s and longer, steps of at most 1363 s): no restart.
fn locate_day(y: [f64; 6]) -> ([Vec<(f64, bool)>; 2], f64) {
    let e = ephemeris();
    let shadows = [Shadow::Umbra, Shadow::Penumbra].map(|s| eclipse(&e, s));
    let (mut found, mut last, mut widest) = ([Vec::new(), Vec::new()], 0.0, 0.0_f64);
    walk(&e, y, EPOCH, |p| {
        let t = p.checkpoint().t;
        (widest, last) = (widest.max(t - last), t);
        for (g, out) in shadows.iter().zip(&mut found) {
            out.extend(p.locate(g).expect("valid"));
        }
    });
    (found, widest)
}

fn assert_times(got: &[(f64, bool)], case: &str, shadow: &str) {
    let want = fixture(case, "apparent", shadow);
    assert_eq!(got.len(), want.len(), "got {got:?}, want {want:?}");
    for (g, w) in got.iter().zip(&want) {
        assert!(
            (g.0 - w.0).abs() < TOL,
            "{case} {shadow}: located {g:?}, gfoclt {w:?}, tolerance {TOL}"
        );
        assert_eq!(g.1, w.1, "{case} {shadow}: direction at {}", g.0);
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn leo_umbra_and_penumbra_times_match_gfoclt() {
    let ([umbra, penumbra], _) = locate_day(LEO);
    assert_eq!(umbra.len() + penumbra.len(), 60);
    assert_times(&umbra, "leo", "umbra");
    assert_times(&penumbra, "leo", "penumbra");
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_equinox_eclipse_times_match_gfoclt_with_steps_longer_than_max_check() {
    let ([umbra, penumbra], widest) = locate_day(GEO);
    assert!(widest > 60.0, "largest step {widest} s, so max_check does not decide the result");
    assert_eq!(umbra.len() + penumbra.len(), 4);
    assert_times(&umbra, "geo", "umbra");
    assert_times(&penumbra, "geo", "penumbra");
}

#[test]
#[ignore = "dataset: de440s"]
fn geo_umbra_entry_is_the_apparent_sun_not_the_geometric_one() {
    let ([umbra, _], _) = locate_day(GEO);
    let geometric = fixture("geo", "geometric", "umbra")[0].0;
    // ADR 0018: a geometric Sun moves the GEO umbra boundary by 1.26 s; the fixture's is 1.2515 s.
    assert!((geometric - umbra[0].0 - 1.26).abs() < 0.05, "{} against {geometric}", umbra[0].0);
}

#[test]
#[ignore = "dataset: de440s"]
fn values_in_a_frame_centred_off_the_earth_equal_the_earth_centred_ones() {
    let e = ephemeris();
    let mut steps = Vec::new();
    walk(&e, LEO, EPOCH, |p| steps.push(p.checkpoint()));
    for shadow in [Shadow::Umbra, Shadow::Penumbra] {
        let g = eclipse(&e, shadow);
        for c in (0..20).map(|i| &steps[i * steps.len() / 20]) {
            let want = g.value(&segment(EPOCH, EARTH), c.t, &c.y);
            let from = CartesianState {
                epoch: Epoch::from_et_seconds(EPOCH + c.t),
                frame: EARTH,
                position: c.y.fixed_rows::<3>(0).into(),
                velocity: c.y.fixed_rows::<3>(3).into(),
            };
            for centre in [301, 3] {
                let frame = FrameId { centre, orientation: 1 };
                let moved = e.transform(&from, frame).expect("covered");
                let got = g.value(&segment(EPOCH, frame), c.t, &moved.to_vector());
                assert!((got - want).abs() < 1e-9, "centre {centre}, t {}: {got}, {want}", c.t);
            }
        }
    }
}

#[test]
#[ignore = "dataset: de440s"]
fn a_body_without_radii_is_rejected_and_max_check_is_sixty_seconds() {
    let e = ephemeris();
    assert!(matches!(Eclipse::new(e.clone(), 3, Shadow::Umbra), Err(EphemerisError::NoRadius(3))));
    assert_eq!(eclipse(&e, Shadow::Penumbra).max_check().to_bits(), 60.0_f64.to_bits());
}

#[test]
#[ignore = "dataset: de440s"]
fn outside_the_kernel_coverage_the_value_is_nan_and_no_event_is_located() {
    // 1e10 s after J2000 is the year 2317; de440s ends in 2150.
    let (e, far) = (ephemeris(), 1e10);
    let shadows = [Shadow::Umbra, Shadow::Penumbra].map(|s| eclipse(&e, s));
    assert!(
        shadows.iter().all(|g| g.value(&segment(far, EARTH), 0.0, &Vector6::from(LEO)).is_nan())
    );
    walk(&e, LEO, far, |p| {
        for g in &shadows {
            assert_eq!(p.locate(g).expect("valid"), []);
        }
    });
}

/// `(region, discs, fraction)` per `eclipse_discs.csv` row; the region is classified in 30 digits.
fn disc_rows() -> Vec<(String, Discs, f64)> {
    let num = |s: &str| s.parse::<f64>().expect("number");
    let disc = |r: &[&str]| Discs { sun: num(r[2]), body: num(r[3]), separation: num(r[4]) };
    rows(include_str!("data/eclipse_discs.csv"))
        .iter()
        .map(|r| (r[1].to_string(), disc(r), num(r[5])))
        .collect()
}

#[test]
fn shadow_fraction_matches_the_overlap_area_across_the_penumbra() {
    let penumbra: Vec<_> = disc_rows().into_iter().filter(|r| r.0 == "penumbra").collect();
    assert!(penumbra.len() >= 50, "{} points", penumbra.len());
    // ADR 0018 measured 2.2e-14 for this form (the acos form is 1.8e-4 off): 1e-13 is the contract's bound.
    for (_, d, want) in penumbra {
        let got = d.shadow_fraction();
        assert!((got - want).abs() < 1e-13, "c {}: {got} against {want}", d.separation);
    }
}

#[test]
fn shadow_fraction_is_exactly_zero_in_light_and_one_in_the_umbra_and_the_cones_change_sign() {
    for (region, d, want) in
        disc_rows().into_iter().filter(|r| ["light", "umbra"].contains(&r.0.as_str()))
    {
        assert_eq!(d.shadow_fraction().to_bits(), want.to_bits(), "{region}, c {}", d.separation);
    }
    for (region, d, _) in disc_rows() {
        assert_eq!(d.penumbra() < 0.0, region != "light", "{region}, c {}", d.separation);
        assert_eq!(d.umbra() < 0.0, region == "umbra", "{region}, c {}", d.separation);
    }
}

#[test]
fn an_annular_eclipse_covers_the_area_ratio_and_just_outside_it_less() {
    // The body's disc inside the Sun's covers b^2 / a^2 of it (ADR 0018 amendment: the geometric answer); no umbra.
    for (region, d, want) in disc_rows().into_iter().filter(|r| r.1.body < r.1.sun) {
        let (got, ratio) = (d.shadow_fraction(), d.body * d.body / (d.sun * d.sun));
        assert!(d.umbra() > 0.0, "{region}, c {}", d.separation);
        if region == "annular" {
            approx::assert_relative_eq!(got, want, max_relative = 1e-15);
        } else {
            assert!(got < ratio, "c {}: {got} against {ratio}", d.separation);
        }
    }
}
