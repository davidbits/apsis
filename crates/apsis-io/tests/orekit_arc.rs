//! The arcs of `scenarios/leo-gravity.toml` against Orekit 13.1.9, five force sets: Earth point mass plus the
//! EGM2008 field to 20 x 20 (`field`), the same plus Sun and Moon point masses (`full`), `full` plus radiation pressure
//! (`srp`), plus NRLMSISE-00 drag on constant activity (`drag`), and plus both with the pinned record (`all`). The
//! fixtures are `tests/data/orekit_arc_<set>.csv`; `tests/data/orekit_arc.py` makes them and lists every model choice.
//!
//! Measured, Apsis against the fixtures at every epoch (position difference in radial, along-track, cross-track; the
//! effect is the one of the added forces, from the fixture header):
//!   field: 433 epochs, largest 0.0350 m (0.0006, 0.0346, 0.0080 largest each), end 0.0100 m; velocity 3.9e-5 m/s.
//!   full:  433 epochs, largest 0.0356 m (0.0006, 0.0352, 0.0080 largest each), end 0.0105 m; velocity 3.9e-5 m/s.
//!   srp:   433 epochs, largest 0.0355 m (0.0006, 0.0352, 0.0080), end 0.0101 m (0.0000, 0.0070, 0.0074); velocity
//!          3.9e-5 m/s. Effect 104 m at the end: the end difference is 1.0e-4 of it.
//!   drag:  145 epochs (1 day), largest and end 0.315 m (0.0057, 0.315, 0.0042; end 0.0008, 0.315, 0.0004); velocity
//!          3.6e-4 m/s. Effect 139.7 km: 2.3e-6 of it.
//!   all:   433 epochs, largest and end 10.39 m (0.057, 10.39, 0.0103; end 0.035, 10.39, 0.0024); velocity 1.2e-2 m/s.
//!          Effect 446.6 km: 2.3e-5 of it.
//!
//! Attributed, `field`, `full`, `srp`: by rerunning Orekit with its ITRF replaced by SPICE's ITRF93 from the pinned
//! BPC, the Earth rotation differs by up to 14 mas (mean 7 mas) and moves the field's tesseral terms; with it removed
//! the largest difference falls to 0.0072 m. The rest is Apsis's own DOP853 error at 1e-12 (0.0035 m against a 1e-14
//! run), Orekit's integration (2 mm between its position tolerances of 1e-6 and 1e-9 m) and 3.6e-7 s between
//! hifitime's ET and Orekit's TDB. Radiation pressure leaves the difference as in `full`.
//!
//! Attributed, `drag`, `all`: Apsis's own DOP853 error at 1e-12, from stepping across jumps in the NRLMSISE-00
//! density: the model's 300 km step in `drag` (2.8e-4, crossed every revolution), the record's 3-hour and UTC-midnight
//! steps in `all`. Largest position difference from the fixture, m, by rtol = atol of Apsis's integrator:
//!   rtol = atol   1e-11   1e-12   1e-13   1e-14
//!   drag          0.317   0.315   0.076   0.033
//!   all           4.97    10.39   0.319   0.091
//! `all` is not monotone, so not truncation error; `drag` falls at every step but is flat from 1e-11 to 1e-12 (0.317 to
//! 0.315). Orekit's own error is 3 mm. What the headers measured is small:
//! the 3.3e-8 and 3.9e-8 density differences are Orekit's model on both sides, its ITRF against ITRF93 only, not
//! Apsis's density against Orekit's, 4.6 mm and 17 mm of the effect; the air velocity 0.1 mm and 0.4 mm; the 8.2 mas
//! rotation 0.1 m as in `full`. Not the epoch: shifting Apsis's by 1 s moves the end 2.2 m (`drag`) and 3.6 m (`all`).
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_io::scenario::{Format, parse};
use apsis_sim::run::Run;
use nalgebra::Vector3;

const SCENARIO: &str = include_str!("../../../scenarios/leo-gravity.toml");
const SUN_MOON: &str = ", { third_body = 10 }, { third_body = 301 }";
const SPACECRAFT: &str = "propellant_mass_kg = 0.0";
const ORBIT: &str = "semi_major_axis_m = 6878000.0, eccentricity = 0.01";
const SRP: (&str, &str) =
    ("\"solar_radiation\"", "\nradiation_coefficient = 1.3\nradiation_area_m2 = 20.0");
const DRAG_KEYS: &str = "\ndrag_coefficient = 2.2\ndrag_area_m2 = 4.0";
const CONSTANT_DRAG: &str =
    "{ drag = { model = \"nrlmsise00\", f107 = 150.0, f107_average = 150.0, ap = 15.0 } }";
const RECORD_DRAG: &str = "{ drag = { model = \"nrlmsise00\" } }";
// Position, m: 2.9 times the largest measured difference, 0.0356. The size of what it must catch: Earth's own GM in
// the central term moves the arc 20 m a day, zero-tide C20 9 m, EME2000 for J2000 0.15 m, a field turned by the
// transposed matrix 16 km, no field or no Sun and Moon kilometres and 256 m; no radiation pressure 278 m, Cr 1.0 for
// 1.3 64 m.
const POSITION_M: f64 = 0.1;
// Velocity, m/s: 3.0 times the largest measured difference, 3.95e-5.
const VELOCITY_M_S: f64 = 1.2e-4;
// `drag`, m and m/s: 3.2 and 3.3 times the measured 0.315 and 3.65e-4; the margin covers Apsis's DOP853 error at
// 1e-12 across the density steps (table above), which ADR 0034 (edges at those jumps) will tighten.
// It must catch: no drag 140 km, Cd 2.0 for 2.2 12.8 km, F10.7
// 151 for 150 392 m, ap 16 for 15 815 m, a second more or less in the epoch 2.2 m.
const DRAG_POSITION_M: f64 = 1.0;
const DRAG_VELOCITY_M_S: f64 = 1.2e-3;
// `all`, m and m/s: 2.9 and 3.0 times the measured 10.39 and 1.18e-2; the margin covers the same integration error
// (table above), which ADR 0034 will tighten.
// It must catch: no drag 447 km, no radiation pressure 182 m, Cd 2.0 for 2.2 41 km,
// the record replaced by constants of 150, 150, 15 225 km or 200, 170, 15 126 km.
const ALL_POSITION_M: f64 = 30.0;
const ALL_VELOCITY_M_S: f64 = 3.5e-2;
// ET, s: 2.8 times the measured 3.6e-7 between hifitime's ET and Orekit's TDB (7.2e-7 in `all`, 7 ulps of an ET in
// 2024); a leap second is 1.
const EPOCH_S: f64 = 1e-6;

/// `[ET s, position m, velocity m/s]` rows of a fixture, comments and header skipped.
fn fixture(csv: &str) -> Vec<[f64; 7]> {
    let numbers = |l: &str| -> [f64; 7] {
        l.split(',')
            .map(|x| x.parse().expect("number"))
            .collect::<Vec<_>>()
            .try_into()
            .expect("7 columns")
    };
    csv.lines().filter(|l| !l.starts_with(['#', 'e'])).map(numbers).collect()
}

/// The scenario run without detectors, sampled every 600 s, after each `(from, to)` edit of its text.
fn apsis(edits: &[(&str, &str)]) -> Vec<[f64; 7]> {
    let mut text = SCENARIO.replace("output_step_s = 60.0", "output_step_s = 600.0");
    for (from, to) in edits {
        assert!(text.contains(from), "{from}");
        text = text.replace(from, to);
    }
    let s = parse(&text, Format::Toml).expect("scenario parses");
    let mut run = Run::new(s.plan.clone(), &s.forces, &[]).expect("run starts");
    let mut rows = vec![];
    while let Some(w) = run.next_sample().expect("steps") {
        let o = &w.spacecraft[0].orbit;
        let (p, v) = (o.position, o.velocity);
        rows.push([o.epoch.to_et_duration().to_seconds(), p.x, p.y, p.z, v.x, v.y, v.z]);
    }
    rows
}

/// The scenario with `forces` added to its Sun and Moon, `keys` to its spacecraft, then the `edits`.
fn with(forces: &[&str], keys: &str, edits: &[(&str, &str)]) -> Vec<[f64; 7]> {
    let forces = forces.iter().fold(SUN_MOON.to_string(), |s, f| format!("{s}, {f}"));
    let spacecraft = format!("{SPACECRAFT}{keys}");
    let added: &[(&str, &str)] = &[(SUN_MOON, &forces), (SPACECRAFT, &spacecraft)];
    apsis(&[added, edits].concat())
}

fn assert_matches(got: &[[f64; 7]], want: &[[f64; 7]], (position_m, velocity_m_s): (f64, f64)) {
    assert_eq!(got.len(), want.len(), "samples");
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        let diff = |from| {
            (Vector3::from_row_slice(&g[from..from + 3])
                - Vector3::from_row_slice(&w[from..from + 3]))
            .norm()
        };
        assert!((g[0] - w[0]).abs() < EPOCH_S, "sample {k}: epochs differ by {} s", g[0] - w[0]);
        assert!(diff(1) < position_m, "sample {k}: position differs by {} m", diff(1));
        assert!(diff(4) < velocity_m_s, "sample {k}: velocity differs by {} m/s", diff(4));
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn field_arc_matches_orekit_over_three_days() {
    let want = fixture(include_str!("data/orekit_arc_field.csv"));
    assert_matches(&apsis(&[(SUN_MOON, "")]), &want, (POSITION_M, VELOCITY_M_S));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn full_arc_matches_orekit_over_three_days() {
    let want = fixture(include_str!("data/orekit_arc_full.csv"));
    assert_matches(&apsis(&[]), &want, (POSITION_M, VELOCITY_M_S));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn radiation_pressure_arc_matches_orekit_over_three_days() {
    let want = fixture(include_str!("data/orekit_arc_srp.csv"));
    assert_matches(&with(&[SRP.0], SRP.1, &[]), &want, (POSITION_M, VELOCITY_M_S));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn drag_arc_matches_orekit_over_one_day() {
    let orbit = "semi_major_axis_m = 6678000.0, eccentricity = 0.001";
    let got = with(&[CONSTANT_DRAG], DRAG_KEYS, &[(ORBIT, orbit), ("259200.0", "86400.0")]);
    let want = fixture(include_str!("data/orekit_arc_drag.csv"));
    assert_matches(&got, &want, (DRAG_POSITION_M, DRAG_VELOCITY_M_S));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008, space_weather"]
fn radiation_pressure_and_drag_arc_matches_orekit_over_three_days_of_the_record() {
    let orbit = "semi_major_axis_m = 6778000.0, eccentricity = 0.001";
    let keys = format!("{}{DRAG_KEYS}", SRP.1);
    let got = with(&[SRP.0, RECORD_DRAG], &keys, &[(ORBIT, orbit), ("2025-06-01", "2024-05-09")]);
    let want = fixture(include_str!("data/orekit_arc_all.csv"));
    assert_matches(&got, &want, (ALL_POSITION_M, ALL_VELOCITY_M_S));
}
