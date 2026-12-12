//! The arcs of `scenarios/leo-gravity.toml` against Orekit 13.1.9, five force sets: Earth point mass plus the
//! EGM2008 field to 20 x 20 (`field`), the same plus Sun and Moon point masses (`full`), `full` plus radiation pressure
//! (`srp`), plus NRLMSISE-00 drag on constant activity (`drag`), and plus both with the pinned record (`all`). The
//! fixtures are `tests/data/orekit_arc_<set>.csv`; `tests/data/orekit_arc.py` makes them and lists every model choice.
//!
//! Measured with the fixtures at equal physical instants (ADR 0043: Earth-centred arcs advance in TT; at equal ET
//! elapsed seconds the field arc was 0.5552 m off), Apsis against the fixtures at every epoch (position difference
//! in radial, along-track, cross-track; the effect is the one of the added forces, from the fixture header):
//!   field: 433 epochs, largest 0.0350 m (0.0006, 0.0346, 0.0080 largest each), end 0.0100 m; velocity 3.9e-5 m/s.
//!   full:  433 epochs, largest 0.0347 m, end 0.0098 m; velocity 3.8e-5 m/s.
//!   srp:   433 epochs, largest 0.0303 m, end 0.0074 m; velocity 3.3e-5 m/s. Effect 104 m at the end: the end
//!          difference is 0.7e-4 of it.
//!   drag:  145 epochs (1 day), largest 0.0332 m; velocity 3.8e-5 m/s. Effect 139.7 km: 2.4e-7 of it.
//!   all:   433 epochs, largest 0.0421 m; velocity 4.8e-5 m/s. Effect 446.6 km: 9.4e-8 of it.
//!
//! Attributed, `field`, `full`, `srp`: by rerunning Orekit with its ITRF replaced by SPICE's ITRF93 from the pinned
//! BPC, the Earth rotation differs by up to 14 mas (mean 7 mas) and moves the field's tesseral terms; with it removed
//! the largest difference falls to 0.0072 m. The rest is Apsis's own DOP853 error at 1e-12 (0.0035 m against a 1e-14
//! run), Orekit's integration (2 mm between its position tolerances of 1e-6 and 1e-9 m) and 3.6e-7 s between
//! hifitime's ET and Orekit's TDB. Radiation pressure leaves the difference as in `full`.
//!
//! All five sets lie within 3.5 to 4.3 cm, so what remains is common to them: the attribution above of `field`'s
//! 3.5 cm (Earth rotation, Apsis's integration, Orekit's, the ET to TDB offset). Before ADR 0034 ended steps on the
//! NRLMSISE-00 density jumps, `drag` differed by 0.315 m and `all` by 10.39 m (T-0158). Heights and the antimeridian
//! are cut in time, so a step can still cross them: ADR 0034 measured that remainder only at 300 km (up to 2.02e-8 m/s
//! a step, b12 h |da|, the millimetre floor); the antimeridian's is not measured.
//! The density differences against Orekit's model on both sides, its ITRF against ITRF93 only (3.3e-8 and 3.9e-8,
//! from the fixture headers), are 4.6 mm and 17 mm of the effect; the arcs bound their summed effect to the figures
//! above. The air velocity is 0.1 mm and 0.4 mm. Shifting Apsis's epoch by 1 s moves the end 2.2 m (`drag`) and 3.6 m
//! (`all`).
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
// Position, m: 2.3 times the largest measured difference of the five sets, 0.0432. The size of what it must catch:
// Earth's own GM in the central term moves the arc 20 m a day, zero-tide C20 9 m, EME2000 for J2000 0.15 m, a field
// turned by the transposed matrix 16 km, no field or no Sun and Moon kilometres and 256 m; no radiation pressure 278 m,
// Cr 1.0 for 1.3 64 m; in `drag` no drag 139.7 km, Cd 2.21 for 2.2 643 m, F10.7 151 for 150 392 m, ap 16 for 15
// 815 m, a second in the epoch 2.2 m; in `all` Cd 2.21 for 2.2 2052 m, the record replaced by constants of 150, 150, 15
// 224.7 km.
const POSITION_M: f64 = 0.1;
// Velocity, m/s: 2.5 times the largest measured difference of the five sets, 4.89e-5.
const VELOCITY_M_S: f64 = 1.2e-4;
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
    let mut run = Run::new(s.plan.clone(), &s.forces, &[], &[]).expect("run starts");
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
    assert_matches(&got, &want, (POSITION_M, VELOCITY_M_S));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008, space_weather"]
fn radiation_pressure_and_drag_arc_matches_orekit_over_three_days_of_the_record() {
    let orbit = "semi_major_axis_m = 6778000.0, eccentricity = 0.001";
    let keys = format!("{}{DRAG_KEYS}", SRP.1);
    let got = with(&[SRP.0, RECORD_DRAG], &keys, &[(ORBIT, orbit), ("2025-06-01", "2024-05-09")]);
    let want = fixture(include_str!("data/orekit_arc_all.csv"));
    assert_matches(&got, &want, (POSITION_M, VELOCITY_M_S));
}
