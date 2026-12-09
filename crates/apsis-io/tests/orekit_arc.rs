//! The 3-day LEO arc of `scenarios/leo-gravity.toml` against Orekit 13.1.9, two force sets: Earth point mass plus the
//! EGM2008 field to 20 x 20 (`field`), and the same plus Sun and Moon point masses (`full`). The fixtures are
//! `tests/data/orekit_arc_<set>.csv`; `tests/data/orekit_arc.py` makes them and lists every model choice.
//!
//! Measured, Apsis against the fixtures at all 433 epochs (position difference in radial, along-track, cross-track):
//!   field: largest 0.0350 m (0.0006, 0.0346, 0.0080 largest each), end 0.0100 m; velocity largest 3.9e-5 m/s.
//!   full:  largest 0.0356 m (0.0006, 0.0352, 0.0080 largest each), end 0.0105 m; velocity largest 3.9e-5 m/s.
//! Attributed, by rerunning Orekit with its ITRF replaced by SPICE's ITRF93 from the pinned BPC: the Earth rotation
//! differs by up to 14 mas (mean 7 mas) and moves the field's tesseral terms; with it removed the largest difference
//! falls to 0.0072 m. The rest is Apsis's own DOP853 error at 1e-12 (0.0035 m against a 1e-14 run), Orekit's
//! integration (2 mm between its position tolerances of 1e-6 and 1e-9 m) and 3.6e-7 s between hifitime's ET and
//! Orekit's TDB.
//! No term grows with time: the along-track difference oscillates once a day, the signature of the rotation.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_io::scenario::{Format, parse};
use apsis_sim::run::Run;
use nalgebra::Vector3;

const SCENARIO: &str = include_str!("../../../scenarios/leo-gravity.toml");
const SUN_MOON: &str = ", { third_body = 10 }, { third_body = 301 }";
// Position, m: 2.9 times the largest measured difference, 0.0356. The size of what it must catch: Earth's own GM in
// the central term moves the arc 20 m a day, zero-tide C20 9 m, EME2000 for J2000 0.15 m, a field turned by the
// transposed matrix 16 km, no field or no Sun and Moon kilometres and 256 m.
const POSITION_M: f64 = 0.1;
// Velocity, m/s: 3.0 times the largest measured difference, 3.95e-5.
const VELOCITY_M_S: f64 = 1.2e-4;
// ET, s: 2.8 times the measured 3.6e-7 between hifitime's ET and Orekit's TDB; a leap second is 1.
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

/// The scenario without detectors, sampled every 600 s, with `SUN_MOON` removed from its forces if `field_only`.
fn apsis(field_only: bool) -> Vec<[f64; 7]> {
    let text = SCENARIO.lines().filter(|l| !l.contains("eclipse")).collect::<Vec<_>>().join("\n");
    assert!(text.contains("output_step_s = 60.0") && text.contains(SUN_MOON));
    let text = text.replace("output_step_s = 60.0", "output_step_s = 600.0");
    let text = if field_only { text.replace(SUN_MOON, "") } else { text };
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

fn assert_matches(got: &[[f64; 7]], want: &[[f64; 7]]) {
    assert_eq!(got.len(), want.len(), "samples");
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        let diff = |from| {
            (Vector3::from_row_slice(&g[from..from + 3])
                - Vector3::from_row_slice(&w[from..from + 3]))
            .norm()
        };
        assert!((g[0] - w[0]).abs() < EPOCH_S, "sample {k}: epochs differ by {} s", g[0] - w[0]);
        assert!(diff(1) < POSITION_M, "sample {k}: position differs by {} m", diff(1));
        assert!(diff(4) < VELOCITY_M_S, "sample {k}: velocity differs by {} m/s", diff(4));
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn field_arc_matches_orekit_over_three_days() {
    assert_matches(&apsis(true), &fixture(include_str!("data/orekit_arc_field.csv")));
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn full_arc_matches_orekit_over_three_days() {
    assert_matches(&apsis(false), &fixture(include_str!("data/orekit_arc_full.csv")));
}
