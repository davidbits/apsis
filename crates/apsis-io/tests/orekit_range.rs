//! `apsis_core::filter::range` against Orekit 13.1.9's two-way `Range` (ADR 0045 test b), on the benchmark orbit
//! from Turin every 60 s above 5 deg for a day (`tests/data/orekit_range.csv`, made by `tests/data/orekit_range.py`).
//! Orekit's two-way value is c (tau down + tau up) / 2 with the measurement at reception, as the rows are (CSV header).
//! Spacecraft and station are both Orekit's EME2000 states, so no Earth-orientation difference enters (ADR 0026).

use apsis_core::filter::range;
use nalgebra::{RowVector6, Vector6};

// ADR 0045: three fixed-point steps leave tau^2 / 2 c < 2.1e-4 m of the exact light time.
const RANGE_M: f64 = 1e-3;
// ADR 0045: the partials of both implementations are of the same function, to rounding and the iteration depth.
const PARTIALS: f64 = 1e-4;

#[test]
fn range_and_partials_match_orekit_two_way_range() {
    let csv = include_str!("data/orekit_range.csv");
    let (mut worst_h, mut worst_pos, mut worst_vel, mut rows) = (0.0_f64, 0.0_f64, 0.0_f64, 0);
    for line in csv.lines().filter(|l| !l.starts_with('#')) {
        let x: Vec<f64> = line.split(',').skip(1).map(|f| f.parse().unwrap()).collect();
        assert_eq!(x.len(), 19, "{line}");
        let (h, big_h) =
            range(&Vector6::from_column_slice(&x[..6]), &Vector6::from_column_slice(&x[6..12]));
        let reference = RowVector6::from_column_slice(&x[13..]);
        let block = |a: usize| {
            (big_h.columns(a, 3) - reference.columns(a, 3)).norm() / reference.columns(a, 3).norm()
        };
        worst_h = worst_h.max((h - x[12]).abs());
        worst_pos = worst_pos.max(block(0));
        worst_vel = worst_vel.max(block(3));
        rows += 1;
    }
    println!("{rows} rows: h {worst_h:e} m, H position {worst_pos:e}, H velocity {worst_vel:e}");
    assert!(rows > 50);
    assert!(worst_h < RANGE_M, "h differs by {worst_h:e} m");
    assert!(
        worst_pos < PARTIALS && worst_vel < PARTIALS,
        "H differs by {worst_pos:e}, {worst_vel:e}"
    );
}
