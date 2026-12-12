//! The state-transition matrix (ADR 0036) on the `drag` arc of `orekit_arc.rs` (6678 km, e 0.001, one day,
//! NRLMSISE-00 on constant activity 150, 150, 15) against differenced Apsis runs and against Orekit 13.1.9's
//! `MatricesHarvester` (`tests/data/orekit_transition_drag.csv`, every 2 h, made by `tests/data/orekit_arc.py`).
//! Each comparison is of each 3 x 3 block's largest difference over its largest entry in the reference.
//!
//! Measured (T-0189), at 24 h unless stated:
//!   Phi against 12 Apsis runs differenced at 10 m and 1e-2 m/s: 1.38e-4 (30 m: 1.39e-4, 100 m: 1.41e-4).
//!   Those runs against Orekit's matrix: 4.8e-6 (30 m: 3.4e-6), against each other 1.4e-6 to 3.7e-6: the two
//!   tools' flows agree, so Phi is what differs.
//!   Phi against Orekit's matrix: 1.5e-6 at 2 h, 1.1e-5 at 6 h, 3.9e-5 at 12 h, 1.42e-4 at 24 h, all four blocks.
//!
//! Cause: the drag partials' central difference (42 m) straddles NRLMSISE-00's 2.8e-4 density jump at 300 km
//! geodetic, which this orbit (293 to 320 km) crosses twice a revolution. Steps end on the jump (ADR 0034), so the
//! last stage of the step before it and the first of the step after sit on it, and each crossing adds the jump over
//! 84 m to da/dr in every position column. The error goes as 1/h: drag partials at h times 1e-3, 1e-2, 0.1, 1, 3,
//! 10 give 0.159, 1.5e-2, 1.5e-3, 1.38e-4, 4.3e-5, 1.4e-5 against the differenced runs. Moved off the jump (15 km
//! higher, crossing only 320 km), Phi matches its runs to 5.6e-8. Partials from the side of the jump without it
//! (second-order one-sided, 42 m) match Orekit's matrix to 2.3e-7 and the differenced runs to 4.7e-6: the jump term
//! ADR 0036 omits is under 5e-6 here, and the density's curvature over 42 m is smaller still.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::force::{ForceModel, Segment};
use apsis_core::propagator::{Checkpoint, Integrator, Propagator};
use apsis_io::scenario::{Format, parse};
use nalgebra::{Matrix6, Vector6};

const SCENARIO: &str = include_str!("../../../scenarios/leo-gravity.toml");
const DAY: f64 = 86400.0;
// Twice the measured 1.38e-4, the straddled jump (module doc).
const AGAINST_RUNS: f64 = 2.8e-4;
// Twice the measured 1.42e-4 at 24 h, the straddled jump (module doc).
const AGAINST_OREKIT: f64 = 2.9e-4;

struct Arc {
    s: Segment,
    forces: Vec<Box<dyn ForceModel>>,
    i: Integrator,
    y: Vector6<f64>,
}

/// The `drag` arc of `orekit_arc.rs`.
fn drag_arc() -> Arc {
    let drag =
        "{ drag = { model = \"nrlmsise00\", f107 = 150.0, f107_average = 150.0, ap = 15.0 } }";
    let text = SCENARIO
        .replace("{ third_body = 301 }", &format!("{{ third_body = 301 }}, {drag}"))
        .replace(
            "propellant_mass_kg = 0.0",
            "propellant_mass_kg = 0.0\ndrag_coefficient = 2.2\ndrag_area_m2 = 4.0",
        )
        .replace(
            "semi_major_axis_m = 6878000.0, eccentricity = 0.01",
            "semi_major_axis_m = 6678000.0, eccentricity = 0.001",
        );
    let mut s = parse(&text, Format::Toml).expect("scenario parses");
    let (config, state) = (&s.plan.world.config()[0], &s.plan.world.state().spacecraft[0]);
    let segment = Segment {
        epoch: state.orbit.epoch,
        frame: state.orbit.frame,
        mass: config.dry_mass + state.propellant_mass,
        thrust: None,
        drag: config.drag,
        radiation: config.radiation,
    };
    let (i, y) = (config.integrator, state.orbit.to_vector());
    Arc { s: segment, forces: s.forces.swap_remove(0), i, y }
}

impl Arc {
    fn start(&self, y: Vector6<f64>, matrix: bool) -> Propagator<'_> {
        let at = Checkpoint { t: 0.0, y, h: 0.0, phi: matrix.then(Matrix6::identity) };
        Propagator::restore(self.s, &self.forces, &self.i, DAY, at).expect("valid")
    }

    fn end(&self, y: Vector6<f64>, matrix: bool) -> Checkpoint {
        let mut p = self.start(y, matrix);
        while !p.step().expect("steps") {}
        p.checkpoint()
    }
}

/// The largest difference in each 3 x 3 block is at most `tol` of the block's largest entry in `want`.
fn assert_close(got: &Matrix6<f64>, want: &Matrix6<f64>, tol: f64, what: &str) {
    for (r, c) in [(0, 0), (0, 3), (3, 0), (3, 3)] {
        let block = |m: &Matrix6<f64>| m.fixed_view::<3, 3>(r, c).into_owned();
        let error = (block(got) - block(want)).amax() / block(want).amax();
        assert!(error <= tol, "{what}: block ({r}, {c}) {error:e} against {tol:e}");
    }
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn drag_arc_matrix_matches_differenced_runs_to_the_straddled_jump() {
    let arc = drag_arc();
    let differenced = Matrix6::from_columns(&[0, 1, 2, 3, 4, 5].map(|j| {
        let (mut up, mut down, d) = (arc.y, arc.y, if j < 3 { 10.0 } else { 1e-2 });
        (up[j], down[j]) = (arc.y[j] + d, arc.y[j] - d);
        (arc.end(up, false).y - arc.end(down, false).y) / (up[j] - down[j])
    }));
    let phi = arc.end(arc.y, true).phi.expect("integrated");
    assert_close(&phi, &differenced, AGAINST_RUNS, "differenced runs");
}

#[test]
#[ignore = "dataset: de440s, gm_de440, pck00011, earth_bpc, egm2008"]
fn drag_arc_matrix_matches_orekit_to_the_straddled_jump_every_two_hours() {
    let csv = include_str!("data/orekit_transition_drag.csv");
    let rows: Vec<Vec<f64>> = csv
        .lines()
        .filter(|l| !l.starts_with(['#', 't']))
        .map(|l| l.split(',').map(|x| x.parse().expect("number")).collect())
        .collect();
    assert_eq!(rows.len(), 13, "a row every 2 h over a day");
    let want = |row: &[f64]| Matrix6::from_row_slice(&row[7..]);
    let arc = drag_arc();
    let mut p = arc.start(arc.y, true);
    assert_eq!(p.checkpoint().phi, Some(want(&rows[0])), "t = 0");
    for row in &rows[1..] {
        while p.checkpoint().t < row[0] {
            p.step().expect("steps");
        }
        let got = p.transition(row[0]).expect("inside the step").expect("integrated");
        assert_close(&got, &want(row), AGAINST_OREKIT, &format!("{} s", row[0]));
    }
}
