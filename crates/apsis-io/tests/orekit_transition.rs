//! The state-transition matrix (ADR 0036) on the `drag` arc of `orekit_arc.rs` (6678 km, e 0.001, one day,
//! NRLMSISE-00 on constant activity 150, 150, 15) against differenced Apsis runs and against Orekit 13.1.9's
//! `MatricesHarvester` (`tests/data/orekit_transition_drag.csv`, every 2 h, made by `tests/data/orekit_arc.py`).
//! Each comparison is of each 3 x 3 block's largest difference over its largest entry in the reference.
//!
//! Trust in the references: Orekit's harvester agrees with its own runs differenced at 10 m and 1e-2 m/s to 2.4e-6
//! to 3.2e-6 of each block at 24 h (fixture header); Apsis's runs differenced at 10 m and at 30 m agree with each
//! other to 1.4e-6 to 1.7e-6 and with Orekit's matrix to 4.8e-6 and 3.4e-6 (T-0189): the two tools' flows agree.
//!
//! What the tests catch (T-0189): the orbit (293 to 320 km) crosses NRLMSISE-00's 2.8e-4 density jump at 300 km
//! twice a revolution, and steps end on it (ADR 0034). Drag partials whose 42 m central stencil differences across
//! it give 1.38e-4 against the differenced runs and 1.42e-4 against Orekit at 24 h, growing as t^2. Differenced from
//! the state's side (ADR 0036 as amended; one-sided, second order, 42 m), they give 4.7e-6 and 2.3e-7: the jump term
//! ADR 0036 omits and the density's curvature over 42 m are under the differencing noise.
//!
//! Tests that read datasets are `#[ignore]`d: the gate runs them when every dataset is cached.

use apsis_core::force::{ForceModel, Segment};
use apsis_core::propagator::{Checkpoint, Integrator, Propagator};
use apsis_io::scenario::{Format, parse};
use nalgebra::{Matrix6, Vector6};

const SCENARIO: &str = include_str!("../../../scenarios/leo-gravity.toml");
const DAY: f64 = 86400.0;
// About twice the 4.7e-6 measured with partials from the state's side: the differences' noise (module doc).
const AGAINST_RUNS: f64 = 1e-5;
// ADR 0036's figure: 4 times the 2.3e-7 measured with partials from the state's side (module doc).
const AGAINST_OREKIT: f64 = 1e-6;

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
        inertia: None,
        flight: None,
    };
    let (i, y) = (config.integrator, state.orbit.to_vector());
    Arc { s: segment, forces: s.forces.swap_remove(0), i, y }
}

impl Arc {
    fn start(&self, y: Vector6<f64>, matrix: bool) -> Propagator<'_> {
        let at =
            Checkpoint { t: 0.0, y, h: 0.0, phi: matrix.then(Matrix6::identity), attitude: None };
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
fn drag_arc_matrix_matches_differenced_runs() {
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
fn drag_arc_matrix_matches_orekit_every_two_hours() {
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
