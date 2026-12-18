//! The propagator's state-transition matrix (ADR 0036): `data/transition_reference.py`, differenced runs, invariants.

use apsis_core::atmosphere::{Atmosphere, Drag, DragArea, Exponential, Nrlmsise00, Weather};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment};
use apsis_core::frame::FrameId;
use apsis_core::gravity::{GravityField, Harmonics};
use apsis_core::maneuver::{Axes, Thrust};
use apsis_core::propagator::{Checkpoint, Integrator, Method, PropagationError, Propagator};
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use apsis_core::{space_weather::SpaceWeather, time::parse_utc};
use hifitime::Epoch;
use nalgebra::{Matrix6, Vector3, Vector6};
use std::{env, fs::File, io::BufReader, path::Path, sync::Arc};

type Forces = Vec<Box<dyn ForceModel>>;
const MU: f64 = 3.986004418e14;
const DAY: f64 = 86400.0;

fn var(name: &str) -> String {
    env::var(format!("APSIS_DATASET_{name}")).expect("dataset unset: run through the gate")
}

fn ephemeris() -> Arc<Ephemeris> {
    let [spk, gm, pck, bpc] = ["DE440S", "GM_DE440", "PCK00011", "EARTH_BPC"].map(var);
    let paths = [Path::new(&spk), Path::new(&bpc)];
    Arc::new(Ephemeris::load(&paths, Path::new(&gm), Path::new(&pck)).expect("kernels load"))
}

fn two_body() -> Forces {
    vec![Box::new(PointMass { mu: MU })]
}

fn earth(air: Option<Arc<dyn Atmosphere>>) -> Forces {
    let (e, file) = (ephemeris(), BufReader::new(File::open(var("EGM2008")).expect("opens")));
    let field = Harmonics::read_gfc(file, 8, 8).expect("reads");
    let mut forces: Forces = vec![Box::new(PointMass { mu: e.gm(399).expect("GM") })];
    forces.push(Box::new(GravityField::new(Arc::new(field), e.clone(), 3000)));
    if let Some(air) = air {
        forces.push(Box::new(Drag::new(air, e.clone())));
        forces.push(Box::new(SolarRadiation::new(e).expect("radii known")));
    }
    forces
}

fn at(y: Vector6<f64>, matrix: bool) -> Checkpoint {
    Checkpoint { t: 0.0, y, h: 0.0, phi: matrix.then(Matrix6::identity), attitude: None }
}

/// The orbit of `benches/propagation.rs`: 6878 km, 51.6 deg, 1.005 times the circular speed.
fn leo() -> Vector6<f64> {
    let (r, inclination) = (6_878e3, 51.6_f64.to_radians());
    let v = (MU / r).sqrt() * 1.005;
    Vector6::new(r, 0.0, 0.0, 0.0, v * inclination.cos(), v * inclination.sin())
}

struct Run {
    s: Segment,
    forces: Forces,
    i: Integrator,
}

impl Run {
    fn new(forces: Forces) -> Self {
        let method = Method::Dop853 { rtol: 1e-12, atol: 1e-12 };
        let s = Segment {
            epoch: Epoch::from_et_seconds(802051200.0),
            frame: FrameId::EARTH_J2000,
            mass: 1000.0,
            thrust: None,
            drag: Some(DragArea { coefficient: 2.2, area: 10.0 }),
            radiation: Some(RadiationArea { coefficient: 1.3, area: 10.0 }),
            inertia: None,
            flight: None,
        };
        Self { s, forces, i: Integrator { method, max_steps: 1_000_000 } }
    }

    fn start(&self, span: f64, at: &Checkpoint) -> Propagator<'_> {
        Propagator::restore(self.s, &self.forces, &self.i, span, *at).expect("valid")
    }

    fn end(&self, span: f64, at: &Checkpoint) -> Checkpoint {
        let mut p = self.start(span, at);
        while !p.step().expect("steps") {}
        p.checkpoint()
    }

    fn transition(&self, span: f64, y: Vector6<f64>) -> Matrix6<f64> {
        self.end(span, &at(y, true)).phi.expect("integrated")
    }

    /// Phi from 12 runs without a matrix: central differences of 1 m and 1e-3 m/s.
    fn differenced(&self, span: f64, y: Vector6<f64>) -> Matrix6<f64> {
        Matrix6::from_columns(&[0, 1, 2, 3, 4, 5].map(|j| {
            let (mut up, mut down, d) = (y, y, if j < 3 { 1.0 } else { 1e-3 });
            (up[j], down[j]) = (y[j] + d, y[j] - d);
            (self.end(span, &at(up, false)).y - self.end(span, &at(down, false)).y)
                / (up[j] - down[j])
        }))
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

fn bits(c: &Checkpoint) -> Vec<u64> {
    let phi = c.phi.iter().flat_map(|m| m.iter());
    [c.t, c.h].iter().chain(c.y.iter()).chain(phi).map(|x| x.to_bits()).collect()
}

#[test]
fn two_body_matches_the_closed_form_matrix() {
    let table = include_str!("data/transition_two_body.csv");
    let run = Run::new(two_body());
    let rows = table.lines().filter(|l| !l.starts_with('#')).skip(1);
    assert_eq!(rows.clone().count(), 2);
    for line in rows {
        let n: Vec<f64> = line.split(',').skip(1).map(|v| v.parse().expect("number")).collect();
        let got = run.transition(n[0], Vector6::from_row_slice(&n[1..7]));
        let want = Matrix6::from_row_slice(&n[7..]);
        assert_close(&got, &want, 1e-8, line); // ADR 0036's bound; the reference is good to 1e-28
    }
}

/// One exponential band, smooth: 6.967e-13 kg/m^3 at 500 km above a sphere of 6378137 m, scale height 63.822 km
/// (Vallado 4th ed. Table 8-4, the 500 km band, continued over all heights).
struct Smooth;

impl Atmosphere for Smooth {
    fn density(&self, itrf93: &Vector3<f64>, _: Epoch) -> f64 {
        6.967e-13 * (-(itrf93.norm() - 6_878_137.0) / 63_822.0).exp()
    }
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn a_leo_day_with_field_drag_and_radiation_matches_differenced_runs() {
    let run = Run::new(earth(Some(Arc::new(Smooth))));
    // ADR 0036 measured 2.95e-8 against 13 runs; 1e-6 is its bound, with the step noise of the differences.
    assert_close(&run.transition(DAY, leo()), &run.differenced(DAY, leo()), 1e-6, "smooth");
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn vallados_table_matches_differenced_runs_to_the_omitted_jump_term() {
    let run = Run::new(earth(Some(Arc::new(Exponential))));
    // `Exponential` jumps in density at each band base and declares no edges; ADR 0036 (Discontinuities) leaves
    // that jump term out of Phi at state edges, so the differences disagree with Phi by 1.0e-6 to 1.6e-6.
    assert_close(&run.transition(DAY, leo()), &run.differenced(DAY, leo()), 3e-6, "table");
}

#[test]
fn a_finite_rtn_burn_matches_differenced_runs() {
    let mut run = Run::new(two_body());
    run.s.thrust = Some(Thrust { force: [10.0, 400.0, -50.0].into(), isp: 300.0, axes: Axes::Rtn });
    assert_close(&run.transition(600.0, leo()), &run.differenced(600.0, leo()), 1e-6, "burn");
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn the_matrix_is_symplectic_with_unit_determinant_under_gravity() {
    let phi = Run::new(earth(None)).transition(DAY, leo());
    let j = Matrix6::from_fn(|r, c| f64::from(i8::from(c == r + 3) - i8::from(r == c + 3)));
    assert!((phi.transpose() * j * phi - j).amax() < 1e-4); // ADR 0036: measured 5.2e-7, bound 1e-4
    assert!((phi.determinant() - 1.0).abs() < 1e-9);
}

fn assert_state_bits_unchanged(run: &Run) {
    let (y, mut done) = (leo(), false);
    let mut with = run.start(DAY, &at(y, true));
    let mut without = run.start(DAY, &at(y, false));
    while !done {
        done = with.step().expect("steps");
        assert_eq!(without.step().expect("steps"), done);
        // `bits` lists t, h and y first.
        assert_eq!(bits(&with.checkpoint())[..8], bits(&without.checkpoint()));
    }
    assert!(with.checkpoint().phi.is_some());
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc, space_weather"]
fn the_state_is_bit_identical_with_and_without_the_matrix_on_a_radiation_and_nrlmsise00_day() {
    let file = BufReader::new(File::open(var("SPACE_WEATHER")).expect("opens"));
    let record = Arc::new(SpaceWeather::read_cssi(file).expect("reads"));
    let air = Arc::new(Nrlmsise00::new(Weather::Record(record)));
    let mut run = Run::new(earth(Some(air)));
    run.s.epoch = parse_utc("2024-05-10T11:00:00Z").expect("UTC");
    // Every orbit crosses the antimeridian and the slots' edges, and radiation pressure adds shadow edges.
    let (rtol, atol) = (1e-10, 1e-10);
    for method in [Method::Dop853 { rtol, atol }, Method::Dopri5 { rtol, atol }] {
        run.i.method = method;
        assert_state_bits_unchanged(&run);
    }
}

#[test]
fn rk4_state_is_bit_identical_with_and_without_the_matrix_on_the_two_body_case() {
    let i = Integrator { method: Method::Rk4 { step: 10.0 }, max_steps: 1_000_000 };
    assert_state_bits_unchanged(&Run { i, ..Run::new(two_body()) });
}

#[test]
#[ignore = "datasets: egm2008, de440s, gm_de440, pck00011, earth_bpc"]
fn restoring_mid_run_gives_the_bits_of_the_uninterrupted_run() {
    let run = Run::new(earth(Some(Arc::new(Exponential))));
    let mut p = run.start(DAY, &at(leo(), true));
    while p.checkpoint().t < DAY / 2.0 {
        p.step().expect("steps");
    }
    let (resumed, whole) = (run.end(DAY, &p.checkpoint()), run.end(DAY, &at(leo(), true)));
    assert_eq!(bits(&resumed), bits(&whole));
}

#[test]
fn dense_output_agrees_with_a_run_ending_there_and_is_the_checkpoint_at_the_step_end() {
    let run = Run::new(two_body());
    let mut p = run.start(DAY, &at(leo(), true));
    for _ in 0..39 {
        p.step().expect("steps");
    }
    let from = p.checkpoint().t;
    p.step().expect("steps");
    let to = p.checkpoint().t;
    for k in 1..4 {
        let t = from + (to - from) * f64::from(k) / 4.0;
        let got = p.transition(t).expect("inside the step").expect("integrated");
        assert_close(&got, &run.transition(t, leo()), 1e-9, "dense output");
    }
    let at_end = Checkpoint { phi: p.transition(to).expect("inside the step"), ..p.checkpoint() };
    assert_eq!(bits(&at_end), bits(&p.checkpoint()));
    for t in [from - 1.0, to + 1.0] {
        assert_eq!(p.interpolate(t), Err(PropagationError::OutsideStep));
        assert_eq!(p.transition(t), Err(PropagationError::OutsideStep));
    }
    let mut plain = run.start(DAY, &at(leo(), false));
    plain.step().expect("steps");
    assert_eq!(plain.transition(0.5 * plain.checkpoint().t), Ok(None));
}

#[test]
fn two_runs_compose_to_the_run_over_the_whole_span() {
    let run = Run::new(two_body());
    let first = run.end(DAY / 2.0, &at(leo(), true));
    let second = run.end(DAY / 2.0, &at(first.y, true));
    let composed = second.phi.expect("integrated") * first.phi.expect("integrated");
    assert_close(&composed, &run.transition(DAY, leo()), 1e-9, "composition");
}
