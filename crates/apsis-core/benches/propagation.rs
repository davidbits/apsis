//! 24 h propagation of a 6878 km, 51.6 deg orbit, Earth-centred J2000 (ADR 0012); numbers in `docs/benchmarks.md`.

use apsis_core::access::{Access, Station};
use apsis_core::atmosphere::{Drag, DragArea, Nrlmsise00, Weather};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, Segment, ThirdBody};
use apsis_core::frame::Geodetic;
use apsis_core::gravity::{GravityField, Harmonics};
use apsis_core::propagator::{
    Checkpoint, Integrator, Method, PropagationError, Propagator, propagate,
};
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use apsis_core::space_weather::SpaceWeather;
use apsis_core::{frame::FrameId, kepler, state::CartesianState};
use criterion::{
    BenchmarkGroup, Criterion, criterion_group, criterion_main, measurement::WallTime,
};
use hifitime::Epoch;
use nalgebra::Vector3;
use std::{env, fs::File, hint::black_box, io::BufReader, path::Path, sync::Arc};

const MU: f64 = 3.986004418e14;
const DAY: f64 = 86400.0;

fn orbit() -> CartesianState {
    let (r, inclination) = (6_878e3, 51.6_f64.to_radians());
    let v = (MU / r).sqrt() * 1.005;
    CartesianState {
        epoch: Epoch::from_et_seconds(0.0),
        frame: FrameId::EARTH_J2000,
        position: Vector3::new(r, 0.0, 0.0),
        velocity: Vector3::new(0.0, v * inclination.cos(), v * inclination.sin()),
    }
}

fn integrator(method: Method) -> Integrator {
    Integrator { method, max_steps: 1_000_000 }
}

fn bench(c: &mut Criterion) {
    let start = orbit();
    let mut group = c.benchmark_group("propagate_24h");
    group.bench_function("kepler", |b| {
        b.iter(|| kepler::propagate(black_box(&start), black_box(MU), black_box(DAY)));
    });
    let point_mass: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: MU })];
    let methods = [
        ("rk4_10s", Method::Rk4 { step: 10.0 }),
        ("dopri5_1e-12", Method::Dopri5 { rtol: 1e-12, atol: 1e-12 }),
        ("dop853_1e-12", Method::Dop853 { rtol: 1e-12, atol: 1e-12 }),
    ];
    for (name, method) in methods {
        let integrator = integrator(method);
        group.bench_function(name, |b| {
            b.iter(|| {
                propagate(black_box(&start), 1.0, None, &point_mass, black_box(&integrator), DAY)
            });
        });
    }
    let [spk, gm, pck] =
        ["DE440S", "GM_DE440", "PCK00011"].map(|n| env::var(format!("APSIS_DATASET_{n}")));
    if let (Ok(spk), Ok(gm), Ok(pck)) = (spk, gm, pck) {
        let ephemeris = Arc::new(
            Ephemeris::load(&[Path::new(&spk)], Path::new(&gm), Path::new(&pck))
                .expect("kernels load"),
        );
        let earth = ephemeris.gm(399).expect("Earth GM");
        let mut forces: Vec<Box<dyn ForceModel>> = vec![Box::new(PointMass { mu: earth })];
        for body in [10, 301] {
            forces.push(Box::new(ThirdBody::new(ephemeris.clone(), body).expect("GM known")));
        }
        let integrator = integrator(methods[2].1);
        group.bench_function("dop853_1e-12_sun_moon", |b| {
            b.iter(|| {
                propagate(black_box(&start), 1.0, None, &forces, black_box(&integrator), DAY)
            });
        });
    } else {
        eprintln!(
            "skipping dop853_1e-12_sun_moon: APSIS_DATASET_DE440S, APSIS_DATASET_GM_DE440 and APSIS_DATASET_PCK00011 must be set"
        );
    }
    field_and_access(&mut group, &start, &point_mass, &integrator(methods[2].1));
    group.finish();
}

fn field_and_access(
    group: &mut BenchmarkGroup<'_, WallTime>,
    start: &CartesianState,
    point_mass: &[Box<dyn ForceModel>],
    integrator: &Integrator,
) {
    let names = ["DE440S", "GM_DE440", "PCK00011", "EARTH_BPC", "EGM2008"];
    let paths = names.map(|n| env::var(format!("APSIS_DATASET_{n}")));
    if let [Ok(spk), Ok(gm), Ok(pck), Ok(bpc), Ok(egm)] = paths {
        let ephemeris = Arc::new(
            Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck))
                .expect("kernels load"),
        );
        let earth = ephemeris.gm(399).expect("Earth GM");
        let field = |n| {
            let file = BufReader::new(File::open(&egm).expect("opens"));
            let harmonics = Harmonics::read_gfc(file, n, n).expect("reads");
            GravityField::new(Arc::new(harmonics), ephemeris.clone(), 3000)
        };
        let table: [(_, _, &[i32]); 4] = [
            ("dop853_1e-12_field_8", 8, &[]),
            ("dop853_1e-12_field_20", 20, &[]),
            ("dop853_1e-12_field_70", 70, &[]),
            ("dop853_1e-12_field_20_sun_moon", 20, &[10, 301]),
        ];
        let cases = table.map(|(name, degree, third_bodies)| {
            let mut forces: Vec<Box<dyn ForceModel>> =
                vec![Box::new(PointMass { mu: earth }), Box::new(field(degree))];
            for &body in third_bodies {
                forces.push(Box::new(ThirdBody::new(ephemeris.clone(), body).expect("GM known")));
            }
            (name, forces)
        });
        for (name, forces) in &cases {
            group.bench_function(*name, |b| {
                b.iter(|| {
                    propagate(black_box(start), 1.0, None, forces, black_box(integrator), DAY)
                });
            });
        }
        spacecraft(group, start, integrator, &ephemeris, &|| field(20));
        let (latitude, longitude) = (45f64.to_radians(), 7.5f64.to_radians());
        let location = Geodetic { latitude, longitude, height: 300.0 };
        let access = Access::new(
            ephemeris,
            Station { location, mask: vec![(0.0, 5f64.to_radians())], availability: None },
        );
        group.bench_function("dop853_1e-12_access", |b| {
            b.iter(|| {
                let mut p =
                    Propagator::new(start, 1.0, None, point_mass, integrator, DAY).expect("valid");
                while !p.step().expect("valid") {
                    black_box(p.locate(&access).expect("valid"));
                }
            });
        });
    } else {
        eprintln!(
            "skipping the field, access, _srp, _drag_nrlmsise00 and _full cases: APSIS_DATASET_{{DE440S,GM_DE440,PCK00011,EARTH_BPC,EGM2008}} must be set"
        );
    }
}

/// The cases of a 1000 kg spacecraft with Cd 2.2, Cr 1.3 and 10 m^2 each; the space-weather record covers ET 0.
fn spacecraft(
    group: &mut BenchmarkGroup<'_, WallTime>,
    start: &CartesianState,
    integrator: &Integrator,
    ephemeris: &Arc<Ephemeris>,
    field: &dyn Fn() -> GravityField,
) {
    let earth = || -> Box<dyn ForceModel> {
        Box::new(PointMass { mu: ephemeris.gm(399).expect("Earth GM") })
    };
    let radiation = || -> Box<dyn ForceModel> {
        Box::new(SolarRadiation::new(ephemeris.clone()).expect("Sun radius known"))
    };
    let mut cases = vec![("dop853_1e-12_srp", vec![earth(), radiation()])];
    if let Ok(record) = env::var("APSIS_DATASET_SPACE_WEATHER") {
        let record = BufReader::new(File::open(record).expect("opens"));
        let weather = Weather::Record(Arc::new(SpaceWeather::read_cssi(record).expect("reads")));
        let drag = || -> Box<dyn ForceModel> {
            let air = Arc::new(Nrlmsise00::new(weather.clone()));
            Box::new(Drag::new(air, ephemeris.clone()))
        };
        let mut full = vec![earth(), Box::new(field()), radiation(), drag()];
        for body in [10, 301] {
            full.push(Box::new(ThirdBody::new(ephemeris.clone(), body).expect("GM known")));
        }
        cases.push(("dop853_1e-12_drag_nrlmsise00", vec![earth(), drag()]));
        cases.push(("dop853_1e-12_full", full));
    } else {
        eprintln!(
            "skipping the _drag_nrlmsise00 and _full cases: APSIS_DATASET_SPACE_WEATHER must be set"
        );
    }
    let (drag, radiation) = (
        Some(DragArea { coefficient: 2.2, area: 10.0 }),
        Some(RadiationArea { coefficient: 1.3, area: 10.0 }),
    );
    let (epoch, frame) = (start.epoch, start.frame);
    let segment = Segment {
        epoch,
        frame,
        mass: 1000.0,
        thrust: None,
        drag,
        radiation,
        inertia: None,
        flight: None,
    };
    for (name, forces) in &cases {
        group.bench_function(*name, |b| {
            b.iter(|| {
                let at = Checkpoint {
                    t: 0.0,
                    y: black_box(start).to_vector(),
                    h: 0.0,
                    phi: None,
                    attitude: None,
                };
                let mut p = Propagator::restore(segment, forces, black_box(integrator), DAY, at)?;
                while !p.step()? {}
                Ok::<_, PropagationError>(p.state())
            });
        });
    }
}

criterion_group!(benches, bench);
criterion_main!(benches);
