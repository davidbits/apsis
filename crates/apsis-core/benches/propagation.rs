//! 24 h propagation of a 6878 km, 51.6 deg orbit, Earth-centred J2000 (ADR 0012); numbers in `docs/benchmarks.md`.

use apsis_core::ephemeris::Ephemeris;
use apsis_core::force::{ForceModel, PointMass, ThirdBody};
use apsis_core::propagator::{Integrator, Method, propagate};
use apsis_core::{frame::FrameId, kepler, state::CartesianState};
use criterion::{Criterion, criterion_group, criterion_main};
use hifitime::Epoch;
use nalgebra::Vector3;
use std::{env, hint::black_box, path::Path, sync::Arc};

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
    group.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
