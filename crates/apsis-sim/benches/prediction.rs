//! Prediction on the world of `scenarios/leo-campaign.toml`, built here by hand because loading it needs
//! `apsis-io`, a higher layer; numbers in `docs/benchmarks.md`.

use apsis_core::atmosphere::{Drag, DragArea, Exponential};
use apsis_core::elements::{KeplerianElements, to_cartesian};
use apsis_core::ephemeris::Ephemeris;
use apsis_core::estimate::Covariance;
use apsis_core::event::{Eclipse, Shadow};
use apsis_core::force::{ForceModel, PointMass, ThirdBody};
use apsis_core::frame::FrameId;
use apsis_core::gravity::{GravityField, Harmonics};
use apsis_core::maneuver::{Axes, FiniteBurn, ImpulsiveManeuver, Thrust};
use apsis_core::propagator::{Integrator, Method};
use apsis_core::radiation::{RadiationArea, SolarRadiation};
use apsis_core::time::parse_utc;
use apsis_sim::branch::predict;
use apsis_sim::campaign::{Campaign, Scale, Variation, record};
use apsis_sim::run::{Detector, Plan, Run};
use apsis_sim::schedule::{Event, Schedule};
use apsis_sim::world::{Phase, SpacecraftConfig, SpacecraftId, SpacecraftState, World, WorldState};
use criterion::{Criterion, criterion_group, criterion_main};
use hifitime::{Duration, Unit};
use nalgebra::{Matrix6, Vector6};
use std::num::NonZeroUsize;
use std::sync::{Arc, atomic::AtomicBool};
use std::thread::available_parallelism;
use std::{env, fs::File, io::BufReader, path::Path};

const LEO: SpacecraftId = SpacecraftId(0);

/// The scenario's plan with its covariance, forces, umbra detector and campaign.
type Leo = (Plan, Vec<Vec<Box<dyn ForceModel>>>, Vec<Vec<Detector>>, Campaign);

/// The scenario's plan; `mu` is Earth's GM, m^3/s^2.
fn plan(mu: f64, covariance: Covariance) -> Plan {
    let at = |utc| parse_utc(utc).expect("UTC");
    let start = at("2025-06-01T12:00:00Z");
    let elements = KeplerianElements {
        semi_major_axis: 6_778_000.0,
        eccentricity: 0.001,
        inclination: 51.6_f64.to_radians(),
        raan: 30_f64.to_radians(),
        arg_periapsis: 0.0,
        true_anomaly: 0.0,
    };
    let state = SpacecraftState {
        orbit: to_cartesian(&elements, mu, start, FrameId::EARTH_J2000),
        propellant_mass: 100.0,
        covariance: Some(covariance),
        attitude: None,
        subsystems: None,
        control: None,
        phase: Phase::Free,
    };
    let config = SpacecraftConfig {
        name: "leo".into(),
        dry_mass: 500.0,
        drag: Some(DragArea { coefficient: 2.2, area: 4.0 }),
        radiation: Some(RadiationArea { coefficient: 1.3, area: 6.0 }),
        integrator: Integrator {
            method: Method::Dop853 { rtol: 1e-12, atol: 1e-12 },
            max_steps: 100_000,
        },
        mass_properties: None,
        subsystems: None,
        control: None,
        vehicle: None,
    };
    let maneuver = ImpulsiveManeuver {
        epoch: at("2025-06-01T14:00:00Z"),
        delta_v: [0.0, 2.0, 0.0].into(),
        axes: Axes::Rtn,
    };
    let thrust = Thrust { force: [0.0, 5.0, 0.0].into(), isp: 300.0, axes: Axes::Rtn };
    let burn =
        FiniteBurn { start: at("2025-06-01T18:00:00Z"), duration: 300.0 * Unit::Second, thrust };
    let world = World::new(vec![config].into(), WorldState { spacecraft: vec![state] });
    Plan {
        world: world.expect("one config per state"),
        end: start + Duration::from_seconds(86400.0),
        output: Duration::from_seconds(60.0),
        schedule: Schedule::new(vec![Event::Maneuver(LEO, maneuver), Event::Burn(LEO, burn)]),
    }
}

fn leo(paths: [String; 5]) -> Leo {
    let [spk, bpc, gm, pck, egm] = paths;
    let e = Arc::new(
        Ephemeris::load(&[Path::new(&spk), Path::new(&bpc)], Path::new(&gm), Path::new(&pck))
            .expect("kernels load"),
    );
    let mu = e.gm(399).expect("Earth GM");
    // State sigma 30 m and 5 cm/s per axis.
    let p = Vector6::new(900.0, 900.0, 900.0, 0.0025, 0.0025, 0.0025);
    let covariance = Covariance::new(&Matrix6::from_diagonal(&p)).expect("positive definite");
    let gfc = BufReader::new(File::open(egm).expect("EGM2008 opens"));
    let field = Arc::new(Harmonics::read_gfc(gfc, 8, 8).expect("field reads"));
    let forces: Vec<Box<dyn ForceModel>> = vec![
        Box::new(PointMass { mu }),
        Box::new(GravityField::new(field, e.clone(), 3000)),
        Box::new(ThirdBody::new(e.clone(), 10).expect("Sun GM")),
        Box::new(ThirdBody::new(e.clone(), 301).expect("Moon GM")),
        Box::new(Drag::new(Arc::new(Exponential), e.clone())),
        Box::new(SolarRadiation::new(e.clone()).expect("Sun radius")),
    ];
    let umbra = Box::new(Eclipse::new(e, 399, Shadow::Umbra).expect("radii"));
    let variations = vec![
        Variation::State(LEO, covariance),
        Variation::Scale(LEO, Scale::Cd, 0.1),
        Variation::Magnitude(0, 0.01),
        Variation::Pointing(0, 0.5_f64.to_radians()),
        Variation::Start(1, 2.0),
    ];
    let detectors = vec![vec![Detector { id: 0, function: umbra }]];
    (plan(mu, covariance), vec![forces], detectors, Campaign { seed: 2026, variations })
}

fn bench(c: &mut Criterion) {
    let names = ["DE440S", "EARTH_BPC", "GM_DE440", "PCK00011", "EGM2008"];
    let [Ok(spk), Ok(bpc), Ok(gm), Ok(pck), Ok(egm)] =
        names.map(|n| env::var(format!("APSIS_DATASET_{n}")))
    else {
        eprintln!(
            "skipping: APSIS_DATASET_{{DE440S,EARTH_BPC,GM_DE440,PCK00011,EGM2008}} must be set"
        );
        return;
    };
    let (with_covariance, forces, detectors, campaign) = leo([spk, bpc, gm, pck, egm]);
    // A branch carries no covariance (ADR 0039), as in `apsis monte-carlo`.
    let mut plan = with_covariance.clone();
    let bare = SpacecraftState { covariance: None, ..plan.world.state().spacecraft[0] };
    plan.world = World::new(plan.world.config().clone(), WorldState { spacecraft: vec![bare] })
        .expect("one config per state");
    let mut nominal = Run::new(plan.clone(), &forces, &detectors, &[]).expect("valid plan");
    nominal.next_sample().expect("first sample");
    let fork = nominal.fork().expect("at a sample");
    let cancel = AtomicBool::new(false);
    let changed = |k: usize| {
        let mut b = fork.clone();
        campaign.apply(k as u64, &plan.schedule, &plan.world, &mut b).map(|_| b)
    };
    let mut group = c.benchmark_group("prediction");
    group.sample_size(10);
    group.bench_function("fork", |b| b.iter(|| nominal.fork()));
    group.bench_function("branch_24h", |b| b.iter(|| record(fork.clone().start()?, &[])));
    group.bench_function("branch_24h_changed", |b| {
        b.iter(|| record(changed(0)?.start()?, &[]));
    });
    let cores = available_parallelism().expect("core count");
    for (name, threads) in
        [("campaign_64_1_thread", NonZeroUsize::MIN), ("campaign_64_all_cores", cores)]
    {
        group.bench_function(name, |b| {
            b.iter(|| {
                let umbra = |_, run| record(run, &[(LEO, 0)]);
                predict(threads, 64, &cancel, changed, umbra)
            });
        });
    }
    group.bench_function("covariance_24h", |b| {
        b.iter(|| record(Run::new(with_covariance.clone(), &forces, &detectors, &[])?, &[]));
    });
    group.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
