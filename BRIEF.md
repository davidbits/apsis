# Apsis — Mission Simulation & Predictive Analysis Platform

## 1. Goal

Build an engineering-grade, entirely Rust-based **space mission simulation and digital-twin platform** capable of:

- Simulating the Solar System, spacecraft, launch vehicles, stages and mission events.
- Running deterministically in real time, accelerated time or as fast as computationally possible.
- Synchronizing simulated spacecraft with real-world state and telemetry.
- Creating faster-than-real-time predictive branches from the current state.
- Evaluating maneuvers, failures, mission schedules and future constraints.
- Executing Monte Carlo and uncertainty analyses.
- Visualizing missions through an interactive native 3D interface.

The fundamental system is a **headless physics and simulation engine**. Visualization, telemetry ingestion and analysis are independent clients of that engine.

All application code shall be written in Rust, without requiring Python, C++ or TypeScript application components.

Initially, Apsis is an engineering and research tool, not a certified operational flight-dynamics system.

---

## 2. Core Architecture

```text
                    External Data
           SPICE / IERS / Space-Track
                     Telemetry
                         │
                         ▼
              Ingestion & Estimation
                         │
                         ▼
                Current World State
                         │
          ┌──────────────┴──────────────┐
          ▼                             ▼
   Live Digital Twin             Predictive Forks
      ~1× realtime               >>1× realtime
          │                             │
          │                     Monte Carlo / What-if
          │                             │
          └──────────────┬──────────────┘
                         ▼
                 Simulation Kernel
                         │
       ┌─────────────────┼─────────────────┐
       ▼                 ▼                 ▼
 Astrodynamics      Vehicle Models     Environment
       │                 │                 │
   Propagation       Subsystems      Celestial Bodies
       └─────────────────┼─────────────────┘
                         ▼
                 Analysis / Results
                    │          │
                    ▼          ▼
                 3D GUI     API / CLI
```

### Simulation kernel

Implementation: **stable Rust, Edition 2024**.

Responsibilities:

- Simulation clock and deterministic event scheduler.
- Entity and component model.
- Reference frames and coordinate transformations.
- Numerical integration and force-model evaluation.
- Continuous dynamics and discrete events.
- State snapshots, restoration and branching.
- Serialization, checkpointing and replay.
- Configurable simulation fidelity.

Support three clock modes:

```rust
enum ClockMode {
    Realtime,
    Accelerated { factor: f64 },
    Unbounded,
}
```

Simulation time, wall-clock time, integration timestep and rendering frequency must remain independent.

Real-time mode provides wall-clock synchronization, not hard real-time execution guarantees.

### Numerical conventions

- Double-precision (`f64`) physics calculations.
- SI units internally.
- Explicit reference frames for spatial states.
- Explicit epochs and time scales.
- Configurable numerical tolerances.
- Continuous internal time representation with UTC conversion at system boundaries.

Use `nalgebra` for linear algebra and `hifitime` for timekeeping.

---

## 3. Astrodynamics

### Initial capability

- Cartesian state vectors.
- Keplerian orbital elements.
- Analytical two-body propagation.
- RK4 and adaptive Dormand–Prince integration.
- Impulsive maneuvers and finite-duration burns.
- Spacecraft mass depletion.
- N-body gravitational interactions.
- Eclipse detection.
- Ground tracks.
- Line-of-sight and access calculations.

### Higher-fidelity capability

- Spherical-harmonic gravity.
- J2/J3/J4 perturbations.
- Atmospheric drag.
- Solar radiation pressure.
- Third-body perturbations.
- Lambert targeting.
- Orbit determination.
- Covariance propagation.
- State estimation.
- Maneuver optimization.

Force models shall be composable through Rust traits.

```text
Propagator
 ├── PointMassGravity
 ├── HarmonicGravity
 ├── ThirdBodyGravity
 ├── AtmosphericDrag
 ├── SolarRadiationPressure
 └── Thrust
```

Use `ode_solvers` initially for numerical integration. Evaluate SatKit as a source of existing Rust-native astrodynamics functionality and reference implementations.

Keep propagation independent of spacecraft entities, mission definitions and visualization.

---

## 4. Celestial Environment

Model:

- Sun.
- All eight planets.
- Major moons.
- Configurable minor bodies.
- Solar System barycentric frames.
- Body-centered inertial and body-fixed frames.
- Spacecraft-relative orbital frames.

Use NASA/JPL SPICE kernels as the authoritative source of celestial ephemerides and orientation data.

Use **ANISE** as the Rust-native interface to supported SPICE kernel formats.

Avoid maintaining custom planetary position tables or independently propagating planetary trajectories when authoritative ephemerides are available.

Celestial environment data should be immutable and shareable between simulation branches.

---

## 5. Earth Environment

Support progressively higher-fidelity environmental models.

### Earth orientation

Use IERS Earth Orientation Parameters for:

- Polar motion.
- UT1–UTC.
- Length-of-day variations.
- Inertial-to-Earth-fixed transformations.

Use Bulletin A for rapid estimates and predictions, and Bulletin B for finalized historical values.

### Gravity

Progress through:

```text
Point mass
    ↓
J2 perturbation
    ↓
Configurable spherical harmonics
    ↓
EGM2008
```

Allow gravity degree and order to be configured according to accuracy and performance requirements.

### Atmosphere

Support:

- Exponential atmosphere for low-fidelity simulations.
- NRLMSISE-00 through a validated Rust implementation.
- NRLMSIS 2.x as a subsequent enhancement, subject to availability or development of a validated Rust implementation.

Ingest solar and geomagnetic activity data, including F10.7 and Ap, from appropriate space-weather datasets.

---

## 6. Spacecraft Model

Represent spacecraft as composable systems rather than monolithic objects.

```text
Spacecraft
 ├── RigidBody
 ├── MassProperties
 ├── Propulsion
 ├── Power
 ├── AttitudeControl
 ├── Communications
 ├── ThermalState
 ├── DataStorage
 └── FlightSoftwareState
```

Begin with translational dynamics and progressively introduce:

- Six-degree-of-freedom dynamics.
- Quaternion-based attitude representation.
- Reaction wheels and thrusters.
- Actuator limits and sensor noise.
- Attitude-control laws.
- Power generation and consumption.
- Battery state.
- Thermal constraints.
- Subsystem failures and operational modes.

Separate immutable vehicle configuration from mutable simulation state.

Subsystem models must support configurable fidelity so that large constellation simulations do not require full subsystem dynamics for every spacecraft.

---

## 7. Launch Vehicles

Represent launch vehicles using the same entity and component system.

```text
LaunchVehicle
 ├── Stage 1
 │    ├── Engines
 │    ├── Propellant
 │    └── MassProperties
 ├── Stage 2
 ├── Fairing
 └── Payload
```

Support:

- Thrust curves and throttle.
- Propellant depletion.
- Changing mass and inertia.
- Atmospheric drag.
- Stage separation.
- Engine ignition and shutdown.
- Fairing separation.
- Payload deployment.
- Guidance programs.

Vehicle transitions are driven by the mission event scheduler.

Vehicle parameters should be supplied explicitly through scenario definitions or authoritative operator data.

---

## 8. Real-World Mission Integration

The digital twin maintains a **current best estimate of mission state**.

Input sources include:

- Spacecraft telemetry.
- GNSS and navigation solutions.
- Ground-based tracking measurements.
- Operator-provided ephemerides.
- Public orbital-element data.
- Mission events and commands.

Support CCSDS Orbit Data Messages:

- OPM — Orbit Parameter Message.
- OMM — Orbit Mean-Elements Message.
- OEM — Orbit Ephemeris Message.

For publicly tracked Earth-orbiting objects, ingest Space-Track or CelesTrak GP/OMM data and propagate using SGP4.

SGP4 states and TEME reference frames must be handled explicitly. Public catalogue data must not be treated as precise operational ephemerides.

Use `tokio` for asynchronous data ingestion, networking and service orchestration.

Support:

- Timestamped telemetry.
- Out-of-order measurements.
- Missing and stale data detection.
- State reconciliation.
- Historical telemetry replay.
- Data provenance.
- Connection recovery.

The physics engine must never depend directly on network availability.

---

## 9. Predictive Simulation

The live simulation can snapshot its complete state at any epoch and create independent future branches.

```text
                      WorldState(t0)
                            │
          ┌─────────────────┼─────────────────┐
          ▼                 ▼                 ▼
       Nominal         Scenario A        Scenario B
          │                 │                 │
          ▼                 ▼                 ▼
        +24 h             +24 h             +24 h
```

Branches can modify:

- Maneuvers.
- Spacecraft configuration.
- Component failures.
- Payload schedules.
- Ground-station availability.
- Subsystem constraints.

### Execution model

- Immutable initial snapshots.
- Shared read-only environment data using `Arc`.
- Independently owned mutable branch state.
- Copy-on-write state where profiling justifies it.
- CPU-bound execution through `rayon`.
- Bounded worker pools, cancellation and resource limits.
- Prediction versioning and invalidation following live state updates.

Support hundreds or thousands of independent predictive scenarios without invoking the renderer.

### Performance

Measure:

- Simulated seconds per wall-clock second.
- Prediction latency.
- Integration steps per second.
- Memory consumption per branch.
- Monte Carlo throughput.
- Parallel scaling efficiency.
- Numerical error relative to reference trajectories.

An initial performance objective is 100× real time for a representative orbital scenario, progressing toward 1000× or greater where fidelity requirements permit.

Performance targets must always specify hardware, scenario complexity, physical models and numerical tolerances.

---

## 10. Uncertainty and Monte Carlo

Represent estimated states with:

```text
State vector
Covariance
Epoch
Reference frame
Data provenance
```

Provide:

- State-transition matrix propagation.
- Covariance propagation.
- Measurement updates.
- Extended Kalman filters.
- Unscented Kalman filters.
- Monte Carlo parameter sampling.
- Sensitivity analysis.
- Statistical result aggregation.

Use seeded random-number generators and deterministic per-branch seed assignment.

Parallel result aggregation must use stable ordering when reproducibility is required.

Predictive outputs should report uncertainty and model assumptions rather than presenting estimated future states as exact.

---

## 11. Native 3D Interface

Implement the viewer entirely in Rust using:

- **Bevy** for 3D rendering.
- **egui / bevy_egui** for engineering controls.
- **egui_plot** for telemetry and analytical plots.

Features:

- Solar System, planet-centered and spacecraft views.
- Orbit trajectories and ground tracks.
- Maneuver and thrust vectors.
- Ground-station access lines.
- Launch trajectories.
- Uncertainty envelopes.
- Mission event timelines.
- Telemetry plots.
- Simulation speed controls.
- Interactive scenario branching.

### Rendering architecture

The authoritative simulation state remains double precision.

Convert physical coordinates into camera-relative rendering coordinates using:

- Floating origins.
- Origin rebasing.
- Camera-relative positioning.
- Hierarchical scale management.

Support both true-scale and explicitly labeled illustrative visualization modes.

NASA Blue Marble and other NASA planetary imagery can provide visual assets.

Bevy's ECS and rendering schedule must remain separate from the authoritative simulation engine. Visual interpolation must never affect physical integration.

---

## 12. Interfaces

Provide four primary interfaces:

```text
Rust Library API
Command-Line Interface
Native Desktop GUI
Remote Service API
```

### Rust API

Provide programmatic access to:

- Scenario creation.
- Mission execution.
- Propagation.
- State snapshots.
- Predictive branching.
- Monte Carlo campaigns.
- Optimization.
- Result extraction.

Illustrative API:

```rust
let mut mission = Mission::load("leo-demo.toml")?;

mission.propagate(Duration::from_hours(24.0))?;

let snapshot = mission.snapshot();

let mut branch = snapshot.fork();
branch.schedule_maneuver(maneuver)?;

let result = branch.run(Duration::from_hours(48.0))?;
```

### CLI

```bash
apsis run scenarios/leo.toml
apsis validate scenarios/leo.toml
apsis predict scenarios/leo.toml --hours 24
apsis monte-carlo scenarios/leo.toml --runs 10000
apsis viewer scenarios/leo.toml
apsis serve
```

These commands represent the intended interface, not an existing implementation.

### Configuration and interchange

Use:

- TOML and JSON for scenario definitions.
- Optional YAML support.
- Serde for structured serialization.
- Versioned schemas for checkpoints and exported results.
- CSV and structured binary output for analytical datasets.
- Protobuf and gRPC for remote services.

No Python bindings or external scripting runtime are required. Advanced programmatic scenarios can be implemented as Rust applications consuming the public library API.

---

## 13. Validation

Every physical model requires automated reference testing.

| Model | Validation reference |
|---|---|
| Two-body propagation | Analytical Kepler solution |
| N-body propagation | Reference trajectories |
| Lambert solver | Published test cases |
| Planetary ephemerides | JPL SPICE |
| Reference frames | SPICE / IERS |
| Earth orientation | IERS reference data |
| Gravity | EGM reference cases |
| Atmospheric density | NRL reference outputs |
| Orbit propagation | GMAT / Orekit |
| Attitude dynamics | Basilisk |
| SGP4 | Vallado reference vectors |
| Energy and momentum | Conservation tests |
| Snapshot restoration | Deterministic replay |
| Monte Carlo | Statistical reference distributions |

Testing infrastructure:

- Rust's built-in unit and integration testing.
- `proptest` for property-based testing.
- `approx` for floating-point comparisons.
- Criterion for performance benchmarks.
- Regression datasets for known trajectories.
- Numerical convergence testing.
- Cross-platform CI.

External validation tools need not be written in Rust; they are independent verification references rather than application dependencies.

Require numerical reproducibility within defined tolerances across supported platforms. Bitwise reproducibility across different hardware architectures is not assumed.

---

## 14. Data Sources

| Data | Authoritative source |
|---|---|
| Planetary and lunar ephemerides | NASA/JPL NAIF SPICE |
| Body orientation and frames | SPICE kernels / IAU |
| Leap seconds | NAIF / IERS |
| Earth orientation | IERS EOP and bulletins |
| Earth gravity | NGA EGM2008 / ICGEM |
| Atmospheric models | NASA / NRL |
| Solar and geomagnetic activity | NOAA SWPC / space-weather archives |
| Public satellite catalogue | Space-Track / CelesTrak |
| Operational ephemerides | Mission operators via CCSDS formats |
| Ground stations | Operator-provided configuration |
| Earth imagery and elevation | NASA Visible Earth / SRTM |
| Planetary imagery and elevation | NASA Planetary Data System |
| Vehicle parameters | Scenario / operator supplied |
| Live spacecraft telemetry | Authorized mission operators |

### Dataset management

Store datasets separately from source code.

Each dataset manifest must record:

- Source URL.
- Dataset identifier and version.
- Retrieval timestamp.
- Validity interval.
- SHA-256 checksum.
- License or access restrictions.

Support cached, offline and pinned dataset versions for reproducible simulations.

Public data availability does not imply access to operational telemetry, precise spacecraft configurations or proprietary mission data.

---

## 15. Implementation Plan

### Phase 1 — Simulation Core

Build:

- Cargo workspace.
- Fundamental mathematical, time and state types.
- Reference frames.
- Simulation clock and event scheduler.
- Numerical integrators.
- Two-body and N-body propagation.
- ANISE ephemeris integration.
- Headless CLI.

**Milestone:** accurately propagate Earth-orbiting and interplanetary trajectories against reference solutions.

### Phase 2 — Spacecraft and Mission Engine

Add:

- Spacecraft entities.
- Propulsion and mass depletion.
- Maneuvers and mission events.
- Eclipses and access calculations.
- Scenario definitions.
- Checkpointing and replay.

**Milestone:** execute complete reproducible spacecraft missions without a GUI.

### Phase 3 — High-Fidelity Environment

Add:

- IERS Earth orientation.
- EGM gravity.
- Atmospheric drag.
- Solar radiation pressure.
- Ground infrastructure.
- Configurable fidelity profiles.

**Milestone:** validated high-fidelity Earth-orbit propagation.

### Phase 4 — Predictive Engine

Add:

- State snapshots and independent branches.
- Accelerated and unbounded execution.
- Rayon-based parallel simulation.
- Monte Carlo analysis.
- Covariance propagation.
- Performance benchmarks.

**Milestone:** execute and compare alternative mission futures faster than real time.

### Phase 5 — Real-Time Digital Twin

Add:

- Tokio-based telemetry ingestion.
- CCSDS message support.
- Public satellite catalogue ingestion.
- State estimation and reconciliation.
- Continuous predictive execution.
- Remote service API.

**Milestone:** synchronize a digital representation with a real orbital object using available observations, continuously predicting future states.

### Phase 6 — Vehicle Dynamics and Launch

Add:

- Six-degree-of-freedom dynamics.
- Attitude-control systems.
- Spacecraft subsystem models.
- Staged launch vehicles.
- Ascent and deployment simulation.

**Milestone:** simulate launch-to-orbit-to-operations missions.

### Phase 7 — Native 3D Interface

Add:

- Bevy Solar System renderer.
- Floating-origin rendering.
- Spacecraft and trajectory visualization.
- egui mission controls.
- Telemetry and analysis plots.
- Event timelines.
- Interactive predictive branching.

**Milestone:** operate the complete mission-analysis platform through a native Rust desktop application.

---

## 16. Target End State

Apsis should be capable of receiving the present state of a real or simulated mission and answering questions such as:

- Where will every vehicle be in 24 hours?
- What happens if a maneuver occurs ten minutes later?
- Will a spacecraft violate power, access or orbital constraints?
- What is the probability of a predicted event under current uncertainty?
- How does the mission change if a component or ground station fails?
- Which feasible mission plan produces the best outcome?

The defining capability is not simply simulating spacecraft.

It is **maintaining a computational representation of a mission, synchronizing it with reality, and evaluating possible futures faster than those futures occur.**

---

## 17. Repository Structure

Use a Rust monorepo organized as a Cargo workspace, with independently testable domain crates and application binaries.

```text
apsis/
│
├── Cargo.toml
├── Cargo.lock
├── rust-toolchain.toml
├── rustfmt.toml
├── clippy.toml
├── deny.toml
├── .cargo/
│   └── config.toml
│
├── crates/
│   ├── apsis-core/
│   │   └── src/
│   │       ├── math/
│   │       ├── time/
│   │       ├── units/
│   │       ├── frames/
│   │       └── state/
│   │
│   ├── apsis-astrodynamics/
│   │   └── src/
│   │       ├── propagators/
│   │       ├── integrators/
│   │       ├── forces/
│   │       ├── orbits/
│   │       └── geometry/
│   │
│   ├── apsis-environment/
│   │   └── src/
│   │       ├── celestial/
│   │       ├── ephemeris/
│   │       ├── atmosphere/
│   │       └── gravity/
│   │
│   ├── apsis-vehicles/
│   │   └── src/
│   │       ├── spacecraft/
│   │       ├── launch/
│   │       ├── propulsion/
│   │       ├── attitude/
│   │       └── subsystems/
│   │
│   ├── apsis-simulation/
│   │   └── src/
│   │       ├── world/
│   │       ├── engine/
│   │       ├── clock/
│   │       ├── scheduler/
│   │       ├── events/
│   │       ├── snapshots/
│   │       └── replay/
│   │
│   ├── apsis-mission/
│   │   └── src/
│   │       ├── scenarios/
│   │       ├── planning/
│   │       ├── maneuvers/
│   │       ├── constraints/
│   │       └── operations/
│   │
│   ├── apsis-estimation/
│   │   └── src/
│   │       ├── filters/
│   │       ├── orbit/
│   │       └── covariance/
│   │
│   ├── apsis-prediction/
│   │   └── src/
│   │       ├── branching/
│   │       ├── monte_carlo/
│   │       ├── optimization/
│   │       └── analysis/
│   │
│   ├── apsis-data/
│   │   └── src/
│   │       ├── spice/
│   │       ├── iers/
│   │       ├── ccsds/
│   │       ├── sgp4/
│   │       ├── catalogue/
│   │       └── datasets/
│   │
│   ├── apsis-telemetry/
│   │   └── src/
│   │       ├── ingestion/
│   │       ├── streams/
│   │       └── reconciliation/
│   │
│   ├── apsis-protocol/
│   │   └── src/
│   │
│   └── apsis-validation/
│       ├── tests/
│       ├── fixtures/
│       └── benches/
│
├── apps/
│   ├── apsis-cli/
│   ├── apsis-viewer/
│   │   └── src/
│   │       ├── rendering/
│   │       ├── camera/
│   │       ├── trajectories/
│   │       ├── interface/
│   │       └── telemetry/
│   ├── apsis-server/
│   └── apsis-worker/
│
├── schemas/
│   ├── scenarios/
│   └── proto/
│
├── scenarios/
│   ├── leo/
│   ├── geo/
│   ├── lunar/
│   ├── interplanetary/
│   └── launch/
│
├── assets/
│   ├── textures/
│   ├── models/
│   └── shaders/
│
├── datasets/
│   └── manifests/
│
├── xtask/
│
├── docs/
│   ├── architecture/
│   ├── physics/
│   ├── specifications/
│   ├── validation/
│   └── adr/
│
└── .github/
    └── workflows/
```

Each crate maintains its own `Cargo.toml`, unit tests, integration tests and benchmarks where appropriate.

The `xtask` crate provides Rust-based development utilities, dataset downloads, conversions and validation automation.

This structure represents the intended end state. Crates should be introduced incrementally as their functionality becomes necessary.

---

## 18. Module Dependency Rules

```text
                   Applications
        CLI · Viewer · Server · Worker
                         │
                         ▼
               Application Services
          Mission · Prediction · Telemetry
                         │
                         ▼
              Simulation / Estimation
                         │
                         ▼
                 Domain Libraries
      Astrodynamics · Environment · Vehicles
                         │
                         ▼
                     Core
           Math · Time · Units · State
```

Data adapters implement domain-defined interfaces. Domain libraries must not depend on concrete external data providers.

### Architectural rules

1. `apsis-core` has no higher-level domain, networking or graphics dependencies.

2. `apsis-astrodynamics` supports standalone propagation without constructing a mission or simulation world.

3. `apsis-simulation` owns authoritative mutable state, simulation time and event ordering.

4. `apsis-prediction` operates on independent snapshots and never mutates the live simulation.

5. `apsis-data` isolates external formats, datasets and providers behind explicit interfaces.

6. `apsis-telemetry` handles asynchronous I/O and state reconciliation outside the physics integration loop.

7. `apsis-viewer` consumes simulation snapshots and submits explicit commands. It never owns authoritative physical state.

8. CPU-bound work uses Rayon; asynchronous I/O uses Tokio.

9. Prefer owned data, immutable shared resources and explicit interfaces over globally shared mutable state.

10. Forbid unsafe code within application crates by default. Any exception requires documentation and review.

11. Begin with a modular monolith. Introduce distributed workers and remote services only when justified by measured requirements.

12. Pin dependencies and toolchains for reproducible builds.

---

## 19. Technology Choices

| Component | Technology |
|---|---|
| Application language | Rust, Edition 2024 |
| Build and package management | Cargo |
| Repository organization | Cargo workspace |
| Linear algebra | `nalgebra` |
| Physical quantities | `uom` / domain-specific types |
| Time systems | `hifitime` |
| SPICE ephemerides | `anise` |
| Astrodynamics | `satkit` / custom Rust models |
| Numerical integration | `ode_solvers` |
| Atmospheric density | SatKit NRLMSISE-00 |
| Scenario definitions | TOML / JSON |
| Serialization | `serde` |
| Binary interchange | `prost` / Protobuf |
| Remote service API | `tonic` / gRPC |
| Asynchronous runtime | `tokio` |
| HTTP data ingestion | `reqwest` |
| Parallel computation | `rayon` |
| Random sampling | `rand` / `rand_distr` |
| 3D rendering | `bevy` |
| Engineering GUI | `egui` / `bevy_egui` |
| Analytical plotting | `egui_plot` |
| Command-line interface | `clap` |
| Logging and instrumentation | `tracing` |
| Error handling | `thiserror` / `anyhow` |
| Dataset checksums | `sha2` |
| Unit testing | Built-in Rust test framework |
| Property-based testing | `proptest` |
| Numerical assertions | `approx` |
| Benchmarking | `criterion` |
| Static analysis | Clippy |
| Formatting | rustfmt |
| Dependency auditing | cargo-deny / cargo-audit |
| CI/CD | GitHub Actions |

Dependency choices should be validated through small integration prototypes before being treated as permanent architectural commitments.

---

## 20. Initial Development Scope

Start with the smallest useful workspace:

```text
apsis/
├── Cargo.toml
├── crates/
│   ├── apsis-core/
│   ├── apsis-astrodynamics/
│   ├── apsis-environment/
│   └── apsis-simulation/
├── apps/
│   └── apsis-cli/
├── scenarios/
├── datasets/
└── docs/
```

The first functional vertical slice:

```text
Load an orbital scenario
          ↓
Initialize spacecraft state
          ↓
Propagate for 24 hours
          ↓
Execute a scheduled maneuver
          ↓
Export trajectory
          ↓
Validate against reference solution
          ↓
Benchmark propagation performance
```

Expand the architecture only after this vertical slice is numerically correct, reproducible and independently testable.

**Guiding principle: physical correctness first, predictive performance second, operational integration third, visualization fourth.**
