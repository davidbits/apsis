# Mission Simulation & Predictive Analysis Platform

## 1. Goal

Build an engineering-grade **space mission simulation and digital-twin platform** capable of:

- simulating the Solar System, spacecraft, launch vehicles, stages and mission events;
- running deterministically in real time, accelerated time, or as fast as computationally possible;
- synchronizing simulated spacecraft with live real-world state/telemetry;
- creating faster-than-real-time predictive branches from the current state;
- evaluating maneuvers, failures, mission schedules and future constraints;
- executing Monte Carlo and uncertainty analyses;
- visualizing missions through an interactive 3D interface.

The fundamental system is a **headless physics/simulation engine**. The 3D GUI, telemetry ingestion and analysis tools are clients of that engine rather than part of the physics implementation.

Initial versions are an engineering/research tool, not a certified operational flight-dynamics system.

---

## 2. Core Architecture

```text
                         External Data
                SPICE / IERS / Space-Track
                         Telemetry
                             │
                             ▼
                    ┌─────────────────┐
                    │ Data Ingestion  │
                    └────────┬────────┘
                             │
                             ▼
                    Current World State
                             │
              ┌──────────────┴──────────────┐
              │                             │
              ▼                             ▼
       Live Digital Twin             Predictive Forks
          ~1× realtime               >>1× realtime
              │                             │
              │                    Monte Carlo / What-if
              │                             │
              └──────────────┬──────────────┘
                             ▼
                    Simulation Kernel
                             │
        ┌────────────────────┼─────────────────────┐
        ▼                    ▼                     ▼
   Astrodynamics        Vehicle Models       Environment
        │                    │                     │
        ▼                    ▼                     ▼
   Events / Missions    Subsystems          Celestial Bodies
                             │
                             ▼
                    Analysis / Results
                       │           │
                       ▼           ▼
                    3D GUI       APIs/CLI
```

### Simulation kernel

Primary implementation: **C++26**.

Responsibilities:

- simulation clock;
- deterministic event scheduler;
- entity/component model;
- reference frames;
- coordinate transformations;
- numerical integration;
- force-model evaluation;
- state snapshots and restoration;
- simulation branching;
- serialization/checkpointing;
- deterministic replay.

Support three clock modes:

```text
REALTIME       simulation synchronized to wall clock
ACCELERATED    fixed multiple such as 10× / 100× / 1000×
UNBOUNDED      execute as quickly as computation permits
```

Rendering must never control simulation timestep.

---

## 3. Astrodynamics

### Initial capability

- Cartesian state vectors;
- Keplerian/orbital elements;
- two-body propagation;
- Runge-Kutta integration;
- adaptive Dormand-Prince/RK45;
- impulsive maneuvers;
- finite-duration burns;
- spacecraft mass depletion;
- N-body gravity;
- eclipse detection;
- ground tracks;
- line-of-sight/access calculations.

### Higher-fidelity capability

- spherical-harmonic Earth gravity;
- J2/J3/J4 perturbations;
- atmospheric drag;
- solar radiation pressure;
- third-body perturbations;
- Lambert targeting;
- orbit determination;
- covariance propagation;
- state estimation;
- maneuver optimization.

The propagation system should allow force models to be composed:

```cpp
Propagator
 ├── PointMassGravity
 ├── HarmonicGravity
 ├── ThirdBodyGravity
 ├── AtmosphericDrag
 ├── SolarRadiationPressure
 └── Thrust
```

---

## 4. Celestial Environment

Model:

- Sun;
- planets;
- major moons;
- configurable minor bodies;
- Earth-fixed and inertial frames;
- spacecraft-relative/local orbital frames.

Do **not** maintain custom planetary position tables.

Use NASA/JPL **SPICE kernels** for planetary and spacecraft ephemerides, body orientation, reference frames and time-related data. NAIF publishes both the SPICE Toolkit and generic/mission-specific kernels for this purpose.

---

## 5. Earth Environment

Use progressively higher-fidelity models.

### Earth orientation

Use **IERS Earth Orientation Parameters** for polar motion and UT1-UTC when converting between inertial and Earth-fixed coordinate systems. Bulletin A provides rapid EOP estimates and predictions; Bulletin B provides final monthly values.

### Gravity

Begin with:

```text
point mass
→ J2
→ configurable spherical harmonics
→ EGM2008
```

NGA publishes EGM2008 spherical-harmonic data, complete to degree/order 2159 with additional coefficients beyond that. The runtime should allow selecting a much lower degree for performance-sensitive simulations.

### Atmosphere

Implement atmospheric drag using **NRLMSIS 2.x**, with a simpler exponential atmosphere available for fast simulations.

NRLMSIS accepts location, time, solar activity and geomagnetic activity and produces atmospheric density required for drag modelling.

Solar-activity inputs such as F10.7 can be obtained from NOAA's Space Weather Prediction Center datasets.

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

Initial spacecraft dynamics can be translational only.

Later versions should support:

- 6-DOF motion;
- quaternions;
- reaction wheels;
- thrusters;
- actuator limits;
- sensor noise;
- attitude-control laws;
- power generation/consumption;
- battery state;
- thermal constraints.

Subsystem models should support different fidelity levels so large constellation simulations do not require full 6-DOF subsystem simulation.

---

## 7. Launch Vehicles

Use the same entity system for launch vehicles.

```text
LaunchVehicle
 ├── Stage 1
 │    ├── engines
 │    ├── propellant
 │    └── dry mass
 ├── Stage 2
 ├── Fairing
 └── Payload
```

Support:

- thrust curves;
- throttle;
- propellant depletion;
- changing mass/inertia;
- atmospheric drag;
- staging;
- ignition/shutdown;
- payload deployment;
- guidance programs.

Mission events should drive transitions:

```text
T+0      ignition
T+150    MECO
T+153    stage separation
T+160    second-stage ignition
T+520    SECO
T+600    spacecraft deployment
```

Vehicle parameters should normally be explicit scenario inputs rather than inferred from public launch data.

---

## 8. Real-World Mission Integration

The digital twin maintains a **current best estimate of mission state**.

Inputs can include:

- spacecraft telemetry;
- GNSS/navigation solutions;
- ground tracking;
- operator-provided ephemerides;
- public orbital-element data;
- mission events and commands.

Support **CCSDS Orbit Data Messages** as a native interchange format, particularly OPM, OMM and OEM. CCSDS defines these formats specifically for exchanging spacecraft orbit information between operators and agencies.

For public Earth-orbiting objects, ingest Space-Track **GP/OMM** data and propagate it using SGP4. Space-Track currently exposes its catalogue through GP/GP-History and supports OMM formats.

Public GP/TLE-derived states must be treated as approximate catalogue information, not a substitute for precise operator ephemerides.

---

## 9. Predictive Simulation

At any point the live system can snapshot the complete state:

```text
WorldState(t0)
```

and create independent future branches:

```text
                         current state
                              │
            ┌─────────────────┼─────────────────┐
            ▼                 ▼                 ▼
          nominal         maneuver A        maneuver B
            │                 │                 │
            ▼                 ▼                 ▼
          +24 h             +24 h             +24 h
```

Branches can modify:

- maneuvers;
- spacecraft configuration;
- failures;
- payload schedules;
- ground-station availability;
- subsystem constraints.

The simulator should permit hundreds or thousands of branches to execute concurrently without invoking the renderer.

---

## 10. Uncertainty and Monte Carlo

Predictive results should ultimately include uncertainty.

Represent estimated states as:

```text
state vector
covariance
timestamp
reference frame
provenance
```

Provide:

- covariance propagation;
- measurement updates;
- EKF initially;
- UKF later;
- Monte Carlo parameter sampling;
- statistical result aggregation.

Example output:

```text
Nominal closest approach:       1.84 km
95% predicted interval:         1.21–2.63 km
Monte Carlo runs:               10,000
Probability threshold exceeded: 2.7%
```

---

## 11. 3D Interface

The GUI is an independent application consuming simulation snapshots.

Features:

- Solar System view;
- planet-centred view;
- spacecraft view;
- orbit trails;
- ground tracks;
- burns/thrust vectors;
- access lines;
- launch trajectories;
- uncertainty envelopes;
- event timeline;
- telemetry plots;
- simulation speed control;
- scenario branching.

NASA Blue Marble imagery/topography can provide Earth visual assets.

Visual interpolation should occur independently from physics integration so rendering frequency never changes numerical results.

---

## 12. Interfaces

Provide three primary interfaces:

```text
C++ API
Python API
CLI
```

Python should be used for:

- scenario creation;
- analysis;
- notebooks;
- Monte Carlo campaigns;
- optimization;
- plotting;
- scripting.

Example:

```python
mission = Mission("leo-demo")

sat = mission.spacecraft(...)
mission.propagate(hours=24)

fork = mission.snapshot().fork()
fork.maneuver(delta_v=[0.0, 12.0, 0.0])

result = fork.run(hours=48)
```

Scenario definitions should also support YAML/JSON.

---

## 13. Validation

Every physical model requires automated reference tests.

```text
Two-body propagation    analytical Kepler solution
Lambert solver          published test cases
Planet positions        JPL SPICE
Earth orientation       IERS reference data
Gravity                  EGM/reference cases
Orbit propagation        GMAT/Basilisk comparison
SGP4                     official/reference test vectors
Energy/momentum          conservation tests
```

Numerical correctness and reproducibility are primary product requirements.

---

## 14. Data Sources

| Data | Source |
|---|---|
| Planet/moon ephemerides | NASA/JPL NAIF SPICE |
| Reference frames/body orientation | SPICE kernels |
| Earth orientation | IERS EOP/Bulletins |
| Earth gravity | NGA EGM2008 |
| Atmospheric model | NASA/NRL NRLMSIS 2.x |
| Solar activity | NOAA SWPC |
| Public satellite states | Space-Track GP/OMM |
| Operational ephemerides | CCSDS OEM/OPM/OMM |
| Earth imagery/topography | NASA Visible Earth |
| Vehicle/subsystem parameters | Scenario/operator supplied |

All downloaded datasets should carry version, retrieval time, source and validity interval for reproducible simulations.

---

## 15. Implementation Plan

### Phase 1 — Simulation Core

Build:

- deterministic clock/event system;
- vectors/matrices/units;
- reference frames;
- numerical integrators;
- two-body/N-body propagation;
- SPICE integration;
- headless CLI.

**Milestone:** accurately propagate Earth-orbiting and interplanetary trajectories.

### Phase 2 — Spacecraft & Mission Engine

Add:

- spacecraft entities;
- propulsion;
- maneuvers;
- mission events;
- eclipses/access;
- checkpoints;
- YAML scenarios.

**Milestone:** execute complete reproducible missions without GUI.

### Phase 3 — Realistic Environment

Add:

- IERS Earth orientation;
- EGM gravity;
- atmospheric drag;
- solar radiation pressure;
- Earth-fixed ground infrastructure.

**Milestone:** high-fidelity Earth-orbit prediction.

### Phase 4 — Real-Time Digital Twin

Add:

- telemetry/state ingestion;
- CCSDS orbit-message support;
- Space-Track ingestion;
- state estimation;
- real-time clock mode;
- state reconciliation.

**Milestone:** synchronize a simulated spacecraft with a real orbital object.

### Phase 5 — Predictive Engine

Add:

- snapshots;
- copy-on-write simulation forks;
- accelerated/unbounded execution;
- parallel propagation;
- Monte Carlo;
- covariance/state uncertainty.

**Milestone:** continuously predict multiple alternative mission futures faster than real time.

### Phase 6 — Launch & 3D Interface

Add:

- staged launch vehicles;
- ascent simulation;
- interactive 3D renderer;
- telemetry/timeline views;
- graphical scenario branching.

**Milestone:** visualize launch-to-orbit-to-operations missions while the same kernel also operates headlessly.

---

## 16. Target End State

The finished platform should be capable of receiving the present state of a real or simulated mission and answering questions such as:

> Where will every vehicle be in 24 hours?

> What happens if this maneuver occurs ten minutes later?

> Will this spacecraft violate power, access, orbital or subsystem constraints?

> What is the probability of a predicted event under current uncertainty?

> How does the mission change if a component, ground station or maneuver fails?

The defining capability is therefore not simply **simulating spacecraft**.

It is:

**maintaining a computational representation of a mission, synchronizing it with reality, and evaluating possible futures faster than those futures occur.**

---

I'd use a C++26 monorepo with a modular simulation engine, keeping the GUI, Python bindings, and real-time infrastructure separate from the physics.

## Recommended repository structure

```
apsis/
│
├── CMakeLists.txt
├── CMakePresets.json
├── cmake/                  # Build configuration
│
├── libs/
│   ├── core/               # Fundamental types and utilities
│   │   ├── math/           # Vectors, matrices, quaternions
│   │   ├── time/           # UTC, TAI, TDB, simulation clocks
│   │   ├── units/          # Dimensional quantities
│   │   └── events/         # Event scheduling
│   │
│   ├── astrodynamics/
│   │   ├── frames/         # Reference-frame transformations
│   │   ├── ephemeris/      # SPICE integration
│   │   ├── propagators/    # Numerical integrators
│   │   ├── forces/         # Gravity, drag, radiation, thrust
│   │   ├── orbits/         # Elements, Lambert, maneuvers
│   │   └── geometry/       # Eclipse, visibility, access
│   │
│   ├── environment/
│   │   ├── celestial/      # Planets, moons, minor bodies
│   │   ├── atmosphere/
│   │   └── gravity/
│   │
│   ├── vehicles/
│   │   ├── spacecraft/
│   │   ├── launch/         # Rockets, stages, separation
│   │   ├── propulsion/
│   │   ├── attitude/
│   │   └── subsystems/     # Power, thermal, communications
│   │
│   ├── simulation/
│   │   ├── world/          # Entities and world state
│   │   ├── engine/         # Simulation lifecycle
│   │   ├── scheduler/      # Time-stepped/event execution
│   │   ├── snapshots/      # Checkpointing and replay
│   │   └── serialization/
│   │
│   ├── mission/
│   │   ├── planning/
│   │   ├── maneuvers/
│   │   ├── constraints/
│   │   └── operations/
│   │
│   ├── estimation/
│   │   ├── filters/        # EKF, UKF
│   │   ├── orbit/          # Orbit determination
│   │   └── covariance/
│   │
│   ├── prediction/
│   │   ├── branching/      # Alternative futures
│   │   ├── montecarlo/
│   │   ├── optimization/
│   │   └── analysis/
│   │
│   └── data/
│       ├── spice/          # SPICE adapters
│       ├── ccsds/          # OPM, OMM, OEM
│       ├── sgp4/
│       └── telemetry/
│
├── apps/
│   ├── cli/                # Headless mission execution
│   ├── viewer/             # Interactive 3D application
│   ├── gateway/            # Live telemetry ingestion
│   └── worker/             # Parallel predictive simulations
│
├── bindings/
│   └── python/             # pybind11 bindings
│
├── schemas/                # Scenario and API schemas
├── scenarios/              # Example mission definitions
├── assets/                 # Rendering assets
├── datasets/               # Data manifests and checksums
│
├── tests/
│   ├── unit/
│   ├── integration/
│   ├── validation/         # Reference physics comparisons
│   └── regression/
│
├── benchmarks/
├── tools/                  # Dataset download/conversion
├── docs/
│   ├── architecture/
│   ├── physics/
│   └── specifications/
│
└── .github/workflows/      # CI, tests, benchmarks
```

## Module dependency rules

Applications

CLI · Viewer · Gateway · Worker · Python

Mission · Prediction · Estimation

Simulation Engine

Astrodynamics

Environment

Vehicles

Core

Math · Time · Units · Events

Logical dependencies. The data adapters connect to the domain modules through explicit interfaces.

### Architectural rules

1. `core` has no domain dependencies. No SPICE, graphics, networking, or mission concepts.
2. `astrodynamics` is independently testable. It should support propagation without constructing a mission.
3. `simulation` owns authoritative state and time. Modules compute dynamics; the engine coordinates execution.
4. `prediction` operates on independent state snapshots. A predictive run must never modify the live simulation.
5. `data` isolates external formats and providers. Physics code should not depend directly on Space-Track, HTTP, or telemetry protocols.
6. `viewer` is read-only with respect to simulation state. It submits commands and visualizes results through defined APIs.

## Technology choices

| Component            | Technology                  |
| -------------------- | --------------------------- |
| Simulation engine    | C++26                       |
| Build system         | CMake + Ninja               |
| Linear algebra       | Eigen                       |
| Ephemerides          | NAIF CSPICE                 |
| Python bindings      | pybind11                    |
| Scenario definitions | YAML                        |
| Serialization        | Protobuf                    |
| 3D interface         | Qt 6 + rendering backend    |
| Telemetry streaming  | gRPC / Protobuf             |
| Parallel simulations | Local thread pool initially |
| Unit testing         | Catch2                      |
| Benchmarking         | Google Benchmark            |
| Package management   | vcpkg                       |
