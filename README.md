# Apsis

A headless, deterministic space-mission simulation engine in Rust. It propagates spacecraft from a scenario
file and writes trajectories and events. Apsis is under construction: Phases 1 and 2 of the plan (simulation
core, spacecraft and mission engine) are built, and Phase 3 (high-fidelity environment) is being completed. `BRIEF.md` is the vision; `docs/plan.md` says what is done.

## What works today

- Two-body propagation (universal variables) and numerical propagation with RK4, DOPRI5 and DOP853; checked
  against Vallado's examples and an independent Kepler-equation reference.
- Keplerian and Cartesian states, UTC boundaries, and J2000, Earth-fixed (ITRF93), RTN and body-centred
  frames from NAIF kernels; checked against CSPICE.
- Third-body gravity from planetary and minor-body ephemerides (Sun, Moon, planets, Phobos, Deimos).
- Earth gravity field up to EGM2008, degree and order 70 benchmarked; checked against Orekit.
- Atmospheric drag (exponential and NRLMSISE-00 with observed space weather) and solar radiation pressure
  with eclipse shadowing; checked against Orekit.
- Impulsive and finite burns with mass depletion (rocket equation) and Lambert targeting (Vallado, Curtis,
  Battin and GMAT cases).
- Eclipse events (CSPICE `gfoclt`), ground-station access windows with masks and availability (CSPICE
  `gfposc` and `gfuds`).
- Fidelity profiles: named force and integrator sets chosen per scenario or per spacecraft.
- Snapshots, resume and replay of a run.

Determinism: the same input and seed give the same output, including after snapshot and restore.

Not built yet: in Phase 3, line of sight between spacecraft and the tightened Orekit arcs of its
milestone; then Phase 4 (branching predictions, Monte Carlo), Phase 5 (telemetry, orbit determination, SGP4,
service API), Phase 6 (attitude, subsystems, launch) and Phase 7 (3D viewer).

## Run a scenario

```sh
cargo xtask fetch                                    # download the pinned datasets into the cache
cargo run --release -p apsis-cli -- validate scenarios/leo-24h.toml
cargo run --release -p apsis-cli -- run scenarios/leo-24h.toml --out leo.csv
```

`validate` prints `ok <path>`. `run` writes `leo.leo.csv` (one trajectory file per spacecraft, named
`<stem>.<spacecraft>.csv`; use `.bin` for the binary format) and `leo.events.csv` (columns `et_ns,spacecraft,other,detector,rising,...`; `other` is the second
spacecraft of a line-of-sight event, empty otherwise), then prints a summary.
`--snapshot-every <s>` also writes `<stem>.<k>.snp`; `--from <snapshot>` resumes; `--speed <factor>` paces
the run in simulated seconds per wall second. To propagate again and report whether the record is identical:

```sh
cargo run --release -p apsis-cli -- replay scenarios/leo-24h.toml --record leo.csv
```

Excerpt of `scenarios/leo-24h.toml`:

```toml
schema = 2
epoch_utc = "2025-06-01T12:00:00Z"   # the initial state of every spacecraft is at this epoch
duration_s = 86400.0                 # ET (TDB) seconds, as are all durations
output_step_s = 60.0
frame_orientation = 1                # NAIF id, J2000; the frame centre is the central body
forces = ["point_mass"]              # every spacecraft, summed in this order
central_body = { naif_id = 399, mu_m3_s2 = 3.986004418e14 }
integrator.dop853 = { rtol = 1e-12, atol = 1e-12, max_steps = 100_000 }

[[spacecraft]]                       # SpacecraftId(0)
name = "leo"                         # unique, [A-Za-z0-9_-]+: it names the output file
dry_mass_kg = 500.0
propellant_mass_kg = 0.0
initial_state.keplerian = { semi_major_axis_m = 6878000.0, eccentricity = 0.01, inclination_deg = 51.6,
  raan_deg = 30.0, arg_periapsis_deg = 0.0, true_anomaly_deg = 0.0 }
```

Shipped scenarios in `scenarios/`:

- `leo-24h`: one LEO orbit, one burn.
- `leo-gravity`: EGM2008 field, Sun, Moon.
- `leo-drag`: two areas decaying under drag.
- `leo-storm`: May 2024 storm, observed weather.
- `leo-stations`: one site, three masks.
- `leo-crosslink`: a GEO relay and a LEO spacecraft, line of sight past the Earth.
- `constellation-profiles`: four LEO spacecraft, two profiles.
- `geo-pair` (also `.json`): GEO, Sun, Moon, burns.
- `geo-radiation`: GEO solar radiation pressure.
- `lunar-orbit`: two days around the Moon.
- `mars-cruise`: thirty-day heliocentric cruise.
- `mars-phobos`: Mars orbiter, Phobos, eclipses.

## Check it

`cargo xtask check` is the gate: architecture layering, formatting, typos, markers, clippy, tests, doctests,
docs, licences and unused dependencies. Use `-p <crate>` for one crate. The data tests need the datasets, so
run `cargo xtask fetch` first (`cargo xtask verify` does).

## Layout

- `crates/apsis-core`: physics: time, frames, elements, Kepler, forces, propagator, ephemeris, events.
- `crates/apsis-sim`: clock, scheduler, world, run loop and snapshots.
- `crates/apsis-io`: dataset manifest, scenario loading, trajectory and event files.
- `apps/apsis-cli`: the `apsis` command (`validate`, `run`, `replay`).
- `scenarios/`: shipped scenario files.
- `docs/adr/`: one-page decisions.
- `docs/plan.md`: done, in progress, next, and the roadmap.
- `docs/benchmarks.md`: propagation benchmarks, one machine.

## How it is built

Decisions are recorded as ADRs in `docs/adr/`. Every physical model is tested against an authoritative
reference (Orekit, CSPICE, GMAT or published values) before it merges. The code is written by AI agents
(Claude Code) working on task contracts in `tasks/`, checked by the gate and reviewed before merge, as
`CLAUDE.md` describes.

## Licence

MIT, see `LICENSE`.
