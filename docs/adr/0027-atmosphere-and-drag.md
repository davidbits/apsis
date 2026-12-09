# 0027. Atmospheric density and drag

Status: accepted
Date: 2026-12-09

## Decision
New module `atmosphere` in `apsis-core`, no new crate. Density is a trait of the ITRF93 position and the epoch, so
NRLMSISE-00 (next ADR) derives its own latitude, longitude, height, UTC and space weather and plugs in with no change
to `Drag`. The exponential model is Vallado, *Fundamentals of Astrodynamics and Applications*, 4th ed. (2013), section
8.6.2, Table 8-4, p. 567: 28 bands, bases 0 to 1000 km, rho = rho0 exp(-(h - h0)/H), h the WGS 84 height from
`geodetic`; the band is the last base <= h, so below 0 km the first and above 1000 km the last (H 268 km) continue.
`Drag` adds -1/2 rho Cd A / m |v_rel| v_rel, v_rel = v - w x r in J2000: the atmosphere turns with the Earth, no winds,
w from the `rotation(3000, epoch)` call that gives the ITRF93 position. Cd and A are fixed properties of a spacecraft,
in `SpacecraftConfig`; `Scenario::forces` is one list per spacecraft, so spacecraft i's `Drag` holds its Cd A, and the
mass is `s.mass_at(t)`: dry plus propellant at the segment start less mdot t in a burn, exact (ADR 0016). `ForceModel`,
`Segment`, `Propagator`, `Run` unchanged; schema 2 (optional keys, ADR 0024); snapshot `VERSION` 4 (plan encoding).
```rust
pub trait Atmosphere: Send + Sync { // atmosphere.rs; Exponential now, NRLMSISE-00 next, each owning its data
    /// Mass density, kg/m^3, at `itrf93` m from the Earth's centre in ITRF93 axes at `epoch` (ET); NaN if unknown.
    fn density(&self, itrf93: &Vector3<f64>, epoch: Epoch) -> f64; }
pub struct Exponential; // Table 8-4 as a private const [(base km, rho0 kg/m^3, H km); 28]; epoch unused
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DragArea { pub coefficient: f64, pub area: f64 } // Cd, dimensionless; m^2 facing the wind; both > 0
pub struct Drag { atmosphere: Arc<dyn Atmosphere>, ephemeris: Arc<Ephemeris>, cd_area: f64 } // ForceModel, m^2
impl Drag { pub fn new(atmosphere: Arc<dyn Atmosphere>, ephemeris: Arc<Ephemeris>, area: DragArea) -> Self; }
// (R, w) = rotation(3000, s.epoch + t); a += -0.5 rho(R r) cd_area / s.mass_at(t) |v_rel| v_rel; else NaN (ADR 0018)
pub struct SpacecraftConfig { pub name: String, pub dry_mass: f64, pub drag: Option<DragArea> } // apsis-sim world.rs
// apsis_io::scenario: ForceTerm::Drag { model: AtmosphereModel }, pub enum AtmosphereModel { Exponential } (Copy,
// Serialize, Deserialize snake_case); no dataset. apsis_sim::snapshot::VERSION = 4 with its pinned literal.
```
```toml
forces = ["point_mass", { gravity_field = { degree = 70 } }, { drag = { model = "exponential" } }]  # drag once
[[spacecraft]]
drag_coefficient = 2.2   # Cd; finite and > 0; required of every spacecraft with a drag force, refused without one
drag_area_m2 = 10.0      # m^2, the same rule; the mass is dry_mass_kg plus propellant_mass_kg as today
```
Refusals: `forces[i]` repeats drag, needs an ephemeris, needs Earth with ITRF93 at start and end; unknown `model`: serde
at its line; `spacecraft[n].drag_coefficient`, `.drag_area_m2`: finite and positive, required by drag, need drag.

## Why
Prototype (not merged), `/home/davidyoung/claude-scratch/apsis-T-0117/`, against Orekit 13.1.9 `DragForce`,
`IsotropicDrag(10 m^2, 2.2)`, 1000 kg, Table 8-4 as a JPype `Atmosphere` on a WGS 84 `OneAxisEllipsoid` in ITRF (IERS
2010), `getVelocity` being Orekit's default body written out (a proxy cannot call default methods). Five circular
states at 2025-06-01T12:00 UTC, 225 to 775 km, latitudes 0 to 80 deg: |da|/|a| 2.9e-10, 1.0e-8, 1.4e-8, 5.5e-9,
2.8e-9, heights 0.2 to 0.85 mm apart (ITRF93 against IERS 2010) over H. On band bases they differed 3.1e-6 (200 km)
and 5.1e-6 (500 km), the table's jumps: test points stay over 1 m off a base. One day from a 300 km circle (51.6 deg,
DOP853, gm_de440, point mass and drag): decay of the semi-major axis 1981.0421 m against 1981.0400 m, 2.2 mm apart
(2.4 mm at worst), end position 0.135 m apart, of 147.7 km moved by drag. A drag call is 1.3 to 1.6 us (`rotation`
1.0, `geodetic` 0.10); the day takes 29 ms, 1.0 ms without drag. Tests (`apsis-core`, data): the five accelerations
within 5e-8 relative, the decay within 1 cm, the position within 0.5 m, against `tests/data/drag_orekit.csv` and script.

## Rejected
- Orekit `SimpleExponentialAtmosphere`: one band; the arc spans geodetic heights 298 to 313 km, across the 300 km base.
- An enum of models: NRLMSISE-00 would edit the enum and its match; a trait adds a type, as `ForceModel` does.
- Density from height alone: NRLMSISE-00 needs latitude, longitude and time. Height above a sphere: 21 km off at the
  poles, a factor 1.5 in density at 300 km. Clamping below 0 or above 1000 km: the table defines both.
- A constant 7.292115e-5 rad/s about J2000 z: 1.4e-4 to 2.6e-4 of the acceleration in 2025, the pole moved 0.35 deg by
  precession; `rotation` is called for R anyway. Sharing R with `GravityField`: a cached R breaks restore (ADR 0025).
- Cd and A on a scenario-wide force, or Cd A / m in `Segment`: the force lists are per spacecraft and the mass already
  reaches every force through `mass_at`, exact during a burn.
