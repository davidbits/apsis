# 0008. Ephemeris and frame API

Status: accepted
Date: 2026-12-08

## Decision
Module `ephemeris` holds `Ephemeris`: the one `Almanac` (ADR 0003) and a GM table, loaded once from kernel paths the
caller resolves (`dataset::locate` stays in `apsis-io`, ADR 0007), shared as `Arc<Ephemeris>`. `state` gives a body
relative to `frame.centre` in `frame.orientation` axes, geometric (no aberration: gravity needs instantaneous
positions), in m and m/s (anise's km times 1e3, ADR 0004). Each GM comes from a new pinned dataset, NAIF's
`pck/gm_de440.tpc` (12406 bytes, SHA-256 `924ddf4fb9ead9fe8a1aa55780bcabde40b09d00065d58226e24b68d8092f140`), the values
DE440 was fitted with, read by anise's `naif::kpl::parser::parse_file`; `ThirdBody`, N-body and SPICE tests all use
`Ephemeris::gm` (Earth: 3.9860043550702266e14 m^3/s^2, not 3.986004418e14). `ThirdBody` (in `force`) adds, for body b at
s from `segment.frame.centre`, a += mu_b ((s - r)/|s - r|^3 - s/|s|^3), without the indirect term when the centre is the
SSB (NAIF 0); the central body is a `PointMass`. A failed lookup adds NaN, which the propagator reports as
`StepSizeUnderflow`; scenario validation checks kernel coverage first. `transform` changes frames; Phase 1 supports any
SPK centre with J2000 axes. anise refuses every rotation, even to its built-in ECLIPJ2000, with `NoOrientationsLoaded`
until a BPC is loaded, so ecliptic and body-fixed (ITRF93) axes come with the Phase 3 Earth BPC. Orbital frames depend
on the spacecraft state, so they are rotations, not `FrameId`s: RTN stays `maneuver::rtn_to_inertial`; LVLH is Orekit's
`LVLH_CCSDS` (x = T, y = -N, z = -R), added beside RTN by its first consumer. No cache layer.

```rust
pub struct Ephemeris { almanac: Almanac, gm: BTreeMap<i32, f64> } // Send + Sync; NAIF id to m^3/s^2
#[derive(Debug, thiserror::Error)] // sources boxed: AlmanacError is 120 bytes
pub enum EphemerisError {
    #[error("kernel {path}")] Kernel { path: PathBuf, source: Box<anise::errors::AlmanacError> },
    #[error("GM kernel {path}")] GmKernel { path: PathBuf, source: Box<anise::structure::dataset::DataSetError> },
    #[error("no GM for NAIF body {0}")] NoGm(i32),
    #[error("ephemeris lookup")] Lookup(#[source] Box<anise::errors::AlmanacError>), // coverage or axes
}
impl Ephemeris {
    pub fn load(kernels: &[&Path], gm: &Path) -> Result<Self, EphemerisError>; // SPK now, BPC in Phase 3
    pub fn gm(&self, body: i32) -> Result<f64, EphemerisError>;
    pub fn state(&self, body: i32, frame: FrameId, epoch: Epoch) -> Result<CartesianState, EphemerisError>;
    pub fn transform(&self, state: &CartesianState, to: FrameId) -> Result<CartesianState, EphemerisError>;
}
pub struct ThirdBody { ephemeris: Arc<Ephemeris>, body: i32, mu: f64 } // force.rs; s from `state` at seg.epoch + t
impl ThirdBody { pub fn new(ephemeris: Arc<Ephemeris>, body: i32) -> Result<Self, EphemerisError>; }
```

## Why
Prototype (not merged): `anise` 0.10.6, pinned `de440s.bsp`, CSPICE N0067 (`spiceypy` 8.4.0), 2025-06-01T12:00:00
TDB (802051200.0 s). SPICE `spkezr` (J2000, geometric), m and m/s; anise is bit-identical (0 m, 0 m/s) to both, to
the Sun from Earth and to an Earth-centred state moved to the SSB by `transform_to`:
- Earth to Moon: (-302965511.4911338, 212802985.83333626, 111954339.18139213), (-681.7250569351359,
  -655.9339683581068, -363.0716537093028). Sun to Earth: (-49638467904.08658, -131521870331.71053,
  -57012357208.67075), (27673.80440588828, -9038.270002593357, -3917.13955655649).
- GM: anise rounds the printed digits correctly; SPICE `bodvrd` is 1 ulp low for bodies 10, 399, 301 and 5
  (398600.43550702266 against 398600.4355070226 km^3/s^2), so a test against `bodvrd` allows 1 ulp.
- Cost, Ryzen 9 5900XT, release, best of 7 x 1e6, 0 allocations each: Moon from Earth 795 ns (`translate`), 862 ns
  (`transform`); Sun from Earth 1011 and 1067 ns; Moon from its barycentre 484 ns, so the cost is per SPK segment.
  Loading: 21 ms, 35 allocations. Sun and Moon add 1.9 us per stage: a 24 h LEO DOP853 run (about 9200 stages) is
  18 ms, 5e6 times real time. A cache would not be bit-identical to SPICE; the Phase 1 Criterion benchmark decides.
  The epoch sum rounds to 1 ns: at most 15 um of Sun position.

## Rejected
- GM from anise constants (0.10.6 has none), scenario input or a table in code (two sources for one body), or
  anise's `convert_tpc` into the `Almanac` (it also needs `pck00011.tpc`, a dataset Phase 1 does not use).
- `translate` inside `state`: 5 to 8 % faster, but mislabels J2000 axes. Aberration: light time waits for Phase 4.
- Battin's F(q): direct minus indirect cancels to eps x mu/|s|^2 = 1.3e-18 m/s^2 for the Sun at LEO, 2e-12 of the term.
