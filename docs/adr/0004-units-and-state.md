# 0004. Units and state representation

Status: accepted
Date: 2026-12-08

## Decision
Physical quantities are bare `f64` and `nalgebra` vectors in SI (m, m/s, kg, N, m^3/s^2, rad), stated in rustdoc.
An unsuffixed name is SI; a non-SI value carries its unit in its name (`radius_km`, `inclination_deg`) and is
converted where it enters, at the crate boundary that produced it (`anise`, CCSDS, scenario files). Time is never
a bare `f64` except inside the integrator: everywhere else it is `hifitime::Epoch` or `Duration` (ADR 0003). A
Cartesian state carries its epoch and frame as fields; the integrator sees a raw `Vector6<f64>` (or `SVector`,
when the state is augmented) and `f64` seconds since the state's epoch. Dependencies, added with the core types:
`nalgebra` 0.35.0 (Apache-2.0, feature `serde-serialize`), `serde` 1.0.229 (MIT OR Apache-2.0), and
`hifitime` 4.3.2 (MPL-2.0, feature `serde`) as ADR 0003 pins it.

```rust
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CartesianState {
    pub epoch: Epoch,
    pub frame: FrameId,         // small Copy id, defined by ADR 0003
    pub position: Vector3<f64>, // m, relative to the frame origin
    pub velocity: Vector3<f64>, // m/s
}

impl CartesianState {
    pub fn to_vector(&self) -> Vector6<f64>; // [r; v], SI
    /// Same frame, epoch + Duration::from_seconds(t).
    pub fn advanced(&self, t: f64, y: &Vector6<f64>) -> Self;
}
```

## Why
BRIEF section 2 requires `f64`, SI internally, explicit frames and epochs. Prototype (not merged): two-body
acceleration and one RK4 step per option, LEO r = 7000 km, h = 10 s, `uom` 0.38.0, `nalgebra` 0.35.0, `criterion`
0.8.2, 20 samples of 1e6 steps, release, Ryzen 9 5900XT. All options give bit-identical states after 1e4 steps;
RK4 energy drift is 4.4e-9 after 1e5 steps. Lines are non-blank, rustfmt-formatted.

| Option | accel + RK4 | call site | extra types | 1e6 steps | caught at compile time |
|---|---|---|---|---|---|
| bare `f64`, `Vector6` | 4 + 11 | 2 | 0 | 53.3 ms | nothing |
| SI newtypes over the bare kernel | 4 + 11, + 14 wrapper | 3 | 9 | 57.9 ms | swapped r/v arguments |
| `uom`, split (r, v) | 5 + 21 | 12 | 6 | 40.3 ms | swapped arguments, r + v, any dimension |
| control: bare `f64`, split (r, v) | | | | 40.8 ms | nothing |

`uom` costs nothing at run time (40.3 against 40.8 ms on the same layout); the gap to `Vector6` is layout, not
units, and is input for ADR 0002. Its cost is code: `Vector3<Length>` adds, but `norm`, `dot` and `cross` need
`ComplexField` and scaling by another dimension needs `.map`: accel plus RK4 grows from 15 to 26 lines, the call
site from 2 to 12. It has no gravitational-parameter unit (a custom `ISQ` type built from volume over time squared), and a
mixed-dimension `Vector6` cannot exist, so every ODE crate boundary unwraps it anyway. Its serde output is the
same bare SI array as `f64`. The dimension errors it would catch inside force models are caught by the reference
test every model needs (rule 3); the errors that escape tests are km against m at boundaries, which the naming
rule confines to one conversion. A typed state advancing its `Epoch` each step costs 53.2 against 53.3 ms; the
integrator still takes raw vectors because ODE crates do and the Phase 4 state-transition matrix augments them.
The state is 80 bytes; its JSON round-trips an epoch with 1 ns digits exactly.

## Rejected
- `uom` 0.38.0: zero run-time cost, but 1.7 times the kernel and six times the call-site code, no `nalgebra` norms.
- SI newtypes: catch only swapped arguments, need `.0` at every `nalgebra` call, 9 % slower from repacking.
- Frame as a type parameter (or `sguaba` 0.10.7): frames are runtime data from scenarios and kernels, so each
  load needs an enum-to-type dispatch and each transform between runtime-chosen frames needs `dyn`.
- Frame and epoch in a separate context: a state leaving the propagator (snapshot, telemetry, branch) loses them.
- `anise` `CartesianState`: km and km/s, against SI internally; it stays at the ephemeris boundary.
- Typed state inside the integrator: ODE crates take `SVector<f64, N>`; no measured gain.
