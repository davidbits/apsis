# 0053. Attitude control

Status: accepted
Date: 2026-12-17

## Decision
**Sampled**: at t_k = start + k T (exact ns), held over [t_k, t_k+1); samples and pulse ends cut ADR 0049's attitude
steps (landed bit-exactly, method restarted), not the orbit's (a body-axes burn's joint step, yes). One epoch: ADR 0050
changes, events, the sample (mode and failures act from it), the output sample; z cuts there too. Else ADR 0049's bits.
**Wheels** (<= 6): axis g_i, spin inertia J_s, held motor torque u_i: h_i(t) = h_i(t_k) + u_i (t - t_k) N m s, closed
form, Omega_i = h_i / J_s - g_i . w; body J' w' = L_env + L_c - U - w x (J' w + H_w), J' = I(t) - S, S = sum J_s g g^T,
H_w = sum g_i h_i, U = sum g_i u_i. No friction (it would tie h to w), no magnetic torquers (no field model). At a
sample |u_i| <= u_max, Omega_i + u_i T / J_s in +-Omega_max: a saturated wheel only slows.
**Couples** (<= 12): thruster r_j, F_j (body), twin -r_j, -F_j: d_j = 2 r_j x F_j N m, no net force (one would need the
joint system every pulse). Pulse t_j = floor_ns(f_j T) from t_k, 0 under `min_on`; their tank (in dry mass) loses sum 2
|F_j| t_j / (Isp_j G0) kg, t_j cut to what is left; no actuator moves the orbit. Main thrust acts through the CoM.
**Sensors**: q_m = q (x) [sigma_a z_1..3 / 2; 1] / norm, w_m = w + b + sigma_w z_4..6, b constant; z: 6 normals of
`Draws::branch(seed, stream)` from word 2^56 (id + 1) + 32 k, a pure function of (seed, stream, id, k): no generator is
stored, restores, forks and threads seek k to the same bits; ADR 0039 sets `stream = k`, its own words from 0.
**Law**: dq = q_r^-1 (x) q_m (dq_4 >= 0), w_rB = q_m^-1 w_r, dw = w_m - w_rB; Regulator tau = -K dq_1..3 - C dw + w_m x
(J' w_m + H_w) + J' (q_m^-1 a_r - w_m x w_rB), K = 2 wn^2 J', C = 2 zeta wn J' (set wn rad/s, zeta); Damper -g J' w_m.
**Allocation** (failed out): couples -k_d H_w while dumping (max |Omega_i| / Omega_max: `above` to `below`), tau if no
wheels: f = D^T M^+ tau_c on f_j >= 0, / max(1, max f); wheels u = G^T (G G^T)^+ (sum d_j t_j / T - tau), clamped.
**Targets** (q_r body to frame): Inertial(q); Rtn(q): w_r = r x v / r^2, a_r = -2 (r . v) w_r / r^2; Align: TRIAD, the
primary exact (d2 within 1e-6 of d1: frame axis least along d1), w_r = d1 x d1' (Sun: 0, < 5e-7 zeta / wn rad); Slew by
P about e in D: P (s - sin(2 pi s) / 2 pi), s = (t - start) / D; Mode: Align, array normal to the mode's `pointing`.
```rust
pub struct Wheel { pub axis: Vector3<f64>, pub inertia: f64, pub torque: f64, pub speed: f64 } // apsis_core::control
pub struct Couple { pub position: Vector3<f64>, pub force: Vector3<f64>, pub isp: f64, pub min_on: f64 } // one of two
pub struct Sensors { pub attitude: f64, pub rate: f64, pub bias: Vector3<f64>, pub seed: u64, pub stream: u64 }
pub enum Law { Regulator { bandwidth: f64, damping: f64 }, Damper { gain: f64 } } pub struct Dump { pub above: f64,
    pub below: f64, pub gain: f64 } pub enum Direction { Frame(Vector3<f64>), Rtn(Vector3<f64>), Sun, Station(Station) }
pub struct Axis { pub body: Vector3<f64>, pub to: Direction } pub enum Target { Inertial(UnitQuaternion<f64>),
    Rtn(UnitQuaternion<f64>), Align(Axis, Axis), Mode(Vector3<f64>, Axis), Slew([UnitQuaternion<f64>; 2], Epoch,
    Duration) } pub struct ControlState { pub momentum: [f64; 6], pub propellant: f64, pub dumping: bool } // h_i, kg
pub struct Control { pub period: Duration, pub law: Law, pub target: Target, pub sensors: Sensors,
    pub wheels: Vec<Wheel>, pub couples: Vec<Couple>, pub dump: Option<Dump> } // wheels <= 6, couples <= 12
pub struct Command { pub torque: [f64; 6], pub on: [f64; 12] } pub enum ControlError { Value, Axis, Span, Gains }
pub struct Controller { ephemeris: Arc<Ephemeris>, control: Control, spin: Matrix3<f64> } impl Controller {
    pub fn new(ephemeris: Arc<Ephemeris>, c: Control, m: &MassProperties) -> Result<Self, ControlError>;
    pub fn command(&self, s: &Segment, t: f64, y: &Vector6<f64>, truth: &Attitude, mode: Option<&Mode>, z: &[f64; 6],
        out: u32, state: &mut ControlState) -> (Command, f64); // out: bit i wheel i, 8 + j couple j; error rad
    pub fn drive(&self, sample: f64, c: &Command, s: &ControlState, from: f64, until: f64) -> Drive; } // segment s
pub struct Drive { pub start: f64, pub until: f64, pub momentum: Vector3<f64>, pub torque: Vector3<f64>,
    pub couples: Vector3<f64>, pub spin: Matrix3<f64> } // propagator; Copy, serde: H_w(start), U, L_c, S
impl Propagator<'_> { pub fn drive(&mut self, d: Drive) -> Res<f64>; } // attitude's t to min(until, step end)
// ADR 0050 Failure + Wheel(u8), Couple(u8); Array + normal_body: Option<Vector3<f64>>; Environment + controller:
// Option<Controller>. apsis_sim: Option<Control> on SpacecraftConfig, Option<ControlState> on SpacecraftState,
// Option<(u64, Command, ControlState)> on SpacecraftCheckpoint: sample k, its command, the state at t_k.
impl Draws { pub fn sensor(seed: u64, stream: u64, id: SpacecraftId, k: u64) -> [f64; 6]; } // id < 4095, k < 2^51
```
```toml
[spacecraft.control]  # needs inertia_kg_m2 and attitude; refused with a `vehicle`; bandwidth * period_s <= 0.5
law = { period_s = 0.5, regulator = { bandwidth_rad_s = 0.05, damping = 0.7 } }  # or damper = { gain_s = 0.1 }
target = { rtn = [0.0, 0.0, 0.0, 1.0] }  # or inertial = q, slew = [q, q, utc, s], "mode", align = [[axis, to], [..]]
sensors = { attitude_deg = 0.001, rate_deg_s = 1e-4, bias_deg_s = [0.0, 0.0, 0.0], seed = 7 }  # 1 sigma; stream 0
wheels = [{ axis = [1.0, 0.0, 0.0], inertia_kg_m2 = 0.05, torque_n_m = 0.2, speed_rpm = 6000, speed0_rpm = 0 }]
couples = [{ position_m = [0.5, 0.0, 0.0], force_n = [0.0, 1.0, 0.0], isp_s = 220.0, min_on_ms = 20 }]
rcs_propellant_kg = 5.0  # dump = { above = 0.8, below = 0.2, gain_s = 0.01 }; failures + wheel = i, couple = j
```
`to`: "sun", [x, y, z] (frame), { rtn = [x, y, z] }, { station = "turin" }; q [qx, qy, qz, qw]. Refused: a value not
finite, of the wrong sign or over its limit; no actuator, > 6 wheels, > 12 couples; an axis off unit by 1e-9; actuators
spanning < 3 axes (least eigenvalue of sum g g^T + sum d^ d^T < 1e-9 trace); I_dry - S not positive definite; |q| off 1
by 1e-6; Align axes within 1e-6; `mode` without `normal_body`; a slew outside the run; not 0 < below < above <= 1;
`dump` without both; a failure index out of range. **Output** `<stem>.<name>.control.csv`:
`et_ns,error_rad,rcs_kg,dumping,w0_rad_s,..`; snapshot `VERSION` + 1. **Tests**, `apsis-core/tests/control_loop.rs`:
`wheels_conserve_momentum` (noisy slew, 1 h: 1e-11 a step); `single_axis_slew_is_the_recurrence` (principal z, a wheel,
90 deg, limit binding; theta_k+1 = theta_k + T w_k + T^2 a_k / 2 in `mpmath`: 1e-10 rad, 1e-12 rad/s, wheel 1e-9 rad/s);
`small_angle_settles` (full J, 1e-4 rad, wn 0.05, zeta 0.7, T 1 s; the sampled linear recurrence: 1e-5 theta_0, est.
5e-6, same 2 % settling). `apsis-sim/tests/control.rs`: `regulated_wheels_match_basilisk` (`bsk` ==2.12.2 wheels,
gravity gradient, this law a Python `SysModel` at 0.5 s after dynamics, RK4 0.01 s, ADR 0049's LEO, 30 deg to RTN, for
3000 s: [BN] 1e-8, 1e-10 rad/s, wheel 1e-7 rad/s); `sensor_noise` (1e5, KS sqrt(n) D < 1.949, bias mean 5 sigma /
sqrt(n), pinned bits); bit for bit: orbit untouched, resume at each sample, 1 or 8 threads, a failed wheel, dumping,
propellant; refusals. Wie et al. 1989: not open. **Tasks** (Rust lines), `apsis-core`: T1 `tests/control_law.rs` 190;
T2 `src/{control,lib}.rs` types, `new` 150; T3 `command`, `drive` 160; T4 `tests/control_loop.rs` 120; T5 after ADR
0049 T6 `propagator.rs` 120; T6 after T-0274 `subsystem.rs` 40; `apsis-sim`: T7 `random.rs`, its test 80; T8
`tests/control.rs` 150; T9 after ADR 0050 T5 `{world,run,snapshot,branch,campaign}.rs`, `apsis-net` `wire.rs` 250;
`apsis-io`: T10 `tests/control.rs` 200; T11 `scenario.rs` 220; T12 `trajectory.rs`, `apsis-cli` 150.

## Why
BRIEF 6; flight software and Basilisk's FSW are sampled, noise in a continuous rhs is undefined. No prototype: ADR 0049
gives 1.1 us an attitude step, 17 s at 1 deg/s: ~0.1 s a day at 1 Hz, 1 s at 10 Hz, + ~0.5 us a sample; orbit 0.284 s.

## Rejected
- Law in the rhs: no noise, unlocated kinks. Integrated wheel speeds: only for friction. Mean thrust: no `min_on`.
