# 0053. Attitude control

Status: accepted
Date: 2026-12-17
Amended by ADR 0056 (2026-12-24): X^+ is taken by `symmetric_eigen` of the Gram matrix, not nalgebra's `pseudo_inverse`.
Amended (2026-12-24) by "Amendment: the loop" below: `Propagator::drive`, the run and the tasks from T4 on.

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

## Amendment: the controller
2026-12-18. t segment ET s, e = `s.epoch` + t, T = `period` s (T_ns ns); frame: `s.frame`'s axes, else body; G, D:
columns g_i, d_j = 2 r_j x F_j, zero past the counts or for bit i, 8 + j of `out`; X^+ = `pseudo_inverse(1e-9 tr X)`; *
Hamilton; n() normalised; +-dq: sign so dq_4 >= 0; [x: v]: a wrong x gives v; l_min least eigenvalue; a90: a by 90 deg.
1. **`new`**, by group. `Value`: > 6 wheels, > 12 couples, none, `dump` without both; a non-finite number, <= 0
   (`period`, wn, zeta, gains, J_s, u_max, Omega_max, `isp`, D) or < 0 (`min_on`, sigma). `Axis`: ||u| - 1| > 1e-9 for g
   and axes, > 1e-6 for q; |b1 x b2| < 1e-6. `Span`: not l_min(Sum g g^T + Sum n(d) n(d)^T) >= 1e-9 tr (d = 0: NaN);
   l_min(`m.at(0.0).start` - S) <= 0. `Gains`: wn T > 0.5; not 0 < below < above <= 1. `spin` S = Sum J_s g g^T (all).
2. **`command`** at t_k: `state` holds h(t_k-1), propellant, `dumping` from k - 1 (k = 0: initial), returns them at t_k:
   the checkpoint's, beside the command, for `drive` and (`held`) k + 1. (a) h_i += `held`.torque_i T; H_w = Sum g_i
   h_i; Omega_i = h_i/J_s - g_i . w (true w); J' = `inertia_at(t)` - S; z_1..3, z_4..6 on body x, y, z: q_m = q *
   n(sigma_a z_1..3/2; 1), w_m = w + b + sigma_w z_4..6. (b) Target (q_r; w_r, a_r frame), none on a failed lookup or r
   x v = 0. `Inertial`(q): (q, 0, 0). `Rtn`(q): C = `rtn_columns(r, v)`, w_o = r x v/r^2: (quat(C) * q, w_o, -2 (r . v)
   w_o/r^2). `Align`, b_i to d_i at e: `Frame`(u) u, d' 0; `Rtn`(u) C u, w_o x d; `Sun` n(`apparent_sun`(s.frame, e) -
   r) (-r if Sun-centred), 0; `Station` [p; p'] `inertial`(s.frame, e), d = n(p - r), d' = (I - d d^T)(p' - v)/|p - r|;
   |d1 x d2| < 1e-6: d2 = e_m, m the first least |d1_m|; B = [b1, n(b1 x b2), B_1 x B_2], F alike: (quat(F B^T), d1 x
   d1', 0). `Mode`(n, a): `Align`((n, `Rtn`(`pointing`)), a), else `Sun`. `Slew`([q0, q1], t0, D): dq = +-q0^-1 q1, P =
   2 atan2(|dq_v|, dq_4), ax = n(dq_v), s = ((`s.epoch` - t0) ET s + t)/D; s <= 0 or P = 0: (q0, 0, 0); s >= 1: (q1, 0,
   0); else (q0 * (ax, P (s - sin(2 pi s)/(2 pi))), q0 ax P (1 - cos 2 pi s)/D, q0 ax 2 pi P sin(2 pi s)/D^2). (c) dq =
   +-q_r^-1 q_m; error 2 atan2(|dq_1..3|, dq_4), NaN without target; tau the Decision's (`Regulator` 0 then). rho =
   max_live |Omega_i|/Omega_max (none: 0); `dumping` = rho > above if off, rho >= below if on; no `dump`: off. (d) tau_c
   = -k_d Sum_live g_i h_i if dumping, tau if none lives, else 0. A = all; f_A = D_A^T (D_A D_A^T)^+ tau_c, drop f_j < 0
   from A, repeat; f /= max(1, max f); t_j = floor(f_j T_ns)/1e9, 0 if < `min_on`; mdot_j = 2 |F_j|/(Isp_j 9.80665); M =
   Sum mdot t > m_p: t_j = floor_ns(t_j m_p/M), `min_on` again; m_p = max(0, m_p - Sum mdot t). (e) u = G^T (G G^T)^+
   (Sum d_j t_j/T - tau); clamp u_i to +-u_max, then [min(0, -Omega_max - Omega_i), max(0, Omega_max - Omega_i)] J_s/T.
3. **`drive`**(t_k, c, state at t_k, from, until), t_k <= from < until <= t_k + T: (from; least of until, t_k + on_j in
   (from, until) if on_j < T; Sum g_i (h_i + u_i (from - t_k)); Sum g_i u_i; Sum d_j for on_j > from - t_k; S).
4. **Tests** `tests/control_law.rs`, 1e-12. Base: J2000, I diag(101, 201, 301), wheels x, y, z (J_s 1, u_max 10,
   Omega_max 1e3), T 1, `Regulator` 0.1, 0.5, `Inertial`(1), r 7e6 x, v 7e3 y, q 1, w 0; u = -tau. `refusals`, a change
   each (two: first group): 7 wheels, 13 couples, `dump` no couple, NaN J_s: `Value`; |g| 1 + 2e-9, |q| 1 + 2e-6,
   `Align` x, n(1, 1e-7, 0): `Axis`; wheels x, y; r || F; J_s,x 101: `Span`; wn 0.6, below = above: `Gains`.
   `regulator`: h (1, 2, 3), held (0.1, -0.2, 0.3), q x 0.2 rad, w (0.01, 0.02, 0): u (2 sin 0.1 + 0.034, 0.433,
   -0.016), 0.2, h (1.1, 1.8, 3.3) [K: u_x -0.1657; gyro: u_y 0.367]. `measurement`: q target z90, sigma 0.002, 1e-3, b
   5e-4 z, z (10, 0, 0, 2, 0, 0): u (0.039999000075, 2e-4, 0.015), 2 atan 0.01 [order: u_y -0.0398]. `rtn`: r 7e6 y, v
   (-7e3, 70, 0), `Rtn`(x90), q = q_r (0.5 each), w 1e-3 y: 0, u_y 4e-6 [order: 2 pi/3; a_r: -4e-6]. `align`: x to y, y
   to -x: pi/2, u_z -6 sqrt 0.5 [B F^T: +]; x, y to x: 0; x, z to `Rtn` x, z: 0, u_z -0.03; `Mode`(z, x to z), -x: pi/2,
   u (0, 4 sqrt 0.5, -0.03). `slew`: [1, z90], t0 e - 10 s, D 40 s, q z(pi/8 - 1/4), w pi/80 z: 0, u_z -3 pi^2/16; q 1,
   w 0, t -20: 0, u 0; t 40: pi/2. de440s, `access.rs` `ET_MASK`, `INIT`, q by TRIAD: `sun`: x to `Sun`, z to z: 0 [no
   light time: 1e-4], as `Mode`(x, z to z), no mode; `station` (+ earth_bpc): Turin: 0, u -C q_r^-1 w_r; `no_coverage`
   (without): NaN, u 0. `wheels`: + (0.6, 0.8, 0), I_dry diag(100, 200, 300) + S, `Damper` 0.1, b 0.1 x: u (0.82, -0.24,
   0, 0.3); u_max,0 0.5, h_1 -100.5, h_3 99.9, Omega_max 100: (0.5, 0, 0, 0.1) [w_m: u_3 0.16]; h 0, bit 3: (1, 0, 0,
   0). `couples`: base, bits 0-2 out, d +-x, +-y, +-z (0.5 N at 1 m, 200 s, 20 ms, 1 kg), `Damper` 1, w (-1/300, 1/1400,
   -1/30000): on_0 0.333333333, on_3 0.142857142, 0.99975721042609 kg; w (-0.02, 0.005, 0): 1, 0.5; bit 8: on_3; 1e-4
   kg: 0.1372931, 0.058839899. `dumping`: + those, (0.8, 0.2, 0.001): h_0 900: on, on_1 0.9 (1 ns), u_0 -0.9; 500 keeps
   either; 150: off; bit 0, 900: off. `drive`: wheels x, (0, 0.6, 0.8) (J_s 1, 2), couples x, y; h (2, -1), u (0.1,
   -0.2), on (0.5, 0.75), t_k 100, 100.25 to 101: cuts 100.5, 100.75; momentum (2.025, -0.63, -0.84) + (0.025, -0.03,
   -0.04) a piece; torque (0.1, -0.12, -0.16); couples (1, 1, 0), y, 0; spin [1, 0, 0; 0, 0.72, 0.96; 0, 0.96, 1.28].
5. **Rust**: `command(&self, at: &Sample, state: &mut ControlState) -> (Command, f64)`, `Sample<'a>`: the rest and
   `held: Command`, pub (clippy's `too_many_arguments`; (a) needs `held`). Sizes: T1 265 (15 behaviours), T2 70, T3 170.
6. **Settled while building** (T-0292, T-0293; 2026-12-19). "None on ... r x v = 0" binds only a target on the RTN
   axes (`Rtn`, an `Align` with an `Rtn` direction, a `Mode` that points); the others keep theirs. A non-finite
   number anywhere is `Value`, before `Axis`; a non-finite I - S is `Span`. A pulse equal to `min_on` fires; rho
   equal to `above` stays off, equal to `below` stays on. Pulses are floored to whole ns with no rounding guard,
   so one on the grid may come out 1 ns short, and the propellant after a cut may be 5e-13 kg, not 0. A `Slew`
   with P = 0 holds q0 for every s. `command` needs the segment's inertia: without it J' is NaN and the clamp
   gives -u_max, so T4 and T11 refuse a control without `mass_properties` before it is reached.

## Amendment: the loop
2026-12-24. It replaces `Propagator::drive`'s signature, `Environment`'s `controller`, the cost under "Why" and T4 to
T12. "Measured" is by the prototype, `/home/davidyoung/claude-scratch/apsis-T-0385/` (`README.txt`; not merged): release
build, DOP853 1e-12. A *piece* is one `drive` call; a *hold* is [t_k, t_k+1). t is segment ET s.

1. **`Propagator::drive`**, the only call that advances a driven segment, its orbit step included.
   ```rust
   pub fn drive(&mut self, d: Drive) -> Res<[f64; 2]>; // [attitude's t, orbit's t], equal once the step is crossed
   pub fn heading(&self) -> Option<(f64, Attitude)>;   // the attitude's own t and value there; None without one
   ```
   - *Split segment* (no body-axes thrust). If the attitude is level with the orbit, `drive` first takes one whole orbit
     step, `step`'s bits, never cut by the loads. Then it takes the attitude's sub-steps from `d.start` to
     min(`d.until`, orbit's t) and lands there bit for bit. The method starts afresh in each piece.
   - *Joint segment* (body-axes thrust). `drive` takes one joint step, cut to end at min(`d.until`, segment end), so the
     two times are always equal. The method starts afresh in each piece: at its start or, with a force's edge within
     `CARRY` ahead and before the piece's end, on the edge's far side, carried under the loads of `d`.
   - *Step length*. A cut keeps the larger of the lengths proposed before and after it. A driven split piece passes on
     the length asked for (`RawAttitude.h`), not `init`'s, which is clamped to the piece: with that one, a pulse's last
     nanosecond set the step of every later RK4 piece and the run did not end. The retake just before a force's edge
     applies only to an edge before the piece's end.
   - *Caller*, until the two times are equal, then again for the next step: `(t, truth) = p.heading()`; if t = t_k: y =
     `p.interpolate(t)` (`p.checkpoint().y` if level), `command`; then `[t, o] = p.drive(ctrl.drive(t_k, &command,
     &state, t, t_k+1))`.
   - *Refusals*, checked in this order, nothing changed by one:

     | Call | Returns |
     |---|---|
     | `drive`, no attitude; segment integrated backward; not `start` < `until` (so NaN) | `InvalidConfig` |
     | `drive`, `start` not the attitude's t, bit for bit (a piece skipped, repeated or overlapping) | `OutsideStep` |
     | `drive` at the segment's end | `Ok([end, end])`, nothing done |
     | `step` while the attitude is behind the orbit | `OutsideStep` |
     | `attitude(t)`, t outside [step start, attitude's t] | `OutsideStep` |

     `until` may be past the step, the segment or infinite. A non-finite load or a singular I - S gives
     `StepSizeUnderflow`, a spent budget `MaxSteps`; after these two the propagator is spent, as after `step`'s.
   - *While behind*, `interpolate` and `locate` work over the whole orbit step. `attitude(t)` retakes a sub-step under
     the drive that made it: the last with `start` <= the sub-step's start, kept until the next orbit step.
   - *`step`* on a level driven segment is allowed and unloaded (a joint one starts afresh).
   - *`Checkpoint`* has no new field. Level, `checkpoint` is the present point; behind, the start of the orbit step, the
     last point where orbit and attitude share a t. The caller keeps the hold in force there (item 3), restores and
     drives the same pieces. Measured: a restore after 154 to 184 pieces spread over each of six runs (split and joint,
     DOP853 and RK4, wheels, couples dumping, T 1 and 0.3 s, noise) and at each level point of ten runs with a force's
     edge: 0 differ.
   - *Never driven*: today's path; the end's bits after 24 h equal the merged code's, with and without an attitude.
     Instructions + 0.06 % (tumble), + 0.30 % (point mass alone, 37 an orbit step), with `#[inline(always)]` on the
     step's body: not zero, because the step loop now takes its limit as an argument.

   Rejected: *`step` for the orbit and `drive` for the attitude*: a flag must then tell `step` whether to turn the
   attitude. *A closure asked for each drive*: the run must integrate the subsystems between the orbit step and the
   samples (item 3). *Cutting the orbit step at samples*: a step per hold where a LEO orbit needs about 1 in 115 s.
   *Drives or the attitude's own t in `Checkpoint`*: serialised at every checkpoint to save retaking one step. *Not
   starting the joint method afresh*: its first stage has the old loads; 155 of 155 restores differed and the slew's
   error rose from 1.3e-15 to 1.8e-8 rad. *A new error variant*: both cases exist.
2. **Right-hand side.** In the Euler equation only, with i = `inertia_at(t)` and L_env as today: undriven w' = i^-1
   (L_env - w x i w), today's expression and bits; driven, J' = i - `d.spin`, w' = J'^-1 (L_env + `d.couples` -
   `d.torque` - w x (J' w + `d.momentum` + `d.torque` (t - `d.start`))).
   - S leaves i here and nowhere else: h_i is the wheel's absolute spin momentum (it includes J_s g . w), so J' w + H_w
     is the total. The gravity gradient keeps the full i: the wheels' mass is there. Rejected: I - S as
     `Segment.inertia`, which would change the gravity gradient and be subtracted twice by `command`.
   - H_w(t) is the closed form: with H_w frozen at the piece's start, the gyrostat of item 4 is off by 5.4e-3 rad/s.
     Rejected: h_i as integrated states, whose error would enter momentum conservation, for no gain without friction.
   - ADR 0043's dTT/dET multiplies w' in an Earth-centred segment, while h_i advances in ET as the samples do. Total
     momentum is therefore off by at most 3.4e-10 of what is exchanged (measured 6.2e-11 of |H|), as that ADR's mass
     flow. Rejected: a factor on U, which would make `ControlState` depend on the frame.
3. **The run** (`apsis-sim`).
   ```rust
   pub struct Held { pub next: u64, pub command: Command, pub state: ControlState, pub error: Option<f64> } // Copy
   // serde. `next`: the next sample's k; the rest is sample next - 1's, before the first zero, the initial state, None.
   // SpacecraftConfig + control: Option<Control>; SpacecraftState + control: Option<ControlState>, at its epoch;
   // SpacecraftCheckpoint + control: Option<Held>, at `step_start`, before a sample due there; WorldError + Control.
   impl Run<'_> { pub fn held(&self, id: SpacecraftId) -> Option<&Held>; } // in force at the last output sample
   impl Sunlight { pub fn ephemeris(&self) -> &Arc<Ephemeris>; }           // apsis_core::subsystem
   ```
   - **Samples**: t_k = (plan start + k T - segment epoch), an exact `Duration`, `to_seconds()`. k runs on across
     segments; a hold or a pulse under way goes on into the next segment. Rejected: k from 0 in each segment: an impulse
     would repeat the noise.
   - **One epoch**, in order: crossings and acts (ADR 0050: modes, failures); maneuvers, burns and burn stops (a new
     segment); the control sample; the output sample. So sample k sees y after an impulse at t_k, the mode and failures
     set at t_k; an output at t_k shows the state after command k. Rejected: output first: a restart from it would hold
     a command its row does not show.
   - **`Track::step`**, controlled: (a) if a sample is due at `heading`'s t, take it; (b) one `drive` piece; (c) after
     the piece that stepped the orbit: `locate`, then `operate` over the whole step, so the mode at each later sample is
     known; (d) again from (a) until level; (e) `margins`. One rule in (a), "due if t_`next` <= t", also serves
     `state_at`, for an output on t_k at a step's end; taking it early changes no bit. `Track` keeps the `Held`s of the
     current step to read any epoch in it: h_i = `state`.h_i + u_i (t - t_k); propellant and `dumping` as `state` (after
     the pulses commanded). Everything outside `Track` sees the attitude level with the orbit. Rejected: `operate` after
     the last piece, as today after `step`: a mode change inside the step would miss the samples behind it. `Held` in
     `SpacecraftState`: the world would carry the run's cursor.
   - **Mode and failures**: `mode` = that of the last `Sub` at or before t_k, None without subsystems. `out` = the bits
     of `Failure::Wheel(i)` (i) and `Couple(j)` (8 + j) at epochs <= t_k, read from the acts, not stored: a failure acts
     from the next sample and a pulse under way ends as commanded. Rejected: cutting the hold at a failure, a sample off
     the grid. `Health::after` ignores the two. A craft with a control and no subsystems accepts only these two acts.
   - **The controller** is built by `Run::with_subsystems` from `SpacecraftConfig.control`, `mass_properties` and
     `environment[i].sunlight.ephemeris()`. Rejected: a built one in `Environment` (the Decision): it is outside the
     plan, so outside the snapshot's digest, and `configure` or a campaign could not change it.
   - **Refusals.** `World::new`: `WorldError::Control` for a control without `mass_properties`, or a control and a
     `ControlState` not both present; `mass_properties` already needs an attitude, so `command` never lacks an inertia.
     `RunError::InvalidPlan`: a `ControlError`; no `environment[i]`; a wheel or couple failure without a control or out
     of its range; a `ControlState` not finite, propellant < 0 or nonzero past the wheels' count; a resumed `Held`
     present without a control or absent with one. Rejected: a check in `command`: it runs at every sample.
   - **Same bits.** *Resume*: retake the step from `step_start` with its `Held`. *Fork*: the same, and a changed future
     cannot reach a sample before the fork. *Threads*: noise is `Draws::sensor(seed, stream, id, k)`; each run owns its
     controller and no state is shared. `VERSION` 21. Rejected: a stored generator or the step's drives in the
     checkpoint: both follow from k and `Held`.
   - **`Branch::configure`, `displace`** keep the `Held` in force at t0 (from the retake that gives Phi, which now needs
     the environment), so t0 need not be a sample. They refuse, as `BranchError::Spacecraft`, a control added or
     dropped, a changed `period` or number of wheels or couples. A campaign sets `stream` = k for branch k through
     `configure`, so the past keeps its noise. Rejected: writing `stream` into the plan alone: the retaken step would
     change.
   - **`Array.normal_body`** (its own task): the power uses the actual attitude, so `operate` runs after each piece,
     over that piece, only for such an array; a mode at t_k then depends on attitudes before t_k alone. It needs a
     control. Cost not measured; a Sun lookup is 3.1 to 3.8 us, a piece 3.9 us. Rejected: the power at the target
     attitude: a slew, a saturated wheel or a failure would not reach the battery.
   - **`apsis-net`**: `Failure`'s `oneof` + `uint32 wheel = 6`, `uint32 couple = 7`, above 255 refused as `WireError`;
     the index is checked by the run. `Estimate` keeps its fields: control telemetry has no consumer yet.
   - **Cost**, 24 h, three wheels, `Rtn`: 0.34 s at T 1 s, 0.69 s at 0.5 s, 3.5 s at 0.1 s (machine loaded; 29.6 k
     instructions a piece, 24.5 k of them `drive`): 3.4 times the estimate under "Why". A controlled campaign is
     dominated by its pieces. Accepted: DOP853's 12 stages, each reading the orbit, are the cost, and T sets it.
4. **Tests.** Bounds: *D* derived, *M* measured on the prototype, its value in brackets. All need kernels (`#[ignore =
   "dataset: gm_de440, pck00011"]`; `Controller::new` takes an `Ephemeris`), except those of hand-built `Drive`s.
   - **Common input.** Epoch ET 1e8 s; frame centre 10, orientation 1 (dTT/dET = 1, so the reference needs no time
     scale); a test `ForceModel` that calls `PointMass` with mu 3.986004418e14 and gives no torque; r (6878e3, 0, 0) m,
     v = 1.005 sqrt(mu/r) (0, cos i, sin i), i 51.6 deg; mass 750 kg; DOP853 1e-12, first steps 0. W3: wheels x, y, z,
     J_s 0.05, u_max 0.2, Omega_max 628. C6: couples (r, 2F) = (y, z), (z, y), (z, x), (x, z), (x, y), (y, x), 1 N m
     each, isp 200 s, `min_on` 0.02 s, 1 kg. `Regulator` 0.05, 0.7. I_f = [100, 3, -2; 3, 150, 4; -2, 4, 200]. No noise,
     w 0, h 0 unless given. "Both": without thrust, and joint with body thrust (1, 2, 3) N, isp 3e5 s.
   - **Reference**: `tests/data/control_loop.py`, 40-digit `mpmath` on the f64 inputs, writes `control_loop.csv` (1227
     rows `case,k,t,values`). Its recurrences and closed forms are below; the prototype's is `ref/control_loop.py`.

   | Test, `apsis-core/tests/control_loop.rs` | Input beyond the common | Bound |
   |---|---|---|
   | `single_axis_slew_is_the_recurrence`, both | I diag(100, 150, 200), W3, T 0.5, `Slew`([1, z90], epoch + 10 s, 90 s), 200 s; every sample; 86 of 401 at u_max | angle 1e-13 rad D [1.3e-15], rate 1e-14 rad/s D [5.4e-17], wheel 1e-11 rad/s D [3.1e-13] |
   | `pulses_are_the_recurrence`, both | the same I, C6, no wheels, T 1, `Inertial`(1), q 0.1 rad about z, 400 s; every sample | angle 1e-12 rad M [3.4e-14], rate 1e-14 rad/s M [1.1e-16], on-time s and propellant kg 1e-14 M [1.1e-16] |
   | `gyrostat_is_the_closed_form`, both | no controller: I diag(150, 150, 200), S diag(0, 0, 5), H_w (20 + 0.02 t) z, U 0.02 z, L_c 0, w (0.02, 0, 0.03), pieces to multiples of 7 s; `attitude(50 j)`, j 1 to 12 | rate 5e-11 rad/s M [7.3e-12], attitude 5e-10 rad M [6.6e-11]; at 1e-13, 5e-12 and 5e-11 M [7.6e-13, 6.3e-12] |
   | `torqued_gyrostat_is_the_closed_form`, both | the same, L_c 0.1 z; rate only | 5e-11 rad/s M [7.9e-12] |
   | `small_angle_settles` | I_f, W3, T 1, `Inertial`(1), 1e-4 rad about (1, 1, 1), 400 s; q's rotation vector / 1e-4 against x_k (1, 1, 1)/sqrt 3 | 1e-8 D [1.5e-10]; last sample over 2 %: k = 117 in both |
   | `wheels_conserve_momentum` | I_f, W3, h (3, -2, 4), T 0.5, sigma 1e-5 rad, 1e-6 rad/s, z_i = sqrt 2 sin(12.9898 (6 k + i)), i 0 to 5, `Slew`([1, exp(0.6, -0.8, 1.2)], epoch + 300 s, 1800 s), 3600 s; q (J' w + Sum g h) against its start after every piece | relative 1e-12 D [5.3e-15]; the same in EARTH_J2000 1e-9 D [6.2e-11] |

     Where D comes from: slew, 401 sums each rounded to eps/2 of its largest value; small angle, the terms left out are
     of order theta_0^2 = 1e-8; momentum, a rounding of eps/2 in each of 7200 holds, and item 2's 3.4e-10 of the
     exchange. The ADR's 1e-10, 1e-12, 1e-9 and 1e-5 are thereby tightened.
   - **Formulas.** Slew and pulses, about z: tau = J (a_r - 2 wn (wn sin((theta - theta_r)/2) + zeta (w - w_r))), J
     199.95 (wheels) or 200. Slew: u = -tau clamped as `command` (e), a = -u/J, theta += T w + T^2 a/2, w += T a, h += u
     T, Omega = h/J_s - w. Pulses: t_j = floor(min(1, |tau|) 1e9)/1e9, 0 under `min_on`, a = sign(tau)/J, theta += T w +
     a t_j (T - t_j/2), w += a t_j. Small: x'' = -(wn^2 x + 2 zeta wn x'), held over T, from (1, 0). Gyrostat, a 150, c
     195, l = L_c, u = U: w3 = 0.03 + (l - u) t/c, H3 = 0.03 c + 20, w1 + i w2 = 0.02 exp(i f), f = (H3 t + l t^2/2)/a
     - 0.03 t - (l - u) t^2/(2 c); for l = 0, H = (0.02 a, 0, H3), q = (H/|H|, |H| t/a) * (z, -f).
   - **What each row catches** (measured, the error it makes): S left out, slew 1.4e-4 rad; H_w frozen, momentum 1.2e-4;
     no w x J' w, momentum 1.4e-2; U's sign, nearly all; a sub-step retaken without its drive, only the split gyrostats
     (5.3e-3 rad/s), as they alone read `attitude(t)` inside a piece; task L1's defect, only the pulses (5.6e-2 rad).

   | Protocol row, same file | Input and what must hold; all D, bit for bit unless said |
   |---|---|
   | `refusals` | each line of item 1's table; to be behind: drive with `until` 1e9 to an orbit step past 60 s, then for 0.01 s. Then `checkpoint` is the step's start, `heading` the piece's end, `interpolate` works at the orbit's t, `attitude` there is refused |
   | `zero_drive_is_step`, both, isp 300 | EARTH_J2000, `PointMass`, I_f, 1 deg/s about (1, 1, 1), 7200 s: zero loads, S 0, `until` 1e9: every checkpoint equals `step`'s |
   | `restore_between_samples` | the same segment, W3, h (0.5, 0.2, -0.3), the noise above, `Rtn`(1), q exp(0.3, -0.2, 0.4), w 1e-3 (1, 1, 1), 600 s. Cases: wheels; + C6 with `Dump` 0.02, 0.005, 0.05; that at T 0.3; that joint, (1, 2, 30) N, isp 300; the last two T 1 cases by RK4 10 s. From `checkpoint` and the hold there after every piece: the same end and hold |
   | `edge_inside_a_hold`, both | the gyrostat, `until` each whole second, + 1 m/s^2 along x from t_e in (10.0005, 20.3, 30.0000005, 40, 49.9995) s with its edge, 60 s: restores as above; r 1e-7 m, v 1e-10 m/s M [2.8e-9, 3.3e-12] against two arcs at 1e-13 cut at t_e |
   | `undriven_bits` | `zero_drive_is_step`'s segment without thrust, 24 h, by `step`: `to_bits` of r, v, q, w as today's code gives them, pinned by the test's author before the model exists |

   - **`apsis-sim/tests/control.rs`.** `regulated_wheels_match_basilisk` can be generated here: `bsk` 2.12.2 runs in
     `/home/davidyoung/claude-scratch/apsis-T-0265/bsk/venv` (Python 3.14), so nothing stands in for it. The script is
     `ref/control_bsk.py`, to be committed as `tests/data/control_bsk.py` with its CSV (step 0.01 s, a row each 50 s).
     Input: common orbit, `PointMass` (gravity gradient), frame centre 10 and `Sunlight` of 10, so Basilisk's time is
     ET; I_f, W3 with u_max 0.1, h (5, -2.5, 2.5), T 0.5, `Rtn`(1), q = q_rtn * (n(1, 1, 1), 30 deg), w 0, 3000 s,
     output 50 s. Bounds M: [BN] 1e-11 [9.9e-13], rate 1e-12 rad/s [8.6e-15], wheel 1e-9 rad/s [1.1e-10]; Basilisk's
     step of 0.02, 0.01 or 0.005 s changes none of them. Seven samples are at u_max. The law is this ADR's in Python, so
     the row checks the dynamics, the hold and the order, not the law; `control_law.rs` checks that by hand. Others, D:
     `orbit_is_untouched` (split: r, v bits with and without the control); `resume_at_each_sample`, `fork`,
     `one_or_eight_threads` (bits, with noise, an impulse and a burn off the grid); `failed_wheel` (at t_k: out at k; at
     t_k + 1 ns: at k + 1); `mode_at_a_sample`; `pulse_across_a_segment` (an impulse of 1 m/s inside a pulse: w at the
     pulse's end as without it, 1e-14 rad/s); `propellant` (sum of the pulses, 1e-12 kg); `refusals` (each of item 3's).
5. **Tasks**, replacing T4 to T12. TA test-author, NE numerics-engineer, IM implementer; Rust lines in brackets.

   | Task | Crate, files owned | Agent | After |
   |---|---|---|---|
   | L1 a pulse that never ends (below) | `apsis-core`: `src/control.rs`, `tests/control_law.rs` (10) | NE | |
   | L2 tests of items 1, 2 | `apsis-core`: `tests/control_loop.rs`, `tests/data/control_loop.{py,csv}` (300) | TA | |
   | L3 `drive`, `heading`; tests = L2 | `apsis-core`: `src/propagator.rs` (120) | NE | L1, L2 |
   | L4 the types of item 3, `VERSION`; a control and the two failures are refused as `InvalidPlan` until L7 | `apsis-core`: `src/subsystem.rs`; `apsis-sim`: `src/{world,run,snapshot,subsystem,schedule}.rs`; every file with a literal of the two structs (200) | IM | T-0384 |
   | L5 `Draws::sensor`, `sensor_noise` (Decision's bounds) | `apsis-sim`: `src/random.rs`, `tests/random.rs` (80) | IM | |
   | L6 tests of item 3 | `apsis-sim`: `tests/control.rs`, `tests/data/control_bsk.{py,csv}` (300) | TA | L4 |
   | L7 the loop; tests = L6 | `apsis-sim`: `src/control.rs` (new), `src/{lib,run,branch}.rs`; `configure` and `displace` refuse a controlled craft until L9 (250) | NE | L3, L4, L5, L6 |
   | L8 tests of branches and campaigns | `apsis-sim`: `tests/control_branch.rs` (120) | TA | L7 |
   | L9 `configure`, `displace`, `stream`; tests = L8 | `apsis-sim`: `src/{branch,campaign,run}.rs` (100) | NE | L8 |
   | L10 tests of `normal_body` | `apsis-sim`: `tests/normal_body.rs` (100) | TA | L7 |
   | L11 `normal_body`; tests = L10; reports its cost | `apsis-core`: `src/subsystem.rs`; `apsis-sim`: `src/{run,subsystem}.rs`; literals of `Array` (120) | NE | L9, L10 |
   | L12 failures on the wire | `apsis-net`: `src/wire.rs`, `proto/apsis.proto`, `tests/proto.rs` (40) | IM | L4 |
   | L13 tests of the scenario's keys | `apsis-io`: `tests/control.rs` (200) | TA | L7 |
   | L14 `[spacecraft.control]`; tests = L13 | `apsis-io`: `src/scenario.rs` (220) | IM | L11, L13 |
   | L15 the CSV | `apsis-io`: `src/trajectory.rs`; `apsis-cli`: `src/lib.rs`, a test (150) | IM | L14 |

   - Pairs, tests then model: L2-L3, L6-L7, L8-L9, L10-L11, L13-L14. A pair lands together (`merge` of the model). L3's
     stub is `drive` and `heading` that return `InvalidConfig` and None: only `undriven_bits` passes on it.
   - Side by side, files disjoint: L1, L2, L4, L5; then L3, L6, L12; L8, L10, L13 after L7.
   - L4 and L11 cross crates because a new public field breaks every literal of its struct: about 35 files for L4, among
     them `apps/apsis-viewer`'s `interpolate.rs`, which T-0384 owns now. Rejected: `Default` on the structs: a missing
     orbit or mass would compile. L14 comes after L11 because `"mode"` needs `normal_body`.
   - **L1.** `Controller::drive`, merged, and item 3 of "the controller" light couple j if on_j > `from` - t_k. After
     the cut at t_k + on_j that difference rounds below on_j in half of 100 000 random pulses, and the couple stays lit
     to the end of the hold. t_k 18, on 0.025831106, d 1 N m: the second piece, 18.025831106 to 19, has couples 1 N m,
     not 0. The test is t_k + on_j > `from`, the sum the cut itself uses; that case is the regression row. Rejected: a
     tolerance, which would drop a 1 ns remainder.

**As built** (T-0387, T-0388; 2026-12-24), where it differs from item 1. Validation refused the rule "a cut keeps the
larger of the lengths proposed before and after it" twice, and the prototype shared both defects.
- *Step length.* A fixed-step method (RK4) takes its configured step again after a cut to a drive's end; only DOPRI5
  and DOP853 keep the larger length. Else a last step of up to 1.01 h became the step of every later piece while
  `restore` returned to the configured one: 5254 of 6150 restores of a joint RK4 0.1 s run ended on other bits.
- *Edges.* A joint piece ends on any force's edge from 1 ns after its start (item 1 implied `step`'s 1 ms); one
  within 1 us ahead is still carried across. Stepped through, RK4 lost h |da| / 6 (0.17 m/s at 1 s for 1 m/s^2).
  After a carry a root counts only ahead of the carried start, or a state edge found again behind it made `drive`
  return its own start.
- *A piece under 1 ns* takes a new stepper: the crate refuses a step under 1e-14 of its last one.
- *Left.* A plain `step` after a joint `drive` can cross an edge within 1 ms of that drive's end (a restore cannot
  know a drive came before). The run cannot reach it: a controlled craft only calls `drive`, and L7 keeps it so.
  A state edge can still cost a fixed step d |da| / 6 when a stage's predicted state crosses it, driven or not
  (ADR 0028; 3.0e-4 m/s at worst in 2400 undriven runs on `main`).
- *Cost*, a segment never driven: bits unchanged; instructions + 0.004 % (`branch_24h`), + 0.06 % (tumble),
  + 0.27 % (point mass alone). Validator's programs: `/home/davidyoung/claude-scratch/apsis-T-0388-val/`.

**Limits.** A twin's update restarts the run at its estimate, so there k is 0, the grid takes that epoch's phase and the
noise sequence begins again; h, propellant and `dumping` go on. The step budget `max_steps` counts joint steps cut at
samples: a body-axes burn needs at least one a hold.

**As built (L14, T-0406).** Where the scenario file differs from the block above: the `"mode"` target is
`target = { mode = [axis, to] }`, since `Target::Mode` needs the second axis and the first is the array's
`normal_body`; `rcs_propellant_kg` and `speed0_rpm` are required; `rcs_propellant_kg` not below `dry_mass_kg` is
refused at its key (the tank is part of the dry mass; the engine itself does not compare them, so a plan built
in code is not held to it); a control whose run the Sun's ephemeris does not cover, and a station target without
the Earth's orientation, are refused at their keys, because the controller would command nothing.
