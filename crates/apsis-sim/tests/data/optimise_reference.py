"""Reference data for tests/optimise.rs (ADR 0052): closed-form maneuvers and states, independent of the Rust.

Run (Python 3.14.10, mpmath 1.4.1, in a venv with only that):

    python crates/apsis-sim/tests/data/optimise_reference.py

writes optimise_reference.csv beside this file, byte for byte the same each run (header: this script's SHA-256).

All at 40 digits, rounded once to a double, mu = 3.986004418e14 m^3/s^2 (the tests' point mass), times in seconds of
elapsed time on the Earth-centred TT clock (ADR 0043), written as repr so every double reads back exactly. The tests
start at ET0 = 1e8 s past J2000 ET and place each event at `*_et*`: the ET seconds after ET0 at which TT has elapsed
the closed-form time, from ET - TT = K sin(M + EB sin M) (naif0012: K = 1.657e-3, EB = 1.671e-2, M = 6.239996 +
1.99096871e-7 ET, hifitime's NAIF_*), solved to 40 digits; rv_tof stays TT.
- hohmann_*: Vallado 4th edition, Algorithm 36, circular equatorial 6678.137 km to 42164.17 km: dv1, dv2 (tangential,
  m/s), and the final circular state at t1 + tof, the first burn at t1 = 600 s on the initial circle at angle
  n1 t1 (x, y, vx, vy, m and m/s, the burn's plane frame), apoapsis 180 deg on; hohmann_c0 the initial circle at angle 0.
- bielliptic_*: Algorithm 37, 7000 km to 105 000 km by way of 210 000 km: dv1..dv3, the final state, a
  full turn from the first burn's direction.
- rv_*: a two-impulse rendezvous: the chaser on a circular equatorial 7000 km orbit, the target on a circular 7200 km
  orbit inclined 5 deg, both starting at angle 0 (rv_c0, rv_t0); the impulses at t1 = 600 s and t1 + tof, tof = 2000 s;
  rv_c1 is the chaser's state at t1 and rv_t2 the target's at t1 + tof, rotated exactly about their circles.
- q_*: a state read after one period: elements q_a (m), q_e, q_i, q_raan, q_argp, q_nu (rad) of an eccentric orbit,
  its Cartesian state q0_* (Vallado 4e, Algorithm 10, elements to state), a circular companion q1_* of the same
  semi-major axis, 0.3 rad inclined at angle 0.2 rad, and q_rel_* (q0 - q1) and q_range, all at the shared initial epoch.
- pc_*: OpenMDAO's plane-change transfer (OpenMDAO docs, "Hohmann Transfer Example - Optimizing a Spacecraft
  Maneuver"): circular 6778 km inclined 28.5 deg to circular equatorial 42164 km, its mu 398600.4418 km^3/s^2. The
  burns at t1 = 600 s, at the ascending node on +x (pc_c0 the state at 0), and half a transfer period later.
  Turning d of the 28.5 deg at the first burn costs dv(d) = |v_t1(d) - v_c1| + |v_c2 - v_a(d)|; pc_split0_*: the
  burns at d = 0 (dv1 transverse in RTN; dv2 y, z inertial); pc_dv_opt, pc_split_opt (deg): the root of dv'(d).
  OpenMDAO gives 4221.581425832 m/s at d = 0 and an optimum of 4196.344172 m/s.
- raise_*, lower_*, box_*: one impulse on pc_c0's circle at t1 to the semi-major axis *_a. a depends on the speed V
  after it alone (vis-viva), so the least impulse lies along the velocity: V - v1 (negative to lower). With the
  transverse component held at box_t_max < V - v1, the radial one makes up: box_r = sqrt(V^2 - (v1 + box_t_max)^2).
- edge_*: an orbit of a = 9000 km, e = 0.2, i = 0.5 rad, periapsis 300 s before the start (edge_c0 the state at 0).
  The impulse reaching edge_a costs sqrt(v^2 + mu (1/a - 1/edge_a)) - v, least where v is greatest, so from the
  start on it is least at the start: edge_dv.
- node_vy, node_vz: the velocity on pc_c0's circle at the node; edge20_dv: vz raised by 100 m/s with the transverse part
  held at 20 under its box, so the normal part is (100 - 20 sin i) / cos i and the radial one 0.
- c3_*, c4_* (the validation of T-0343, cases 3 and 4): initial state, bounds and the delta-v of a local optimum, from
  Kepler coasts in TT and, for c4's burn, RK4 of two-body motion plus thrust along the turning RTN axes (pointing as in
  optimise::Control). The KKT conditions of the named active set are solved here and every multiplier's sign asserted.
  c3: two RTN impulses, the first 90 s early (its box edge), a at most, i at least and e at most their bounds.
  c4: one burn, started 90 s late and pointed at a = -0.6 (both edges), a at most and i at least their bounds, so
  duration and pointing b solve those two.
"""

import hashlib
import pathlib

import mpmath as mp

mp.mp.dps = 40
MU = mp.mpf("3.986004418e14")
T1, TOF_RV = 600, 2000
ET0, K, EB, M0, M1 = 10**8, mp.mpf("1.657e-3"), mp.mpf("1.671e-2"), mp.mpf("6.239996"), mp.mpf("1.99096871e-7")
out = {}


def put(name, value):
    out[name] = repr(float(value))


def et_after(tt_elapsed):
    """ET seconds after ET0 at which `tt_elapsed` TT seconds have passed."""

    def et_minus_tt(et):
        m = M0 + M1 * et
        return K * mp.sin(m + EB * mp.sin(m))

    return mp.findroot(lambda x: x - (et_minus_tt(ET0 + x) - et_minus_tt(ET0)) - tt_elapsed, tt_elapsed)


def put_state(prefix, s):
    for k, v in zip(("x", "y", "z", "vx", "vy", "vz"), s):
        put(f"{prefix}_{k}", v)


def circular(r, incl, u0):
    """State of the circular orbit of radius r, inclination incl, at angle u0 + n t, as a function of t."""
    n = mp.sqrt(MU / r**3)

    def at(t):
        u = u0 + n * t
        c, s, ci, si = mp.cos(u), mp.sin(u), mp.cos(incl), mp.sin(incl)
        return [r * c, r * s * ci, r * s * si, -r * n * s, r * n * c * ci, r * n * c * si]

    return at


def transfer_speeds(r, a):
    """Speed at radius r on an orbit of semi-major axis a."""
    return mp.sqrt(2 * MU / r - MU / a)


def half_period(a):
    return mp.pi * mp.sqrt(a**3 / MU)


def final_state(r, angle):
    v = mp.sqrt(MU / r)
    return [r * mp.cos(angle), r * mp.sin(angle), 0, -v * mp.sin(angle), v * mp.cos(angle), 0]


# Algorithm 36
r1, r2 = mp.mpf(6678137), mp.mpf(42164170)
at = (r1 + r2) / 2
put("hohmann_dv1", transfer_speeds(r1, at) - mp.sqrt(MU / r1))
put("hohmann_dv2", mp.sqrt(MU / r2) - transfer_speeds(r2, at))
put("hohmann_et1", et_after(T1))
put("hohmann_et2", et_after(T1 + half_period(at)))
put_state("hohmann_c0", final_state(mp.mpf(6678137), 0))
theta1 = mp.sqrt(MU / r1**3) * T1
put_state("hohmann_final", final_state(r2, theta1 + mp.pi))

# Algorithm 37
r1, rb, r2 = mp.mpf(7000000), mp.mpf(210000000), mp.mpf(105000000)
a1, a2 = (r1 + rb) / 2, (rb + r2) / 2
put("bielliptic_dv1", transfer_speeds(r1, a1) - mp.sqrt(MU / r1))
put("bielliptic_dv2", transfer_speeds(rb, a2) - transfer_speeds(rb, a1))
put("bielliptic_dv3", mp.sqrt(MU / r2) - transfer_speeds(r2, a2))
put_state("bielliptic_c0", final_state(r1, 0))
put("bielliptic_et1", et_after(T1))
put("bielliptic_et2", et_after(T1 + half_period(a1)))
put("bielliptic_et3", et_after(T1 + half_period(a1) + half_period(a2)))
theta1 = mp.sqrt(MU / r1**3) * T1
put_state("bielliptic_final", final_state(r2, theta1 + 2 * mp.pi))

# Rendezvous
chaser = circular(mp.mpf(7000000), 0, 0)
target = circular(mp.mpf(7200000), mp.radians(5), 0)
put("rv_tof", TOF_RV)
put("rv_et1", et_after(T1))
put("rv_et2", et_after(T1 + TOF_RV))
put_state("rv_c0", chaser(0))
put_state("rv_t0", target(0))
put_state("rv_c1", chaser(T1))
put_state("rv_t2", target(T1 + TOF_RV))

# Elements to state
a, e, i, raan, argp, nu = mp.mpf(8000000), mp.mpf("0.1"), mp.mpf("0.6"), mp.mpf(1), mp.mpf("0.5"), mp.mpf("0.8")
for name, v in zip(("a", "e", "i", "raan", "argp", "nu"), (a, e, i, raan, argp, nu)):
    put(f"q_{name}", v)
p = a * (1 - e**2)
r = p / (1 + e * mp.cos(nu))
pf_r = mp.matrix([r * mp.cos(nu), r * mp.sin(nu), 0])
pf_v = mp.sqrt(MU / p) * mp.matrix([-mp.sin(nu), e + mp.cos(nu), 0])


def rot_z(t):
    return mp.matrix([[mp.cos(t), -mp.sin(t), 0], [mp.sin(t), mp.cos(t), 0], [0, 0, 1]])


def rot_x(t):
    return mp.matrix([[1, 0, 0], [0, mp.cos(t), -mp.sin(t)], [0, mp.sin(t), mp.cos(t)]])


rotation = rot_z(raan) * rot_x(i) * rot_z(argp)
s0 = list(rotation * pf_r) + list(rotation * pf_v)
s1 = circular(a, mp.mpf("0.3"), mp.mpf("0.2"))(0)
put_state("q0", s0)
put_state("q1", s1)
put_state("q_rel", [x - y for x, y in zip(s0, s1)])
put("q_range", mp.sqrt(sum((x - y) ** 2 for x, y in zip(s0[:3], s1[:3]))))
put("q_et", et_after(2 * mp.pi * mp.sqrt(a**3 / MU)))

# OpenMDAO's plane change
r1, r2, inc = mp.mpf(6778000), mp.mpf(42164000), mp.radians(mp.mpf("28.5"))
at = (r1 + r2) / 2
v1, v2 = mp.sqrt(MU / r1), mp.sqrt(MU / r2)
vt, va = transfer_speeds(r1, at), transfer_speeds(r2, at)


def total_dv(d):
    return mp.sqrt(v1**2 + vt**2 - 2 * v1 * vt * mp.cos(d)) + mp.sqrt(va**2 + v2**2 - 2 * va * v2 * mp.cos(inc - d))


split = mp.findroot(lambda d: mp.diff(total_dv, d), mp.radians(2))
put_state("pc_c0", circular(r1, inc, -mp.sqrt(MU / r1**3) * T1)(0))
put("pc_et1", et_after(T1))
put("pc_et2", et_after(T1 + half_period(at)))
put_state("pc_final", final_state(r2, mp.pi))
put("pc_v1", v1)
put("pc_split0_dv1t", vt - v1)
put("pc_split0_dv2y", va * mp.cos(inc) - v2)
put("pc_split0_dv2z", va * mp.sin(inc))
put("pc_dv_split0", total_dv(0))
put("pc_dv_opt", total_dv(split))
put("pc_split_opt", mp.degrees(split))


def speed_at(r, a):
    return mp.sqrt(2 * MU / r - MU / a)


# One impulse to a semi-major axis
for name, a1 in (("raise", 6800000), ("lower", 6760000), ("box", 8000000)):
    put(f"{name}_a", a1)
    put(f"{name}_dv", speed_at(r1, a1) - v1)
t_max = 500
radial = mp.sqrt(speed_at(r1, 8000000) ** 2 - (v1 + t_max) ** 2)
put("box_t_max", t_max)
put("box_r", radial)
put("box_dv", mp.sqrt(t_max**2 + radial**2))

# The optimum lies before the start
a, e, i, since = mp.mpf(9000000), mp.mpf("0.2"), mp.mpf("0.5"), 300
mean = mp.sqrt(MU / a**3) * since
anomaly = mp.findroot(lambda x: x - e * mp.sin(x) - mean, mean)
rate = mp.sqrt(MU / a**3) / (1 - e * mp.cos(anomaly))
b = a * mp.sqrt(1 - e**2)
px, py = a * (mp.cos(anomaly) - e), b * mp.sin(anomaly)
vx, vy = -a * mp.sin(anomaly) * rate, b * mp.cos(anomaly) * rate
put_state("edge_c0", [px, py * mp.cos(i), py * mp.sin(i), vx, vy * mp.cos(i), vy * mp.sin(i)])
a1 = mp.mpf(12000000)
speed = mp.sqrt(vx**2 + vy**2)
put("edge_a", a1)
put("edge_dv", mp.sqrt(speed**2 + MU * (1 / a - 1 / a1)) - speed)

# The node of the plane change, and the transverse part on its edge
vy, vz = v1 * mp.cos(inc), v1 * mp.sin(inc)
put("node_vy", vy)
put("node_vz", vz)
put("edge20_dv", mp.sqrt(20**2 + ((100 - 20 * mp.sin(inc)) / mp.cos(inc)) ** 2))


def vec(*v):
    return mp.matrix([mp.mpf(x) for x in v])


def cross(a, b):
    return vec(a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return sum(a[k] * b[k] for k in range(3))


def unit(a):
    return a / mp.sqrt(dot(a, a))


def rtn(r, v, f):
    """`f` in the R, T, N axes of (r, v), in inertial ones."""
    radial, normal = unit(r), unit(cross(r, v))
    return radial * f[0] + cross(normal, radial) * f[1] + normal * f[2]


def tt(t1, t2):
    """TT seconds from t1 to t2, ET seconds after ET0."""

    def et_minus_tt(t):
        m = M0 + M1 * (ET0 + t)
        return K * mp.sin(m + EB * mp.sin(m))

    return t2 - t1 - (et_minus_tt(t2) - et_minus_tt(t1))


def coast(r, v, dt):
    """Kepler motion for dt s, by the difference of eccentric anomaly and Lagrange's f and g."""
    r0 = mp.sqrt(dot(r, r))
    a = 1 / (2 / r0 - dot(v, v) / MU)
    n, s = mp.sqrt(MU / a**3), dot(r, v) / mp.sqrt(MU * a)
    x = mp.findroot(lambda x: x - (1 - r0 / a) * mp.sin(x) + s * (1 - mp.cos(x)) - n * dt, n * dt)
    f, g = 1 - a / r0 * (1 - mp.cos(x)), dt - (x - mp.sin(x)) / n
    r1 = r * f + v * g
    d1 = mp.sqrt(dot(r1, r1))
    return r1, r * (-mp.sqrt(MU * a) * mp.sin(x) / (d1 * r0)) + v * (1 - a / d1 * (1 - mp.cos(x)))


def elements(r, v):
    """Semi-major axis, inclination and eccentricity."""
    d, h = mp.sqrt(dot(r, r)), cross(r, v)
    ecc = r * (dot(v, v) - MU / d) - v * dot(r, v)
    return [1 / (2 / d - dot(v, v) / MU), mp.acos(h[2] / mp.sqrt(dot(h, h))), mp.sqrt(dot(ecc, ecc)) / MU]


def gradient(f, x):
    step = mp.mpf("1e-12")
    at = lambda k, h: f([y + (h if j == k else 0) for j, y in enumerate(x)])
    return [[(u - w) / (2 * step) for u, w in zip(at(k, step), at(k, -step))] for k in range(len(x))]


# Case 3
c3 = ["-8222526.969140031", "-12752134.15508307", "-5619425.028188959"]
c3 += ["3993.016029909589", "-3351.3073734584896", "-88.69559691249428"]
T0, T1_C3 = mp.mpf("8646.13514044731"), mp.mpf("14811.328410897477")
c3_bounds = [mp.mpf(b) for b in ("16906816.31834066", "0.3868762001561997", "0.17449427829944253")]


def c3_elements(x):
    """x: both impulses (RTN) and the first one's shift."""
    t = T0 + x[6]
    r, v = coast(vec(*c3[:3]), vec(*c3[3:]), tt(0, t))
    r, v = coast(r, v + rtn(r, v, x[:3]), tt(t, T1_C3))
    return elements(r, v + rtn(r, v, x[3:6]))


def c3_dv(x):
    return mp.sqrt(sum(y**2 for y in x[:3])) + mp.sqrt(sum(y**2 for y in x[3:6]))


def c3_kkt(*z):
    """Stationarity in the six impulse components and the three conditions, z = (dv, multipliers)."""
    x = list(z[:6]) + [-90]
    value = lambda y: c3_elements(y + [-90])
    jac = gradient(value, x[:6])
    grad = gradient(lambda y: [c3_dv(y)], x[:6])
    stationary = [grad[k][0] - sum(z[6 + i] * jac[k][i] for i in range(3)) for k in range(6)]
    return stationary + [(v - b) / b for v, b in zip(value(x[:6]), c3_bounds)]


with mp.workdps(40):
    guess = [-50, -39, 134, 103, -115, -32]
    jac = gradient(lambda y: c3_elements(y + [-90]), guess)
    start = mp.lu_solve(mp.matrix(jac), mp.matrix([g[0] for g in gradient(lambda y: [c3_dv(y)], guess)]))
    z = mp.findroot(c3_kkt, guess + list(start), tol=mp.mpf("1e-40"))
    x = list(z[:6]) + [-90]
    shift = gradient(lambda y: c3_elements(x[:6] + y), [-90])[0]
    assert z[6] < 0 < z[7] and z[8] < 0 < -sum(z[6 + i] * shift[i] for i in range(3))
    assert mp.mpf("95.65762440067557") < x[3]
    put_state("c3", [mp.mpf(y) for y in c3])
    for name, b in zip(("a", "i", "e"), c3_bounds):
        put(f"c3_{name}", b)
    put("c3_dv", c3_dv(x))

# Case 4
c4 = ["-6070790.487550427", "-8693161.357894486", "10453852.402694786"]
c4 += ["-4393.372583988896", "151.36597351965028", "-1441.957928702686"]
start4, end4 = mp.mpf("4507.272906875707") + 90, mp.mpf("5200.089064298594")
force = vec("-45.172507441948234", "-37.75600704007863", "-16.7235915465289")
c4_bounds = [mp.mpf("11918103.098124677"), mp.mpf("2.199203026991104")]
exhaust = 250 * mp.mpf("9.80665")


def c4_elements(x, steps=50):
    """x: duration, pointing a, pointing b, shift of the start."""
    duration, a, b, shift = x
    t = start4 + shift - 90
    least = min(range(3), key=lambda k: abs(force[k]))
    u1 = unit(cross(force, vec(*(int(k == least) for k in range(3)))))
    u2 = unit(cross(force, u1))
    size = mp.sqrt(dot(force, force))
    thrust = unit(unit(force) + u1 * a + u2 * b) * size
    r, v = coast(vec(*c4[:3]), vec(*c4[3:]), tt(0, t))
    span = tt(t, t + duration)
    h = span / steps

    def rate(s, r, v):
        mass = 60 - size / exhaust * duration * s / span
        return v, r * (-MU / mp.sqrt(dot(r, r)) ** 3) + rtn(r, v, thrust) / mass

    for k in range(steps):
        s = k * h
        k1 = rate(s, r, v)
        k2 = rate(s + h / 2, r + k1[0] * (h / 2), v + k1[1] * (h / 2))
        k3 = rate(s + h / 2, r + k2[0] * (h / 2), v + k2[1] * (h / 2))
        k4 = rate(s + h, r + k3[0] * h, v + k3[1] * h)
        r = r + (k1[0] + k2[0] * 2 + k3[0] * 2 + k4[0]) * (h / 6)
        v = v + (k1[1] + k2[1] * 2 + k3[1] * 2 + k4[1]) * (h / 6)
    r, v = coast(r, v, tt(t + duration, end4))
    return elements(r, v)[:2]


def c4_dv(duration):
    return exhaust * mp.log(60 / (60 - mp.sqrt(dot(force, force)) / exhaust * duration))


with mp.workdps(30):
    miss = lambda d, b: [(v - w) / w for v, w in zip(c4_elements([d, mp.mpf("-0.6"), b, 90]), c4_bounds)]
    duration, b = mp.findroot(miss, (mp.mpf(163), mp.mpf("0.37")), tol=mp.mpf("1e-36"))
    jac = gradient(c4_elements, [duration, mp.mpf("-0.6"), b, mp.mpf(90)])
    # Rows: variables; the last two columns are the edges of pointing a and the start.
    active = mp.matrix([[jac[k][0], jac[k][1], int(k == 1), int(k == 3)] for k in range(4)])
    multiplier = mp.lu_solve(active, mp.matrix([mp.diff(c4_dv, duration), 0, 0, 0]))
    assert multiplier[0] < 0 < multiplier[1] and multiplier[2] > 0 > multiplier[3] and abs(b) < 0.6
    put_state("c4", [mp.mpf(y) for y in c4])
    put("c4_a", c4_bounds[0])
    put("c4_i", c4_bounds[1])
    put("c4_dv", c4_dv(duration))

digest = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
header = [
    "# Reference values for tests/optimise.rs, generated 2026-12-23 by optimise_reference.py, mpmath 1.4.1 at 40 digits",
    f"# source: Vallado 4th edition Algorithms 10, 36, 37, OpenMDAO's Hohmann example and exact two-body motion; generator sha256 {digest}",
    "name,value",
]
rows = [f"{k},{v}" for k, v in out.items()]
(pathlib.Path(__file__).parent / "optimise_reference.csv").write_text("\n".join(header + rows) + "\n")
