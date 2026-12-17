"""Reference data for tests/optimise.rs (ADR 0052): closed-form maneuvers and states, independent of the Rust.

Run (Python 3.14.10, mpmath 1.4.1, in a venv with only that):

    python crates/apsis-sim/tests/data/optimise_reference.py

writes optimise_reference.csv beside this file, byte for byte the same each run (header: this script's SHA-256).

All at 40 digits, rounded once to a double, mu = 3.986004418e14 m^3/s^2 (the tests' point mass), times in seconds of
elapsed time on the Earth-centred TT clock (ADR 0043), written as repr so every double reads back exactly. The tests
start at ET0 = 1e8 s past J2000 ET and place each event at `*_et*`: the ET seconds after ET0 at which TT has elapsed
the closed-form time, from ET - TT = K sin(M + EB sin M) (naif0012: K = 1.657e-3, EB = 1.671e-2, M = 6.239996 +
1.99096871e-7 ET, hifitime's NAIF_*), solved to 40 digits; the tof and period rows stay TT.
- hohmann_*: Vallado 4th edition, Algorithm 36, circular equatorial 6678.137 km to 42164.17 km: dv1, dv2 (tangential,
  m/s), tof, and the final circular state at t1 + tof, the first burn at t1 = 600 s on the initial circle at angle
  n1 t1 (x, y, vx, vy, m and m/s, the burn's plane frame), apoapsis 180 deg on; hohmann_c0 the initial circle at angle 0.
- bielliptic_*: Algorithm 37, 7000 km to 105 000 km by way of 210 000 km: dv1..dv3, tof1, tof2, the final state, a
  full turn from the first burn's direction.
- rv_*: a two-impulse rendezvous: the chaser on a circular equatorial 7000 km orbit, the target on a circular 7200 km
  orbit inclined 5 deg, both starting at angle 0 (rv_c0, rv_t0); the impulses at t1 = 600 s and t1 + tof, tof = 2000 s;
  rv_c1 is the chaser's state at t1 and rv_t2 the target's at t1 + tof, rotated exactly about their circles.
- q_*: a state read after one period: elements q_a (m), q_e, q_i, q_raan, q_argp, q_nu (rad) of an eccentric orbit,
  its Cartesian state q0_* (Vallado 4e, Algorithm 10, elements to state), P, a circular companion q1_* of the same
  semi-major axis, 0.3 rad inclined at angle 0.2 rad, and q_rel_* (q0 - q1) and q_range, all at the shared initial epoch.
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
put("hohmann_tof", half_period(at))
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
put("bielliptic_tof1", half_period(a1))
put("bielliptic_tof2", half_period(a2))
put("bielliptic_et1", et_after(T1))
put("bielliptic_et2", et_after(T1 + half_period(a1)))
put("bielliptic_et3", et_after(T1 + half_period(a1) + half_period(a2)))
theta1 = mp.sqrt(MU / r1**3) * T1
put_state("bielliptic_final", final_state(r2, theta1 + 2 * mp.pi))

# Rendezvous
chaser = circular(mp.mpf(7000000), 0, 0)
target = circular(mp.mpf(7200000), mp.radians(5), 0)
put("rv_t1", T1)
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
put("q_period", 2 * mp.pi * mp.sqrt(a**3 / MU))
put("q_et", et_after(2 * mp.pi * mp.sqrt(a**3 / MU)))

digest = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
header = [
    "# Reference values for tests/optimise.rs, generated 2026-12-17 by optimise_reference.py, mpmath 1.4.1 at 40 digits",
    f"# source: Vallado 4th edition Algorithms 10, 36, 37 and exact circular motion; generator sha256 {digest}",
    "name,value",
]
rows = [f"{k},{v}" for k, v in out.items()]
(pathlib.Path(__file__).parent / "optimise_reference.csv").write_text("\n".join(header + rows) + "\n")
