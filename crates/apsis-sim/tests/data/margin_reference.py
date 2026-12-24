"""Reference data for tests/margin.rs (ADR 0054, "Amendment: the margin as a quantity"), independent of the Rust.

Run (Python 3.14.10, mpmath 1.4.1, in a venv with only that):

    python crates/apsis-sim/tests/data/margin_reference.py

writes margin_reference.csv beside this file, byte for byte the same each run (header: this script's SHA-256).

All at 40 digits, rounded once to a double: a Moon orbit, mu = 4.902800066e12 m^3/s^2, a = 2500 km, e = 0.2, at mean
anomaly pi/2 at the start (period T), over a floor 300 km above R = 1737.4 km.
- dv_floor, dv_reserve: the transverse impulse at apolune that puts perilune at the floor, or reserve_m above it, by
  vis-viva: v(rp) = sqrt(2 mu rp / (ra (ra + rp))), m/s.
- raise_dv: the transverse impulse at perilune that raises the semi-major axis to 2600 km, by vis-viva:
  sqrt(mu (2 / rp - 1 / a')) - sqrt(mu (2 / rp - 1 / a)), m/s. Perilune stays, so a floor below it stays clear.
- mirror_dv: on a 2500 km circle inclined i = 20 deg, the least impulse in the plane of the velocity and the orbit
  normal, at the node, from v at i to a velocity at -i or steeper, which keeps the inclination at i or above:
  v sin 2i, the distance to that line, m/s.
- held_dv: the transverse impulse at apolune that puts the perilune of another orbit, given by its state, at
  R + 221830.60567042045 m, by vis-viva with its own apsides, m/s.
- perilune_margin: the orbit's own perilune altitude less the floor, m.
- tie_dv: the least impulse T/8 after the start (mean anomaly 3 pi/4) to the orbit with rp = 2020 km, ra = 2980 km:
  h = sqrt(2 mu rp ra / (rp + ra)), energy -mu / (rp + ra), at the radius there by Kepler's equation; the radial speed
  keeps its sign (outbound), m/s.
- wide_tie_dv: the same with rp = 2010 km, ra = 2960 km.
- skew_tie_dv: the same for another orbit, given by its state at the start, 5106.044880520317 s on (Kepler's equation
  in the eccentric anomaly's change), with rp and ra at R + 911131.9724526736 m and R + 1095298.2648033788 m.
  The radial and out-of-plane parts aside, the allowed (v_r, v_t) are convex, so each is the only minimum.
"""

import hashlib
import pathlib

import mpmath as mp

mp.mp.dps = 40
MU = mp.mpf("4.902800066e12")
R, FLOOR, RESERVE = 1737400, 300000, 1000
A, E = mp.mpf(2500000), mp.mpf("0.2")
RP, RA = A * (1 - E), A * (1 + E)


def apolune_speed(rp):
    return mp.sqrt(2 * MU * rp / (RA * (RA + rp)))


def speeds(r, rp, ra):
    """Radial (outbound) and transverse speed at radius r on the orbit of these apsides."""
    h = mp.sqrt(2 * MU * rp * ra / (rp + ra))
    v_t = h / r
    return mp.sqrt(2 * (MU / r - MU / (rp + ra)) - v_t**2), v_t


def impulse_to(r, before, rp, ra):
    after = speeds(r, rp, ra)
    return mp.sqrt((after[0] - before[0]) ** 2 + (after[1] - before[1]) ** 2)


def coast(r, v, dt):
    """Radius and (radial, transverse) speed dt after the state r, v."""
    r0, v2 = mp.sqrt(mp.fdot(r, r)), mp.fdot(v, v)
    a = 1 / (2 / r0 - v2 / MU)
    c, s = 1 - r0 / a, mp.fdot(r, v) / mp.sqrt(MU * a)
    n_dt = mp.sqrt(MU / a**3) * dt
    x = mp.findroot(lambda x: x - c * mp.sin(x) + s * (1 - mp.cos(x)) - n_dt, n_dt)
    r1 = a * (1 - c * mp.cos(x) + s * mp.sin(x))
    h = mp.sqrt(r0**2 * v2 - mp.fdot(r, v) ** 2)
    return r1, (mp.sqrt(MU * a) * (c * mp.sin(x) + s * mp.cos(x)) / r1, h / r1)


def held(r, v):
    """The least impulse at apolune from the orbit of state r, v to perilune at R + 221830.60567042045 m."""
    r0, v2 = mp.sqrt(mp.fdot(r, r)), mp.fdot(v, v)
    a = 1 / (2 / r0 - v2 / MU)
    e = mp.sqrt(1 - (r0**2 * v2 - mp.fdot(r, v) ** 2) / (MU * a))
    rp, ra, target = a * (1 - e), a * (1 + e), R + mp.mpf("221830.60567042045")
    return mp.sqrt(2 * MU * target / (ra * (ra + target))) - mp.sqrt(2 * MU * rp / (ra * (ra + rp)))


big_e = mp.findroot(lambda x: x - E * mp.sin(x) - 3 * mp.pi / 4, mp.mpf("2.5"))
r = A * (1 - E * mp.cos(big_e))
before = speeds(r, RP, RA)
position = [mp.mpf(x) for x in ("-681345.167434662", "544063.3387325528", "2478409.827213661")]
velocity = [mp.mpf(x) for x in ("1325.0666526922905", "-215.01850068509978", "351.7099858324521")]
skew_r, skew = coast(position, velocity, mp.mpf("5106.044880520317"))
skew_rp, skew_ra = R + mp.mpf("911131.9724526736"), R + mp.mpf("1095298.2648033788")

held_r = [mp.mpf(x) for x in ("-1175788.0171938234", "-1730869.0833303893", "-955772.9393931733")]
held_v = [mp.mpf(x) for x in ("110.46160719914879", "324.3189061292533", "-1450.9694576087174")]

out = {
    "dv_floor": apolune_speed(R + FLOOR) - apolune_speed(RP),
    "dv_reserve": apolune_speed(R + FLOOR + RESERVE) - apolune_speed(RP),
    "reserve_m": RESERVE,
    "raise_dv": mp.sqrt(MU * (2 / RP - 1 / mp.mpf(2600000))) - mp.sqrt(MU * (2 / RP - 1 / A)),
    "mirror_dv": mp.sqrt(MU / 2500000) * mp.sin(mp.radians(40)),
    "held_dv": held(held_r, held_v),
    "perilune_margin": RP - R - FLOOR,
    "tie_dv": impulse_to(r, before, 2020000, 2980000),
    "wide_tie_dv": impulse_to(r, before, 2010000, 2960000),
    "skew_tie_dv": impulse_to(skew_r, skew, skew_rp, skew_ra),
}

digest = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
header = [f"# source: vis-viva, Kepler's equation and two-body angular momentum; generator sha256 {digest}"]
rows = [f"{name},{float(value)!r}" for name, value in out.items()]
(pathlib.Path(__file__).parent / "margin_reference.csv").write_text("\n".join(header + rows) + "\n")
