"""Reference data for tests/margin.rs (ADR 0054, "Amendment: the margin as a quantity"), independent of the Rust.

Run (Python 3.14.10, mpmath 1.4.1, in a venv with only that):

    python crates/apsis-sim/tests/data/margin_reference.py

writes margin_reference.csv beside this file, byte for byte the same each run (header: this script's SHA-256).

All at 40 digits, rounded once to a double: a Moon orbit, mu = 4.902800066e12 m^3/s^2, a = 2500 km, e = 0.2, at mean
anomaly pi/2 at the start (period T), over a floor 300 km above R = 1737.4 km.
- dv_floor, dv_reserve: the transverse impulse at apolune that puts perilune at the floor, or reserve_m above it, by
  vis-viva: v(rp) = sqrt(2 mu rp / (ra (ra + rp))), m/s.
- perilune_margin: the orbit's own perilune altitude less the floor, m.
- tie_dv: the least impulse T/8 after the start (mean anomaly 3 pi/4) to the orbit with rp = 2020 km, ra = 2980 km:
  h = sqrt(2 mu rp ra / (rp + ra)), energy -mu / (rp + ra), at the radius there by Kepler's equation; the radial speed
  keeps its sign (outbound), m/s.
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


big_e = mp.findroot(lambda x: x - E * mp.sin(x) - 3 * mp.pi / 4, mp.mpf("2.5"))
r = A * (1 - E * mp.cos(big_e))
before, after = speeds(r, RP, RA), speeds(r, 2020000, 2980000)

out = {
    "dv_floor": apolune_speed(R + FLOOR) - apolune_speed(RP),
    "dv_reserve": apolune_speed(R + FLOOR + RESERVE) - apolune_speed(RP),
    "reserve_m": RESERVE,
    "perilune_margin": RP - R - FLOOR,
    "tie_dv": mp.sqrt((after[0] - before[0]) ** 2 + (after[1] - before[1]) ** 2),
}

digest = hashlib.sha256(pathlib.Path(__file__).read_bytes()).hexdigest()
header = [f"# source: vis-viva, Kepler's equation and two-body angular momentum; generator sha256 {digest}"]
rows = [f"{name},{float(value)!r}" for name, value in out.items()]
(pathlib.Path(__file__).parent / "margin_reference.csv").write_text("\n".join(header + rows) + "\n")
