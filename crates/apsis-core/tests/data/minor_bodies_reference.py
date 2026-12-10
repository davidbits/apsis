"""Reference data for tests/minor_bodies.rs (ADR 0032): Phobos and Deimos states, Phobos's third-body force, and two
invented-body SPKs the loader must refuse. Independent of Apsis and anise.

Run: python minor_bodies_reference.py   (spiceypy 8.4.0 = CSPICE N0067, mpmath, numpy; writes minor_bodies_states.csv,
minor_bodies_third_body.csv, minor_bodies_ecliptic.bsp, minor_bodies_type13.bsp (and minor_bodies_type13.csv, spkgeo states of it from 10),
minor_bodies_type15.bsp, minor_bodies_gap.bsp, minor_bodies_cycle.bsp next to this file, from any directory).
Kernels come from the pinned dataset cache (ADR 0007). The SPKs are body 2999001 about 10 (the Sun), made with spkw08 (type 8, ECLIPJ2000,
frame 17; degree 3 Lagrange, 1000 s step over 6 states of a circular 1.5e8 km orbit), spkw13 (type 13, J2000) and spkw15 (type 15, J2000;
conic with J2 precession, in the J2000 equatorial plane, e = 0.1, periapsis 1.35e8 km at ET 0, j2 = 0); the script checks their SHA-256.
The gap file is three spkw13 segments of the type 13 epochs, offset 0, 28000 and 35000 s: ET [0, 7000], a 21000 s hole, then [28000, 35000] and [35000, 42000], which join at 35000 s.
The cycle file is two type 13 segments over ET [0, 7000], bodies 2999002 and 2999003 each about the other,. CSPICE refuses a body about itself (BODYANDCENTERSAME).
  minor_bodies_ecliptic.bsp  937d5ec3d36450301b5ddcc20778bbdb7a850dd8c73cc299dd3f850c558bf98b
  minor_bodies_type13.bsp    1a0d7317ea40ad25b2a58d13239ce06e2d6858cca7e402d14e98a91d60e16fe7
  minor_bodies_type15.bsp    49a5b9e354350c57d3f5706bc977d333b438a5c73f17181a22a4425b2d26d071
  minor_bodies_cycle.bsp     127b266053c00acb53764862caebf6493bb894feb5e7f2d04035bc60ee9681ce
  minor_bodies_gap.bsp       ba261a55681846a2f3e3866896de617e073dff7ceb880ad072137e0d07cad563
"""
import glob, hashlib, os
import mpmath as mp
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
KERNELS = {n: glob.glob(f"{CACHE}*/{n}")[0] for n in ("de440s.bsp", "mar099s.bsp", "gm_de440.tpc")}
EXPECT_ECLIPTIC = "937d5ec3d36450301b5ddcc20778bbdb7a850dd8c73cc299dd3f850c558bf98b"
EXPECT_TYPE13 = "1a0d7317ea40ad25b2a58d13239ce06e2d6858cca7e402d14e98a91d60e16fe7"
EXPECT_TYPE15 = "49a5b9e354350c57d3f5706bc977d333b438a5c73f17181a22a4425b2d26d071"
EXPECT_CYCLE = "127b266053c00acb53764862caebf6493bb894feb5e7f2d04035bc60ee9681ce"
EXPECT_GAP = "ba261a55681846a2f3e3866896de617e073dff7ceb880ad072137e0d07cad563"
for path in KERNELS.values():
    sp.furnsh(path)
mp.mp.dps = 50


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def header(what):
    hashes = "".join(f"# {n} sha256 {sha(p)}\n" for n, p in KERNELS.items())
    return (f"# {what}\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), mpmath {mp.__version__}, "
            f"numpy {np.__version__}; command: python minor_bodies_reference.py\n{hashes}")


def fmt(x):
    return repr(float(x))


def gm(body):
    """GM in m^3/s^2 (mpf) from the printed digits of gm_de440.tpc, km^3/s^2 times 1e9."""
    for line in open(KERNELS["gm_de440.tpc"]):
        if line.split("=")[0].strip() == f"BODY{body}_GM":
            return mp.mpf(line.split("(")[1].split(")")[0].strip().replace("D", "E")) * 10**9
    raise KeyError(body)


# 14 epochs, ET s, 1995-03 to 2049-09: inside the common coverage of de440s (1849 to 2150) and mar099s (1995 to 2050).
EPOCHS = [-1.5e8 + k * 1.32e8 for k in range(14)]


def states_csv():
    out = header("CSPICE spkgeo(body, et, 'J2000', centre): geometric state of Phobos 401 and Deimos 402 from centre, "
                 "no aberration, km and km/s, with de440s and mar099s loaded.")
    out += "body,centre,et,x,y,z,vx,vy,vz\n"
    for et in EPOCHS:
        for body in (401, 402):
            for centre in (499, 4, 399, 10):
                state, _ = sp.spkgeo(body, et, "J2000", centre)
                out += ",".join([str(body), str(centre), fmt(et)] + [fmt(x) for x in state]) + "\n"
    open(os.path.join(HERE, "minor_bodies_states.csv"), "w").write(out)


def third_body_csv():
    unit = lambda v: np.array(v) / np.linalg.norm(v)
    # Spacecraft position from the Mars centre, m: low orbit, areostationary, near Phobos's orbit, far.
    cases = [(3.8e6, [0.6, -0.5, 0.62]), (4.5e6, [-0.3, 0.8, 0.5]), (2.04e7, [0.1, 0.2, -0.97]),
             (9.0e6, [0.9, 0.1, 0.4]), (9.5e6, [-0.7, -0.6, 0.2]), (9.3e6, [0.2, -0.9, -0.3]),
             (3.6e7, [-0.5, 0.3, 0.8]), (1.0e7, [0.3, 0.7, -0.6])]
    out = header("Third-body acceleration of Phobos 401 at a spacecraft position r (m) from Mars 499, J2000: a = mu "
                 "(d/|d|^3 - s/|s|^3), d = s - r, s = Phobos from Mars; extended precision (50 digits) from CSPICE "
                 "positions s (spkgeo, km times 1e3) and gm_de440.tpc GM of 401. scale = mu/|s|^2 m/s^2, the size "
                 "of the cancelling terms.")
    out += "label,centre,body,et,rx,ry,rz,ax,ay,az,scale\n"
    for i, ((radius, direction), et) in enumerate(zip(cases, EPOCHS[1::2] + EPOCHS[::3])):
        r = radius * unit(direction)
        s = np.array(sp.spkgeo(401, et, "J2000", 499)[0][:3]) * 1e3
        rm, sm = [mp.matrix([mp.mpf(float(c)) for c in v]) for v in (r, s)]
        d = sm - rm
        a = [gm(401) * c for c in d / mp.norm(d) ** 3 - sm / mp.norm(sm) ** 3]
        out += ",".join([f"phobos_{i}", "499", "401", fmt(et)] + [fmt(c) for c in r] + [fmt(c) for c in a]
                        + [fmt(gm(401) / mp.norm(sm) ** 2)]) + "\n"
    open(os.path.join(HERE, "minor_bodies_third_body.csv"), "w").write(out)


def write_spk(name, expect, write):
    path = os.path.join(HERE, name)
    if os.path.exists(path):
        os.remove(path)
    handle = sp.spkopn(path, "apsis T-0154", 0)
    write(handle)
    sp.spkcls(handle)
    assert sha(path) == expect, f"{name}: {sha(path)}"


def spks():
    sun_gm = 1.3271244004127942e11  # km^3/s^2, gm_de440.tpc
    r, v = 1.5e8, np.sqrt(sun_gm / 1.5e8)
    first, step = 0.0, 1000.0
    states = [[r * np.cos(w), r * np.sin(w), 0.0, -v * np.sin(w), v * np.cos(w), 0.0]
              for w in (v / r * (first + step * k) for k in range(6))]
    write_spk("minor_bodies_ecliptic.bsp", EXPECT_ECLIPTIC, lambda h: sp.spkw08(
        h, 2999001, 10, "ECLIPJ2000", first, first + 5 * step, "ecliptic", 3, 6, states, first, step))
    epochs = np.cumsum([0, 900, 1100, 1000, 950, 1050, 1000, 1000]).astype(float)
    states13 = [[r * np.cos(w), r * np.sin(w), 0.0, -v * np.sin(w), v * np.cos(w), 0.0] for w in v / r * epochs]
    write_spk("minor_bodies_type13.bsp", EXPECT_TYPE13, lambda h: sp.spkw13(
        h, 2999001, 10, "J2000", epochs[0], epochs[-1], "type13", 3, 8, states13, list(epochs)))
    def two_segments(h):
        for offset in (0.0, 28000.0, 35000.0):
            e = epochs + offset
            st = [[r * np.cos(w), r * np.sin(w), 0.0, -v * np.sin(w), v * np.cos(w), 0.0] for w in v / r * e]
            sp.spkw13(h, 2999001, 10, "J2000", e[0], e[-1], "gap", 3, 8, st, list(e))
    def cycles(h):
        for body, centre in ((2999002, 2999003), (2999003, 2999002)):
            sp.spkw13(h, body, centre, "J2000", epochs[0], epochs[-1], "cycle", 3, 8, states13, list(epochs))
    write_spk("minor_bodies_cycle.bsp", EXPECT_CYCLE, cycles)
    write_spk("minor_bodies_gap.bsp", EXPECT_GAP, two_segments)
    sp.furnsh(os.path.join(HERE, "minor_bodies_type13.bsp"))
    out = header("CSPICE spkgeo(2999001, et, 'J2000', 10) from minor_bodies_type13.bsp, km and km/s.")
    out += "body,centre,et,x,y,z,vx,vy,vz\n"
    for et in (500.0, 1234.5, 2900.0, 4100.0, 6999.0):
        out += ",".join(["2999001", "10", fmt(et)] + [fmt(x) for x in sp.spkgeo(2999001, et, "J2000", 10)[0]]) + "\n"
    open(os.path.join(HERE, "minor_bodies_type13.csv"), "w").write(out)
    ecc, rp = 0.1, 1.35e8
    p = rp * (1 + ecc)
    write_spk("minor_bodies_type15.bsp", EXPECT_TYPE15, lambda h: sp.spkw15(
        h, 2999001, 10, "J2000", 0.0, 1e7, "type15", 0.0, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], p, ecc, 1.0, [0.0, 0.0, 1.0], sun_gm, 0.0, 1.0))


if __name__ == "__main__":
    states_csv()
    third_body_csv()
    spks()
