"""Reference data for tests/subsystem.rs (ADR 0050 T1): the apparent Sun and the lit fraction from a spacecraft.

Run: python subsystem_reference.py   (spiceypy 8.4.0 = CSPICE N0067, mpmath, numpy; kernels from the pinned dataset
cache of ADR 0007; writes subsystem_sunlight.csv next to this file). Independent of Apsis and anise.

Sun: ADR 0018's apparent Sun from the Earth, the direction of CSPICE spkezr LT+S and the length of the geometric
spkezr NONE, less the spacecraft's position. Lit: 1 - the overlap of the Sun's disc (asin(695700 km / |Sun|)) and
the Earth's (asin(6378.1366 km / |r|)) at the separation of -r and the Sun, by mpmath quadrature in 30 digits.
Spacecraft: 6878 km from the Earth, in the plane of the Sun direction u and u x z, at the angle phi from the shadow
axis; phi walks the umbra, the penumbra and the light on 13 dates, 25 days apart from ET 795700800.
"""
import glob, hashlib, os
import mpmath as mp
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
SPK = glob.glob(CACHE + "c1c7feeab882*/de440s.bsp")[0]
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
PCK = glob.glob(CACHE + "3dff7b1dbeceaa*/pck00011.tpc")[0]
ET0, R, C = 795700800.0, 6878e3, 299792458.0
# Fractions of the penumbra's angular width 2a above the umbra edge: below 0 umbra, 0 to 1 penumbra, above 1 light.
FRACS = [-0.5, -0.1, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.1, 1.5]


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def overlap_fraction(a, b, c):
    """Fraction of the disc of radius a (at the origin) covered by the disc of radius b centred at (c, 0)."""
    lo, hi = max(-a, c - b), min(a, c + b)
    x0 = (c * c + a * a - b * b) / (2 * c)  # where the chords are equal: a breakpoint for the quadrature only
    half = lambda x: min(mp.sqrt(a * a - x * x), mp.sqrt(b * b - (x - c) ** 2))
    return 2 * mp.quad(half, [lo, x0, hi]) / (mp.pi * a * a)


def lit(r, sun, perturb=0.0):
    """(region, 1 - covered fraction) in 30 digits; `perturb` rad is added to the separation."""
    v = lambda x: [mp.mpf(float(c)) for c in x]
    r, s = v(r), v(sun)
    dot = lambda p, q: sum(i * j for i, j in zip(p, q))
    a, b = mp.asin(mp.mpf(695700e3) / mp.sqrt(dot(s, s))), mp.asin(mp.mpf(6378136.6) / mp.sqrt(dot(r, r)))
    cross = [r[1] * s[2] - r[2] * s[1], r[2] * s[0] - r[0] * s[2], r[0] * s[1] - r[1] * s[0]]
    c = mp.atan2(mp.sqrt(dot(cross, cross)), -dot(r, s)) + perturb
    if c >= a + b:
        return "light", mp.mpf(1)
    if c <= b - a:
        return "umbra", mp.mpf(0)
    return "penumbra", 1 - overlap_fraction(a, b, c)


def main():
    mp.mp.dps = 30
    for k in (LSK, PCK, SPK):
        sp.furnsh(k)
    assert sp.bodvrd("SUN", "RADII", 3)[1][0] == 695700.0 and sp.bodvrd("EARTH", "RADII", 3)[1][0] == 6378.1366
    rows, worst_lt, worst_df = [], 0.0, 0.0
    for k, frac in enumerate(FRACS):
        et = ET0 + 25 * 86400.0 * k
        app = np.array(sp.spkezr("SUN", et, "J2000", "LT+S", "EARTH")[0][:3]) * 1e3
        geo = np.array(sp.spkezr("SUN", et, "J2000", "NONE", "EARTH")[0][:3]) * 1e3
        sun_e = app / np.linalg.norm(app) * np.linalg.norm(geo)
        # the closed form of ADR 0018 (s at t - tau) differs from LT+S by the 1.4e-10 rad it quotes
        back = np.array(sp.spkezr("SUN", et - np.linalg.norm(geo) / C, "J2000", "NONE", "EARTH")[0][:3])
        worst_lt = max(worst_lt, float(np.arctan2(np.linalg.norm(np.cross(back, app)), back @ app)))
        u = sun_e / np.linalg.norm(sun_e)
        w = np.cross(u, [0, 0, 1.0])
        w /= np.linalg.norm(w)
        a = np.arcsin(695700e3 / np.linalg.norm(sun_e))
        phi = np.arcsin(6378136.6 / R) - a + frac * 2 * a
        r = R * (-np.cos(phi) * u + np.sin(phi) * w)
        sun = sun_e - r
        region, f = lit(r, sun)
        assert region == ("umbra" if frac < 0 else "penumbra" if frac < 1 else "light"), (frac, region)
        worst_df = max(worst_df, abs(float(f - lit(r, sun, 1e-9)[1])))
        rows.append((et, region, *r, *sun, mp.nstr(f, 30)))
    print(f"LT+S against s(t - tau): {worst_lt:.2e} rad; lit changes {worst_df:.2e} for 1e-9 rad of separation")
    with open(os.path.join(HERE, "subsystem_sunlight.csv"), "w") as f:
        f.write("# Spacecraft 6878 km from the Earth (J2000, m) at ET et_s, region 0 umbra 1 penumbra 2 light, the apparent Sun from it (m) and the lit fraction of "
                "the Sun's disc, exact doubles; CSPICE spkezr LT+S direction, NONE length; fraction by mpmath 30 digits\n"
                f"# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), mpmath {mp.__version__}, numpy {np.__version__}; "
                "command: python subsystem_reference.py; retrieved 2026-12-17\n"
                f"# de440s.bsp sha256 {sha(SPK)}\n# pck00011.tpc sha256 {sha(PCK)}\n# naif0012.tls sha256 {sha(LSK)}\n"
                "et_s,region,rx,ry,rz,sx,sy,sz,lit\n")
        for et, region, *rest in rows:
            code = ["umbra", "penumbra", "light"].index(region)
            f.write(f"{et!r},{code}," + ",".join(repr(float(x)) for x in rest) + "\n")


if __name__ == "__main__":
    main()
