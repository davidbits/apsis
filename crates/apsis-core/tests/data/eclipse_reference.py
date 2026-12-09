"""Reference data for tests/eclipse.rs: eclipse times and shadow fractions, independent of Apsis and anise.

Run: python eclipse_reference.py <workdir>   (spiceypy 8.4.0 = CSPICE N0067, mpmath, numpy; writes
eclipse_events.csv and eclipse_discs.csv next to this file, the SPK it builds into <workdir>). Kernels from the
pinned dataset cache (ADR 0007, 0018).

Events: CSPICE gfoclt (gfstol 1e-9 s) on spheres, ADR 0018's radii, over 24 h from 2025-03-20 00:00 TDB. The
spacecraft is the analytic two-body motion (prop2b) written to an SPK. The Sun is a body whose SPK is its position
from the Earth by spkezr(LT+S), the apparent direction, in a J2000-axes frame centred on it: gfoclt with no
correction on it is the conical shadow along that direction. Plain gfoclt "LT" is 0.133 s off in LEO (ADR 0018), so
it is not used. The geometric Sun (spkezr NONE, gfoclt NONE) is written for the GEO umbra only.
Discs: the covered fraction of the Sun's disc by numerical integration of the overlap of the two discs, 30 digits.
"""
import glob, hashlib, os, sys
import mpmath as mp
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
SPK = glob.glob(CACHE + "c1c7feeab882*/de440s.bsp")[0]
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
GM = glob.glob(CACHE + "924ddf4fb9ea*/gm_de440.tpc")[0]
PCK = glob.glob(CACHE + "3dff7b1dbeceaa*/pck00011.tpc")[0]
WORK = sys.argv[1]
ET0 = 795700800.0  # 2025-03-20 00:00 TDB
DAY = 86400.0
# Earth-centred J2000, m and m/s: LEO 6878 km circular at 51.6 deg from the equator at the ascending node, GEO
# circular and equatorial at the x axis.
INITS = {
    "leo": [6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389],
    "geo": [42164169.6, 0.0, 0.0, 0.0, 3074.6600761238974, 0.0],
}
IDS = {"leo": -1001, "geo": -1002}
SPACING = {"leo": 60.0, "geo": 300.0}  # SPK sample spacing, s; Lagrange order 15 interpolates between


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def header(what):
    return (f"# {what}\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), mpmath {mp.__version__}, "
            f"numpy {np.__version__}; command: python eclipse_reference.py <workdir>\n"
            f"# de440s.bsp sha256 {sha(SPK)}\n# gm_de440.tpc sha256 {sha(GM)}\n# pck00011.tpc sha256 {sha(PCK)}\n"
            f"# naif0012.tls sha256 {sha(LSK)}\n")


def gm_earth_km3():
    for line in open(GM):
        if line.split("=")[0].strip() == "BODY399_GM":
            return float(line.split("(")[1].split(")")[0].strip().replace("D", "E"))
    raise KeyError("BODY399_GM")


def events():
    for k in (LSK, PCK, SPK):
        sp.furnsh(k)
    assert sp.str2et("2025-03-20 00:00:00 TDB") == ET0
    r_sun, r_earth = sp.bodvrd("SUN", "RADII", 3)[1][0], sp.bodvrd("EARTH", "RADII", 3)[1][0]
    assert (r_sun, r_earth) == (695700.0, 6378.1366)
    sp.pdpool("BODY399_RADII", [r_earth] * 3)  # a sphere: the equatorial radius on all axes
    sp.gfstol(1e-9)
    mu = gm_earth_km3()
    spk = os.path.join(WORK, "sc.bsp")
    if os.path.exists(spk):
        os.remove(spk)
    h = sp.spkopn(spk, "eclipse reference", 0)
    for name, s0 in INITS.items():
        ets = ET0 + np.arange(-3600.0, DAY + 3600.0 + 1, SPACING[name])
        states = np.array([sp.prop2b(mu, np.array(s0) / 1e3, et - ET0) for et in ets])
        sp.spkw13(h, IDS[name], 399, "J2000", ets[0], ets[-1], name, 15, len(ets), states, ets)
    ets = ET0 + np.arange(-3600.0, DAY + 3600.0 + 1, 600.0)
    app = np.array([sp.spkezr("SUN", et, "J2000", "LT+S", "EARTH")[0] for et in ets])
    sp.spkw13(h, -1010, 399, "J2000", ets[0], ets[-1], "apparent sun", 15, len(ets), app, ets)
    sp.spkcls(h)
    sp.lmpool([
        "FRAME_APPSUN_FIXED = -1010000", "FRAME_-1010000_NAME = 'APPSUN_FIXED'", "FRAME_-1010000_CLASS = 4",
        "FRAME_-1010000_CLASS_ID = -1010000", "FRAME_-1010000_CENTER = -1010",
        "TKFRAME_-1010000_RELATIVE = 'J2000'", "TKFRAME_-1010000_SPEC = 'MATRIX'",
        "TKFRAME_-1010000_MATRIX = ( 1 0 0 0 1 0 0 0 1 )", f"BODY-1010_RADII = ( {r_sun} {r_sun} {r_sun} )",
    ])
    sp.furnsh(spk)
    # SPK interpolation errors at off-grid times bound the reference: reported, and asserted far below 1 mm.
    for name, s0 in INITS.items():
        err = max(np.linalg.norm(sp.spkezr(str(IDS[name]), t, "J2000", "NONE", "EARTH")[0][:3]
                                 - sp.prop2b(mu, np.array(s0) / 1e3, t - ET0)[:3])
                  for t in ET0 + np.linspace(17.3, 86000.0, 2000))
        print(f"spk {name} max interpolation error {err * 1e3:.3e} m")
        assert err * 1e3 < 1e-3
    err = max(np.linalg.norm(sp.spkezr("-1010", t, "J2000", "NONE", "EARTH")[0][:3]
                             - sp.spkezr("SUN", t, "J2000", "LT+S", "EARTH")[0][:3])
              for t in ET0 + np.linspace(17.3, 86000.0, 500))
    print(f"spk apparent sun max interpolation error {err * 1e3:.3e} m")
    assert err * 1e3 < 1e-3
    rows = []
    for name in INITS:
        for sun, back, frame in (("apparent", "-1010", "APPSUN_FIXED"), ("geometric", "SUN", "IAU_SUN")):
            if sun == "geometric" and name != "geo":
                continue
            for occ, kind in (("FULL", "umbra"), ("ANY", "penumbra")):
                if sun == "geometric" and kind != "umbra":
                    continue
                cnfine = sp.cell_double(2)
                sp.wninsd(ET0, ET0 + DAY, cnfine)
                res = sp.cell_double(1000)
                sp.gfoclt(occ, "EARTH", "ELLIPSOID", "IAU_EARTH", back, "ELLIPSOID", frame, "NONE",
                          str(IDS[name]), 20.0, cnfine, res)
                for i in range(sp.wncard(res)):
                    a, b = sp.wnfetd(res, i)
                    if a > ET0:
                        rows.append((name, sun, kind, "entry", a - ET0))
                    if b < ET0 + DAY:
                        rows.append((name, sun, kind, "exit", b - ET0))
    with open(os.path.join(HERE, "eclipse_events.csv"), "w") as f:
        f.write(header("Eclipse entries and exits, s after ET 795700800.0 (2025-03-20 TDB), Earth-centred J2000, "
                       "spherical Earth 6378.1366 km, spherical Sun 695700 km (pck00011), CSPICE gfoclt, "
                       "gfstol 1e-9 s; LEO 6878 km i 51.6 deg, GEO; sun apparent (LT+S) or geometric"))
        f.write("case,sun,shadow,edge,t\n")
        for r in rows:
            f.write(f"{r[0]},{r[1]},{r[2]},{r[3]},{r[4]:.9f}\n")


def overlap_fraction(a, b, c):
    """Fraction of the disc of radius a (at the origin) covered by the disc of radius b centred at (c, 0)."""
    lo, hi = max(-a, c - b), min(a, c + b)
    x0 = (c * c + a * a - b * b) / (2 * c)  # where the chords are equal: a breakpoint for the quadrature only
    half = lambda x: min(mp.sqrt(a * a - x * x), mp.sqrt(b * b - (x - c) ** 2))
    return 2 * mp.quad(half, [lo, x0, hi]) / (mp.pi * a * a)


def closed_form(a, b, c):
    """Montenbruck and Gill 2000 eq. 3.87, for the sanity print only."""
    x = (c * c + a * a - b * b) / (2 * c)
    y = mp.sqrt(a * a - x * x)
    return (a * a * mp.acos(x / a) + b * b * mp.acos((c - x) / b) - c * y) / (mp.pi * a * a)


def discs():
    mp.mp.dps = 30
    r_sun, r_earth, au = 695700e3, 6378.1366e3, 1.495978707e11
    a = float(mp.asin(mp.mpf(r_sun) / au))
    rows, worst = [], mp.mpf(0)
    # "annular": the Moon (1737.4 km) at 3.844e8 m, its disc inside the Sun's when c <= a - b.
    for name, radius in (("leo", 6878e3), ("geo", 42164169.6), ("annular", 3.844e8)):
        b = float(mp.asin(mp.mpf(1737.4e3 if name == "annular" else r_earth) / radius))
        lo, hi = abs(b - a), b + a
        cs = [lo - 1e-3, lo - 1e-9, lo + 1e-9, hi - 1e-9, hi + 1e-9, hi + 1e-3]
        if name == "annular":
            cs += [0.0, lo / 3, 2 * lo / 3]
        cs += [lo + (hi - lo) * (k / 30) ** 1.5 for k in range(1, 30)]  # denser at the umbra edge
        cs += [lo + (hi - lo) * (1 - (k / 30) ** 1.5) for k in range(1, 30)]  # and at the light edge
        for c in sorted({c for c in cs if c >= 0}):
            mpa, mpb, mpc = mp.mpf(a), mp.mpf(b), mp.mpf(c)
            if mpc >= mpa + mpb:
                region, f = "light", mp.mpf(0)
            elif mpc <= mpa - mpb:
                region, f = "annular", mpb * mpb / (mpa * mpa)
            elif mpc <= mpb - mpa:
                region, f = "umbra", mp.mpf(1)
            else:
                region, f = "penumbra", overlap_fraction(mpa, mpb, mpc)
                worst = max(worst, abs(f - closed_form(mpa, mpb, mpc)))
            rows.append((name, region, a, b, c, f))
    print(f"discs: {len(rows)} rows, {sum(r[1] == 'penumbra' for r in rows)} in the penumbra; "
          f"integral vs eq. 3.87 at 30 digits: {mp.nstr(worst, 3)}")
    with open(os.path.join(HERE, "eclipse_discs.csv"), "w") as f:
        f.write(header("Shadow fraction of the Sun's disc (apparent radius a rad, Earth's b, separation c, exact doubles; "
                       "a from 695700 km at 1 au, b from 6378.1366 km at 6878 km (leo) and 42164.1696 km (geo); annular: the Moon, 1737.4 km at 384400 km); "
                       "fraction by mpmath 30 digits from the overlap area of two discs by quadrature"))
        f.write("case,region,a,b,c,fraction\n")
        for name, region, a, b, c, fr in rows:
            f.write(f"{name},{region},{a!r},{b!r},{c!r},{mp.nstr(fr, 30)}\n")


if __name__ == "__main__":
    events()
    discs()
