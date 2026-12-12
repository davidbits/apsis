"""Reference data for tests/sight.rs: line-of-sight windows between spacecraft by CSPICE alone, independent of Apsis.

Run: python sight.py <workdir> [path/to/earth_1962_260806_2126_combined.bpc]   (spiceypy 8.4.0 = CSPICE N0067, numpy;
writes sight.csv and sight_states.csv next to this file, the SPK it builds into <workdir>). Kernels from the pinned dataset cache
(ADR 0007, 0023, 0033); sha256 below.

States: the three spacecraft's initial states (sight_states.csv: Earth-centred J2000, m and m/s, circular orbits from
the elements in SC) are propagated by exact two-body motion (prop2b, GM of gm_de440) to a state every 10 s from an
hour before the start to an hour after the end, and those states are written as a type 5 SPK, which CSPICE evaluates
by two-body propagation of them: the SPK equals the two-body motion to 2e-6 m (km round trip; 1.3e-6 of it the TT motion against the SPK's ET), asserted below. Apsis starts its
spacecraft from the same initial states and integrates the same two-body motion, so the comparison tests event
finding, not propagation (Apsis's own error is ADR 0026's 8.9e-6 m over 24 h).
ADR 0043: the Earth-centred orbits advance in TT: every prop2b of this script is over the TT seconds elapsed since ET0
(tt_elapsed: ET - TT = K sin(M + EB sin M), naif0012 DELTET/K, EB, M), the states and event times stay ET; the Moon-centred
cases of tests/sight.rs have no data here.
Events: CSPICE gfoclt "ANY", front EARTH ELLIPSOID in ITRF93 (BODY399_RADII of pck00011 each grown by the 100 km margin
through pdpool), back the second spacecraft POINT, observer the first, no aberration correction, gfstol 1e-9 s, over
24 h from 2025-03-20 00:00 TDB. The ends of an occultation window are the loss (start) and the acquisition (end) of
sight; those at the ends of the 24 h are not events. Each row also holds the first spacecraft's state at the event
(two-body, exact) and the tangent-height rate, m/s: the distance from the grown ellipsoid (npedln, the nearest
point of the line of sight) 0.1 s on the clear side, over 0.1 s; the tangent point is asserted inside the segment.
Every rate must be at least 20 m/s, the bound ADR 0033's accuracy argument takes: the script fails otherwise.
It also fails if gfoclt misses a change a 1 s sampling of the line-of-sight function finds, or the reverse.
"""
import glob, hashlib, os, sys
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
SPK = glob.glob(CACHE + "c1c7feeab882*/de440s.bsp")[0]
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
GM = glob.glob(CACHE + "924ddf4fb9ea*/gm_de440.tpc")[0]
PCK = glob.glob(CACHE + "3dff7b1dbeceaa*/pck00011.tpc")[0]
BPC = sys.argv[2] if len(sys.argv) > 2 else glob.glob(CACHE + "cc87ad1a495c*/*.bpc")[0]
WORK = sys.argv[1]
ET0 = 795700800.0  # 2025-03-20 00:00 TDB
DAY = 86400.0
MARGIN = 100.0  # km
# Circular orbits about the Earth: (NAIF id, radius km, inclination deg, RAAN deg, argument of latitude deg).
SC = {
    "leo": (-1001, 6878.0, 51.6, 0.0, 0.0),
    "polar": (-1002, 7178.0, 97.8, 40.0, 100.0),
    "geo": (-1003, 42164.1696, 0.0, 0.0, 60.0),
}
CASES = {"leo_polar": ("leo", "polar"), "leo_geo": ("leo", "geo")}
SPACING = 10.0  # SPK state spacing, s: the TT motion is not the SPK's two-body in ET; 300 s leaves 2e-5 m (ADR 0043)


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def header(what):
    return (f"# {what}\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), numpy {np.__version__}; "
            f"command: python sight.py <workdir>\n# de440s.bsp sha256 {sha(SPK)}\n# earth BPC sha256 {sha(BPC)}\n# gm_de440.tpc sha256 {sha(GM)}\n"
            f"# pck00011.tpc sha256 {sha(PCK)}\n# naif0012.tls sha256 {sha(LSK)}\n")


def gm_earth_km3():
    for line in open(GM):
        if line.split("=")[0].strip() == "BODY399_GM":
            return float(line.split("(")[1].split(")")[0].strip().replace("D", "E"))
    raise KeyError("BODY399_GM")


def initial(name, mu):
    """Earth-centred J2000 state, km and km/s, of the circular orbit of SC[name]."""
    _, r, inc, raan, u = SC[name]
    i, o, u = np.radians([inc, raan, u])
    x = np.array([np.cos(o) * np.cos(u) - np.sin(o) * np.sin(u) * np.cos(i),
                  np.sin(o) * np.cos(u) + np.cos(o) * np.sin(u) * np.cos(i), np.sin(u) * np.sin(i)])
    y = np.array([-np.cos(o) * np.sin(u) - np.sin(o) * np.cos(u) * np.cos(i),
                  -np.sin(o) * np.sin(u) + np.cos(o) * np.cos(u) * np.cos(i), np.cos(u) * np.sin(i)])
    return np.concatenate([r * x, np.sqrt(mu / r) * y])


def tt_elapsed(dt):
    """TT seconds in `dt` ET seconds after ET0, from the loaded LSK."""
    k, eb, (m0, m1) = sp.gdpool("DELTET/K", 0, 1)[0], sp.gdpool("DELTET/EB", 0, 1)[0], sp.gdpool("DELTET/M", 0, 2)

    def et_minus_tt(et):
        m = m0 + m1 * et
        return k * np.sin(m + eb * np.sin(m))

    return dt - (et_minus_tt(ET0 + dt) - et_minus_tt(ET0))


def main():
    for k in (LSK, PCK, BPC, SPK):
        sp.furnsh(k)
    assert sp.str2et("2025-03-20 00:00:00 TDB") == ET0
    mu = gm_earth_km3()
    radii = sp.bodvrd("EARTH", "RADII", 3)[1]
    assert list(radii) == [6378.1366, 6378.1366, 6356.7519]
    grown = np.array(radii) + MARGIN
    init = {n: initial(n, mu) for n in SC}
    spk = os.path.join(WORK, "sight.bsp")
    if os.path.exists(spk):
        os.remove(spk)
    h = sp.spkopn(spk, "sight reference", 0)
    ets = ET0 + np.arange(-3600.0, DAY + 3600.0 + 1, SPACING)
    for n, (naif, *_) in SC.items():
        states = np.array([sp.prop2b(mu, init[n], tt_elapsed(et - ET0)) for et in ets])
        sp.spkw05(h, naif, 399, "J2000", ets[0], ets[-1], n, mu, len(ets), states, ets)
    sp.spkcls(h)
    sp.furnsh(spk)
    sp.pdpool("BODY399_RADII", list(grown))
    sp.gfstol(1e-9)

    def exact(n, t):
        return sp.prop2b(mu, init[n], tt_elapsed(t - ET0))

    for n, (naif, *_) in SC.items():
        err = max(np.linalg.norm(sp.spkezr(str(naif), t, "J2000", "NONE", "EARTH")[0] - exact(n, t))
                  for t in ET0 + np.linspace(17.3, DAY - 17.3, 2000))
        print(f"spk {n} max error {err * 1e3:.3e} m")
        assert err * 1e3 < 2e-6

    def blocked(a, b, t):
        """Whether the segment of the two spacecraft meets the grown ellipsoid, by hand in scaled ITRF93 axes."""
        qa, qb = (np.array(sp.spkezr(str(SC[n][0]), t, "ITRF93", "NONE", "EARTH")[0][:3]) / grown for n in (a, b))
        d = qb - qa
        s = min(max(-qa @ d / (d @ d), 0.0), 1.0)
        return np.linalg.norm(qa + s * d) < 1.0

    rows = []
    for case, (a, b) in CASES.items():
        cnfine = sp.cell_double(2)
        sp.wninsd(ET0, ET0 + DAY, cnfine)
        res = sp.cell_double(1000)
        sp.gfoclt("ANY", "EARTH", "ELLIPSOID", "ITRF93", str(SC[b][0]), "POINT", "", "NONE", str(SC[a][0]),
                  20.0, cnfine, res)
        found = []
        for i in range(sp.wncard(res)):
            lo, hi = sp.wnfetd(res, i)
            if lo > ET0:
                found.append((lo, False))
            if hi < ET0 + DAY:
                found.append((hi, True))
        sampled = [t for t in ET0 + np.arange(0.0, DAY) if blocked(a, b, t) != blocked(a, b, t + 1.0)]
        assert len(sampled) == len(found), (case, len(sampled), len(found))
        assert all(abs(s - f[0]) < 1.0 for s, f in zip(sampled, found)), case
        for t, rising in found:
            # Tangent height 0.1 s on the clear side: after the crossing when sight is acquired, before when lost.
            t1 = t + (0.1 if rising else -0.1)
            pa, pb = (sp.spkezr(str(SC[n][0]), t1, "ITRF93", "NONE", "EARTH")[0][:3] for n in (a, b))
            _, dist = sp.npedln(*grown, pa, pb - pa)
            rate = dist * 1e3 / 0.1
            u = -(pa @ (pb - pa)) / ((pb - pa) @ (pb - pa))
            assert 0.0 < u < 1.0, (case, t, u)
            assert rate >= 20.0, f"{case} at {t - ET0}: tangent-height rate {rate:.3f} m/s"
            rows.append((case, "acquired" if rising else "lost", t - ET0, rate, exact(a, t) * 1e3))
        print(f"{case}: {len(found)} events, slowest rate "
              f"{min(r[3] for r in rows if r[0] == case):.1f} m/s")
    with open(os.path.join(HERE, "sight.csv"), "w") as f:
        f.write(header("Line-of-sight losses and acquisitions, s after ET 795700800.0 (2025-03-20 TDB), Earth grown by "
                       "100 km (pck00011 RADII) as ELLIPSOID in ITRF93, CSPICE gfoclt ANY, gfstol 1e-9 s; state is the "
                       "first spacecraft's, Earth-centred J2000, m and m/s; rate is the tangent-height rate, m/s"))
        f.write("case,event,t,rate,x,y,z,vx,vy,vz\n")
        for case, ev, t, rate, y in rows:
            f.write(f"{case},{ev},{t:.9f},{rate:.3f}," + ",".join(repr(float(v)) for v in y) + "\n")
    with open(os.path.join(HERE, "sight_states.csv"), "w") as f:
        f.write(header("Initial states of the spacecraft, ET 795700800.0, Earth-centred J2000, m and m/s, exact doubles; "
                       "circular orbits of radius r km, inclination, RAAN and argument of latitude in degrees: "
                       + "; ".join(f"{n} {v[1:]}" for n, v in SC.items())))
        f.write("spacecraft,x,y,z,vx,vy,vz\n")
        for n in SC:
            f.write(f"{n}," + ",".join(repr(float(v)) for v in init[n] * 1e3) + "\n")


if __name__ == "__main__":
    main()
