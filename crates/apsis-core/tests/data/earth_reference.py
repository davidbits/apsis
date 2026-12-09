"""Reference data for tests/earth.rs: Earth-fixed axes and geodetic coordinates by CSPICE alone, independent of anise.

Run: python earth_reference.py [path/to/earth_1962_260806_2126_combined.bpc]   (spiceypy 8.4.0 = CSPICE N0067,
numpy; writes earth_states.csv, earth_rotation.csv, earth_geodetic.csv and earth_track.csv next to this file).
The BPC defaults to the pinned dataset cache (ADR 0023); its sha256 is checked.

Everything is SI (m, m/s, rad): sxform, pxform and recgeo are scale free, so no km round trip enters.
States: sxform("J2000", "ITRF93", et) applied to a LEO and a GEO state. Rotation: pxform, and xf2rav of the same
sxform, whose angular velocity is of ITRF93 relative to J2000 in J2000 axes (asserted below against the sxform
derivative block, dR/dt = -R [w]x). Geodetic: recgeo with the WGS 84 radius and inverse flattening
(NGA.STND.0036_1.0.0_WGS84). Track: LEO two-body motion by prop2b, then pxform and recgeo.
"""
import glob, hashlib, math, os, sys
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
GM = glob.glob(CACHE + "924ddf4fb9ea*/gm_de440.tpc")[0]
BPC = sys.argv[1] if len(sys.argv) > 1 else glob.glob(CACHE + "cc87ad1a495c*/*.bpc")[0]
BPC_SHA = "cc87ad1a495cf598800ba403763d350f087ac0b97da9fec603278a3864c6a53e"
A, F = 6378137.0, 1.0 / 298.257223563
# Earth-centred J2000, m and m/s: the circular LEO (6878 km, 51.6 deg) and GEO of tests/eclipse.rs.
LEO = np.array([6878000.0, 0.0, 0.0, 0.0, 4728.601724414744, 5966.010587791389])
GEO = np.array([42164169.6, 0.0, 0.0, 0.0, 3074.6600761238974, 0.0])
UTC = ["1965-06-01T00:00:00", "1970-01-01T00:00:00", "1975-01-01T08:00:00", "1980-06-15T06:00:00", "1985-07-01T00:00:00", "1990-03-21T00:00:00", "1995-12-25T12:00:00", "2000-01-01T12:00:00",
       "2005-07-04T00:00:00", "2010-10-10T10:10:10", "2016-12-31T12:00:00", "2016-12-31T23:59:60",
       "2013-03-14T15:09:26", "2017-01-01T00:00:30", "2018-11-05T05:00:00", "2022-02-02T22:22:22", "2020-02-29T18:00:00", "2023-09-23T03:00:00", "2025-06-01T12:00:00",
       "2026-08-05T12:00:00", "2026-08-05T23:59:00"]
TRACK_START = 802051200.0  # 2025-06-01T12:00:00 TDB
TRACK_STEP, TRACK_POINTS = 300.0, 20


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def write(name, what, columns, rows):
    with open(os.path.join(HERE, name), "w") as f:
        f.write(f"# {what}\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), numpy {np.__version__}; "
                f"command: python earth_reference.py\n# {os.path.basename(BPC)} sha256 {sha(BPC)}\n"
                f"# gm_de440.tpc sha256 {sha(GM)}\n# naif0012.tls sha256 {sha(LSK)}\n{columns}\n")
        f.writelines(",".join(map(repr, map(float, r))) + "\n" for r in rows)


def recgeo(p):
    lon, lat, h = sp.recgeo(p, A, F)
    return lat, lon, h


def main():
    assert sha(BPC) == BPC_SHA
    sp.furnsh(LSK)
    sp.furnsh(BPC)
    start = sp.wnfetd(sp.pckcov(BPC, 3000), 0)[0]
    ets = [start + 60.0, start + 86000.0] + [sp.str2et(s) for s in UTC]
    states, rotation = [], []
    for et in ets:
        m = sp.sxform("J2000", "ITRF93", et)
        rot, w = sp.xf2rav(m)
        assert np.allclose(rot, sp.pxform("J2000", "ITRF93", et), rtol=0, atol=1e-15)
        wx = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
        assert np.allclose(m[3:, :3], -rot @ wx, rtol=0, atol=1e-18)  # w in J2000 axes
        rotation.append([et, *rot.flatten(), *w])
        states += [[i, et, *y, *(m @ y)] for i, y in enumerate((LEO, GEO))]
    write("earth_states.csv", "J2000 and ITRF93 states from sxform, m and m/s; case 0 LEO, 1 GEO",
          "case,et,x,y,z,vx,vy,vz,itrf_x,itrf_y,itrf_z,itrf_vx,itrf_vy,itrf_vz", states)
    write("earth_rotation.csv", "pxform J2000 to ITRF93 row-major, xf2rav angular velocity in J2000 axes, rad/s",
          "et,r00,r01,r02,r10,r11,r12,r20,r21,r22,wx,wy,wz", rotation)

    b = A * (1 - F)
    pole = math.pi / 2 - 1e-6
    heights = [0.0, 4e5, 3.5786e7]
    points = [sp.georec(math.radians(-170 + 14 * i), math.radians(-85 + 7.4 * i), heights[i % 3], A, F)
              for i in range(24)]
    for lat, lon, h in [(pole, 0.5, 0.0), (-pole, -2.5, 4e5), (pole, 3.0, 3.5786e7), (0.3, math.pi - 1e-9, 4e5),
                        (0.3, -math.pi + 1e-9, 4e5)]:
        points.append(sp.georec(lon, lat, h, A, F))
    points += [(0, 0, b), (0, 0, -b), (0, 0, b + 4e5), (0, 0, -(b + 4e5)), (A, 0, 0), (A + 4e5, 0, 0),
               (42164169.6, 0, 0), (-A, 0, 0), (-(A + 4e5), 0, 0), (-42164169.6, 0, 0)]
    write("earth_geodetic.csv", "recgeo of ITRF93 positions, WGS 84, m and rad",
          "x,y,z,latitude,longitude,height", [[*p, *recgeo(np.array(p))] for p in points])

    mu = next(float(l.split("(")[1].split(")")[0].replace("D", "E")) for l in open(GM)
              if l.split("=")[0].strip() == "BODY399_GM") * 1e9  # km^3/s^2 to m^3/s^2
    track = [[dt, *recgeo(sp.pxform("J2000", "ITRF93", TRACK_START + dt) @ sp.prop2b(mu, LEO, dt)[:3])]
             for dt in (k * TRACK_STEP for k in range(TRACK_POINTS))]
    write("earth_track.csv", f"LEO ground track from {TRACK_START} ET: prop2b, pxform, recgeo; m and rad",
          "dt,latitude,longitude,height", track)


main()
