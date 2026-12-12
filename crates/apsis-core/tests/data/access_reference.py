"""Reference data for tests/access.rs: geodetic points, elevations and access windows by CSPICE alone, independent of anise.

Run: python access_reference.py <workdir>   (spiceypy 8.4.0 = CSPICE N0067, numpy; writes access_geodetic.csv,
access_elevation.csv and access_passes.csv next to this file, the SPK and frame kernel it builds into <workdir>).
Kernels from the pinned dataset cache (ADR 0007, 0023).

Geodetic: georec, WGS 84 (NGA.STND.0036_1.0.0_WGS84), SI. Orbit: the two-body motion from INIT (Earth-centred J2000,
m and m/s, GM of gm_de440) as an SPK type 5 of exact prop2b states 10 s apart, so Apsis's kepler::propagate and the
SPK are one orbit. Each station is a point on ITRF93 (SPK type 8) with a topocentric frame on it (-lon, -(90 - lat),
180 degrees about 3, 2, 3: z is the ellipsoid normal). Elevation: asin(z / |rho|) of spkpos, no aberration.
Passes: gfposc LATITUDE > mask in that frame, no aberration, gfstol 1e-9 s, over 24 h from ET0 (ADR 0026).
ADR 0043: the orbit is Earth-centred, so it advances in TT: the SPK's states are the two-body motion over the TT seconds
elapsed (tt_elapsed), at each ET.
"""
import glob, hashlib, math, os, sys
import numpy as np
import spiceypy as sp
from spiceypy.utils import support_types as st

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
GM = glob.glob(CACHE + "924ddf4fb9ea*/gm_de440.tpc")[0]
BPC = glob.glob(CACHE + "cc87ad1a495c*/*.bpc")[0]
WORK = sys.argv[1]
A, F = 6378137.0, 1.0 / 298.257223563
ET0 = 802048000.0  # 2025-06-01T11:06:40 TDB; the 24 h from it cut no pass at the three masks
SPAN = 86400.0
STEP = 10.0  # SPK sample spacing, s
# a 6878 km x 0.99, e 0.01, i 51.6, raan 30, w 0, nu 0 at ET0 (conics, km to m).
INIT = [5896957.499957076, 3404609.9999999995, 0.0, -2388.063276978523, 4136.246927416231, 6025.971999802136]
# name: (NAIF id, latitude deg, longitude deg, height m)
STATIONS = {"turin": (399901, 45.0, 7.5, 300.0), "antarctic": (399902, -65.0, -120.5, 20.0)}
MASKS = [0.0, 5.0, 20.0]  # of the passes, deg, for the first station only: the high-latitude one sees none at 20


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def write(name, what, columns, rows):
    with open(os.path.join(HERE, name), "w") as f:
        f.write(f"# {what}\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), numpy {np.__version__}; "
                f"command: python access_reference.py <workdir>\n# {os.path.basename(BPC)} sha256 {sha(BPC)}\n"
                f"# gm_de440.tpc sha256 {sha(GM)}\n# naif0012.tls sha256 {sha(LSK)}\n{columns}\n")
        f.writelines(",".join(repr(float(x)) for x in r) + "\n" for r in rows)


def tt_elapsed(dt):
    """TT seconds in `dt` ET seconds after ET0: ET - TT = K sin(M + EB sin M) of the LSK, as SPICE's two-term model."""
    k, eb, (m0, m1) = sp.gdpool("DELTET/K", 0, 1)[0], sp.gdpool("DELTET/EB", 0, 1)[0], sp.gdpool("DELTET/M", 0, 2)

    def et_minus_tt(et):
        m = m0 + m1 * et
        return k * math.sin(m + eb * math.sin(m))

    return dt - (et_minus_tt(ET0 + dt) - et_minus_tt(ET0))


def geodetic_rows():
    pole, geo = math.pi / 2, 3.5786e7
    points = [(pole, 0.3, 0.0), (-pole, -2.5, 4e5), (pole, 3.0, geo), (-pole, 0.0, -400.0)]
    points += [(0.0, lon, h) for lon in (0.0, math.pi, -math.pi, math.pi / 2, -math.pi / 2) for h in (0.0, geo)]
    points += [(0.4, math.pi - 1e-9, 4e5), (0.4, -math.pi + 1e-9, 4e5), (-0.9, 3.0, -400.0), (0.5, -0.5, 100.0)]
    points += [(math.radians(-80 + 8 * i), math.radians(-170 + 17 * i), [-400.0, 0.0, 300.0, 4e5, geo][i % 5])
               for i in range(21)]
    rows = []
    for lat, lon, h in points:
        p = sp.georec(lon, lat, h / 1e3, A / 1e3, F)
        rows.append([lat, lon, h, *(np.array(p) * 1e3)])
    return rows


def build_kernels():
    sp.furnsh(LSK)
    sp.furnsh(BPC)
    mu = next(float(l.split("(")[1].split(")")[0].replace("D", "E")) for l in open(GM)
              if l.split("=")[0].strip() == "BODY399_GM")  # km^3/s^2
    init = np.array(INIT) / 1e3
    epochs = [ET0 - 600 + STEP * k for k in range(int((SPAN + 1200) / STEP) + 1)]
    states = [sp.prop2b(mu, init, tt_elapsed(e - ET0)) for e in epochs]
    spk = os.path.join(WORK, "access.bsp")
    if os.path.exists(spk):
        os.remove(spk)
    h = sp.spkopn(spk, "T-0110", 0)
    sp.spkw05(h, -999, 399, "J2000", epochs[0], epochs[-1], "leo", mu, len(epochs), states, epochs)
    fk = os.path.join(WORK, "access.tf")
    with open(fk, "w") as f:
        for name, (nid, lat, lon, height) in STATIONS.items():
            stn = sp.georec(math.radians(lon), math.radians(lat), height / 1e3, A / 1e3, F)
            sp.spkw08(h, nid, 399, "ITRF93", epochs[0], epochs[-1], name, 1, 2, [list(stn) + [0, 0, 0]] * 2,
                      epochs[0], epochs[-1] - epochs[0])
            f.write(f"""\\begindata
FRAME_TOPO_{nid} = 1{nid}
FRAME_1{nid}_NAME = 'TOPO_{nid}'
FRAME_1{nid}_CLASS = 4
FRAME_1{nid}_CLASS_ID = 1{nid}
FRAME_1{nid}_CENTER = {nid}
TKFRAME_1{nid}_RELATIVE = 'ITRF93'
TKFRAME_1{nid}_SPEC = 'ANGLES'
TKFRAME_1{nid}_UNITS = 'DEGREES'
TKFRAME_1{nid}_AXES = ( 3, 2, 3 )
TKFRAME_1{nid}_ANGLES = ( {-lon}, {-(90 - lat)}, 180.0 )
NAIF_BODY_NAME += 'STN{nid}'
NAIF_BODY_CODE += {nid}
\\begintext
""")
    sp.spkcls(h)
    sp.furnsh(spk)
    sp.furnsh(fk)
    sp.gfstol(1e-9)
    # The SPK against the exact two-body state, in J2000: its interpolation error, m.
    worst = max(np.linalg.norm(sp.spkpos("-999", ET0 + dt, "J2000", "NONE", "399")[0] - sp.prop2b(mu, init, tt_elapsed(dt))[:3])
                for dt in np.linspace(0.0, SPAN, 97) + 17.3) * 1e3
    print("SPK against prop2b, worst position difference m:", worst)


def elevation(nid, et):
    p, _ = sp.spkpos("-999", et, f"TOPO_{nid}", "NONE", f"STN{nid}")
    return math.asin(p[2] / sp.vnorm(p))


def windows(nid, mask):
    cnfine = st.SPICEDOUBLE_CELL(2)
    sp.wninsd(ET0, ET0 + SPAN, cnfine)
    result = st.SPICEDOUBLE_CELL(2000)
    sp.gfposc("-999", f"TOPO_{nid}", "NONE", f"STN{nid}", "LATITUDINAL", "LATITUDE", ">", math.radians(mask),
              0.0, 5.0, 1000, cnfine, result)
    w = [sp.wnfetd(result, i) for i in range(sp.wncard(result))]
    assert w and w[0][0] > ET0 and w[-1][1] < ET0 + SPAN, (nid, mask, w[0], w[-1])
    return [(a - ET0, b - ET0) for a, b in w]


def main():
    write("access_geodetic.csv", "georec of geodetic points, WGS 84, m and rad",
          "latitude,longitude,height,x,y,z", geodetic_rows())
    build_kernels()
    passes = [[399901, m, a, b] for m in MASKS for a, b in windows(399901, m)]
    write("access_passes.csv", f"gfposc access windows, s after ET {ET0!r} (2025-06-01T11:06:40 TDB), 24 h",
          "station,mask_deg,start_s,end_s", passes)
    rows = []
    for nid, *_ in STATIONS.values():
        peaks = [round((a + b) / 2) for a, b in windows(nid, 0.0)][:6]
        for dt in [4321.0 * k for k in range(1, 20)] + [float(p) for p in peaks]:
            rows.append([nid, dt, elevation(nid, ET0 + dt)])
    write("access_elevation.csv", "geometric elevation (spkpos NONE, topocentric frame), rad, dt s after ET0",
          "station,dt,elevation", rows)


main()
