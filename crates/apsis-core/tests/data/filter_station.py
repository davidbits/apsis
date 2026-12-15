"""Reference for the `Station::inertial` test of tests/filter.rs (ADR 0045), by CSPICE alone, independent of anise.

Run: python filter_station.py   (spiceypy 8.4.0 = CSPICE N0067, numpy; writes filter_station.csv next to this file).
Kernels from the pinned dataset cache (ADR 0007, 0023): the Earth orientation kernel (ITRF93), DE440s, naif0012.tls.
The station is a fixed point of ITRF93: p = georec (WGS 84, NGA.STND.0036_1.0.0_WGS84) of its geodetic position, and its
[s; w] in Earth-centred J2000 axes is sxform(ITRF93, J2000, et) applied to [p; 0]. The Sun-centred row adds
spkezr(EARTH, J2000, NONE, SUN) (geometric, ADR 0023). Columns: centre NAIF id, et (s past J2000 TDB), latitude deg,
longitude deg, height m, then [s; w] in m and m/s.
"""
import glob, hashlib, math, os
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
BPC = glob.glob(CACHE + "cc87ad1a495c*/*.bpc")[0]
SPK = glob.glob(CACHE + "c1c7feeab882*/de440s.bsp")[0]
A, F = 6378137.0, 1.0 / 298.257223563
STATIONS = [(45.0, 7.5, 300.0), (-65.0, -120.5, 20.0)]  # Turin, an Antarctic site
EPOCHS = [802048000.0, 802088000.5, 802125777.25]  # 2025-06-01 and the following 11 h and 22 h, exact in binary


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


for k in (LSK, BPC, SPK):
    sp.furnsh(k)
rows = []
for lat, lon, height in STATIONS:
    p = np.array(sp.georec(math.radians(lon), math.radians(lat), height / 1e3, A / 1e3, F)) * 1e3
    for et in EPOCHS:
        s = np.array(sp.sxform("ITRF93", "J2000", et)) @ np.r_[p / 1e3, 0, 0, 0] * 1e3
        earth = np.array(sp.spkezr("EARTH", et, "J2000", "NONE", "SUN")[0]) * 1e3
        rows += [[399, et, lat, lon, height, *s], [10, et, lat, lon, height, *(s + earth)]]
with open(os.path.join(HERE, "filter_station.csv"), "w") as f:
    f.write(f"# Station [s; w] in J2000 axes by CSPICE sxform and spkezr, SI.\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), "
            f"numpy {np.__version__}; command: python filter_station.py\n# {os.path.basename(BPC)} sha256 {sha(BPC)}\n"
            f"# de440s.bsp sha256 {sha(SPK)}\n# naif0012.tls sha256 {sha(LSK)}\ncentre,et,latitude,longitude,height,x,y,z,vx,vy,vz\n")
    f.writelines(",".join(repr(float(x)) for x in r) + "\n" for r in rows)
