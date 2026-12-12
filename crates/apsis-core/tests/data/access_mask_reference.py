"""Reference data for tests/access.rs, the masked passes: CSPICE gfuds on elevation minus an azimuth mask (ADR 0030).

Run: python access_mask_reference.py <workdir>   (spiceypy 8.4.0 = CSPICE N0067, numpy; writes access_mask_passes.csv
next to this file, the SPK and frame kernel it builds into <workdir>). Kernels from the pinned dataset cache.

Orbit, station and kernels as access_reference.py (two-body SPK of exact prop2b states from INIT, Turin on ITRF93,
topocentric frame with X north, Y west, Z up), but from 2025-06-01T12:00:00 UTC, where one pass is masked behind the
35 deg point (four crossings). The mask is linear in azimuth and wraps at 360 deg: numpy.interp(period=360). The
azimuth is atan2(-y, x) of the position in that frame. g = elevation - mask(azimuth) > 0 by gfuds, gfstol 1e-9 s, 5 s
step, over 24 h; a 1 s scan of the sign changes must count the same crossings.
ADR 0043: the orbit is Earth-centred, so it advances in TT: the SPK's states are the two-body motion over the TT seconds
elapsed (tt_elapsed, as access_reference.py), at each ET.
"""
import glob, hashlib, math, os, sys
import numpy as np
import spiceypy as sp
from spiceypy.utils import support_types as st
from spiceypy.utils.callbacks import SpiceUDFUNB, SpiceUDFUNS

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
GM = glob.glob(CACHE + "924ddf4fb9ea*/gm_de440.tpc")[0]
BPC = glob.glob(CACHE + "cc87ad1a495c*/*.bpc")[0]
WORK = sys.argv[1]
A, F = 6378137.0, 1.0 / 298.257223563
LAT, LON, H = 45.0, 7.5, 300.0
MASK = [(20.0, 2.0), (185.0, 5.0), (220.0, 35.0), (255.0, 5.0)]  # (azimuth deg from north, clockwise; elevation deg)
SPAN, STEP = 86400.0, 10.0
INIT = [5896957.499957076, 3404609.9999999995, 0.0, -2388.063276978523, 4136.246927416231, 6025.971999802136]
NID = 399901


def tt_elapsed(dt):
    """TT seconds in `dt` ET seconds after et0: ET - TT = K sin(M + EB sin M) of the LSK, as SPICE's two-term model."""
    k, eb, (m0, m1) = sp.gdpool("DELTET/K", 0, 1)[0], sp.gdpool("DELTET/EB", 0, 1)[0], sp.gdpool("DELTET/M", 0, 2)

    def et_minus_tt(et):
        m = m0 + m1 * et
        return k * math.sin(m + eb * math.sin(m))

    return dt - (et_minus_tt(et0 + dt) - et_minus_tt(et0))


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


sp.furnsh(LSK)
sp.furnsh(BPC)
et0 = sp.str2et("2025-06-01 12:00:00 UTC")
mu = next(float(l.split("(")[1].split(")")[0].replace("D", "E")) for l in open(GM)
          if l.split("=")[0].strip() == "BODY399_GM")  # km^3/s^2
init = np.array(INIT) / 1e3
epochs = [et0 - 600 + STEP * k for k in range(int((SPAN + 1200) / STEP) + 1)]
spk = os.path.join(WORK, "access_mask.bsp")
if os.path.exists(spk):
    os.remove(spk)
h = sp.spkopn(spk, "T-0132", 0)
sp.spkw05(h, -999, 399, "J2000", epochs[0], epochs[-1], "leo", mu, len(epochs),
          [sp.prop2b(mu, init, tt_elapsed(e - et0)) for e in epochs], epochs)
stn = sp.georec(math.radians(LON), math.radians(LAT), H / 1e3, A / 1e3, F)
sp.spkw08(h, NID, 399, "ITRF93", epochs[0], epochs[-1], "stn", 1, 2, [list(stn) + [0, 0, 0]] * 2,
          epochs[0], epochs[-1] - epochs[0])
sp.spkcls(h)
fk = os.path.join(WORK, "access_mask.tf")
with open(fk, "w") as f:
    f.write(f"""\\begindata
FRAME_STN_TOPO = 1{NID}
FRAME_1{NID}_NAME = 'STN_TOPO'
FRAME_1{NID}_CLASS = 4
FRAME_1{NID}_CLASS_ID = 1{NID}
FRAME_1{NID}_CENTER = {NID}
TKFRAME_1{NID}_RELATIVE = 'ITRF93'
TKFRAME_1{NID}_SPEC = 'ANGLES'
TKFRAME_1{NID}_UNITS = 'DEGREES'
TKFRAME_1{NID}_AXES = ( 3, 2, 3 )
TKFRAME_1{NID}_ANGLES = ( {-LON}, {-(90 - LAT)}, 180.0 )
NAIF_BODY_NAME += 'STN'
NAIF_BODY_CODE += {NID}
\\begintext
""")
sp.furnsh(spk)
sp.furnsh(fk)
sp.gfstol(1e-9)

XP, FP = [a for a, _ in MASK], [e for _, e in MASK]


def g(et):
    p, _ = sp.spkpos("-999", et, "STN_TOPO", "NONE", "STN")
    az = math.degrees(math.atan2(-p[1], p[0])) % 360.0
    return math.radians(math.degrees(math.asin(p[2] / sp.vnorm(p))) - np.interp(az, XP, FP, period=360.0))


@SpiceUDFUNS
def udfuns(et):
    return g(et)


@SpiceUDFUNB
def udqdec(udf, et):
    return sp.uddc(udf, et, 1e-3)


cnfine = st.SPICEDOUBLE_CELL(2)
sp.wninsd(et0, et0 + SPAN, cnfine)
result = st.SPICEDOUBLE_CELL(2000)
sp.gfuds(udfuns, udqdec, ">", 0.0, 0.0, 5.0, 1000, cnfine, result)
wins = [sp.wnfetd(result, i) for i in range(sp.wncard(result))]
v = np.array([g(t) for t in et0 + np.arange(0.0, SPAN + 1.0, 1.0)])
scan = len(np.flatnonzero(np.diff(np.sign(v)) != 0))
events = 2 * len(wins) - (wins[-1][1] >= et0 + SPAN)
assert scan == events, (scan, events)
with open(os.path.join(HERE, "access_mask_passes.csv"), "w") as f:
    f.write(f"# gfuds intervals of elevation > mask(azimuth), Turin, s after ET {et0!r} (2025-06-01T12:00:00 UTC), "
            f"24 h; an end at {SPAN!r} is the span's, not a crossing\n"
            f"# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), numpy {np.__version__}; "
            f"command: python access_mask_reference.py <workdir>\n# {os.path.basename(BPC)} sha256 {sha(BPC)}\n"
            f"# gm_de440.tpc sha256 {sha(GM)}\n# naif0012.tls sha256 {sha(LSK)}\nstart_s,end_s\n")
    f.writelines(f"{a - et0!r},{b - et0!r}\n" for a, b in wins)
print("ET0", repr(et0), "intervals", len(wins), "scan sign changes", scan)
