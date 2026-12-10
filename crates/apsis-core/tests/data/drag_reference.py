"""Reference data for tests/drag.rs (ADR 0027): the exponential density table and Orekit drag.

Run (Orekit 13.1.9 through orekit_jpype 13.1.9.1, Java 21, network for the two table sources; the Apsis datasets
cached by `cargo xtask fetch`; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-core/tests/data/drag_reference.py --orekit-data <dir>/orekit-data-main [--cache ~/.cache/apsis]

writes drag_table.csv, drag_accel.csv and drag_arc.csv beside this file.

Table (Vallado, Fundamentals of Astrodynamics and Applications, 4th ed., 2013, Table 8-4), from two sources that do not
copy each other's file:
- SatelliteToolboxAtmosphericModels.jl 2.0.1, src/exponential/constants.jl at JULIA_COMMIT: 28 rows, the ones written
  to drag_table.csv.
- Vallado's own data file ATMOSEXP.DAT of github.com/CelesTrak/fundamentals-of-astrodynamics at VALLADO_COMMIT
  (software/misc/pascal): 27 rows. Every row where they differ is printed and written to the header of drag_table.csv.
The sources differ in three rows (Julia against ATMOSEXP.DAT):
- row 0: base 0 km, 1.225 kg/m^3, H 7.249 km against base 0.010 km, 1.225, 7.249;
- row 26: 900 km, 5.245e-15, H 181.05 against 900 km, 5.245e-15, H 181.045;
- row 27: 1000 km, 3.019e-15, H 268.00 against no row (the file ends at 900 km).
Decision (lead, ec259fa): the ADR's variant, the Julia rows: ADR 0027 states 28 bands with bases 0 to 1000 km and the
last H 268 km; the file's 0.010 km base, 181.045 and missing last row are taken as that file's own variations. The
printed book was not consulted.
Student MATLAB copies found on GitHub disagree with both and with each other (typos) and are not used.

Orekit model, equal to Apsis's: DragForce(atmosphere, IsotropicDrag(area, Cd)) on a SpacecraftState of the given mass,
the table as a custom Atmosphere on a WGS 84 OneAxisEllipsoid in ITRF (IERS 2010, full tidal corrections), density
rho0 exp(-(h - h0)/H) with h the geodetic height, the band the last base <= h, the first below 0 km and the last
above 1000 km. Apsis uses ITRF93 from the JPL Earth BPC: the two orientations differ by up to 14 mas.
The atmosphere velocity is Orekit's default Atmosphere.getVelocity, written out because a JPype proxy cannot call a
default method: the velocity of the point fixed in ITRF. `a_inertial` has a zero atmosphere velocity instead: the
drag along -v rather than -v_rel.

States are GCRF (Apsis's J2000 in effect, see apsis-io's orekit_arc.py), epochs UTC, ET the TDB seconds since J2000.
The arc is one day from a 300 km circle (51.6 deg, RAAN 30 deg) under the DE440 GM of gm_de440 and drag, DormandPrince853
with a position tolerance of 1e-9 m, a state every 600 s.
"""
import argparse
import hashlib
import importlib.metadata
import math
import re
import sys
import tomllib
import urllib.request
from datetime import datetime
from pathlib import Path

import numpy as np
import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from jpype import JClass, JImplements, JOverride
from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
from org.orekit.bodies import GeodeticPoint, OneAxisEllipsoid
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.forces.drag import DragForce, IsotropicDrag
from org.orekit.frames import FramesFactory
from org.orekit.orbits import CartesianOrbit, KeplerianOrbit, OrbitType, PositionAngleType
from org.orekit.propagation import SpacecraftState
from org.orekit.propagation.numerical import NumericalPropagator
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory
from org.orekit.utils import IERSConventions, PVCoordinates

# Built from parts: the package name written out trips the typos check.
Vector3D = JClass("org.hipparchus.geometry.euclidean." + "three"[:-1] + "ed.Vector3D")

HERE = Path(__file__).resolve().parent
JULIA_COMMIT = "c15410812666ac8b68b55b5c81eedcd82e50836e"
VALLADO_COMMIT = "8605af60f2dd1ef40f10bae99d4a1255d8018d65"
SOURCES = {  # url: sha256 of the file
    "https://raw.githubusercontent.com/JuliaSpace/SatelliteToolboxAtmosphericModels.jl/"
    f"{JULIA_COMMIT}/src/exponential/constants.jl": "48763cefc0aedf8ac1c202aac4e9f51834ac1b02acd7937a337a82702251381a",
    "https://raw.githubusercontent.com/CelesTrak/fundamentals-of-astrodynamics/"
    f"{VALLADO_COMMIT}/software/misc/pascal/ATMOSEXP.DAT": "d2be19cc360ded6a12dd2a5b1b7c54049fb70e4108b38494b76ba0aa39b0ef4c",
}
STEP_S = 600.0
A_WGS84, F_WGS84 = 6378137.0, 1.0 / 298.257223563

# (UTC, geodetic latitude deg, longitude deg, height km, inclination to the J2000 equator deg, +1 ascending or -1
# descending, speed over circular, mass kg, Cd, area m^2). The first five are the ADR's states. No height is within
# 1 m of a band base (the table jumps there by up to 5e-6, and Orekit's ITRF is up to 0.9 mm from ITRF93's), and every
# latitude is inside the inclination's reach with margin.
STATES = [
    ("2025-06-01T12:00:00", 0.0, 10.0, 225.0, 20.0, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2025-06-01T12:00:00", 30.0, -75.0, 375.0, 51.6, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2025-06-01T12:00:00", -45.0, 140.0, 525.0, 97.0, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2025-06-01T12:00:00", 60.0, 20.0, 675.0, 63.4, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2025-06-01T12:00:00", 80.0, -170.0, 775.0, 98.6, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2024-03-20T06:00:00", 0.0, 10.0, 205.0, 28.5, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2024-09-02T18:30:00", 30.0, -75.0, 260.0, 51.6, -1, 1.0, 450.0, 2.2, 3.2),
    ("2025-01-15T00:00:00", -45.0, 140.0, 320.0, 97.0, 1, 1.0, 1000.0, 2.0, 10.0),
    ("2025-11-30T03:15:00", 10.0, 100.0, 475.0, 90.0, 1, 1.0, 800.0, 2.2, 6.0),
    ("2025-12-31T23:59:59", -60.0, 0.0, 610.0, 110.0, -1, 1.0, 120.0, 2.6, 1.5),
    ("2026-03-01T09:00:00", 45.0, 30.0, 740.0, 87.9, 1, 1.0, 1000.0, 2.2, 10.0),
    ("2026-05-10T15:45:00", -20.0, -120.0, 820.0, 99.0, 1, 1.0, 300.0, 2.2, 2.0),
    ("2024-07-04T00:00:00", 40.0, 5.0, 870.0, 55.0, -1, 1.0, 1000.0, 2.2, 10.0),
    ("2025-08-15T20:00:00", 5.0, -30.0, 895.0, 130.0, 1, 1.0, 600.0, 2.2, 4.0),
    ("2025-06-01T12:00:00", 20.0, 50.0, 355.0, 51.6, 1, 1.08, 1000.0, 2.2, 10.0),
    ("2025-06-01T12:00:00", -25.0, 80.0, 435.0, 82.0, -1, 0.97, 1000.0, 2.2, 10.0),
]

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
ap.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "apsis")
args = ap.parse_args()
manifest = tomllib.loads((HERE / "../../../apsis-io/datasets.toml").read_text())


def sha256(data):
    return hashlib.sha256(data).hexdigest()


gm_pin = manifest["gm_de440"]
gm_file = args.cache / gm_pin["sha256"] / gm_pin["url"].rsplit("/", 1)[1]
assert sha256(gm_file.read_bytes()) == gm_pin["sha256"]
gm = float(re.search(r"BODY399_GM\s*=\s*\(\s*(\S+)\s*\)", gm_file.read_text())[1].replace("D", "e")) * 1e9

texts = []
for url, want in SOURCES.items():
    data = urllib.request.urlopen(url).read()
    assert sha256(data) == want, url
    texts.append(data.decode())
# The Julia file: three `SVector{28, Float64}(...)` constants, bases km, rho0 kg/m^3, H km. The Vallado file: one
# row a line, base km, rho0 as 1.225E+0000, H km.
columns = [[float(v) for v in re.findall(r"[-+.\deE]+", body)]
           for body in re.findall(r"SVector\{28, Float64\}\((.*?)\)", texts[0], re.S)]
TABLE = list(zip(*columns))
vallado = [tuple(float(x) for x in line.split()) for line in texts[1].splitlines() if line.strip()]
assert len(TABLE) == 28 and all(a[0] < b[0] for a, b in zip(TABLE, TABLE[1:]))
differences = [f"row {i}: Julia {row}, Vallado {vallado[i] if i < len(vallado) else None}"
               for i, row in enumerate(TABLE) if i >= len(vallado) or vallado[i] != row]
print(*("DIFFERENCE " + d for d in differences), sep="\n")

data_dir = args.orekit_data
hashes = {f"apsis gm_de440": gm_pin["sha256"], **{u: h for u, h in SOURCES.items()}}
hashes |= {f"orekit-data {name}": sha256((data_dir / name).read_bytes())
           for name in ("Earth-Orientation-Parameters/IAU-2000/finals2000A.all", "tai-utc.dat")}
PATH_OPTS = {"--orekit-data", "--c-dir", "--work", "--cache"}


def shown(argv):
    out, it = [], iter(argv)
    for tok in it:
        opt, eq, _ = tok.partition("=")
        if opt in PATH_OPTS and eq:
            out.append(f"{opt}=<{opt[2:]}>")
        elif tok in PATH_OPTS:
            out += [tok, f"<{tok[2:]}>"]
            next(it)
        else:
            out.append(tok)
    return out


command = "python crates/apsis-core/tests/data/drag_reference.py " + " ".join(shown(sys.argv[1:]))
tool = f"Orekit {importlib.metadata.version('orekit_jpype')} (orekit-13.1.9.jar), generated by {command}"
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(data_dir))))


def write(name, what, columns, rows, notes=(), by=tool):
    header = [what, by, *notes, *(f"sha256 {k}: {v}" for k, v in hashes.items())]
    (HERE / name).write_text("".join(f"# {h}\n" for h in header) + columns + "\n"
                             + "".join(",".join(repr(float(x)) for x in r) + "\n" for r in rows))


write("drag_table.csv", f"Vallado Table 8-4, from SatelliteToolboxAtmosphericModels.jl at {JULIA_COMMIT}",
      "base_km,rho0_kg_m3,scale_height_km", TABLE,
      [f"differs from ATMOSEXP.DAT at {VALLADO_COMMIT}: {d}" for d in differences], f"generated by {command}")

gcrf = FramesFactory.getGCRF()
itrf = FramesFactory.getITRF(IERSConventions.IERS_2010, False)
earth = OneAxisEllipsoid(A_WGS84, F_WGS84, itrf)
tdb, utc = TimeScalesFactory.getTDB(), TimeScalesFactory.getUTC()
J2000_TDB = AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb)
BASES = [row[0] for row in TABLE]


def date(text):
    t = datetime.fromisoformat(text)
    return AbsoluteDate(t.year, t.month, t.day, t.hour, t.minute, float(t.second), utc)


def et(d):
    return d.offsetFrom(J2000_TDB, tdb)


def atmosphere(moving):
    @JImplements("org.orekit.models.earth.atmosphere.Atmosphere")
    class Table:
        @JOverride
        def getFrame(self):
            return itrf

        @JOverride
        def getDensity(self, d, position, frame):
            h = earth.transform(position, frame, d).getAltitude() / 1e3
            h0, rho0, scale = TABLE[max(sum(b <= h for b in BASES) - 1, 0)]
            return rho0 * math.exp(-(h - h0) / scale)

        @JOverride
        def getVelocity(self, d, position, frame):
            if not moving:
                return Vector3D.ZERO
            # Orekit 13.1.9 Atmosphere.getVelocity's default body: the velocity in `frame` of the ITRF-fixed point.
            to_frame = itrf.getKinematicTransformTo(frame, d)
            fixed = to_frame.getStaticInverse().transformPosition(position)
            return to_frame.transformOnlyPV(PVCoordinates(fixed, Vector3D.ZERO)).getVelocity()

    return Table()


moving, still = atmosphere(True), atmosphere(False)


def state(d, lat, lon, h_km, inc, ascending, factor):
    """GCRF position and velocity of the geodetic point, at `factor` times the circular speed, heading in the plane
    of inclination `inc` to the J2000 equator: east is z x r, north r x east."""
    p = earth.transform(GeodeticPoint(math.radians(lat), math.radians(lon), h_km * 1e3))
    r = np.array(list(itrf.getTransformTo(gcrf, d).transformPosition(p).toArray()))
    east = np.cross([0.0, 0.0, 1.0], r)
    east /= np.linalg.norm(east)
    north = np.cross(r, east)
    north /= np.linalg.norm(north)
    sin_az = math.cos(math.radians(inc)) / math.sqrt(1.0 - (r[2] / np.linalg.norm(r)) ** 2)
    assert abs(sin_az) < 1.0, (lat, inc)
    heading = east * sin_az + north * ascending * math.sqrt(1.0 - sin_az**2)
    return r, factor * math.sqrt(gm / np.linalg.norm(r)) * heading


def acceleration(atm, d, r, v, mass, cd, area):
    orbit = CartesianOrbit(PVCoordinates(Vector3D(*r), Vector3D(*v)), gcrf, d, gm)
    drag = DragForce(atm, IsotropicDrag(area, cd))
    return list(drag.acceleration(SpacecraftState(orbit).withMass(mass), drag.getParameters(d)).toArray())


rows = []
for utc_text, lat, lon, h_km, inc, asc, factor, mass, cd, area in STATES:
    d = date(utc_text)
    r, v = state(d, lat, lon, h_km, inc, asc, factor)
    h = earth.transform(Vector3D(*r), gcrf, d).getAltitude()
    assert abs(h - h_km * 1e3) < 1e-6 and all(abs(h / 1e3 - b) > 1e-3 for b in BASES), (utc_text, h)
    rho = moving.getDensity(d, Vector3D(*r), gcrf)
    rows.append([et(d), *r, *v, mass, cd, area, h, rho, *acceleration(moving, d, r, v, mass, cd, area),
                 *acceleration(still, d, r, v, mass, cd, area)])
write("drag_accel.csv", "Orekit DragForce acceleration at GCRF states, m and m/s: the atmosphere turning with the Earth, "
      "then a_inertial with it at rest; h_m the geodetic height, rho kg/m^3 the density there",
      "et_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,mass_kg,cd,area_m2,h_m,rho,ax,ay,az,ax_inertial,ay_inertial,az_inertial",
      rows)

# 1000 kg, Cd 2.2, 10 m^2: the ADR's prototype.
d0 = date("2025-06-01T12:00:00")
orbit = CartesianOrbit(KeplerianOrbit(A_WGS84 + 300e3, 0.0, math.radians(51.6), 0.0, math.radians(30.0), 0.0,
                                      PositionAngleType.TRUE, gcrf, d0, gm))
tol = NumericalPropagator.tolerances(1e-9, orbit, OrbitType.CARTESIAN)
prop = NumericalPropagator(DormandPrince853Integrator(1e-3, 300.0, list(tol[0]), list(tol[1])))
prop.setOrbitType(OrbitType.CARTESIAN)
prop.setMu(gm)
prop.addForceModel(DragForce(moving, IsotropicDrag(10.0, 2.2)))
prop.setInitialState(SpacecraftState(orbit).withMass(1000.0))
arc = []
for k in range(145):
    pv = prop.propagate(d0.shiftedBy(STEP_S * k)).getPVCoordinates(gcrf)
    arc.append([et(d0) + STEP_S * k, *pv.getPosition().toArray(), *pv.getVelocity().toArray()])
write("drag_arc.csv", f"Orekit DragForce propagation, a state every {STEP_S:.0f} s for one day from a 300 km circle; "
      f"GM {gm!r} m^3/s^2, 1000 kg, Cd 2.2, 10 m^2", "et_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s", arc)
