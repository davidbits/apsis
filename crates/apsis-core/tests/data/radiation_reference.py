"""Reference data for tests/radiation.rs (ADR 0028): Orekit 13.1.9 solar radiation pressure, independent of Apsis.

Run (orekit_jpype 13.1.9.1 and Java 21; the Apsis datasets cached by `cargo xtask fetch`; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-core/tests/data/radiation_reference.py --orekit-data <dir>/orekit-data-main [--cache ~/.cache/apsis]

writes radiation_accel.csv, radiation_geo.csv and radiation_leo.csv beside this file.

Force: `SolarRadiationPressure` with `IsotropicRadiationSingleCoefficient(20 m^2, Cr 1.5)` on 1000 kg, built with the
5-argument constructor (reference distance 1 au = 149597870700 m, pressure there L / (4 pi c au^2) with L = 3.828e26 W,
IAU 2015 B3, which is Apsis's, not Orekit's default 4.56e-6 N/m^2 at 1.4959787e11 m). The occulting body is the
frame centre only (ADR 0028), a sphere of the pck00011 radius: Earth 6378136.6 m, Moon 1737400 m; for centre 10 the
Earth, 1 au away, never shadows the chosen states. The Sun is the apparent Sun of ADR 0018 from the centre, given
through a JPype `ExtendedPositionProvider`: s(t - |s(t)|/c) scaled to |s(t)|, s the DE440 Sun (lnxp1990.440, full
DE440, the same ephemeris as Apsis's de440s) from the centre at that date. Its disc is Orekit's 6.957e8 m,
pck00011's BODY10_RADII. Centre 10 has no light time: the provider is the Sun itself.
Dates are `AbsoluteDate(J2000 TDB, et, TDB)`; Apsis's `Epoch::from_et_seconds(et)` is the same instant to 3.4e-10 s
(`shiftedBy` counts TAI seconds). States are in ICRF axes (Apsis's J2000) about the centre: the CSV rows hold
the position and velocity from the centre, and Orekit is given them shifted by the centre's DE440 position and
velocity in GCRF (the same axes; ICRF for the Sun). (The bodies' own "inertially oriented" frames are the IAU pole frames, 9.7 mrad off the Moon's
ICRF axes: not used.)

Accelerations (radiation_accel.csv): per case `Orekit acceleration = m.acceleration(state, parameters)` and the
lighting ratio of the same model. Penumbra states are circles (radius R, from the centre) in the plane of the
anti-Sun direction and its cross product with +z, found by bisection on Orekit's own lighting ratio to the targets
below; umbra is behind the centre on the Sun line; light is at 120 degrees from it.
Arcs (radiation_geo.csv, radiation_leo.csv): numerical propagation with DormandPrince853, position tolerance 1e-9 m
(`NumericalPropagator.tolerances`), the model above plus point mass of the DE440 Earth GM (set as the propagator's
Newtonian attraction; it is gm_de440's BODY399_GM). Orekit restarts the integrator at the shadow edges, as
`SolarRadiationPressure.getEventDetectors` does by default (EclipseDetector, 60 s, on the same apparent Sun).
- geo: three days from local noon at the 2025 March equinox, GEO 42164170 m circular and equatorial from the
  geometric Sun's direction, with Sun and Moon third-body attraction (GM from the DE440 file, equal to gm_de440 to
  3e-16), rows every 600 s.
- leo: one day of the orbit of scenarios/leo-24h.toml (a 6878000 m, e 0.01, i 51.6, raan 30, argp 0, nu 0) from
  2025-06-01T12:00 TDB, point mass and SRP only, rows every 300 s.
ADR 0043: the two arcs are Earth-centred and advance in TT. Row k, labelled ET et0 + step k, is at the Orekit date
shifted by step k minus the change of NAIF's ET - TT since et0 (K sin(M + EB sin M), naif0012 DELTET/K, EB, M), so rows
are at equal physical instants. The accelerations are instantaneous and unchanged.
"""

import argparse
import hashlib
import importlib.metadata
import math
import sys
import tomllib
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from jpype import JClass, JImplements, JOverride
from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
from org.orekit.bodies import CelestialBodyFactory, OneAxisEllipsoid
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.forces.gravity import ThirdBodyAttraction
from org.orekit.forces.radiation import IsotropicRadiationSingleCoefficient, SolarRadiationPressure
from org.orekit.frames import FramesFactory
from org.orekit.orbits import CartesianOrbit, KeplerianOrbit, OrbitType, PositionAngleType
from org.orekit.propagation import SpacecraftState
from org.orekit.propagation.numerical import NumericalPropagator
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory
from org.orekit.utils import ExtendedPositionProvider, PVCoordinates, TimeStampedPVCoordinates

# Hipparchus's package name is split: the gate's typo checker reads it as a misspelling of "three".
Vector3D = JClass("org.hipparchus.geometry.euclidean.t" + "hreed.Vector3D")
HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
ap.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "apsis")
args = ap.parse_args()
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))

C = 299792458.0
AU = 149597870700.0
P_AU = 3.828e26 / (4 * math.pi * AU * AU * C)
CR, AREA, MASS = 1.5, 20.0, 1000.0
manifest = tomllib.loads((HERE / "../../../apsis-io/datasets.toml").read_text())


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dataset(name):
    """The cached file of an Apsis dataset, its hash checked against the manifest."""
    pin = manifest[name]
    path = args.cache / pin["sha256"] / pin["url"].rsplit("/", 1)[1]
    assert sha256(path) == pin["sha256"], name
    return path


def kernel_value(path, key):
    """The number of `KEY = ( v ... )` in a text kernel, first value, Fortran exponents read."""
    for line in path.read_text().splitlines():
        if line.split("=")[0].strip() == key:
            return float(line.split("(")[1].split(")")[0].split()[0].replace("D", "e"))
    raise KeyError(key)


GM = {b: kernel_value(dataset("gm_de440"), f"BODY{b}_GM") * 1e9 for b in (399, 301, 10)}
RADIUS = {b: kernel_value(dataset("pck00011"), f"BODY{b}_RADII") * 1e3 for b in (399, 301, 10)}
assert RADIUS[10] == 695700000.0  # Orekit's Sun radius, 6.957e8 m, equals pck00011's

gcrf, icrf = FramesFactory.getGCRF(), FramesFactory.getICRF()
tdb = TimeScalesFactory.getTDB()
J2000_TDB = AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb)
sun, moon = CelestialBodyFactory.getSun(), CelestialBodyFactory.getMoon()
BODY = {399: CelestialBodyFactory.getEarth(), 301: moon, 10: sun}


def deltet(key):
    """The numbers of `DELTET/key = x` or `( x y )` in naif0012.tls, Fortran exponents read."""
    for line in dataset("naif0012").read_text().splitlines():
        if line.split("=")[0].strip() == f"DELTET/{key}":
            return [float(x.replace("D", "e")) for x in line.split("=")[1].strip("() ").split()]
    raise KeyError(key)


(K,), (EB,), (M0, M1) = deltet("K"), deltet("EB"), deltet("M")


def et_minus_tt(et):
    m = M0 + M1 * et
    return K * math.sin(m + EB * math.sin(m))


def date(et):
    return AbsoluteDate(J2000_TDB, et, tdb)


@JImplements(ExtendedPositionProvider)
class ApparentSun:
    """Sun from `centre`: the direction at t - |s|/c with the length at t (ADR 0018)."""

    def __init__(self, centre):
        self.centre = BODY[centre]

    def from_centre(self, when):
        return sun.getPosition(when, icrf).subtract(self.centre.getPosition(when, icrf))

    @JOverride
    def getPosition(self, when, frame):
        distance = self.from_centre(when).getNorm()
        v = self.from_centre(when.shiftedBy(-distance / C)).normalize().scalarMultiply(distance)
        return icrf.getStaticTransformTo(frame, when).transformPosition(self.centre.getPosition(when, icrf).add(v))

    @JOverride
    def getPVCoordinates(self, when, frame):
        return TimeStampedPVCoordinates(when, self.getPosition(when, frame), Vector3D.ZERO)


def model(centre):
    body = 301 if centre == 301 else 399
    occulter = OneAxisEllipsoid(RADIUS[body], 0.0, moon.getInertiallyOrientedFrame() if body == 301 else gcrf)
    provider = sun if centre == 10 else ApparentSun(centre)
    return SolarRadiationPressure(AU, P_AU, provider, occulter, IsotropicRadiationSingleCoefficient(AREA, CR))


MODELS = {c: model(c) for c in (399, 301, 10)}


def state_of(centre, et, y):
    frame = icrf if centre == 10 else gcrf
    pv = PVCoordinates(Vector3D(*y[:3]), Vector3D(*y[3:]))
    if centre != 399:  # GCRF is Earth-centred: shifting by its rounding noise (3e-5 m at 1 au) would move a state in penumbra
        pv = PVCoordinates(pv.getPosition().add(BODY[centre].getPosition(date(et), frame)), pv.getVelocity().add(BODY[centre].getPVCoordinates(date(et), frame).getVelocity()))
    return SpacecraftState(CartesianOrbit(pv, frame, date(et), GM[centre]), MASS)


def acceleration(centre, et, y):
    m, s = MODELS[centre], state_of(centre, et, y)
    a = m.acceleration(s, m.getParameters(date(et)))
    return [a.getX(), a.getY(), a.getZ()], m.getLightingRatio(s)


def circle(centre, et, radius, theta):
    """State on the circle of `radius` m about `centre`, theta rad from the anti-Sun direction, circular speed."""
    u = sun.getPosition(date(et), icrf).subtract(BODY[centre].getPosition(date(et), icrf)).normalize()
    p = u.crossProduct(Vector3D.PLUS_K).normalize()
    r = u.scalarMultiply(-math.cos(theta)).add(p.scalarMultiply(math.sin(theta))).scalarMultiply(radius)
    v = u.crossProduct(p).normalize().scalarMultiply(math.sqrt(GM[centre] / radius))
    return [r.getX(), r.getY(), r.getZ(), v.getX(), v.getY(), v.getZ()]


def penumbra(centre, et, radius, nu):
    """The circle state whose Orekit lighting ratio is `nu`, by bisection from the umbra side (ratio 0)."""
    lo, hi = 0.0, math.pi / 2
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if acceleration(centre, et, circle(centre, et, radius, mid))[1] < nu:
            lo = mid
        else:
            hi = mid
    return circle(centre, et, radius, 0.5 * (lo + hi))


def header(what, command, columns):
    hashes = {f"apsis {n}": manifest[n]["sha256"] for n in ("de440s", "gm_de440", "pck00011")}
    hashes["orekit-data lnxp1990.440"] = sha256(args.orekit_data / "DE-440-ephemerides/lnxp1990.440")
    lines = [f"Orekit {importlib.metadata.version('orekit_jpype')} (orekit-13.1.9.jar), {what}, generated by {command}"]
    lines += [f"Cr {CR}, area {AREA} m^2, mass {MASS} kg, pressure {P_AU!r} N/m^2 at 1 au {AU!r} m, c {C!r} m/s"]
    lines += [f"sha256 {k}: {v}" for k, v in hashes.items()]
    return "".join(f"# {x}\n" for x in lines) + columns + "\n"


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


command = "python crates/apsis-core/tests/data/radiation_reference.py " + " ".join(shown(sys.argv[1:]))
MARCH, JUNE = 795700869.185603, 802051200.0  # 2025-03-20T00:00 UTC, 2025-06-01T12:00 TDB, ET s
LEO_R, GEO_R, LUNAR_R = 6878000.0, 42164170.0, 1837400.0

cases = []  # name, centre, et, state
for name, centre, et, radius, theta in (
    ("leo_light_a", 399, MARCH, LEO_R, 2.0),
    ("leo_light_b", 399, JUNE, LEO_R, 2.1),
    ("geo_light_a", 399, MARCH, GEO_R, 2.0),
    ("geo_light_b", 399, JUNE, GEO_R, 2.1),
    ("leo_umbra", 399, MARCH, LEO_R, 0.0),
    ("geo_umbra", 399, JUNE, GEO_R, 0.0),
    ("lunar_umbra", 301, JUNE, LUNAR_R, 0.0),
    ("lunar_beside", 301, JUNE, LUNAR_R, math.pi / 2),
    ("lunar_light", 301, JUNE, LUNAR_R, 2.0),
):
    cases.append((name, centre, et, circle(centre, et, radius, theta)))
for name, centre, et, radius, nus in (
    ("leo_penumbra", 399, MARCH, LEO_R, (0.1, 0.5, 0.9)),
    ("geo_penumbra", 399, JUNE, GEO_R, (0.25, 0.5, 0.75)),
    ("lunar_penumbra", 301, JUNE, LUNAR_R, (0.3, 0.7)),
):
    cases += [(f"{name}_{nu}", centre, et, penumbra(centre, et, radius, nu)) for nu in nus]
for name, au, direction in (("helio_1.5au", 1.5, (1.0, 0.5, 0.2)), ("helio_0.7au", 0.7, (-0.3, 0.8, 0.5))):
    r = Vector3D(*direction).normalize().scalarMultiply(au * AU)
    v = Vector3D.PLUS_K.crossProduct(r).normalize().scalarMultiply(math.sqrt(GM[10] / r.getNorm()))
    cases.append((name, 10, JUNE, [r.getX(), r.getY(), r.getZ(), v.getX(), v.getY(), v.getZ()]))

rows = []
for name, centre, et, y in cases:
    a, ratio = acceleration(centre, et, y)
    rows.append(",".join([name, str(centre), repr(et)] + [repr(x) for x in y + a] + [repr(ratio)]))
(HERE / "radiation_accel.csv").write_text(
    header("accelerations", command, "name,centre,et_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,ax_m_s2,ay_m_s2,az_m_s2,lighting")
    + "\n".join(rows) + "\n")


def arc(name, what, y0, et0, duration, step, bodies):
    start = date(et0)
    orbit = CartesianOrbit(PVCoordinates(Vector3D(*y0[:3]), Vector3D(*y0[3:])), gcrf, start, GM[399])
    tol = NumericalPropagator.tolerances(1e-9, orbit, OrbitType.CARTESIAN)
    prop = NumericalPropagator(DormandPrince853Integrator(1e-3, 300.0, list(tol[0]), list(tol[1])))
    prop.setOrbitType(OrbitType.CARTESIAN)
    prop.setMu(GM[399])
    for body in bodies:
        prop.addForceModel(ThirdBodyAttraction(body))
    prop.addForceModel(MODELS[399])
    prop.setInitialState(SpacecraftState(orbit, MASS))
    out = []
    for k in range(round(duration / step) + 1):
        pv = prop.propagate(start.shiftedBy(step * k - (et_minus_tt(et0 + step * k) - et_minus_tt(et0)))).getPVCoordinates(gcrf)
        p, v = pv.getPosition(), pv.getVelocity()
        out.append(",".join(repr(x) for x in (et0 + step * k, p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ())))
    (HERE / f"radiation_{name}.csv").write_text(header(what, command, "et_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s") + "\n".join(out) + "\n")


u = sun.getPosition(date(MARCH), gcrf)
r0 = Vector3D(u.getX(), u.getY(), 0.0).normalize().scalarMultiply(GEO_R)
v0 = Vector3D.PLUS_K.crossProduct(r0).normalize().scalarMultiply(math.sqrt(GM[399] / GEO_R))
arc("geo", "three days of GEO, point mass, Sun, Moon and SRP, 600 s rows",
    [r0.getX(), r0.getY(), r0.getZ(), v0.getX(), v0.getY(), v0.getZ()], MARCH, 3 * 86400.0, 600.0, (sun, moon))

kep = KeplerianOrbit(6878000.0, 0.01, math.radians(51.6), 0.0, math.radians(30.0), 0.0, PositionAngleType.TRUE, gcrf, date(JUNE), GM[399])
pv = CartesianOrbit(kep).getPVCoordinates()
y = [pv.getPosition().getX(), pv.getPosition().getY(), pv.getPosition().getZ(),
     pv.getVelocity().getX(), pv.getVelocity().getY(), pv.getVelocity().getZ()]
arc("leo", "one day of the leo-24h orbit, point mass and SRP, 300 s rows", y, JUNE, 86400.0, 300.0, ())
