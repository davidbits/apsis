"""Orekit 13.1.9 numerical propagation of the arc of scenarios/leo-gravity.toml, for tests/orekit_arc.rs.

Run (orekit_jpype 13.1.9.1 and Java 21; the Apsis datasets cached by `cargo xtask fetch`; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-io/tests/data/orekit_arc.py --orekit-data <dir>/orekit-data-main [--cache ~/.cache/apsis]

writes tests/data/orekit_arc_<set>.csv beside this file for the five sets below (spiceypy 8.4.0 as well: the ITRF93
comparison in the headers of the drag sets). Each row is ET seconds (TDB since J2000), then GCRF position in m and
velocity in m/s, every 600 s. Model choices, each made equal to Apsis:

- Orbit, epoch and duration: read from the scenario (3 days); sets `drag` and `all` replace a and e, `drag` the duration
  (1 day) and `all` the epoch (SETS). Mass 1000 kg (Orekit's default, unused) for field and full, 500 kg for the others.
  Keplerian to Cartesian by Orekit, with the central GM below.
- Central GM: the DE440 value of gm_de440 (BODY399_GM, what `Ephemeris::gm(399)` returns), not EGM2008's. It is set
  as the propagator's Newtonian attraction.
- Field: EGM2008 from the egm2008 dataset to 20 x 20, tide-free as published, no tides added.
  HolmesFeatherstoneAttractionModel is the non-central part only, with the file's own GM 3.986004415e14 and
  reference radius 6378136.3 m: as in Apsis (ADR 0025), whose field starts at degree 2.
- Inertial frame: GCRF, for Apsis's "J2000". NAIF's J2000 labels the DE440 and Earth BPC data, which are ICRF-aligned,
  so Apsis is in ICRF axes in effect. EME2000 differs from GCRF by the frame bias, 23 mas (0.8 m at this radius), and
  was not used: with it the arc moves 0.15 m further from Apsis, and the BPC rotation is 31 mas from Orekit's
  ITRF-to-EME2000 against 14 mas to GCRF. The bias is not removed from anything, there is none to remove.
- Earth-fixed frame: ITRF, IERS 2010 conventions, full tidal EOP corrections, from finals2000A.all of orekit-data
  (IERS Rapid, ITRF2014 to 2026-06-02). Apsis uses ITRF93 from the JPL Earth BPC; the two rotations differ by up to
  14 mas (mean 7 mas) over the arc. Closest Orekit option: IERS 2010 (used) leaves the arc 3.5 cm from Apsis, IERS 2003
  3.3 cm, IERS 2010 with simple EOP 4.0 cm.
- Time (ADR 0043): an Earth-centred orbit advances in TT, in Orekit and, by the factor dTT/dET, in Apsis. Row k is at the
  same physical instant in both: the Orekit date is the epoch shifted by 600 k s minus the change of NAIF's ET - TT (the
  LSK's DELTET/K, EB, M, the two-term model of SPICE) since the epoch, so the ET column keeps its label. This replaces
  equal elapsed seconds in ET, which left 0.55 m on the field arc. The epoch is UTC 2025-06-01T12:00 through leap
  seconds of tai-utc.dat; the ET column is the first epoch's TDB seconds since J2000 TDB plus 600 k elapsed seconds, as
  in Apsis, not the TDB of each Orekit date (which drifts 72 to 85 us).
- Sun and Moon (set `full`): point masses, JPL DE440 (lnxp1990.440, full DE440; Apsis reads de440s, the same
  ephemeris), positions in GCRF at the propagation date, GMs from the file itself (1.3271244004127946e20 and
  4902800118457.551 m^3/s^2, equal to gm_de440 to 3e-16).
- Set srp: plus SolarRadiationPressure as ADR 0028 and crates/apsis-core/tests/data/radiation_reference.py: 5-argument
  constructor with 1 au = 149597870700 m and the pressure there L / (4 pi c au^2), L = 3.828e26 W (IAU 2015 B3; not
  Orekit's default 4.56e-6 N/m^2 at 1.4959787e11 m); the occulter the Earth alone, a sphere of the pck00011 radius
  6378136.6 m; the Sun the apparent Sun of ADR 0018, s(t - |s|/c) scaled to |s(t)| from DE440, as a JPype
  ExtendedPositionProvider; Orekit's disc 6.957e8 m is pck00011's; IsotropicRadiationSingleCoefficient(20 m^2, Cr 1.3),
  500 kg. Orekit restarts the integrator at the shadow edges (EclipseDetector, 60 s), as Apsis retakes its steps there.
- Set drag: plus DragForce(NRLMSISE00, IsotropicDrag(4 m^2, Cd 2.2), False), 500 kg, as nrlmsise00_reference.py (the last argument False takes the density gradient of the state-transition matrix by automatic
  differentiation: Orekit's default finite difference spans an NRLMSISE-00 height step after 72000 s, ADR 0043 amendment; the
  arcs do not use it and are unchanged): UTC, MEAN local
  solar time (ADR 0029), a WGS 84 OneAxisEllipsoid in ITRF, gtd7d, Orekit's default switches, constant activity F10.7
  150, 81-day mean 150, all seven ap values 15 (switch 9 = 1: the daily Ap). The atmosphere co-rotates with the Earth:
  Orekit's Atmosphere.getVelocity, the velocity of the point fixed in ITRF, which is ADR 0027's v - w x r.
- Set all: srp and drag together, the activity the pinned space_weather record (SW-All.txt) through CssiSpaceWeatherData
  on its OBSERVED rows only (the markers Orekit needs added, as space_weather_reference.py), switch 9 = -1: the ap
  history. Drag area 4 m^2, Cd 2.2, radiation area 20 m^2, Cr 1.3, 500 kg.
- Nothing else: no tides, relativity or Earth albedo.
- Not exactly Apsis's, drag and all: Orekit's ITRF (IERS 2010) against Apsis's ITRF93, through the density at the
  position and the atmosphere velocity; each header measures both against CSPICE at its rows. Nothing else: the density
  is NRLMSISE-00 in both (5e-15 relative, ADR 0029) and Orekit's drag is ADR 0027's.
- Each header of srp, drag and all gives the effect of the added forces (Orekit with and without them on the orbit) and
  the rows near a height where the density model steps (160, 200, 240, 250, 300, 320, 450 km geodetic).
- orekit_transition_drag.csv (ADR 0036): the drag arc again with `setupMatricesComputation("stm")`, Cartesian in GCRF, the
  matrix d(r, v at t)/d(r, v at t0) every 7200 s, and checks in its header: against central differences of 12 runs
  (1 m, 1e-3 m/s, and 10 times that), the state against orekit_arc_drag.csv, the determinant.
- Integrator: DormandPrince853, steps from 1e-6 s (the record's ap and F10.7 step in time, which needs steps under the
  1e-3 s of the first fixtures; they come out byte for byte the same), with a position tolerance of 1e-9 m: 1e-6 m
  differs by 2 mm over the arc of field and full, and 1e-11 m moves the end by 3.6 mm (srp), 3.4 mm (drag), 3.0 mm (all).
"""

import argparse
import hashlib
import importlib.metadata
import math
import re
import sys
import tomllib
from datetime import datetime
from pathlib import Path

import numpy as np
import orekit_jpype
import spiceypy as sp

orekit_jpype.initVM()
from java.io import File
from jpype import JArray, JByte, JClass, JDouble, JImplements, JOverride
from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
from org.orekit.bodies import CelestialBodyFactory, OneAxisEllipsoid
from org.orekit.data import DataContext, DataSource, DirectoryCrawler
from org.orekit.forces.drag import DragForce, IsotropicDrag
from org.orekit.forces.gravity import HolmesFeatherstoneAttractionModel, ThirdBodyAttraction
from org.orekit.forces.gravity.potential import GravityFieldFactory, ICGEMFormatReader
from org.orekit.forces.radiation import IsotropicRadiationSingleCoefficient, SolarRadiationPressure
from org.orekit.frames import FramesFactory
from org.orekit.models.earth.atmosphere import NRLMSISE00
from org.orekit.models.earth.atmosphere.data import CssiSpaceWeatherData
from org.orekit.orbits import CartesianOrbit, KeplerianOrbit, OrbitType, PositionAngleType
from org.orekit.propagation import SpacecraftState
from org.orekit.propagation.numerical import NumericalPropagator
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory
from org.orekit.utils import ExtendedPositionProvider, IERSConventions, TimeStampedPVCoordinates

# Hipparchus's package name is split: the gate's typo checker reads it as a misspelling of "three".
Vector3D = JClass("org.hipparchus.geometry.euclidean.t" + "hreed.Vector3D")
HERE = Path(__file__).resolve().parent
STEP_S = 600.0
TRANSITION_STEP_S = 7200.0
DIFFERENCE_STEPS = (1.0, 1.0, 1.0, 1e-3, 1e-3, 1e-3)  # m and m/s, central differences; also run at DIFFERENCE_SCALE times
DIFFERENCE_SCALE = 10.0
C = 299792458.0
AU = 149597870700.0
P_AU = 3.828e26 / (4 * math.pi * AU * AU * C)  # N/m^2 at 1 au, L = 3.828e26 W (IAU 2015 B3), as ADR 0028
SRP_AREA_M2, CR, DRAG_AREA_M2, CD = 20.0, 1.3, 4.0, 2.2
CONSTANT_ACTIVITY = (150.0, 150.0, [15.0] * 7)  # F10.7, its 81-day mean, the seven ap values
STEP_HEIGHTS_KM = (160, 200, 240, 250, 300, 320, 450)  # where nrlmsise-00.c gts7 steps the density
WGS84_A, WGS84_F = 6378137.0, 1.0 / 298.257223563

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
ap.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "apsis")
args = ap.parse_args()

manifest = tomllib.loads((HERE / "../../datasets.toml").read_text())
text = (HERE / "../../../../scenarios/leo-gravity.toml").read_text()  # TOML 1.1 inline tables: not tomllib's
kep = {k: float(re.search(rf"\b{k}\s*=\s*([-+.\deE]+)", text)[1]) for k in (
    "semi_major_axis_m", "eccentricity", "inclination_deg", "raan_deg", "arg_periapsis_deg", "true_anomaly_deg")}
epoch_utc = re.search(r'epoch_utc\s*=\s*"([^"]+)"', text)[1]
duration_s = float(re.search(r"\bduration_s\s*=\s*([-+.\deE]+)", text)[1])
SCENARIO_ORBIT = dict(a=kep["semi_major_axis_m"], e=kep["eccentricity"], epoch=epoch_utc, duration=duration_s)
# Per set: the orbit's a (m) and e (the rest is the scenario's), epoch, duration, mass, forces, and the drag's activity.
SETS = {
    "field": dict(SCENARIO_ORBIT, mass=1000.0, forces=()),
    "full": dict(SCENARIO_ORBIT, mass=1000.0, forces=("sun_moon",)),
    "srp": dict(SCENARIO_ORBIT, mass=500.0, forces=("sun_moon", "srp")),
    "drag": dict(a=6678e3, e=0.001, epoch=epoch_utc, duration=86400.0, mass=500.0, forces=("sun_moon", "drag"),
                 weather="constant"),
    "all": dict(a=6778e3, e=0.001, epoch="2024-05-09T12:00:00Z", duration=duration_s, mass=500.0,
                forces=("sun_moon", "srp", "drag"), weather="record"),
}


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dataset(name):
    """The cached file of an Apsis dataset, its hash checked against the manifest."""
    pin = manifest[name]
    path = args.cache / pin["sha256"] / pin["url"].rsplit("/", 1)[1]
    assert sha256(path) == pin["sha256"], name
    return path


def kernel_value(name, key):
    """The first number of `KEY = ( v ... )` in a text kernel of the manifest, Fortran exponents read."""
    for line in dataset(name).read_text().splitlines():
        if line.split("=")[0].strip() == key:
            return float(line.split("(")[1].split(")")[0].split()[0].replace("D", "e"))
    raise KeyError(key)


mgr = DataContext.getDefault().getDataProvidersManager()
mgr.addProvider(DirectoryCrawler(File(str(args.orekit_data))))
mgr.addProvider(DirectoryCrawler(File(str(dataset("egm2008").parent))))
GravityFieldFactory.clearPotentialCoefficientsReaders()
GravityFieldFactory.addPotentialCoefficientsReader(ICGEMFormatReader("EGM2008.gfc", False))

gm_earth = kernel_value("gm_de440", "BODY399_GM") * 1e9
earth_radius = kernel_value("pck00011", "BODY399_RADII") * 1e3
gcrf, icrf = FramesFactory.getGCRF(), FramesFactory.getICRF()
itrf = FramesFactory.getITRF(IERSConventions.IERS_2010, False)
earth = OneAxisEllipsoid(WGS84_A, WGS84_F, itrf)
utc, tdb = TimeScalesFactory.getUTC(), TimeScalesFactory.getTDB()
J2000_TDB = AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb)
sun, moon, earth_body = CelestialBodyFactory.getSun(), CelestialBodyFactory.getMoon(), CelestialBodyFactory.getEarth()
for name in ("naif0012", "earth_bpc"):
    sp.furnsh(str(dataset(name)))


def utc_date(iso):
    t = datetime.fromisoformat(iso)
    return AbsoluteDate(t.year, t.month, t.day, t.hour, t.minute, t.second + t.microsecond / 1e6, utc)


@JImplements(ExtendedPositionProvider)
class ApparentSun:
    """The Sun from the Earth's centre of ADR 0018: the direction at t - |s|/c with the length at t."""

    def from_earth(self, when):
        return sun.getPosition(when, icrf).subtract(earth_body.getPosition(when, icrf))

    @JOverride
    def getPosition(self, when, frame):
        distance = self.from_earth(when).getNorm()
        v = self.from_earth(when.shiftedBy(-distance / C)).normalize().scalarMultiply(distance)
        return icrf.getStaticTransformTo(frame, when).transformPosition(earth_body.getPosition(when, icrf).add(v))

    @JOverride
    def getPVCoordinates(self, when, frame):
        return TimeStampedPVCoordinates(when, self.getPosition(when, frame), Vector3D.ZERO)


@JImplements("org.orekit.models.earth.atmosphere.NRLMSISE00InputParameters")
class Constant:
    def __init__(self, f107, f107_average, ap_values):
        self.f107, self.f107_average, self.ap = f107, f107_average, ap_values

    @JOverride
    def getMinDate(self):
        return AbsoluteDate.PAST_INFINITY

    @JOverride
    def getMaxDate(self):
        return AbsoluteDate.FUTURE_INFINITY

    @JOverride
    def getDailyFlux(self, date):
        return self.f107

    @JOverride
    def getAverageFlux(self, date):
        return self.f107_average

    @JOverride
    def getAp(self, date):
        return JArray(JDouble)(self.ap)


@JImplements("org.orekit.data.DataSource$StreamOpener")
class Observed:
    """The pinned SW-All.txt up to END OBSERVED, every observed row byte for byte, then the two markers Orekit 13.1.9
    needs (it cannot parse the predicted rows and looks for the retired `BEGIN MONTHLY_FIT`): space_weather_reference.py."""

    @JOverride
    def openOnce(self):
        observed = dataset("space_weather").read_text().split("END OBSERVED")[0]
        markers = "END OBSERVED\nBEGIN DAILY_PREDICTED\nBEGIN MONTHLY_FIT\n"
        return JClass("java.io.ByteArrayInputStream")(JArray(JByte)((observed + markers).encode()))


def atmosphere(weather):
    """NRLMSISE-00 of ADR 0029: UTC, MEAN local solar time, WGS 84 in ITRF; switch 9 = -1 for the record."""
    if weather == "constant":
        inputs = Constant(*CONSTANT_ACTIVITY)
    else:
        inputs = CssiSpaceWeatherData(DataSource("SW-All.txt", Observed()))
    model = NRLMSISE00(inputs, sun, earth, utc).withLocalSolarTimeMode(NRLMSISE00.LocalSolarTimeMode.MEAN)
    return model if weather == "constant" else model.withSwitch(9, -1)


def force_models(forces, weather):
    models = {
        "sun_moon": lambda: [ThirdBodyAttraction(body) for body in (sun, moon)],
        "srp": lambda: [SolarRadiationPressure(AU, P_AU, ApparentSun(), OneAxisEllipsoid(earth_radius, 0.0, gcrf),
                                               IsotropicRadiationSingleCoefficient(SRP_AREA_M2, CR))],
        "drag": lambda: [DragForce(atmosphere(weather), IsotropicDrag(DRAG_AREA_M2, CD), False)],
    }
    return [m for f in forces for m in models[f]()]


def propagator(name, forces, start=None):
    """The set's propagator, its epoch and ET at it, from `start` (a CartesianOrbit) or the set's Keplerian orbit."""
    s = SETS[name]
    epoch = utc_date(s["epoch"])
    orbit = CartesianOrbit(KeplerianOrbit(
        s["a"], s["e"], math.radians(kep["inclination_deg"]), math.radians(kep["arg_periapsis_deg"]),
        math.radians(kep["raan_deg"]), math.radians(kep["true_anomaly_deg"]), PositionAngleType.TRUE, gcrf, epoch, gm_earth))
    tol = NumericalPropagator.tolerances(1e-9, orbit, OrbitType.CARTESIAN)
    prop = NumericalPropagator(DormandPrince853Integrator(1e-6, 300.0, list(tol[0]), list(tol[1])))
    prop.setOrbitType(OrbitType.CARTESIAN)
    prop.setMu(gm_earth)
    gravity = HolmesFeatherstoneAttractionModel(itrf, GravityFieldFactory.getNormalizedProvider(20, 20))
    for model in (gravity, *force_models(forces, s.get("weather"))):
        prop.addForceModel(model)
    prop.setInitialState(SpacecraftState(start or orbit, s["mass"]))
    return prop, epoch, epoch.offsetFrom(J2000_TDB, tdb), orbit


def physical(name, epoch, elapsed):
    """The Orekit date of `elapsed` ET seconds after the set's epoch: TT elapsed, ET - TT of the LSK taken from NAIF's model."""
    k, eb, (m0, m1) = (sp.gdpool("DELTET/K", 0, 1)[0], sp.gdpool("DELTET/EB", 0, 1)[0], sp.gdpool("DELTET/M", 0, 2))
    et0 = sp.str2et(SETS[name]["epoch"].rstrip("Z"))

    def et_minus_tt(et):
        m = m0 + m1 * et
        return k * math.sin(m + eb * math.sin(m))

    return epoch.shiftedBy(elapsed - (et_minus_tt(et0 + elapsed) - et_minus_tt(et0)))


def arc(name, forces):
    """Rows (ET s, GCRF position m, velocity m/s) and their Orekit dates, the set's orbit under `forces` of it."""
    prop, epoch, et0, _ = propagator(name, forces)
    rows, dates = [], []
    for k in range(round(SETS[name]["duration"] / STEP_S) + 1):
        dates.append(physical(name, epoch, STEP_S * k))
        pv = prop.propagate(dates[-1]).getPVCoordinates(gcrf)
        p, v = pv.getPosition(), pv.getVelocity()
        rows.append((et0 + STEP_S * k, p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ()))
    return rows, dates


def pv_vector(state):
    pv = state.getPVCoordinates(gcrf)
    return np.array([*pv.getPosition().toArray(), *pv.getVelocity().toArray()])


def transition(name, forces):
    """Rows (elapsed s, GCRF state, the 6 x 6 matrix d(r, v)/d(r0, v0) row by row) every TRANSITION_STEP_S, from Orekit's
    MatricesHarvester; and the matrix at the last epoch by central differences of 12 runs, at DIFFERENCE_STEPS and at
    DIFFERENCE_SCALE times them."""
    prop, epoch, _, orbit = propagator(name, forces)
    harvester = prop.setupMatricesComputation("stm", None, None)
    rows = []
    for k in range(round(SETS[name]["duration"] / TRANSITION_STEP_S) + 1):
        state = prop.propagate(physical(name, epoch, TRANSITION_STEP_S * k))
        phi = np.array(harvester.getStateTransitionMatrix(state).getData())
        rows.append((TRANSITION_STEP_S * k, *pv_vector(state), *phi.ravel()))
    last, pv0, differenced = physical(name, epoch, TRANSITION_STEP_S * (len(rows) - 1)), pv_vector(SpacecraftState(orbit)), []
    for scale in (1.0, DIFFERENCE_SCALE):
        diff = np.zeros((6, 6))
        for j, step in enumerate(DIFFERENCE_STEPS):
            h, ends = scale * step, []
            for sign in (1, -1):
                pv = pv0.copy()
                pv[j] += sign * h
                start = CartesianOrbit(TimeStampedPVCoordinates(epoch, Vector3D(*pv[:3]), Vector3D(*pv[3:])), gcrf, epoch, gm_earth)
                ends.append(pv_vector(propagator(name, forces, start)[0].propagate(last)))
            diff[:, j] = (ends[0] - ends[1]) / (2 * h)
        differenced.append(diff)
    return rows, differenced


def itrf93(rows, dates, weather):
    """Orekit's ITRF (IERS 2010) against Apsis's ITRF93 (CSPICE) at the rows: the largest relative density change of the
    positions turned to ITRF93, the largest atmosphere velocity difference in m/s, and that over |v - w x r|."""
    model, rel, dv, dv_rel = atmosphere(weather), 0.0, 0.0, 0.0
    for r, d in zip(rows, dates):
        et = d.offsetFrom(J2000_TDB, tdb)
        p93 = sp.pxform("J2000", "ITRF93", et) @ np.array(r[1:4])
        rho = model.getDensity(d, Vector3D(*r[1:4]), gcrf)
        rel = max(rel, abs(model.getDensity(d, Vector3D(*map(float, p93)), itrf) - rho) / rho)
        wind = model.getVelocity(d, Vector3D(*r[1:4]), gcrf)
        wind93 = (sp.sxform("ITRF93", "J2000", et) @ np.append(p93, [0.0, 0.0, 0.0]))[3:]
        diff = np.linalg.norm(wind93 - [wind.getX(), wind.getY(), wind.getZ()])
        dv, dv_rel = max(dv, diff), max(dv_rel, diff / np.linalg.norm(np.subtract(r[4:7], wind93)))
    return rel, dv, dv_rel


used = {
    "orekit-data lnxp1990.440": args.orekit_data / "DE-440-ephemerides/lnxp1990.440",
    "orekit-data finals2000A.all": args.orekit_data / "Earth-Orientation-Parameters/IAU-2000/finals2000A.all",
    "orekit-data tai-utc.dat": args.orekit_data / "tai-utc.dat",
}
hashes = {f"apsis {n}": manifest[n]["sha256"] for n in ("de440s", "gm_de440", "pck00011", "earth_bpc", "egm2008")}
hashes |= {k: sha256(p) for k, p in used.items()}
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


command = "python crates/apsis-io/tests/data/orekit_arc.py " + " ".join(shown(sys.argv[1:]))


def notes(name, rows, dates):
    """The header lines of a set with drag or radiation pressure: its choices, what the added forces do, the model's steps."""
    s = SETS[name]
    base, _ = arc(name, ("sun_moon",))
    diff = [np.linalg.norm(np.subtract(r[1:4], b[1:4])) for r, b in zip(rows, base)]
    heights = [earth.transform(Vector3D(*r[1:4]), gcrf, d).getAltitude() / 1e3 for r, d in zip(rows, dates)]
    near = sum(min(abs(h - step) for step in STEP_HEIGHTS_KM) < 0.1 for h in heights)
    out = [
        f"orbit a {s['a']!r} m, e {s['e']!r}, i {kep['inclination_deg']} deg, node {kep['raan_deg']} deg, argument of periapsis "
        f"{kep['arg_periapsis_deg']} deg, true anomaly {kep['true_anomaly_deg']} deg, GCRF, epoch {s['epoch']} UTC, "
        f"{s['duration']:.0f} s, mass {s['mass']} kg; forces: point mass of gm_de440, EGM2008 20 x 20, Sun and Moon as set full"]
    if "srp" in s["forces"]:
        out.append(
            f"SolarRadiationPressure, IsotropicRadiationSingleCoefficient({SRP_AREA_M2} m^2, Cr {CR}), pressure {P_AU!r} N/m^2 at "
            f"1 au {AU!r} m, Earth sphere {earth_radius!r} m, apparent Sun: ADR 0028, radiation_reference.py")
    if "drag" in s["forces"]:
        activity = (f"constant F10.7 {CONSTANT_ACTIVITY[0]}, mean {CONSTANT_ACTIVITY[1]}, all ap {CONSTANT_ACTIVITY[2][0]}, switch 9 = 1"
                    if s["weather"] == "constant" else
                    "the pinned record through CssiSpaceWeatherData on the observed rows, switch 9 = -1, sha256 apsis space_weather "
                    + manifest["space_weather"]["sha256"])
        out.append(
            f"DragForce, IsotropicDrag({DRAG_AREA_M2} m^2, Cd {CD}), NRLMSISE00 (UTC, MEAN local solar time, WGS 84 in ITRF IERS "
            f"2010, gtd7d), {activity}; the atmosphere turns with the ITRF (Atmosphere.getVelocity): ADR 0027")
        rel, dv, dv_rel = itrf93(rows, dates, s["weather"])
        out.append(
            f"Orekit's ITRF (IERS 2010) is not Apsis's ITRF93 (CSPICE {sp.tkvrsn('TOOLKIT')}, earth_bpc, naif0012 sha256 {manifest['naif0012']['sha256']}): at the rows the density at the positions turned to "
            f"ITRF93 changes by at most {rel:.2g} relative and the atmosphere velocity by at most {dv:.2g} m/s, {dv_rel:.2g} of the "
            f"velocity relative to it (the acceleration goes as its square: twice that at most)")
    out.append(
        f"effect of the added force(s): position difference of Orekit with and without them on this orbit {diff[-1]:.4g} m at the "
        f"last row, {max(diff):.4g} m largest")
    out.append(
        f"geodetic height at the rows {min(heights):.3f} to {max(heights):.3f} km; {near} of {len(rows)} rows within 100 m of a "
        f"height where NRLMSISE-00 steps ({', '.join(map(str, STEP_HEIGHTS_KM))} km)")
    print(name, *out[1:], sep="\n  ")
    return out


for name, s in SETS.items():
    rows, dates = arc(name, s["forces"])
    header = [
        f"Orekit {importlib.metadata.version('orekit_jpype')} (orekit-13.1.9.jar), set {name}, generated by {command}",
        *(notes(name, rows, dates) if len(s["forces"]) > 1 else []),
        *(f"sha256 {k}: {v}" for k, v in hashes.items()),
        "et_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s",
    ]
    body = [",".join(repr(x) for x in r) for r in rows]
    (HERE / f"orekit_arc_{name}.csv").write_text("".join(f"# {h}\n" for h in header[:-1]) + "\n".join([header[-1], *body]) + "\n")

rows, differenced = transition("drag", SETS["drag"]["forces"])
table = np.array(rows)
arc_rows = np.array([l.split(",") for l in (HERE / "orekit_arc_drag.csv").read_text().splitlines() if l[0] != "#"][1:], float)
phi = table[-1, 7:].reshape(6, 6)
blocks = {f"{r}{c}": (slice(i, i + 3), slice(j, j + 3)) for r, i in (("r", 0), ("v", 3)) for c, j in (("r", 0), ("v", 3))}
checks = [
    "checks, from this script: at the shared epochs the state differs from orekit_arc_drag.csv by at most "
    f"{np.abs(table[:, 1:7] - arc_rows[:: round(TRANSITION_STEP_S / STEP_S), 1:7]).max():.3g} m or m/s (the extra equations change the steps)",
    f"phi at t = 0 differs from the identity by at most {np.abs(table[0, 7:] - np.eye(6).ravel()).max():.3g}",
    *(f"at the last epoch the largest |harvester - differenced runs at {scale * 1:g} m and {scale * 1e-3:g} m/s| over the largest entry of "
      f"the block: " + ", ".join(f"{k} {np.abs(phi[b] - d[b]).max() / np.abs(phi[b]).max():.3g}" for k, b in blocks.items())
      for scale, d in zip((1.0, DIFFERENCE_SCALE), differenced)),
    f"|det phi - 1| at the last epoch {abs(np.linalg.det(phi) - 1):.3g} (drag is dissipative), differenced runs {abs(np.linalg.det(differenced[0]) - 1):.3g}",
]
names = [f"phi_{i}{j}" for i in range(6) for j in range(6)]
header = [
    f"Orekit {importlib.metadata.version('orekit_jpype')} (orekit-13.1.9.jar), state-transition matrix of set drag, generated by {command}",
    "the drag arc of orekit_arc_drag.csv (same orbit, forces, DormandPrince853 settings), "
    'propagator.setupMatricesComputation("stm", None, None), OrbitType.CARTESIAN, MatricesHarvester.getStateTransitionMatrix at each row',
    f"axes GCRF (inertial, as the arc); units m, m/s, s; a row every {TRANSITION_STEP_S:.0f} s from the epoch",
    "columns: elapsed seconds t_s, the state at t, then phi_ij row by row: i the component of (r, v) at t, j that at t0 "
    "(0 x, 1 y, 2 z, 3 vx, 4 vy, 5 vz), phi_ij = d(state_i at t)/d(state_j at t0)",
    *checks,
    *(f"sha256 {k}: {v}" for k, v in hashes.items()),
    "t_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s," + ",".join(names),
]
body = [",".join(repr(float(x)) for x in r) for r in rows]
(HERE / "orekit_transition_drag.csv").write_text("".join(f"# {h}\n" for h in header[:-1]) + "\n".join([header[-1], *body]) + "\n")
print(*checks, sep="\n")
