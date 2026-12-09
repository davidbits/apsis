"""Orekit 13.1.9 numerical propagation of the arc of scenarios/leo-gravity.toml, for tests/orekit_arc.rs.

Run (orekit_jpype 13.1.9.1 and Java 21; the Apsis datasets cached by `cargo xtask fetch`; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-io/tests/data/orekit_arc.py --orekit-data <dir>/orekit-data-main [--cache ~/.cache/apsis]

writes tests/data/orekit_arc_field.csv and orekit_arc_full.csv beside this file. Each row is ET seconds (TDB since
J2000), then GCRF position in m and velocity in m/s, every 600 s for 3 days. Model choices, each made equal to Apsis:

- Orbit, epoch and duration: read from the scenario. Keplerian to Cartesian by Orekit, with the central GM below.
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
- Time: the state is propagated for the elapsed seconds and the same seconds are the Apsis ET seconds, so both
  integrate the same equation; only the epochs at which the Earth's rotation and the Sun and Moon are evaluated
  differ, by the TT/TDB offset (below 2 ms, drifting 85 us over the arc: below 1 mm). The epoch is UTC 2025-06-01T12:00
  through leap seconds of tai-utc.dat; the ET column is the first epoch's TDB seconds since J2000 TDB plus 600 k elapsed
  seconds, as in Apsis, not the TDB of each Orekit date (which drifts 72 to 85 us).
- Sun and Moon (set `full`): point masses, JPL DE440 (lnxp1990.440, full DE440; Apsis reads de440s, the same
  ephemeris), positions in GCRF at the propagation date, GMs from the file itself (1.3271244004127946e20 and
  4902800118457.551 m^3/s^2, equal to gm_de440 to 3e-16).
- Nothing else: no tides, relativity, drag, radiation pressure or Earth albedo.
- Integrator: DormandPrince853 with a position tolerance of 1e-9 m (1e-6 m differs by 2 mm over the arc).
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

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
from org.orekit.bodies import CelestialBodyFactory
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.forces.gravity import HolmesFeatherstoneAttractionModel, ThirdBodyAttraction
from org.orekit.forces.gravity.potential import GravityFieldFactory, ICGEMFormatReader
from org.orekit.frames import FramesFactory
from org.orekit.orbits import CartesianOrbit, KeplerianOrbit, OrbitType, PositionAngleType
from org.orekit.propagation import SpacecraftState
from org.orekit.propagation.numerical import NumericalPropagator
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory
from org.orekit.utils import IERSConventions

HERE = Path(__file__).resolve().parent
STEP_S = 600.0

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


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def dataset(name):
    """The cached file of an Apsis dataset, its hash checked against the manifest."""
    pin = manifest[name]
    path = args.cache / pin["sha256"] / pin["url"].rsplit("/", 1)[1]
    assert sha256(path) == pin["sha256"], name
    return path


mgr = DataContext.getDefault().getDataProvidersManager()
mgr.addProvider(DirectoryCrawler(File(str(args.orekit_data))))
mgr.addProvider(DirectoryCrawler(File(str(dataset("egm2008").parent))))
GravityFieldFactory.clearPotentialCoefficientsReaders()
GravityFieldFactory.addPotentialCoefficientsReader(ICGEMFormatReader("EGM2008.gfc", False))

gm_earth = float(re.search(r"BODY399_GM\s*=\s*\(\s*(\S+)\s*\)", dataset("gm_de440").read_text())[1].replace("D", "e")) * 1e9
gcrf = FramesFactory.getGCRF()
itrf = FramesFactory.getITRF(IERSConventions.IERS_2010, False)
tdb = TimeScalesFactory.getTDB()
_t = datetime.fromisoformat(epoch_utc)
epoch = AbsoluteDate(_t.year, _t.month, _t.day, _t.hour, _t.minute, _t.second + _t.microsecond / 1e6, TimeScalesFactory.getUTC())
et0 = epoch.offsetFrom(AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb), tdb)
orbit = CartesianOrbit(KeplerianOrbit(
    kep["semi_major_axis_m"], kep["eccentricity"], math.radians(kep["inclination_deg"]),
    math.radians(kep["arg_periapsis_deg"]), math.radians(kep["raan_deg"]), math.radians(kep["true_anomaly_deg"]),
    PositionAngleType.TRUE, gcrf, epoch, gm_earth))

used = {
    "orekit-data lnxp1990.440": args.orekit_data / "DE-440-ephemerides/lnxp1990.440",
    "orekit-data finals2000A.all": args.orekit_data / "Earth-Orientation-Parameters/IAU-2000/finals2000A.all",
    "orekit-data tai-utc.dat": args.orekit_data / "tai-utc.dat",
}
hashes = {f"apsis {n}": manifest[n]["sha256"] for n in ("de440s", "gm_de440", "pck00011", "earth_bpc", "egm2008")}
hashes |= {k: sha256(p) for k, p in used.items()}
command = "python crates/apsis-io/tests/data/orekit_arc.py " + " ".join(sys.argv[1:])

for name in ("field", "full"):
    tol = NumericalPropagator.tolerances(1e-9, orbit, OrbitType.CARTESIAN)
    prop = NumericalPropagator(DormandPrince853Integrator(1e-3, 300.0, list(tol[0]), list(tol[1])))
    prop.setOrbitType(OrbitType.CARTESIAN)
    prop.setMu(gm_earth)
    prop.addForceModel(HolmesFeatherstoneAttractionModel(itrf, GravityFieldFactory.getNormalizedProvider(20, 20)))
    if name == "full":
        for body in (CelestialBodyFactory.getSun(), CelestialBodyFactory.getMoon()):
            prop.addForceModel(ThirdBodyAttraction(body))
    prop.setInitialState(SpacecraftState(orbit))
    header = [
        f"Orekit {importlib.metadata.version('orekit_jpype')} (orekit-13.1.9.jar), set {name}, generated by {command}",
        *(f"sha256 {k}: {v}" for k, v in hashes.items()),
        "et_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s",
    ]
    rows = []
    for k in range(round(duration_s / STEP_S) + 1):
        pv = prop.propagate(epoch.shiftedBy(STEP_S * k)).getPVCoordinates(gcrf)
        p, v = pv.getPosition(), pv.getVelocity()
        rows.append(",".join(repr(x) for x in (et0 + STEP_S * k, p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ())))
    (HERE / f"orekit_arc_{name}.csv").write_text("".join(f"# {h}\n" for h in header[:-1]) + "\n".join([header[-1], *rows]) + "\n")
