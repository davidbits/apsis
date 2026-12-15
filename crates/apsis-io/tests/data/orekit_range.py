"""Orekit 13.1.9 two-way Range of the benchmark orbit from Turin, for tests/orekit_range.rs (ADR 0045 test b).

Run (orekit_jpype 13.1.9.1 and Java 21; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-io/tests/data/orekit_range.py --orekit-data <dir>/orekit-data-main

writes orekit_range.csv beside this file. The orbit is that of scenarios/leo-gravity.toml (6878 km, e 0.01, 51.6 deg,
raan 30, arg of periapsis 0, true anomaly 0) at UTC 2025-06-01T12:00, a Keplerian (point mass, mu 3.986004418e14 m^3/s^2)
arc in EME2000: only the geometry matters here, not the force model. Station: GroundStation at 45 N 7.5 E 300 m on
WGS 84, ITRF IERS 2010; no troposphere, no biases, no clock offsets, two-way. A row every 60 s over one day where the
geometric elevation is above 5 deg.

Orekit's Range.estimate (two-way): the measurement date is the reception at the station; the spacecraft state is at
that date and the downlink and uplink times are found from it (the satellite at emission, the station at reception for
the downlink and at its own emission, tau_d + tau_u earlier, for the uplink); the value is c (tau_d + tau_u) / 2, half the
sum of the legs. Rows are at reception.

Columns: reception epoch (UTC, ISO), spacecraft x y z vx vy vz at reception (m, m/s, EME2000), station x y z vx vy vz at
reception (EME2000), Orekit's estimated range (m), its partials by the spacecraft x y z vx vy vz (m/m, m/(m/s)).
"""

import argparse
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from org.hipparchus.util import FastMath
from org.orekit.bodies import GeodeticPoint, OneAxisEllipsoid
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.estimation.measurements import GroundStation, ObservableSatellite, Range
from org.orekit.frames import FramesFactory, TopocentricFrame
from org.orekit.orbits import KeplerianOrbit, PositionAngleType
from org.orekit.propagation import SpacecraftState
from org.orekit.propagation.analytical import KeplerianPropagator
from org.orekit.time import AbsoluteDate, TimeScalesFactory
from org.orekit.utils import Constants, IERSConventions

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
args = ap.parse_args()
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))

STEP_S, DAY_S, MIN_ELEVATION = 60.0, 86400.0, FastMath.toRadians(5.0)
eme, itrf = FramesFactory.getEME2000(), FramesFactory.getITRF(IERSConventions.IERS_2010, False)
epoch = AbsoluteDate(2025, 6, 1, 12, 0, 0.0, TimeScalesFactory.getUTC())
rad = FastMath.toRadians
orbit = KeplerianOrbit(6878e3, 0.01, rad(51.6), 0.0, rad(30.0), 0.0, PositionAngleType.TRUE, eme, epoch, 3.986004418e14)
propagator = KeplerianPropagator(orbit)
earth = OneAxisEllipsoid(6378137.0, 1.0 / 298.257223563, itrf)
topocentric = TopocentricFrame(earth, GeodeticPoint(rad(45.0), rad(7.5), 300.0), "turin")
station = GroundStation(topocentric)
for driver in (station.getPrimeMeridianOffsetDriver(), station.getPrimeMeridianDriftDriver(),
               station.getPolarOffsetXDriver(), station.getPolarDriftXDriver(),
               station.getPolarOffsetYDriver(), station.getPolarDriftYDriver()):
    driver.setReferenceDate(epoch)  # the EOP drivers keep their zero values: no correction
satellite = ObservableSatellite(0)


def pv(coordinates):
    p, v = coordinates.getPosition(), coordinates.getVelocity()
    return [p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ()]


rows = []
for k in range(int(DAY_S / STEP_S) + 1):
    date = epoch.shiftedBy(k * STEP_S)
    state = propagator.propagate(date)
    if topocentric.getElevation(state.getPosition(eme), eme, date) < MIN_ELEVATION:
        continue
    measurement = Range(station, True, date, 0.0, 1.0, 1.0, satellite)
    estimated = measurement.estimate(0, 0, [state])
    partials = list(estimated.getStateDerivatives(0)[0])
    row = [str(date.toString(TimeScalesFactory.getUTC()))] + [repr(float(x)) for x in
        pv(state.getPVCoordinates(eme)) + pv(topocentric.getPVCoordinates(date, eme))
        + [estimated.getEstimatedValue()[0]] + partials]
    rows.append(",".join(row))

header = [l for l in __doc__.strip().splitlines()]
out = Path(__file__).resolve().parent / "orekit_range.csv"
out.write_text("".join(f"# {l}\n" if l else "#\n" for l in header) + "\n".join(rows) + "\n")
