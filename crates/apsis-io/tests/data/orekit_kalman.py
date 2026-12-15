"""Orekit 13.1.9 KalmanEstimator on two-way ranges, for tests/orekit_kalman.rs (ADR 0045 test c).

Run (orekit_jpype 13.1.9.1 and Java 21; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-io/tests/data/orekit_kalman.py --orekit-data <dir>/orekit-data-main

writes orekit_kalman.csv beside this file. Orbit, station and epochs are those of orekit_range.py (6878 km, e 0.01,
51.6 deg, UTC 2025-06-01T12:00, Turin, a row every 60 s above 5 deg for a day, no troposphere, biases or clock
offsets). The ranges are Orekit's two-way values of the Keplerian truth (point mass, mu 3.986004418e14 m^3/s^2),
with no noise added; their weight is sigma 5 m. The filter is KalmanEstimator on a Cartesian NumericalPropagatorBuilder
with NewtonianAttraction of the same mu only, Dormand-Prince 8(5,3) with position tolerance 1e-6 m (1 m leaves 0.15 m after the 15 h gap), and an explicit zero process noise matrix (the
one-argument ConstantProcessNoise adds the initial covariance as process noise at every step). Prior: the truth plus
(60, -40, 30) m and (0.05, -0.03, 0.04) m/s, covariance diag(100 m, 0.1 m/s)^2 (ADR 0045 test d).

The first row is the prior at the orbit epoch, with no measurement (range 0); the others one row per range.

Columns: reception epoch (UTC, ISO), seconds since the orbit epoch, station x y z vx vy vz at reception (m, m/s,
EME2000), range (m), Orekit's posterior x y z vx vy vz after this measurement (EME2000, at reception) and its six
posterior standard deviations (m, m/s).
"""

import argparse
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from org.hipparchus.linear import MatrixUtils
from org.hipparchus.util import FastMath
from org.orekit.bodies import GeodeticPoint, OneAxisEllipsoid
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.estimation.measurements import GroundStation, ObservableSatellite, Range
from org.orekit.estimation.sequential import ConstantProcessNoise, KalmanEstimatorBuilder
from org.orekit.forces.gravity import NewtonianAttraction
from org.orekit.frames import FramesFactory, TopocentricFrame
from org.orekit.orbits import CartesianOrbit, KeplerianOrbit, PositionAngleType
from org.orekit.propagation.analytical import KeplerianPropagator
from org.orekit.propagation.conversion import DormandPrince853IntegratorBuilder, NumericalPropagatorBuilder
from org.orekit.time import AbsoluteDate, TimeScalesFactory
from org.orekit.utils import IERSConventions, PVCoordinates

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
args = ap.parse_args()
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))

MU, SIGMA = 3.986004418e14, 5.0
STEP_S, DAY_S, MIN_ELEVATION = 60.0, 86400.0, FastMath.toRadians(5.0)
eme, itrf = FramesFactory.getEME2000(), FramesFactory.getITRF(IERSConventions.IERS_2010, False)
epoch = AbsoluteDate(2025, 6, 1, 12, 0, 0.0, TimeScalesFactory.getUTC())
rad = FastMath.toRadians
truth = KeplerianPropagator(KeplerianOrbit(6878e3, 0.01, rad(51.6), 0.0, rad(30.0), 0.0, PositionAngleType.TRUE, eme, epoch, MU))
earth = OneAxisEllipsoid(6378137.0, 1.0 / 298.257223563, itrf)
topocentric = TopocentricFrame(earth, GeodeticPoint(rad(45.0), rad(7.5), 300.0), "turin")
station = GroundStation(topocentric)
for driver in (station.getPrimeMeridianOffsetDriver(), station.getPrimeMeridianDriftDriver(),
               station.getPolarOffsetXDriver(), station.getPolarDriftXDriver(),
               station.getPolarOffsetYDriver(), station.getPolarDriftYDriver()):
    driver.setReferenceDate(epoch)
satellite = ObservableSatellite(0)

# The prior: truth plus a fixed offset.
pv0 = truth.getInitialState().getPVCoordinates(eme)
Vector3D = type(pv0.getPosition())
start = PVCoordinates(pv0.getPosition().add(Vector3D(60.0, -40.0, 30.0)), pv0.getVelocity().add(Vector3D(0.05, -0.03, 0.04)))
builder = NumericalPropagatorBuilder(CartesianOrbit(start, eme, epoch, MU), DormandPrince853IntegratorBuilder(1e-3, 300.0, 1e-6),
                                     PositionAngleType.TRUE, 1.0)
builder.addForceModel(NewtonianAttraction(MU))
p0 = MatrixUtils.createRealDiagonalMatrix([100.0**2] * 3 + [0.1**2] * 3)
kalman = KalmanEstimatorBuilder().addPropagationConfiguration(builder, ConstantProcessNoise(p0, MatrixUtils.createRealMatrix(6, 6))).build()


def pv(c):
    p, v = c.getPosition(), c.getVelocity()
    return [p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ()]


rows = []
for k in range(int(DAY_S / STEP_S) + 1):
    date = epoch.shiftedBy(k * STEP_S)
    state = truth.propagate(date)
    if k == 0:
        value, posterior = 0.0, builder.buildPropagator(builder.getSelectedNormalizedParameters()).getInitialState()
        sigmas = [100.0] * 3 + [0.1] * 3
    elif topocentric.getElevation(state.getPosition(eme), eme, date) < MIN_ELEVATION:
        continue
    else:
        value = float(Range(station, True, date, 0.0, SIGMA, 1.0, satellite).estimate(0, 0, [state]).getEstimatedValue()[0])
        posterior = kalman.estimationStep(Range(station, True, date, value, SIGMA, 1.0, satellite))[0].getInitialState()
        cov = kalman.getPhysicalEstimatedCovarianceMatrix()
        sigmas = [FastMath.sqrt(cov.getEntry(i, i)) for i in range(6)]
    assert posterior.getDate().durationFrom(date) == 0.0
    row = [str(date.toString(TimeScalesFactory.getUTC())), repr(k * STEP_S)] + [repr(float(x)) for x in
        pv(topocentric.getPVCoordinates(date, eme)) + [value] + pv(posterior.getPVCoordinates(eme))
        + sigmas]
    rows.append(",".join(row))

# No outlier manager is attached, so none is rejected; Orekit counts every range it processed.
assert kalman.getCurrentMeasurementNumber() == len(rows) - 1

header = [l for l in __doc__.strip().splitlines()]
out = Path(__file__).resolve().parent / "orekit_kalman.csv"
out.write_text("".join(f"# {l}\n" if l else "#\n" for l in header) + "\n".join(rows) + "\n")
