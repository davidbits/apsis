"""Orekit 13.1.9 TLEPropagator states of satellite 00005, for tests/orekit_sgp4.rs (ADR 0042).

Run (orekit_jpype 13.1.9.1 and Java 21; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped):

    python crates/apsis-core/tests/data/orekit_sgp4.py --orekit-data <dir>/orekit-data-main

writes orekit_sgp4.csv beside this file. The TLE is 00005 of Vallado's SGP4-VER.TLE (Vallado, Crawford, Hujsak and
Kelso, AIAA 2006-6753). Rows are 0, 360, ..., 4320 minutes after the element epoch, the file's own span for 00005.
Orekit steps in UTC-labelled dates and Apsis counts the minutes as a TAI difference (ADR 0042): no leap second falls
between the element epoch (2000-06-27) and 3 days later, so the two agree.

Columns: minutes since the element epoch, position x y z (m) and velocity vx vy vz (m/s) in TEME, then the same in GCRF.
"""

import argparse
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.frames import FramesFactory
from org.orekit.propagation.analytical.tle import TLE, TLEPropagator

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
args = ap.parse_args()
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))

TLE_1 = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753"
TLE_2 = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667"
tle = TLE(TLE_1, TLE_2)
propagator = TLEPropagator.selectExtrapolator(tle)
teme, gcrf = FramesFactory.getTEME(), FramesFactory.getGCRF()


def pv(coordinates):
    p, v = coordinates.getPosition(), coordinates.getVelocity()
    return [repr(float(x)) for x in (p.getX(), p.getY(), p.getZ(), v.getX(), v.getY(), v.getZ())]


rows = []
for minutes in range(0, 4321, 360):
    date = tle.getDate().shiftedBy(minutes * 60.0)
    rows.append(",".join([str(minutes)] + pv(propagator.getPVCoordinates(date, teme))
                         + pv(propagator.getPVCoordinates(date, gcrf))))

out = Path(__file__).resolve().parent / "orekit_sgp4.csv"
out.write_text("".join(f"# {l}\n" if l else "#\n" for l in __doc__.strip().splitlines()) + "\n".join(rows) + "\n")
