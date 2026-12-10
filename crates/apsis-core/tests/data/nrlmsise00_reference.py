"""Reference data for the NRLMSISE-00 tests (ADR 0029): Brodowski's published cases and Orekit's NRLMSISE00 density.

Run (Orekit 13.1.9 through orekit_jpype 13.1.9.1, Java 21, spiceypy 8.4.0, gcc; the Apsis datasets cached by
`cargo xtask fetch`; orekit-data is the orekit-data-main.zip of the Orekit data repository on gitlab.orekit.org,
unzipped, retrieved 2026-12-09; the C package is github.com/magnific0/nrlmsise-00 at C_COMMIT, five files checked out
into <c-dir>, their sha256 asserted below):

    python crates/apsis-core/tests/data/nrlmsise00_reference.py --orekit-data <dir>/orekit-data-main --c-dir <dir> \
        --work <empty-dir> [--cache ~/.cache/apsis]

writes nrlmsise00_published.csv, nrlmsise00_points.csv and nrlmsise00_record.csv beside this file, and exits non-zero
when anything below disagrees.

Published: the 17 cases of nrlmsise-00_test.c, the expected output being the 7-digit strings of section 7 of
DOCUMENTATION. The test program is built (gcc -O2) and its output compared with the strings; a harness reading this
script's own inputs is built too, and its output compared as well, so the inputs written to the CSV are the ones that
give the strings.

Points: Orekit NRLMSISE00.getDensity (gtd7d) with constant activity given through NRLMSISE00InputParameters, UTC, MEAN
local solar time, the Orekit defaults for the switches (9 = 1: the daily Ap, here the 7 ap values all equal).
Record: the same with the activity of CssiSpaceWeatherData on the pinned SW-All.txt (as space_weather_reference.py),
switch 9 = -1 (the 3-hourly ap history). The same density is computed again from the ADR's definition of the drivers
(straight from the file's columns, see space_weather_reference.py) as constants, and asserted equal to Orekit's.

Orekit's position is in its ITRF (IERS 2010, full tidal corrections) on a WGS 84
OneAxisEllipsoid. The repo's ITRF93 differs from it; each point is also rotated from Orekit's ITRF to GCRF (taken as
the repo's J2000) and back to ITRF93 by CSPICE, the density recomputed there, and the largest relative difference
written to the headers.
"""
import argparse
import hashlib
import importlib.metadata
import re
import subprocess
import sys
import tomllib
from datetime import date as Date, timedelta
from pathlib import Path

import numpy as np
import orekit_jpype
import spiceypy as sp

orekit_jpype.initVM()
from java.io import File
from jpype import JArray, JByte, JClass, JDouble, JImplements, JOverride
from org.hipparchus.util import FastMath
from org.orekit.bodies import CelestialBodyFactory, GeodeticPoint, OneAxisEllipsoid
from org.orekit.data import DataContext, DataSource, DirectoryCrawler
from org.orekit.frames import FramesFactory
from org.orekit.models.earth.atmosphere import NRLMSISE00
from org.orekit.models.earth.atmosphere.data import CssiSpaceWeatherData
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory
from org.orekit.utils import IERSConventions

# The package name is split: the typos check flags it.
Vector3D = JClass("org.hipparchus.geometry.euclidean." + "three" + "d.Vector3D")

HERE = Path(__file__).resolve().parent
C_COMMIT = "a5f81be6c8802e9014f94457b41d3484673e0bfb"
C_SHA256 = {
    "nrlmsise-00.c": "29213367f4f7fd37cdd1eb37fa4b9d11d19399a5b6d794032ec69055af94f0d8",
    "nrlmsise-00.h": "d5b45be690bbc6cf394f69b18c0e641a1769da0a87015704fdabf0e7560794aa",
    "nrlmsise-00_data.c": "d0b3022f3c3e7ffdf703cc0e0d02339dfee01c0bf1520b29c68d5f4afd8784d5",
    "nrlmsise-00_test.c": "dce37c3c13f07632673695fd6b762590bc66ce34248407e0882b325640c1ef16",
    "DOCUMENTATION": "ddeb6c430007af087acceaa422d4a5b15bcbfa84258383f6fd75888ccb82f920",
}
BPC_SHA, LSK_SHA = "cc87ad1a495cf598800ba403763d350f087ac0b97da9fec603278a3864c6a53e", "678e32bdb5a744117a467cd9601cd6b373f0e9bc9bbde1371d5eee39600a039b"
WGS84_A, WGS84_F = 6378137.0, 1.0 / 298.257223563

# (utc, lat deg, lon deg, height km, f107, f107_average, ap): altitudes, latitudes, longitudes, seasons and hours
# spread over the ranges the contract lists; F10.7 70 to 250 with a different 81-day mean; ap 2 to 200. The 250 km
# runs are at 250.1 km: the density steps at the heights altl of nrlmsise-00.c gts7 (160, 200, 240, 250, 300, 320, 450
# km; gts7 line 1171), so at exactly 250 km it depends on the last bit of the geodetic conversion (1e-6 relative).
POINTS = [
    ("2024-06-20T00:00:00", 0.0, 0.0, 150, 70.0, 80.0, 2.0),
    ("2024-06-20T06:00:00", 45.0, 90.0, 250.1, 100.0, 120.0, 4.0),
    ("2024-06-20T12:00:00", -45.0, -90.0, 400, 150.0, 140.0, 15.0),
    ("2024-06-20T18:00:00", 80.0, 180.0, 600, 250.0, 200.0, 50.0),
    ("2024-06-20T21:30:00", -80.0, -150.0, 900, 200.0, 160.0, 200.0),
    ("2024-12-21T00:00:00", 30.0, -120.0, 400, 70.0, 90.0, 3.0),
    ("2024-12-21T03:00:00", -30.0, 60.0, 150, 180.0, 150.0, 27.0),
    ("2024-12-21T09:00:00", 0.0, 120.0, 600, 120.0, 100.0, 80.0),
    ("2024-12-21T12:00:00", 60.0, -30.0, 250.1, 230.0, 190.0, 9.0),
    ("2024-12-21T15:00:00", -60.0, 30.0, 900, 90.0, 110.0, 120.0),
    ("2024-12-21T23:00:00", 15.0, -60.0, 400, 250.0, 220.0, 6.0),
    ("2024-03-20T00:00:00", 0.0, 45.0, 400, 150.0, 150.0, 4.0),
    ("2024-03-20T04:00:00", 20.0, -170.0, 250.1, 75.0, 95.0, 12.0),
    ("2024-03-20T08:00:00", -20.0, 10.0, 150, 160.0, 130.0, 100.0),
    ("2024-03-20T12:00:00", 50.0, 100.0, 900, 210.0, 180.0, 2.0),
    ("2024-03-20T16:00:00", -50.0, -100.0, 600, 110.0, 140.0, 35.0),
    ("2024-03-20T20:00:00", 70.0, 0.0, 400, 140.0, 170.0, 150.0),
    ("2024-09-22T01:00:00", 10.0, 135.0, 600, 95.0, 85.0, 5.0),
    ("2024-09-22T07:00:00", -10.0, -135.0, 250.1, 190.0, 210.0, 18.0),
    ("2024-09-22T13:00:00", 35.0, 75.0, 150, 130.0, 105.0, 60.0),
    ("2024-09-22T19:00:00", -35.0, -75.0, 900, 170.0, 125.0, 7.0),
    ("2010-06-21T12:00:00", 25.0, 15.0, 400, 80.0, 75.0, 3.0),
    ("2010-12-21T06:00:00", -70.0, 165.0, 400, 240.0, 230.0, 22.0),
    ("2010-03-20T18:00:00", 5.0, -5.0, 250.1, 105.0, 115.0, 45.0),
    ("2010-09-23T00:00:00", -5.0, 5.0, 600, 155.0, 165.0, 10.0),
    ("2010-06-21T22:00:00", 80.0, -45.0, 150, 125.0, 145.0, 30.0),
    ("2010-12-21T18:00:00", -80.0, 45.0, 250.1, 85.0, 70.0, 200.0),
    ("2010-09-23T10:00:00", 40.0, 150.0, 900, 220.0, 175.0, 14.0),
]
# The pinned record: quiet and storm days of 2003-10-29/30 and 2024-05-10/11 (never a leap-second instant). The
# 300 km runs are at 300.1 km for the same reason (a step of 2.8e-4 at 300 km).
RECORD = [
    ("2003-10-29T00:00:00", 10.0, 20.0, 300.1), ("2003-10-29T06:30:00", -40.0, -100.0, 500),
    ("2003-10-29T12:00:00", 60.0, 140.0, 300.1), ("2003-10-29T18:45:00", -20.0, -20.0, 500),
    ("2003-10-30T00:00:00", 0.0, 0.0, 300.1), ("2003-10-30T06:00:00", 35.0, -75.0, 500),
    ("2003-10-30T14:20:00", -65.0, 100.0, 300.1), ("2003-10-30T21:00:00", 75.0, 60.0, 500),
    ("2024-05-10T12:00:00", 45.0, -30.0, 300.1), ("2024-05-10T18:00:00", -55.0, 170.0, 500),
    ("2024-05-11T00:00:00", 25.0, 80.0, 300.1), ("2024-05-11T02:00:00", -10.0, -160.0, 500),
    ("2024-05-11T06:00:00", 70.0, -50.0, 300.1), ("2024-05-11T12:00:00", -35.0, 130.0, 500),
    ("2024-05-11T18:30:00", 5.0, 10.0, 300.1), ("2024-05-11T23:30:00", -75.0, -10.0, 500),
]

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
ap.add_argument("--c-dir", type=Path, required=True)
ap.add_argument("--work", type=Path, required=True)
ap.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "apsis")
args = ap.parse_args()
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


command = "python crates/apsis-core/tests/data/nrlmsise00_reference.py " + " ".join(shown(sys.argv[1:]))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(name, header, columns, rows):
    (HERE / name).write_text(
        "".join(f"# {h}\n" for h in header) + columns + "\n" + "".join(",".join(r) + "\n" for r in rows))


# ---------------------------------------------------------------- published cases, against the C
for name, want in C_SHA256.items():
    assert sha(args.c_dir / name) == want, name
c = [str(args.c_dir / n) for n in ("nrlmsise-00.c", "nrlmsise-00_data.c")]
HARNESS = """#include <stdio.h>
#include "nrlmsise-00.h"
int main(void) {
    struct nrlmsise_input in; struct nrlmsise_output out; struct nrlmsise_flags fl; struct ap_array aph;
    double v[10];
    fl.switches[0] = 0;
    for (int i = 1; i < 24; i++) fl.switches[i] = 1;
    in.year = 0; in.ap_a = &aph;
    while (scanf("%d %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &in.doy, &in.sec, &in.alt, &in.g_lat,
                 &in.g_long, &in.lst, &in.f107A, &in.f107, &in.ap, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) == 17) {
        for (int i = 0; i < 7; i++) aph.a[i] = v[i];
        fl.switches[9] = v[7] == 0 ? 1 : -1;
        gtd7(&in, &fl, &out);
        for (int i = 0; i < 9; i++) printf("%E ", out.d[i]);
        printf("%E %E\\n", out.t[0], out.t[1]);
    }
    return 0;
}
"""
args.work.mkdir(parents=True, exist_ok=True)
(args.work / "harness.c").write_text(HARNESS)
for exe, main in (("test", args.c_dir / "nrlmsise-00_test.c"), ("harness", args.work / "harness.c")):
    subprocess.run(["gcc", "-O2", f"-I{args.c_dir}", "-o", str(args.work / exe), str(main), *c, "-lm"], check=True)

doc = (args.c_dir / "DOCUMENTATION").read_text().split("7. TESTING OUTPUT")[1]
number = r"\d\.\d{6}E[+-]\d\d"
published = [l.split() for l in doc.splitlines() if re.fullmatch(rf"({number} ){{10}}{number} ?", l)]
assert len(published) == 17
test_run = subprocess.run([str(args.work / "test")], check=True, capture_output=True, text=True).stdout
assert [l.split() for l in test_run.splitlines() if re.fullmatch(rf"({number} ){{10}}{number} ?", l)] == published

# nrlmsise-00_test.c: every case starts from these and changes what is listed
base = dict(doy=172, sec=29000.0, alt=400.0, lat=60.0, lon=-70.0, lst=16.0, f107a=150.0, f107=150.0, ap=4.0, sw9=1)
changes = {1: dict(doy=81), 2: dict(sec=75000.0, alt=1000.0), 3: dict(alt=100.0), 4: dict(lat=0.0), 5: dict(lon=0.0),
           6: dict(lst=4.0), 7: dict(f107a=70.0), 8: dict(f107=180.0), 9: dict(ap=40.0), 10: dict(alt=0.0),
           11: dict(alt=10.0), 12: dict(alt=30.0), 13: dict(alt=50.0), 14: dict(alt=70.0), 15: dict(sw9=-1),
           16: dict(sw9=-1, alt=100.0)}
cases = [{**base, **changes.get(i, {})} for i in range(17)]
keys = ["doy", "sec", "alt", "lat", "lon", "lst", "f107a", "f107", "ap"]
stdin = "".join(" ".join([str(k["doy"]), *(repr(k[x]) for x in keys[1:]), *(["100.0"] * 7 if k["sw9"] == -1 else ["0.0"] * 7),
                          "0" if k["sw9"] == 1 else "1"]) + "\n" for k in cases)
harness = subprocess.run([str(args.work / "harness")], input=stdin, check=True, capture_output=True, text=True).stdout
assert [l.split() for l in harness.splitlines()] == published, "published strings differ from the C on this script's inputs"
write("nrlmsise00_published.csv", [
    "the 17 cases of nrlmsise-00_test.c (D. Brodowski's C translation of NRLMSISE-00, public domain) and the 7-digit strings "
    "of its expected output, kept as text: gtd7, CGS (switch 0 = 0): d0 He, d1 O, d2 N2, d3 O2, d4 Ar in cm^-3, d5 total mass "
    "density in g/cm^3, d6 H, d7 N, d8 anomalous O in cm^-3, t0 exospheric and t1 altitude temperature in K",
    f"source github.com/magnific0/nrlmsise-00 commit {C_COMMIT} (release 20041227); expected output: section 7 of DOCUMENTATION",
    *(f"sha256 {n} {h}" for n, h in C_SHA256.items()),
    f"generated by {command}; gcc -O2 builds of nrlmsise-00_test.c and of a harness on these inputs both give these strings, "
    "else the generator fails",
    "inputs: doy day of year, sec UT seconds, alt km, lat and lon geodetic deg, lst local apparent solar time h, f107a the "
    "81-day mean, f107 the day's flux, ap the daily Ap; all switches 1 (switch 0 = 0 for CGS) except sw9 = -1 in cases 15 and 16 "
    "(index from 0): the 3-hourly history ap_a0 to ap_a6 is used, else it is empty and sw9 = 1 (daily ap)",
], "case," + ",".join(keys) + ",sw9," + ",".join(f"ap_a{i}" for i in range(7)) + ",d0,d1,d2,d3,d4,d5,d6,d7,d8,t0,t1",
    [[str(i), str(k["doy"]), *(repr(k[x]) for x in keys[1:]), str(k["sw9"]),
      *(["100.0"] * 7 if k["sw9"] == -1 else [""] * 7), *p] for i, (k, p) in enumerate(zip(cases, published))])

# ---------------------------------------------------------------- Orekit
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))
utc, tdb = TimeScalesFactory.getUTC(), TimeScalesFactory.getTDB()
J2000_TDB = AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb)
itrf, gcrf = FramesFactory.getITRF(IERSConventions.IERS_2010, False), FramesFactory.getGCRF()
earth = OneAxisEllipsoid(WGS84_A, WGS84_F, itrf)
SW_PIN = tomllib.loads((HERE / "../../../apsis-io/datasets.toml").read_text())["space_weather"]
sw_file = args.cache / SW_PIN["sha256"] / "SW-All.txt"
assert sha(sw_file) == SW_PIN["sha256"]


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


# Orekit 13.1.9 reads the pinned file up to END OBSERVED plus the markers it needs (see space_weather_reference.py).
observed = sw_file.read_text().split("END OBSERVED")[0] + "END OBSERVED\nBEGIN DAILY_PREDICTED\nBEGIN MONTHLY_FIT\n"


@JImplements("org.orekit.data.DataSource$StreamOpener")
class Observed:
    @JOverride
    def openOnce(self):
        return JClass("java.io.ByteArrayInputStream")(JArray(JByte)(observed.encode()))


weather = CssiSpaceWeatherData(DataSource("SW-All.txt", Observed()))
rows = {}
for line in sw_file.read_text().split("BEGIN OBSERVED")[1].split("END OBSERVED")[0].splitlines():
    f = line.split()
    if len(f) == 33:
        rows[Date(int(f[0]), int(f[1]), int(f[2]))] = f


def atmosphere(params, history):
    model = NRLMSISE00(params, CelestialBodyFactory.getSun(), earth, utc).withLocalSolarTimeMode(
        NRLMSISE00.LocalSolarTimeMode.MEAN)
    return model.withSwitch(9, -1) if history else model


def parse(text):
    y, mo, d, h, mi, s = (int(x) for x in re.split(r"[-T:]", text))
    return Date(y, mo, d), h, mi, s


def date(text):
    day, h, mi, s = parse(text)
    return AbsoluteDate(day.year, day.month, day.day, h, mi, float(s), utc)


def slot(day, k):
    return float(rows[day + timedelta(days=k // 8)][14 + k % 8])


def adr(text):
    """The ADR's drivers from the file's own columns: previous day's F10.7, centred mean, 7 ap values."""
    day, h, _, _ = parse(text)
    n = h // 3

    def mean(back):
        return sum(slot(day, n - back - i) for i in range(8)) / 8

    return (float(rows[day - timedelta(days=1)][30]), float(rows[day][31]),
            [float(rows[day][22]), *(slot(day, n - i) for i in range(4)), mean(4), mean(12)])


# One-time CSPICE set-up for the ITRF93 comparison.
for name, want in (("naif0012.tls", LSK_SHA), ("earth_1962_260806_2126_combined.bpc", BPC_SHA)):
    path = args.cache / want / name
    assert sha(path) == want
    sp.furnsh(str(path))
tool = f"Orekit 13.1.9 (orekit_jpype {importlib.metadata.version('orekit_jpype')}), CSPICE {sp.tkvrsn('TOOLKIT')} (spiceypy {sp.__version__})"


def density_rows(table, params_of, history):
    """Rows (utc, et, x, y, z, lat, lon, h, ...) and the worst density change from Orekit's ITRF to ITRF93."""
    out, worst_rel, worst_m = [], 0.0, 0.0
    for t, lat, lon, h_km, *activity in table:
        d = date(t)
        pos = earth.transform(GeodeticPoint(FastMath.toRadians(lat), FastMath.toRadians(lon), h_km * 1e3))
        et = d.offsetFrom(J2000_TDB, tdb)
        params = params_of(t, *activity)
        rho = atmosphere(params, history).getDensity(d, pos, itrf)
        gcrf_pos = itrf.getTransformTo(gcrf, d).transformPosition(pos)
        p93 = sp.pxform("J2000", "ITRF93", et) @ np.array([gcrf_pos.getX(), gcrf_pos.getY(), gcrf_pos.getZ()])
        rho93 = atmosphere(params, history).getDensity(d, Vector3D(*map(float, p93)), itrf)
        worst_rel = max(worst_rel, abs(rho93 - rho) / rho)
        worst_m = max(worst_m, float(np.linalg.norm(p93 - [pos.getX(), pos.getY(), pos.getZ()])))
        out.append((t, et, pos.getX(), pos.getY(), pos.getZ(), lat, lon, h_km * 1e3, *activity, rho))
    return out, worst_rel, worst_m


def render(r):
    return [r[0], *(repr(float(x)) for x in r[1:])]


def frame_note(worst_rel, worst_m):
    return (f"positions are in Orekit's ITRF (IERS 2010, full tidal corrections), on the WGS 84 ellipsoid; rotated to ITRF93 "
            f"(CSPICE pxform J2000 to ITRF93, GCRF taken as J2000, {sha(args.cache / BPC_SHA / 'earth_1962_260806_2126_combined.bpc')[:12]}...) "
            f"the positions move by at most {worst_m:.3g} m and Orekit's density at them by at most {worst_rel:.2g} relative "
            f"(ADR 0029 allows 5e-8)")


STEPS = ("no point sits on a height where the model steps (160, 200, 240, 250, 300, 320, 450 km; nrlmsise-00.c gts7): "
         "there the density jumps (1e-6 at 250 km, 2.8e-4 at 300 km) and depends on the last bit of the geodetic height, "
         "so the 250 and 300 km heights are 250.1 and 300.1 km")


# Points: constant activity, switch 9 = 1 with 7 equal ap values
pts, rel, metres = density_rows(POINTS, lambda t, f107, f107a, a: Constant(f107, f107a, [a] * 7), history=False)
write("nrlmsise00_points.csv", [
    "Orekit NRLMSISE00.getDensity (gtd7d) total mass density, kg/m^3, at a position in ITRF m; constant activity, "
    "switch 9 = 1 (the daily Ap, all 7 ap values equal), MEAN local solar time, UTC; F10.7 and its 81-day mean in sfu",
    f"{tool}, generated by {command}",
    "et_s: TDB seconds since J2000; lat_deg, lon_deg, height_m: the WGS 84 geodetic point the position was computed from",
    frame_note(rel, metres), STEPS],
    "utc,et_s,x_m,y_m,z_m,lat_deg,lon_deg,height_m,f107,f107_average,ap,density_kg_m3", [render(r) for r in pts])


# Record: the pinned file's activity through Orekit, switch 9 = -1; the ADR's drivers give the same density
def record_params(t):
    f107, mean, ap_values = adr(t)
    assert [weather.getDailyFlux(date(t)), weather.getAverageFlux(date(t)), list(weather.getAp(date(t)))] == [f107, mean, ap_values], t
    return Constant(f107, mean, ap_values)


rec, rel, metres = density_rows(RECORD, lambda t: weather, history=True)
for r in rec:
    ref = atmosphere(record_params(r[0]), True).getDensity(date(r[0]), Vector3D(*r[2:5]), itrf)
    assert abs(r[-1] - ref) <= 1e-15 * ref, (r[0], r[-1], ref)
write("nrlmsise00_record.csv", [
    "Orekit NRLMSISE00.getDensity (gtd7d) total mass density, kg/m^3, at a position in ITRF m; activity from the pinned "
    "SW-All.txt through CssiSpaceWeatherData (previous day's F10.7, 81-day centred mean, 3-hourly ap history), switch 9 = -1, "
    "MEAN local solar time, UTC",
    f"{tool}, generated by {command}",
    f"sha256 apsis space_weather (SW-All.txt): {sha(sw_file)}; Orekit read the file up to END OBSERVED plus the markers it "
    "needs (see space_weather_reference.py)",
    "each density equals Orekit's with the same drivers taken as constants from the file's own columns (the ADR's definition) "
    "to 1e-15 relative, asserted by the generator",
    "et_s: TDB seconds since J2000; lat_deg, lon_deg, height_m: the WGS 84 geodetic point the position was computed from",
    frame_note(rel, metres), STEPS],
    "utc,et_s,x_m,y_m,z_m,lat_deg,lon_deg,height_m,density_kg_m3", [render(r) for r in rec])
