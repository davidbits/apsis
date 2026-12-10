"""Reference data for the space-weather reader tests (ADR 0029): Orekit's CSSI reader on the pinned SW-All.txt.

Run (Orekit 13.1.9 through orekit_jpype 13.1.9.1, Java 21; the Apsis datasets cached by `cargo xtask fetch`; orekit-data
is the orekit-data-main.zip of the Orekit data repository on gitlab.orekit.org, unzipped, retrieved 2026-12-09):

    python crates/apsis-core/tests/data/space_weather_reference.py --orekit-data <dir>/orekit-data-main [--cache ~/.cache/apsis]

writes space_weather_drivers.csv beside this file.

Reference: CssiSpaceWeatherData (Orekit 13.1.9) reading the file itself, through the NRLMSISE00InputParameters methods
getDailyFlux, getAverageFlux and getAp (7 values), at each epoch below (UTC; ET is the TDB seconds since J2000).

The ADR's definition is also computed here, straight from the file's own columns by calendar day and 3-hour slot (never
from Orekit); every `orekit` row is asserted equal to it, and the two rows across the leap second take it (`file`), Orekit being one
second early there.
SW-All.txt columns (0-based, 33 fields a row): 0-2 year month day, 14-21 Ap of the eight 3-h slots, 22 Ap daily mean,
30 F10.7 Obs, 31 Ctr81 Obs.
"""
import argparse
import hashlib
import importlib.metadata
import json
import re
import sys
import tomllib
from datetime import date as Date, timedelta
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from jpype import JArray, JByte, JClass, JImplements, JOverride
from org.orekit.data import DataContext, DataSource, DirectoryCrawler
from org.orekit.models.earth.atmosphere.data import CssiSpaceWeatherData
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory

HERE = Path(__file__).resolve().parent

# UTC epochs. The ADR's first usable day is 1957-11-10 (first row + 40 days), the first excluded one 2026-10-26.
EPOCHS = [
    "1957-11-10T00:00:00", "1957-11-10T00:00:01",
    "2026-10-25T23:59:58", "2026-10-25T23:59:59",
    # UTC midnight
    "2012-03-14T23:59:59", "2012-03-15T00:00:00", "2012-03-15T00:00:01",
    # every 3-h boundary of one day
    *(t for h in range(3, 24, 3) for t in (f"2015-06-10T{h - 1:02d}:59:59", f"2015-06-10T{h:02d}:00:00")),
    # leap second 2016-12-31T23:59:60 and the 3-h slots after it
    "2016-12-31T23:59:58", "2016-12-31T23:59:59", "2016-12-31T23:59:60", "2017-01-01T00:00:00", "2017-01-01T00:00:01",
    "2017-01-01T02:59:59", "2017-01-01T03:00:00", "2017-01-01T12:00:00", "2017-01-02T00:00:00",
    # the leap day and the year end of 2020
    "2020-02-29T12:00:00", "2020-12-31T23:59:59", "2021-01-01T00:00:00", "2021-01-01T00:00:01",
    # storms
    "2003-10-29T00:00:00", "2003-10-29T06:30:00", "2003-10-29T12:00:00", "2003-10-29T18:45:00",
    "2003-10-30T00:00:00", "2003-10-30T06:00:00", "2003-10-30T14:20:00", "2003-10-30T21:00:00",
    "2024-05-10T12:00:00", "2024-05-10T18:00:00", "2024-05-11T00:00:00", "2024-05-11T02:00:00",
    "2024-05-11T06:00:00", "2024-05-11T12:00:00", "2024-05-11T18:30:00",
    # quiet days: solar minimum 2008, 2019; solar maximum 1958, 2001, 2014, 2024
    "2008-07-15T12:00:00", "2019-07-15T12:00:00", "1958-03-15T12:00:00", "2001-09-15T12:00:00",
    "2014-02-10T12:00:00", "2024-02-20T12:00:00",
    # the previous day's F10.7 differs strongly from the day's own (938.6 then 166.7 sfu, 2011-03-07 and -08)
    "2011-03-08T00:00:00", "2011-03-08T12:00:00", "2011-03-09T05:00:00",
]
# Just outside the ADR's span, then outside the observed rows (the first is 1957-10-01, the last 2026-12-04).
OUTSIDE = ["1957-11-09T23:59:59", "2026-10-26T00:00:00", "1957-09-30T23:59:59", "2026-12-05T00:00:00"]

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
ap.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "apsis")
args = ap.parse_args()
pin = tomllib.loads((HERE / "../../../apsis-io/datasets.toml").read_text())["space_weather"]
sw_file = args.cache / pin["sha256"] / "SW-All.txt"
sw_hash = hashlib.sha256(sw_file.read_bytes()).hexdigest()
assert sw_hash == pin["sha256"], sw_hash

DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))
utc, tdb = TimeScalesFactory.getUTC(), TimeScalesFactory.getTDB()
J2000_TDB = AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb)

# Orekit 13.1.9 cannot read the file as it is: its parser takes the blank flux qualifier of the predicted rows for an
# integer (NumberFormatException at the first DAILY_PREDICTED row, line 25289), and it looks for the retired marker
# `BEGIN MONTHLY_FIT` where the file says MONTHLY_PREDICTED, which leaves lastDailyPredictedDate null. So Orekit reads
# the file up to `END OBSERVED`, every observed row byte for byte, then the two markers it needs and no predicted
# row; the ADR takes OBSERVED rows only and its span ends 39 days before the last of them, where no marker matters.
observed = sw_file.read_text().split("END OBSERVED")[0] + "END OBSERVED\nBEGIN DAILY_PREDICTED\nBEGIN MONTHLY_FIT\n"


@JImplements("org.orekit.data.DataSource$StreamOpener")
class Observed:
    @JOverride
    def openOnce(self):
        return JClass("java.io.ByteArrayInputStream")(JArray(JByte)(observed.encode()))


weather = CssiSpaceWeatherData(DataSource("SW-All.txt", Observed()))


def parse(text):
    y, mo, d, h, mi, s = (int(x) for x in re.split(r"[-T:]", text))
    return Date(y, mo, d), h, mi, s


def date(text):
    day, h, mi, s = parse(text)
    return AbsoluteDate(day.year, day.month, day.day, h, mi, float(s), utc)


# The file's observed rows by calendar day, for the ADR's definition.
rows = {}
for line in sw_file.read_text().split("BEGIN OBSERVED")[1].split("END OBSERVED")[0].splitlines():
    f = line.split()
    if len(f) == 33:
        rows[Date(int(f[0]), int(f[1]), int(f[2]))] = f


def slot(day, k):
    """Ap of 3-h slot k counted from the day's 00:00 UTC, k any integer."""
    return float(rows[day + timedelta(days=k // 8)][14 + k % 8])


def adr(text):
    day, h, _, _ = parse(text)
    n = h // 3

    def mean(back):
        return sum(slot(day, n - back - i) for i in range(8)) / 8

    return [float(rows[day - timedelta(days=1)][30]), float(rows[day][31]), float(rows[day][22]),
            *(slot(day, n - i) for i in range(4)), mean(4), mean(12)]


def orekit(text):
    d = date(text)
    return [weather.getDailyFlux(d), weather.getAverageFlux(d), *(float(a) for a in weather.getAp(d))]


# Orekit steps by elapsed seconds, one second early across the 2016 leap second; ADR 0029 steps by UTC calendar day and
# 3-h slot (23:59:60 belongs to 2016-12-31, 02:59:59 is before the 03:00 boundary), so these two rows take the file's values.
FILE_ROWS = {"2016-12-31T23:59:60", "2017-01-01T02:59:59"}
table, notes = [], []
for text in EPOCHS:
    got, want = orekit(text), adr(text)
    if text in FILE_ROWS:
        assert got != want, text
        notes.append(f"{text} Orekit gives {got}, the file's columns {want}")
    else:
        assert got == want, f"{text}: Orekit {got}, file {want}"
    table.append((text, date(text).offsetFrom(J2000_TDB, tdb), *want, "file" if text in FILE_ROWS else "orekit"))


def outside(text):
    try:
        return "values " + json.dumps(orekit(text))
    except Exception as e:
        return "exception " + str(e).strip().replace("\n", " ")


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


command = "python crates/apsis-core/tests/data/space_weather_reference.py " + " ".join(shown(sys.argv[1:]))
header = [
    "Orekit CssiSpaceWeatherData getDailyFlux (F10.7 of the previous day), getAverageFlux (81-day centred mean of the day), "
    "getAp (7 values) on the pinned SW-All.txt; sfu and ap",
    f"Orekit 13.1.9 (orekit_jpype {importlib.metadata.version('orekit_jpype')}), generated by {command}",
    f"sha256 apsis space_weather (SW-All.txt): {sw_hash}",
    "ap0 the day's Ap, ap1 the 3-h ap of the epoch, ap2 to ap4 the three before, ap5 mean of 12-33 h before, "
    "ap6 mean of 36-57 h before",
    "Rows with source file take the ADR's definition from the file's own columns, Orekit being one second early across "
    "the leap second: " + "; ".join(notes),
    "Orekit read the file up to END OBSERVED plus the markers it needs (see the generator); the sha256 is of the whole file",
    "Just outside the ADR span: " + "; ".join(f"{t} {outside(t)}" for t in OUTSIDE[:2]),
    "Outside the observed rows: " + "; ".join(f"{t} {outside(t)}" for t in OUTSIDE[2:]),
]
(HERE / "space_weather_drivers.csv").write_text(
    "".join(f"# {h}\n" for h in header)
    + "utc,et_s,f107,f107_average," + ",".join(f"ap{i}" for i in range(7)) + ",source\n"
    + "".join(f"{r[0]},{','.join(repr(float(x)) for x in r[1:-1])},{r[-1]}\n" for r in table))
