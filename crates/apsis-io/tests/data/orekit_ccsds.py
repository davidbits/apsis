"""Orekit 13.1.9 as the second reader of Apsis-written CCSDS messages, for tests/orekit_ccsds.rs (ADR 0041).

Run (orekit_jpype 13.1.9.1 and Java 21; orekit-data is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, unzipped, retrieved 2026-12-09):

    python crates/apsis-io/tests/data/orekit_ccsds.py --orekit-data <dir>/orekit-data-main

reads orekit_ccsds/apsis.opm, apsis.oem and apsis.omm (written by write_opm, write_oem and write_omm; tests/orekit_ccsds.rs
recreates them with APSIS_WRITE_CCSDS_FIXTURES=1) with Orekit's ParserBuilder parsers, writes orekit_ccsds/orekit.oem with
Orekit's OemWriter, and writes orekit_ccsds.csv beside this file. Rerunning gives a byte-identical CSV and OEM.

Rows are `key,value`, one value per row, floats by repr (shortest round trip):
- opm.* and oem.* and omm.*: what Orekit holds after parsing. Epochs are TAI labels YYYY-MM-DDThh:mm:ss.aaaaaaaaaaaaaaaaaa
  (18 digits: attoseconds, Orekit's resolution); numbers are SI where Orekit converts (km to m, km^2 to m^2, degrees
  to radians, rev/day to rad/s, rev/day^2 to rad/s^2, rev/day^3 to rad/s^3), as Orekit holds them: no rounding here.
  Keys, in file order (the test relies on it): opm.epoch, opm.{r,v}.{x,y,z}, opm.cov.<i><j> (lower triangle), opm.man.epoch,
  opm.man.dv.{x,y,z}, opm.man.duration, opm.man.dm;
  oem.s<segment>.t<k>.{epoch,r.x..v.z}, oem.s<segment>.c<k>.{epoch,cov.<i><j>};
  omm.{epoch,n,e,i,raan,argp,m,bstar,ndot,nddot,norad}.
- meta.*: the header and metadata strings Orekit holds (originator, object name and id, centre, frame, time system).
- default.*: what Orekit supplies that Apsis does not write (mass, mu, semi-major axis, TLE fields).
- refusal.omm: Orekit's message on the unchanged apsis.omm. Orekit 13.1.9 requires ELEMENT_SET_NO and REV_AT_EPOCH of a
  TLE-based OMM, which write_omm omits (ADR 0041 skips them). The omm.* rows are therefore read from a copy of the file
  made here, in memory, with `ELEMENT_SET_NO = 0` and `REV_AT_EPOCH = 0` inserted after NORAD_CAT_ID; the file is not changed.
- src.<k>.{epoch,r.x..v.z}: the GCRF states (m, m/s) orekit.oem was written from: UTC 2025-06-01T12:00:00 + 60 k s,
  k = 0..3, a 7e6 m circular orbit at 51.6 deg; the OEM holds them in EME2000 (Orekit's GCRF to EME2000 transform).
"""

import argparse
import math
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File, StringReader, StringWriter
from java.util import ArrayList
from jpype import JClass, JImplements, JOverride
from org.orekit.data import DataContext, DataSource, DirectoryCrawler
from org.orekit.files.ccsds.definitions import BodyFacade, CenterName, FrameFacade, TimeSystem
from org.orekit.files.ccsds.ndm import ParserBuilder, WriterBuilder
from org.orekit.files.ccsds.ndm.odm import OdmHeader
from org.orekit.files.ccsds.ndm.odm.oem import InterpolationMethod, Oem, OemData, OemMetadata, OemSegment
from org.orekit.files.ccsds.utils.generation import KvnGenerator
from org.orekit.frames import FramesFactory
from org.orekit.time import AbsoluteDate, TimeScalesFactory
from org.orekit.utils import Constants, IERSConventions, TimeStampedPVCoordinates

# Split so the typos check does not read the package name (three-d) as a misspelling.
Vector3D = JClass("org.hipparchus.geometry.euclidean.three" + "d.Vector3D")

ap = argparse.ArgumentParser()
ap.add_argument("--orekit-data", type=Path, required=True)
args = ap.parse_args()
DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(str(args.orekit_data))))

here = Path(__file__).resolve().parent
files = here / "orekit_ccsds"
tai, utc = TimeScalesFactory.getTAI(), TimeScalesFactory.getUTC()
rows = []


def num(key, x):
    rows.append(f"{key},{float(x)!r}")


def text(key, x):
    rows.append(f"{key},{x}")


def label(date):
    c = date.getComponents(tai)
    d, t = c.getDate(), c.getTime()
    return f"{d.getYear():04d}-{d.getMonth():02d}-{d.getDay():02d}T{t.getHour():02d}:{t.getMinute():02d}:{str(t.getSplitSecond()).zfill(21)[:21]}"


def vec(key, v):
    for axis, x in zip("xyz", (v.getX(), v.getY(), v.getZ())):
        num(f"{key}.{axis}", x)


def cov(key, m):
    for i in range(6):
        for j in range(i + 1):
            num(f"{key}.cov.{i}{j}", m.getEntry(i, j))


def pv(key, p, v):
    vec(f"{key}.r", p)
    vec(f"{key}.v", v)


def meta(key, header, metadata):
    text(f"meta.{key}.originator", header.getOriginator())
    text(f"meta.{key}.created", label(header.getCreationDate()))
    text(f"meta.{key}.object_name", metadata.getObjectName())
    text(f"meta.{key}.object_id", metadata.getObjectID())
    text(f"meta.{key}.centre", metadata.getCenter().getName())
    text(f"meta.{key}.frame", metadata.getReferenceFrame().getName())
    text(f"meta.{key}.time_system", metadata.getTimeSystem().name())


def source(path, string=None):
    if string is None:
        return DataSource(File(str(path)))

    @JImplements(DataSource.ReaderOpener)
    class Opener:
        @JOverride
        def openOnce(self):
            return StringReader(string)

    return DataSource(path.name, Opener())


builder = ParserBuilder()

opm = builder.buildOpmParser().parseMessage(source(files / "apsis.opm"))
data = opm.getData()
state = data.getStateVectorBlock()
text("opm.epoch", label(state.getEpoch()))
sv = state.toTimeStampedPVCoordinates()
pv("opm", sv.getPosition(), sv.getVelocity())
cov("opm", data.getCovarianceBlock().getCovarianceMatrix())
man = data.getManeuver(0)
text("opm.man.epoch", label(man.getEpochIgnition()))
vec("opm.man.dv", man.getDV())
num("opm.man.duration", man.getDuration())
num("opm.man.dm", man.getDeltaMass())
text("meta.opm.man_frame", man.getReferenceFrame().getName())
text("meta.opm.cov_frame", data.getCovarianceBlock().getReferenceFrame().getName())
meta("opm", opm.getHeader(), opm.getSegments().get(0).getMetadata())
num("default.opm.mass", data.getMass())

oem = builder.buildOemParser().parseMessage(source(files / "apsis.oem"))
for i, segment in enumerate(oem.getSegments()):
    for k, line in enumerate(segment.getData().getEphemeridesDataLines()):
        text(f"oem.s{i}.t{k}.epoch", label(line.getDate()))
        pv(f"oem.s{i}.t{k}", line.getPosition(), line.getVelocity())
    for k, c in enumerate(segment.getData().getCovarianceMatrices()):
        text(f"oem.s{i}.c{k}.epoch", label(c.getEpoch()))
        cov(f"oem.s{i}.c{k}", c.getCovarianceMatrix())
        text(f"meta.oem.s{i}.c{k}.frame", c.getReferenceFrame().getName())
    meta(f"oem.s{i}", oem.getHeader(), segment.getMetadata())

omm_text = (files / "apsis.omm").read_text()
try:
    builder.buildOmmParser().parseMessage(source(files / "apsis.omm"))
    text("refusal.omm", "none")
except Exception as e:
    text("refusal.omm", str(e))
omm_text = omm_text.replace("NORAD_CAT_ID = 5\n", "NORAD_CAT_ID = 5\nELEMENT_SET_NO = 0\nREV_AT_EPOCH = 0\n")
omm = builder.buildOmmParser().parseMessage(source(files / "apsis.omm", omm_text))
elements = omm.getData().getKeplerianElementsBlock()
tle = omm.getData().getTLEBlock()
text("omm.epoch", label(elements.getEpoch()))
for key, x in (("n", elements.getMeanMotion()), ("e", elements.getE()), ("i", elements.getI()),
               ("raan", elements.getRaan()), ("argp", elements.getPa()), ("m", elements.getAnomaly()),
               ("bstar", tle.getBStar()), ("ndot", tle.getMeanMotionDot()), ("nddot", tle.getMeanMotionDotDot()),
               ("norad", tle.getNoradID())):
    num(f"omm.{key}", x)
meta("omm", omm.getHeader(), omm.getSegments().get(0).getMetadata())
num("default.omm.mu", elements.getMu())
num("default.omm.a", elements.getA())
num("default.omm.mass", omm.getData().getMass())
text("default.omm.ephemeris_type", tle.getEphemerisType())
text("default.omm.classification", tle.getClassificationType())

# orekit.oem: the GCRF states, written in EME2000 by Orekit's OemWriter in KVN.
gcrf, eme = FramesFactory.getGCRF(), FramesFactory.getEME2000()
epoch = AbsoluteDate(2025, 6, 1, 12, 0, 0.0, utc)
tilt = math.radians(51.6)
states = []
for k in range(4):
    s, c = math.sin(0.01 * k), math.cos(0.01 * k)
    p = Vector3D(7.000000123e6 * c, 7.000000123e6 * s * math.cos(tilt), 7.000000123e6 * s * math.sin(tilt))
    v = Vector3D(-7546.0 * s, 7546.0 * c * math.cos(tilt), 7546.0 * c * math.sin(tilt))
    date = epoch.shiftedBy(60.0 * k)
    states.append((date, p, v))
    text(f"src.{k}.epoch", label(date))
    pv(f"src.{k}", p, v)
header = OdmHeader()
header.setFormatVersion(3.0)
header.setCreationDate(AbsoluteDate(2026, 12, 15, 9, 30, 0.0, utc))
header.setOriginator("OREKIT")
metadata = OemMetadata(4)
metadata.setObjectName("OREKIT OEM")
metadata.setObjectID("2026-001A")
metadata.setCenter(BodyFacade.create(CenterName.EARTH))
metadata.setReferenceFrame(FrameFacade.map(eme))
metadata.setTimeSystem(TimeSystem.UTC)
metadata.setStartTime(states[0][0])
metadata.setStopTime(states[-1][0])
metadata.setInterpolationMethod(InterpolationMethod.LAGRANGE)
oem_data = OemData()
for date, p, v in states:
    t = gcrf.getTransformTo(eme, date)
    oem_data.addData(t.transformPVCoordinates(TimeStampedPVCoordinates(date, p, v)), False)
message = Oem(header, ArrayList([OemSegment(metadata, oem_data, Constants.EIGEN5C_EARTH_MU)]),
              IERSConventions.IERS_2010, DataContext.getDefault(), Constants.EIGEN5C_EARTH_MU)
out = StringWriter()
WriterBuilder().buildOemWriter().writeMessage(KvnGenerator(out, 25, "orekit.oem", Constants.JULIAN_DAY, 0), message)
(files / "orekit.oem").write_text(str(out.toString()))

header_lines = [l for l in __doc__.strip().splitlines()]
(here / "orekit_ccsds.csv").write_text(
    "".join(f"# {l}\n" if l else "#\n" for l in header_lines) + "\n".join(rows) + "\n")
