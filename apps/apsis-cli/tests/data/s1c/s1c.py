"""Sentinel-1C orbit files to the Phase 5 milestone fixture (ADR 0048): observations.jsonl and truth.csv.

Contains modified Copernicus Sentinel data 2026
(EU legal notice: https://sentinels.copernicus.eu/documents/247904/690755/Sentinel_Data_Legal_Notice)

Run (orekit_jpype 13.1.9.1 and Java 21), from any directory:

    python -I apps/apsis-cli/tests/data/s1c/s1c.py --eof-dir <dir> --orekit-zip <orekit-data-main.zip>

<dir> holds the 25 EOF files named in EOF, downloaded from BASE/<AUX_RESORB or AUX_POEORB>/<name>.EOF on 2026-12-15
(the bucket keeps RESORB for 90 days; the hashes below are the check); --orekit-zip is
https://gitlab.orekit.org/orekit/orekit-data/-/archive/main/orekit-data-main.zip, retrieved 2026-12-09. Every hash
is checked first. Writes observations.jsonl and truth.csv beside this file; rerunning gives byte-identical files.

- observations.jsonl: ADR 0044 `observe` position lines (GCRF, UTC, sigma 0.1 m, source s1c, sequence from 0). The
  RESORB files are read in creation order; from each, the OSVs later than the last one delivered by at least 300 s.
  ITRF2020 to GCRF is Orekit's `getITRF(ITRF_2020, IERS_2010, false)` with the finals2000A.all of the zip.
- truth.csv, written after the lines and from POEORB only: ET (TDB s past J2000), GCRF r, v, Hermite (8 points, PV)
  at every fix epoch ("fix") and at every UTC multiple of 300 s from the first fix to the end ("grid").
- stdout: the first fix's r, v, the scenario's initial state.
"""
import argparse
import hashlib
import re
import tempfile
from pathlib import Path

import orekit_jpype

orekit_jpype.initVM()
from java.io import File
from java.util import ArrayList
from jpype import JClass
from org.orekit.data import DataContext, ZipJarCrawler
from org.orekit.frames import FramesFactory, ITRFVersion
from org.orekit.time import AbsoluteDate, DateComponents, TimeComponents, TimeScalesFactory
from org.orekit.utils import (CartesianDerivativesFilter, IERSConventions, PVCoordinates,
                              TimeStampedPVCoordinates, TimeStampedPVCoordinatesHermiteInterpolator)

# Split so the typos check does not read the package name (three-d) as a misspelling.
Vector3D = JClass("org.hipparchus.geometry.euclidean.three" + "d.Vector3D")
BASE = "https://s1-orbits.s3.amazonaws.com"
OREKIT_ZIP_SHA256 = "192d29812ae672a0e899bf5cfb8f67572f83f167e437a01d6cfe3e2f71b0ec78"
CADENCE_S, SIGMA_M, GRID_S = 300.0, 0.1, 300
NOTICE = "Contains modified Copernicus Sentinel data 2026"
# (name, SHA-256) of each EOF file; the URL is BASE/AUX_RESORB/<name>.EOF or BASE/AUX_POEORB/<name>.EOF.
EOF = [
    ("S1C_OPER_AUX_POEORB_OPOD_20260717T071129_V20260626T225942_20260628T005942", "1f389f538b88f3755880300522de584a23e8fb785698b2f8c46b362951e4b7c8"),
    ("S1C_OPER_AUX_POEORB_OPOD_20260718T071142_V20260627T225942_20260629T005942", "21f475a855b0d7eb70db44453de1c44742e45a70abb608d33160068d58d8d4f5"),
    ("S1C_OPER_AUX_POEORB_OPOD_20260719T071405_V20260628T225942_20260630T005942", "ffaebfea1d5a45195f21718a64cf644a2f62a7a1f1dd055b54f60295517fe290"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T072520_V20260627T032717_20260627T064447", "e8368d2b315a544c6d6ff4b2d6863587acdd0d0341470f73420d7d15a276c6d4"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T090327_V20260627T050602_20260627T082332", "cd53b5a64e7b6e2788122571d455e053f54440ffcc272014fdb3f0d8f82bebd4"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T104132_V20260627T064446_20260627T100216", "9822c671de397f79c4075f156eec32587adefa86f0e85c6cfa69b72374cce15d"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T121946_V20260627T082331_20260627T114101", "13fc4e64b95afecdf16198ec01c23a093c658805380c3bc6c105b4241e7ba03e"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T135728_V20260627T100215_20260627T131945", "aa5ebf01f823241b3512300f6840b8fbb4b9802fc8f83ac486b349aad7769aae"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T152418_V20260627T114100_20260627T145830", "dcaf9ed1b364a1f896db26302c169963c99b4942e10509e3407eb948a4bfefe4"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T171128_V20260627T131945_20260627T163715", "95e6e777f946c35feaf6249aa166f66d710b2862c57689e4e9996e0b21f3cab1"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T184223_V20260627T145829_20260627T181559", "8f12e890adf6f3206591d00bb6abb22e159fce310d46d8b6522d644ac1feeb73"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T201530_V20260627T163714_20260627T195444", "4ae37edfbeaaf6d6a890598ac61f7a124aeb4e7a75a7727e4c3f91142ea1a75f"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260627T220830_V20260627T181558_20260627T213328", "56e25c016948a28db4ebb945381c1462a90dcd6c233a53387d5c5cded60b8fdf"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T030233_V20260627T231212_20260628T022942", "1bf7ae60a6bf3d1f3d477f274d7bd712894698c90a834a6b11679d5e71317e50"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T080733_V20260628T040826_20260628T072556", "21a818feceb18c4212f0d9528700af2050ff3d62d75ade4f24ac2b846e3537c6"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T094422_V20260628T054710_20260628T090440", "3ecc3dff1b6a4190ff26f63e5fa3b3773782de023e4b8a6ee91777cdaeb9a07d"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T112142_V20260628T072555_20260628T104325", "c70833a007d7ab13043fc2fee12916b9c390756b89ffa42c8cfc4302830231e0"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T125918_V20260628T090439_20260628T122209", "3922c5ae94f902e39b3d923639b32c17ffb8fab4278b910192fe79973a4a5d29"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T143724_V20260628T104324_20260628T140054", "81227fecbdde3d26f45c9ed2ca3af01fbdd86dcdd13ec8a9d2d7a353ded1317a"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T161618_V20260628T122209_20260628T153939", "66bd037c265298ccf075a1227644377058cc2923ad946e44ef1044aba137c85a"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T173926_V20260628T140053_20260628T171823", "625af24e26e904e5156285fddca17430f9d428d9a7c19b6d2663475e2270233a"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T191919_V20260628T153938_20260628T185708", "ac668c61ab1400911d62cae401fdc4ad16f1e92dbc999e7d1aa3c673804ae92d"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T211007_V20260628T171822_20260628T203552", "4a5c15fcb9805251eeacf3b495555aa3cc270a991c23481db96194cf0d57c6f2"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260628T225709_V20260628T185707_20260628T221437", "31fef97da32e10c9bf31ab4120c3f4ef40998f6613316a3d24e32d52f755d065"),
    ("S1C_OPER_AUX_RESORB_OPOD_20260629T084722_V20260629T044934_20260629T080704", "788f18457b00aa5c45263f75e15d154da460978477ea73bb8e468f841314fe83"),
]

ap = argparse.ArgumentParser()
ap.add_argument("--eof-dir", type=Path, required=True)
ap.add_argument("--orekit-zip", type=Path, required=True)
args = ap.parse_args()
here = Path(__file__).resolve().parent


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


assert sha256(args.orekit_zip) == OREKIT_ZIP_SHA256, "orekit-data zip"
assert sorted(p.name for p in args.eof_dir.glob("*.EOF")) == [n + ".EOF" for n, _ in EOF], "EOF files"
for name, digest in EOF:
    assert sha256(args.eof_dir / (name + ".EOF")) == digest, name

DataContext.getDefault().getDataProvidersManager().addProvider(ZipJarCrawler(File(str(args.orekit_zip))))
utc, tdb = TimeScalesFactory.getUTC(), TimeScalesFactory.getTDB()
gcrf = FramesFactory.getGCRF()
itrf = FramesFactory.getITRF(ITRFVersion.ITRF_2020, IERSConventions.IERS_2010, False)
j2000_tdb = AbsoluteDate(DateComponents.J2000_EPOCH, TimeComponents.H12, tdb)

OSV = re.compile(r"<UTC>UTC=([^<]+)</UTC>.*?<X unit=\"m\">([^<]+)</X>\s*<Y unit=\"m\">([^<]+)</Y>\s*"
                 r"<Z unit=\"m\">([^<]+)</Z>\s*<VX unit=\"m/s\">([^<]+)</VX>\s*<VY unit=\"m/s\">([^<]+)</VY>\s*"
                 r"<VZ unit=\"m/s\">([^<]+)</VZ>\s*<Quality>([^<]+)</Quality>", re.S)


def osvs(name):
    text = (args.eof_dir / (name + ".EOF")).read_text()
    assert "<Ref_Frame>EARTH_FIXED</Ref_Frame>" in text and "<Time_Reference>UTC</Time_Reference>" in text
    return [(m[0], [float(x) for x in m[1:7]], m[7]) for m in OSV.findall(text)]


def gcrf_pv(stamp, xyz):
    date = AbsoluteDate(stamp, utc)
    pv = PVCoordinates(Vector3D(*xyz[:3]), Vector3D(*xyz[3:]))
    return date, itrf.getTransformTo(gcrf, date).transformPVCoordinates(pv)


def vec(v):
    return [v.getX(), v.getY(), v.getZ()]


# Observations: RESORB files in creation order (the name's first timestamp), each from after the last OSV delivered.
fixes, last = [], None
for name in sorted(n for n, _ in EOF if "_AUX_RESORB_" in n):
    for stamp, xyz, quality in osvs(name):
        date = AbsoluteDate(stamp, utc)
        if last is not None and date.durationFrom(last) < CADENCE_S - 1e-6:
            continue
        assert quality == "NOMINAL", (name, stamp, quality)  # CPOD flags a manoeuvre as DEGRADED-MANOEUVRE
        fixes.append((stamp, xyz))
        last = date

dates = [AbsoluteDate(s, utc) for s, _ in fixes]
gaps = [round(b.durationFrom(a) / 60, 1) for a, b in zip(dates, dates[1:]) if b.durationFrom(a) > 3600]
assert len(fixes) == 516 and len(gaps) == 3, (len(fixes), gaps)  # the three RESORB gaps, over 1 h
assert all(b.durationFrom(a) > 0 for a, b in zip(dates, dates[1:])), "epochs not increasing"
print("fixes", len(fixes), "gaps (min)", gaps)

lines = []
for k, (stamp, xyz) in enumerate(fixes):
    r = vec(gcrf_pv(stamp, xyz)[1].getPosition())
    lines.append(
        '{"source":"s1c","sequence":%d,"time_system":"UTC","epoch":"%sZ","input":{"observe":{"spacecraft":0,'
        '"ref_frame":"GCRF","center_name":"EARTH","sigma_m":%r,"position":{"r_m":[%.6f,%.6f,%.6f]}}}}'
        % (k, stamp, SIGMA_M, *r))
(here / "observations.jsonl").write_text("\n".join(lines) + "\n")
pv0 = gcrf_pv(*fixes[0])[1]
print("epoch_utc = \"%sZ\"\nposition_m = [%.6f, %.6f, %.6f]\nvelocity_m_s = [%.9f, %.9f, %.9f]"
      % (fixes[0][0], *vec(pv0.getPosition()), *vec(pv0.getVelocity())))

# Truth: POEORB, each file's middle 24 h (validity start + 1 h to stop - 1 h), GCRF, Hermite on 8 points.
truth = {}
for name in (n for n, _ in EOF if "_AUX_POEORB_" in n):
    for stamp, xyz, quality in osvs(name)[360:-360]:
        if stamp < fixes[0][0][:13]:
            continue  # before the hour of the first fix: the manoeuvre of 2026-06-27T00:29 is flagged there
        assert quality == "NOMINAL", (name, stamp, quality)
        date, pv = gcrf_pv(stamp, xyz)
        truth[stamp] = TimeStampedPVCoordinates(date, pv)
samples = [truth[k] for k in sorted(truth)]
t0 = samples[0].getDate()
step = samples[1].getDate().durationFrom(t0)
interp = TimeStampedPVCoordinatesHermiteInterpolator(8, CartesianDerivativesFilter.USE_PV)


def at(date):
    lo = max(0, min(len(samples) - 8, int(date.durationFrom(t0) / step) - 3))
    assert samples[lo].getDate().compareTo(date) <= 0 <= samples[lo + 7].getDate().compareTo(date)
    window = ArrayList()
    for s in samples[lo:lo + 8]:
        window.add(s)
    return interp.interpolate(date, window)


def et(date):
    return date.offsetFrom(j2000_tdb, tdb)


rows = [(et(d), "fix", at(d)) for d in dates]
midnight = AbsoluteDate(fixes[0][0][:10] + "T00:00:00", utc)
n = int(-(-dates[0].durationFrom(midnight) // GRID_S))
end = samples[-8].getDate()
d = midnight.shiftedBy(float(n * GRID_S))
while d.compareTo(end) < 0:
    rows.append((et(d), "grid", at(d)))
    d = d.shiftedBy(float(GRID_S))
rows.sort(key=lambda r: r[0])
with open(here / "truth.csv", "w") as f:
    f.write("# %s\n# https://sentinels.copernicus.eu/documents/247904/690755/Sentinel_Data_Legal_Notice\n" % NOTICE)
    f.write("# Sentinel-1C AUX_POEORB, GCRF, Hermite 8 points PV, ET = TDB s past J2000; see README.md\n")
    f.write("et_s,kind,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n")
    for e, kind, pv in rows:
        f.write("%.6f,%s,%.4f,%.4f,%.4f,%.7f,%.7f,%.7f\n" % (e, kind, *vec(pv.getPosition()), *vec(pv.getVelocity())))
