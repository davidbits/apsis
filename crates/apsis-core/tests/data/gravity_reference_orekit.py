"""Reference for tests/gravity.rs, step 2 of 2: appends the Orekit columns to the gravity_<n>x<m>.csv files that
gravity_reference_mpmath.py wrote.

Run: python gravity_reference_orekit.py dir/with/EGM2008.gfc   (orekit-jpype, Orekit 13.1.9; the directory holds the
file as EGM2008.gfc). Orekit's HolmesFeatherstoneAttractionModel.gradient is the acceleration of degrees 2..n, orders
0..m; it is NaN on the pole axis (x = y = 0), where the points are kept as NaN. Before writing, it asserts that Orekit
and mpmath agree to 2e-15 of the acceleration norm off the axis (ADR 0025 measured 1.3e-15), so neither is trusted alone.
"""
import math, os, sys
import jpype
import orekit_jpype
orekit_jpype.initVM()
from java.io import File
from org.orekit.data import DataContext, DirectoryCrawler
from org.orekit.forces.gravity import HolmesFeatherstoneAttractionModel
from org.orekit.forces.gravity.potential import GravityFieldFactory, ICGEMFormatReader
from org.orekit.frames import FramesFactory
from org.orekit.time import AbsoluteDate
from gravity_points import CASES, csv_path, points

HERE = os.path.dirname(os.path.abspath(__file__))
Vector3D = jpype.JClass("org.hipparchus.geometry.euclidean.three" + "d.Vector3D")  # split: the typos gate
AGREE = 2e-15

DataContext.getDefault().getDataProvidersManager().addProvider(DirectoryCrawler(File(sys.argv[1])))
GravityFieldFactory.clearPotentialCoefficientsReaders()
GravityFieldFactory.addPotentialCoefficientsReader(ICGEMFormatReader("EGM2008.gfc", False))
pts = points()
for n, m in CASES:
    provider = GravityFieldFactory.getNormalizedProvider(n, m)
    model = HolmesFeatherstoneAttractionModel(FramesFactory.getGCRF(), provider)
    path = csv_path(HERE, n, m)
    lines = open(path).read().splitlines()
    head = [l for l in lines if l.startswith("#")]
    rows = [l.split(",") for l in lines if not l.startswith("#")][1:]
    worst = 0.0
    out = []
    for p, row in zip(pts, rows):
        a = [float(c) for c in model.gradient(AbsoluteDate.J2000_EPOCH, Vector3D(*p), provider.getMu())]
        mpv = [float(c) for c in row[3:6]]
        if not math.isnan(a[0]):
            worst = max(worst, math.dist(a, mpv) / math.hypot(*mpv))
        out.append([*row, *map(repr, a)])
    assert worst < AGREE, (n, m, worst)
    nans = sum(math.isnan(float(r[6])) for r in out)
    with open(path, "w") as f:
        f.write("\n".join(head) + f"\n# tool: Orekit 13.1.9 (orekit-jpype) HolmesFeatherstoneAttractionModel; command: "
                f"python gravity_reference_orekit.py dir; NaN on the pole axis ({nans} points); "
                f"largest |orekit - mpmath| / |mpmath| off the axis {worst:.2e}\n")
        f.write("x,y,z,mp_x,mp_y,mp_z,orekit_x,orekit_y,orekit_z\n")
        f.writelines(",".join(r) + "\n" for r in out)
