"""Reference for tests/partials.rs (ADR 0036): the Jacobian da/dr of the acceleration, from 40-digit mpmath numerical
derivatives. No code is shared with the Rust implementation.

Run: python partials_reference.py path/to/EGM2008.gfc   (mpmath 1.4.1; EGM2008.gfc sha256 ab5b524d...80af70fd, ICGEM
2017-01-04, retrieved 2026-12-09). Writes partials_point_mass.csv, partials_gravity_4x4.csv and partials_gravity_20x20.csv
next to this file. The gravity files reuse the summation of gravity_reference_mpmath.py (degrees 2..n, EGM2008).
"""
import os
import types
import sys
import mpmath as mp
from gravity_points import points

# gravity_reference_mpmath.py calls main() on import, so run it without its last line.
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gravity_reference_mpmath.py")).read()
g = types.SimpleNamespace()
g.__file__ = __file__
exec(src.rsplit("\nmain()", 1)[0], g.__dict__)

HERE = os.path.dirname(os.path.abspath(__file__))
MU = mp.mpf("3.986004418e14")
# x, y, z, vx, vy, vz: LEO, polar LEO, GEO, a hyperbola (v above escape), on the x axis, on the z axis.
STATES = [(6778137.0, 1200000.0, -900000.0, -1100.0, 7200.0, 2300.0), (1.0e6, -2.0e6, 6.6e6, 3000.0, 5000.0, 4000.0),
          (-3.1e7, 2.8e7, 1.5e6, -2000.0, -2300.0, 100.0), (-1.2e7, 4.0e6, -2.5e6, 9000.0, 11000.0, 3000.0),
          (7.0e6, 0.0, 0.0, 0.0, 7500.0, 0.0), (0.0, 0.0, 7.2e6, 7400.0, 0.0, 0.0)]
GRAVITY_POINTS = [0, 3, 5, 7, 12, 16]  # indices into gravity_points.points()
HEADER = "# tool: mpmath {}, 40 digits; command: python partials_reference.py EGM2008.gfc\n".format(mp.__version__)


def acceleration(r):
    d = mp.sqrt(sum(c * c for c in r))
    return [-MU * c / d**3 for c in r]


def jacobian_point_mass(r):
    return [[mp.diff(lambda h: acceleration([c + (h if k == j else 0) for k, c in enumerate(r)])[i], 0)
             for j in range(3)] for i in range(3)]


def hessian(field, n, p):
    """The matrix of second derivatives of the potential at p, symmetric."""
    f = lambda x, y, z: g.potential(field, n, n, x, y, z)
    h = [[None] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(i, 3):
            order = [(i == k) + (j == k) for k in range(3)]
            h[i][j] = h[j][i] = mp.diff(f, p, tuple(order))
    return h


def write(path, head, header, rows):
    with open(path, "w") as f:
        f.write(head + HEADER + header + "\n")
        for r, m in rows:
            f.write(",".join([*map(repr, r), *(mp.nstr(c, 25) for row in m for c in row)]) + "\n")


def main():
    gfc = sys.argv[1]
    assert g.hashlib.sha256(open(gfc, "rb").read()).hexdigest() == g.SHA
    cols = "dxx,dxy,dxz,dyx,dyy,dyz,dzx,dzy,dzz"
    mu = mp.nstr(MU, 15)
    rows = [(s, jacobian_point_mass([mp.mpf(c) for c in s[:3]])) for s in STATES]
    write(f"{HERE}/partials_point_mass.csv", f"# da/dr of -mu r/|r|^3, mu = {mu} m^3/s^2, 1/s^2, row-major\n",
          "x,y,z,vx,vy,vz," + cols, rows)
    pts = points()
    for n in (4, 20):
        field = g.load(gfc, n)
        rows = [(pts[i], hessian(field, n, [mp.mpf(c) for c in pts[i]])) for i in GRAVITY_POINTS]
        write(f"{HERE}/partials_gravity_{n}x{n}.csv",
              f"# Hessian of the degree 2..{n}, order 0..{n} EGM2008 potential at body-fixed points, 1/s^2, row-major\n"
              f"# EGM2008.gfc sha256 {g.SHA}\n", "x,y,z," + cols, rows)


main()
