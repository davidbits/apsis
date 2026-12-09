"""Reference for tests/gravity.rs, step 1 of 2: the acceleration of degrees 2..n, orders 0..m of EGM2008 at the 20
points of gravity_points.py, from a 40-digit mpmath Legendre sum.

Run: python gravity_reference_mpmath.py path/to/EGM2008.gfc   (mpmath 1.4.1; sha256 ab5b524d...80af70fd, ICGEM
2017-01-04, retrieved 2026-12-09), then gravity_reference_orekit.py. Writes gravity_<n>x<m>.csv next to this file.

The potential is U = GM/r sum (R/r)^n Pnm(sin lat) (Cnm cos m lon + Snm sin m lon) over fully normalised Pnm, written
in Cartesian form (cos^m(lat) e^{i m lon} = ((x + iy)/r)^m) so it is smooth on the pole axis; the gradient is
mpmath's numerical derivative. No code is shared with the Rust implementation or with Orekit.
"""
import hashlib, os, sys
import mpmath as mp
from gravity_points import CASES, csv_path, points

HERE = os.path.dirname(os.path.abspath(__file__))
SHA = "ab5b524da073e63b5bdceb7ca47a0de07a26dd44a1c5798f39fc98dc80af70fd"
mp.mp.dps = 40


def load(gfc, nmax):
    C, S = {}, {}
    for line in open(gfc):
        w = line.split()
        if w[:1] == ["earth_gravity_constant"]:
            gm = mp.mpf(w[1].replace("E", "e"))
        elif w[:1] == ["radius"]:
            radius = mp.mpf(w[1].replace("E", "e"))
        elif w[:1] == ["gfc"]:
            n, m = int(w[1]), int(w[2])
            if n > nmax:
                break
            C[n, m], S[n, m] = (mp.mpf(v.replace("d", "e")) for v in w[3:5])
    return gm, radius, C, S


def norm(n, m):
    return mp.sqrt((2 if m else 1) * (2 * n + 1) * mp.factorial(n - m) / mp.factorial(n + m))


def potential(field, n_max, m_max, x, y, z):
    gm, radius, C, S = field
    r = mp.sqrt(x * x + y * y + z * z)
    u = z / r
    total = mp.mpf(0)
    for m in range(m_max + 1):
        e = (mp.mpc(x, y) / r) ** m
        q2, q1 = mp.mpf(0), (mp.mpf(mp.fac2(2 * m - 1)) if m else mp.mpf(1))  # Pnm = cos^m(lat) Qnm
        for n in range(m, n_max + 1):
            if n == m:
                q = q1
            else:
                q = ((2 * n - 1) * u * q1 - (n + m - 1) * q2) / (n - m)
                q2, q1 = q1, q
            if n >= 2:
                total += (radius / r) ** n * norm(n, m) * q * (C[n, m] * e.real + S[n, m] * e.imag)
    return gm / r * total


def main():
    gfc = sys.argv[1]
    assert hashlib.sha256(open(gfc, "rb").read()).hexdigest() == SHA
    pts = points()
    for n, m in CASES:
        field = load(gfc, n)
        with open(csv_path(HERE, n, m), "w") as f:
            f.write(f"# Gradient of the degree 2..{n}, order 0..{m} EGM2008 potential at body-fixed points, m and m/s^2\n"
                    f"# tool: mpmath {mp.__version__}, 40 digits; command: python gravity_reference_mpmath.py EGM2008.gfc\n"
                    f"# EGM2008.gfc sha256 {SHA}\nx,y,z,mp_x,mp_y,mp_z\n")
            for p in pts:
                mpp = [mp.mpf(c) for c in p]
                g = [mp.diff(lambda h: potential(field, n, m, *[mpp[j] + (h if j == i else 0) for j in range(3)]), 0)
                     for i in range(3)]
                f.write(",".join([*map(repr, p), *(mp.nstr(c, 25) for c in g)]) + "\n")


main()
