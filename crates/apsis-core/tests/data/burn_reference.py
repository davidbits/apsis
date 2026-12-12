"""Reference data for tests/burn.rs: a constant RTN thrust in low Earth orbit, independent of Apsis.

Run: python burn_reference.py   (mpmath only; writes burn_leo.csv next to this file).
Point-mass Earth, thrust F = (10, 400, -50) N in RTN axes (R = r/|r|, N = r x v/|r x v|, T = N x R, rotated at every
evaluation), isp 300 s, g0 = 9.80665 m/s^2, mass 1000 - mdot t kg with mdot = |F|/(isp g0). Classical RK4 in 40
digits at n = 3000, 6000 and 12000 steps over 1200 s; Richardson extrapolation (16 y(h/2) - y(h)) / 15 cancels the
h^4 term. The extrapolations from (3000, 6000) and (6000, 12000) agree to the figure in the output header.
ADR 0043: the orbit is Earth-centred, so it advances in TT: the whole derivative is multiplied by dTT/dET at the epoch of
tests/burn.rs (EPOCH_ET) plus t, 1 - dE/dET of ET - TT = K sin E, E = M + EB sin M, M = MA0 + MA1 ET (naif0012.tls DELTET/K,
EB, M). The mass law and the rows' t stay in ET seconds.
"""
import os
import mpmath as mp

HERE = os.path.dirname(os.path.abspath(__file__))
mp.mp.dps = 40
MU = mp.mpf(3.986004418e14)  # the double the test uses, taken as exact
F_RTN = [mp.mpf(c) for c in (10, 400, -50)]
ISP, G0, M0, SPAN, SAMPLE = mp.mpf(300), mp.mpf("9.80665"), mp.mpf(1000), 1200, 300
EPOCH_ET = mp.mpf(10) ** 8  # the epoch of tests/burn.rs, ET s past J2000
K, EB, MA0, MA1 = mp.mpf("1.657e-3"), mp.mpf("1.671e-2"), mp.mpf("6.239996"), mp.mpf("1.99096871e-7")  # naif0012.tls DELTET
MDOT = mp.sqrt(sum(c * c for c in F_RTN)) / (ISP * G0)


def initial():
    """r = 6878 km along x, 1.005 circular speed along (0, cos i, sin i), i = 51.6 deg; rounded to doubles."""
    r, i = mp.mpf(6878000), mp.radians(mp.mpf("51.6"))
    v = mp.mpf("1.005") * mp.sqrt(MU / r)
    return [float(c) for c in (r, 0, 0, 0, v * mp.cos(i), v * mp.sin(i))]


def cross(a, b):
    return mp.matrix([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def tt_rate(t):
    m = MA0 + MA1 * (EPOCH_ET + t)
    return 1 - K * MA1 * mp.cos(m + EB * mp.sin(m)) * (1 + EB * mp.cos(m))


def rhs(t, y):
    r, v = mp.matrix(y[:3]), mp.matrix(y[3:])
    h = cross(r, v)
    rh, nh = r / mp.norm(r), h / mp.norm(h)
    th = cross(nh, rh)
    thrust = (F_RTN[0] * rh + F_RTN[1] * th + F_RTN[2] * nh) / (M0 - MDOT * t)
    a = -MU * r / mp.norm(r) ** 3 + thrust
    return [tt_rate(t) * c for c in list(v) + list(a)]


def rk4(y0, n):
    """Rows of y at every SAMPLE seconds, n steps over SPAN."""
    h, y, rows = mp.mpf(SPAN) / n, [mp.mpf(c) for c in y0], [[mp.mpf(c) for c in y0]]
    every = n * SAMPLE // SPAN
    for s in range(n):
        t = h * s
        k1 = rhs(t, y)
        k2 = rhs(t + h / 2, [a + h / 2 * b for a, b in zip(y, k1)])
        k3 = rhs(t + h / 2, [a + h / 2 * b for a, b in zip(y, k2)])
        k4 = rhs(t + h, [a + h * b for a, b in zip(y, k3)])
        y = [a + h / 6 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(y, k1, k2, k3, k4)]
        if (s + 1) % every == 0:
            rows.append(y)
    return rows


def richardson(coarse, fine):
    return [[(16 * f - c) / 15 for c, f in zip(rc, rf)] for rc, rf in zip(coarse, fine)]


def main():
    y0 = initial()
    runs = {n: rk4(y0, n) for n in (3000, 6000, 12000)}
    a, b = richardson(runs[3000], runs[6000]), richardson(runs[6000], runs[12000])
    dp = max(mp.norm(mp.matrix(x[:3]) - mp.matrix(y[:3])) for x, y in zip(a, b))
    dv = max(mp.norm(mp.matrix(x[3:]) - mp.matrix(y[3:])) for x, y in zip(a, b))
    out = ("# Point-mass Earth (mu 3.986004418e14), constant RTN thrust (10, 400, -50) N, isp 300 s, mass 1000 kg, "
           "1200 s, rows every 300 s; t (s), x y z (m), vx vy vz (m/s). Row 0 is the initial state, the doubles taken "
           f"as exact. Classical RK4 in 40-digit mpmath {mp.__version__}, Richardson-extrapolated from n = 6000 and "
           f"12000; the extrapolation from n = 3000 and 6000 differs by at most {float(dp):.1e} m and {float(dv):.1e} "
           "m/s over the rows.\n# command: python burn_reference.py\nt,x,y,z,vx,vy,vz\n")
    for i, row in enumerate(b):
        out += ",".join([repr(float(i * SAMPLE))] + [repr(float(c)) for c in row]) + "\n"
    open(os.path.join(HERE, "burn_leo.csv"), "w").write(out)


if __name__ == "__main__":
    main()
