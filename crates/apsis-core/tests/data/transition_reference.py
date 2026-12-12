"""Reference for tests/transition.rs (ADR 0036): the two-body state-transition matrix Phi = dy(t)/dy(0), independent of Apsis.

Run: python transition_reference.py   (mpmath 1.4.1 only; writes transition_two_body.csv next to this file).
Source: the closed-form Kepler flow of the f and g functions in universal variables (Battin 1999, ch. 4 and the
state-transition matrix of ch. 9; Montenbruck and Gill 2000, 7.2.2). Phi is the exact Jacobian of that flow: each of
the six columns is a central difference of the flow in 60 digits, step 1e-14 m (1e-17 m/s)
(truncation about 1e-28 relative, rounding about 1e-46), so it carries no integrator and no variational equation.
Cases: the benchmark LEO of benches/propagation.rs over 24 h, and an e = 0.7 orbit (perigee 7200 km, same inclination)
over two periods. mu is the double the test uses, taken as exact; initial states are rounded to doubles.
ADR 0043: an Earth-centred segment advances in TT, so Phi is that of the flow at the TT seconds elapsed, not the ET span
(column t, which the test integrates over): ET - TT = K sin(M + EB sin M), M = M0 + M1 ET (naif0012.tls DELTET/K, EB, M), taken
at the test's epoch EPOCH_ET and at its end.
"""
import os
import mpmath as mp

HERE = os.path.dirname(os.path.abspath(__file__))
mp.mp.dps = 60
MU = mp.mpf(3.986004418e14)
INC = mp.radians(mp.mpf("51.6"))
EPOCH_ET = mp.mpf(802051200)  # the epoch of tests/transition.rs, ET s past J2000
K, EB, M0, M1 = mp.mpf("1.657e-3"), mp.mpf("1.671e-2"), mp.mpf("6.239996"), mp.mpf("1.99096871e-7")  # naif0012.tls DELTET


def stumpff(z):
    if z > 0:
        s = mp.sqrt(z)
        return (1 - mp.cos(s)) / z, (s - mp.sin(s)) / s**3
    s = mp.sqrt(-z)
    return (mp.cosh(s) - 1) / -z, (mp.sinh(s) - s) / s**3


def flow(y0, t):
    """y(t) from y(0) by the universal-variable Kepler solution (Battin 1999, ch. 4), Newton on chi to 1e-55."""
    r0, v0 = mp.matrix(y0[:3]), mp.matrix(y0[3:])
    rn, vr = mp.norm(r0), (r0.T * v0)[0] / mp.sqrt(MU)
    alpha = 2 / rn - mp.norm(v0) ** 2 / MU
    chi = mp.sqrt(MU) * t * alpha
    for _ in range(200):
        c2, c3 = stumpff(alpha * chi**2)
        f = vr * chi**2 * c2 + (1 - alpha * rn) * chi**3 * c3 + rn * chi - mp.sqrt(MU) * t
        r = chi**2 * c2 + vr * chi * (1 - alpha * chi**2 * c3) + rn * (1 - alpha * chi**2 * c2)
        step = f / r
        chi -= step
        if abs(step) < mp.mpf(10) ** -55 * (1 + abs(chi)):
            break
    z = alpha * chi**2
    c2, c3 = stumpff(z)
    fl = 1 - chi**2 / rn * c2
    gl = t - chi**3 * c3 / mp.sqrt(MU)
    r = fl * r0 + gl * v0
    rr = mp.norm(r)
    fd = mp.sqrt(MU) / (rr * rn) * chi * (z * c3 - 1)
    gd = 1 - chi**2 / rr * c2
    v = fd * r0 + gd * v0
    return list(r) + list(v)


def transition(y0, t):
    phi = [[None] * 6 for _ in range(6)]
    for j in range(6):
        h = mp.mpf(10) ** -14 if j < 3 else mp.mpf(10) ** -17
        up, dn = list(y0), list(y0)
        up[j] += h
        dn[j] -= h
        fu, fd = flow(up, t), flow(dn, t)
        for i in range(6):
            phi[i][j] = (fu[i] - fd[i]) / (2 * h)
    return phi


def tt_elapsed(span):
    """TT seconds in `span` ET seconds after EPOCH_ET."""
    def et_minus_tt(et):
        m = M0 + M1 * et
        return K * mp.sin(m + EB * mp.sin(m))
    return span - (et_minus_tt(EPOCH_ET + span) - et_minus_tt(EPOCH_ET))


def leo():
    r = mp.mpf(6878000)
    v = mp.sqrt(MU / r) * mp.mpf("1.005")
    return [float(c) for c in (r, 0, 0, 0, v * mp.cos(INC), v * mp.sin(INC))]


def eccentric():
    e, rp = mp.mpf("0.7"), mp.mpf(7200000)
    v = mp.sqrt(MU * (1 + e) / rp)
    return [float(c) for c in (rp, 0, 0, 0, v * mp.cos(INC), v * mp.sin(INC))], 2 * mp.pi * mp.sqrt((rp / (1 - e)) ** 3 / MU)


def main():
    y_e, period = eccentric()
    cases = [("leo", leo(), mp.mpf(86400)), ("e07", y_e, mp.mpf(float(2 * period)))]
    cols = [f"p{i}{j}" for i in range(6) for j in range(6)]
    with open(f"{HERE}/transition_two_body.csv", "w") as f:
        f.write("# Phi = dy(t)/dy(0) of the two-body flow, mu = 398600441800000.0 m^3/s^2, row-major (p<row><col>); y0 in m and m/s; t the ET span, the flow taken at its TT elapsed (ADR 0043)\n")
        f.write(f"# tool: mpmath {mp.__version__}, 60 digits, Jacobian of the closed-form Kepler flow (Battin 1999, ch. 4 and 9); command: python transition_reference.py\n")
        f.write("case,t," + ",".join(["x", "y", "z", "vx", "vy", "vz"] + cols) + "\n")
        for name, y0, t in cases:
            phi = transition([mp.mpf(c) for c in y0], tt_elapsed(t))
            f.write(",".join([name, repr(float(t)), *map(repr, y0), *(repr(float(c)) for row in phi for c in row)]) + "\n")


main()
