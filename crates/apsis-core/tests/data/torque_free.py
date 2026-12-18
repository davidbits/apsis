"""Reference data for tests/attitude.rs: a torque-free rigid body, independent of Apsis (ADR 0049, case 2 and 3).

Run: python torque_free.py   (mpmath 1.4.1 on Python 3.14; writes torque_free.csv next to this file).
Landau and Lifshitz, Mechanics, section 37: I = diag(100, 150, 200) kg m^2, omega(0) = (a, 0, c) in body axes with
h^2 > 2 E I2, so omega is Jacobi cn, sn and dn of lambda t with parameter m. The precession angle psi, of the line
of nodes h x z_body about h, is the integral of psi' = |h| (I1 w1^2 + I2 w2^2) / (I1^2 w1^2 + I2^2 w2^2), by `quad`
over 40 subintervals an hour. Both are in 40 digits on the exact f64 inputs, taken as exact.
Cases: "tumble" (0.8, 0, 0.6) deg/s; "separatrix" (0.8 deg/s, 0, 0.009873083068980677 rad/s), 1 - m = 2e-6.
ADR 0043: the attitude advances in TT as the orbit does, so row k holds omega and psi at the TT elapsed of
t = 3600 k ET s from EPOCH_ET (the epoch of the test), TT - ET = -K sin E, E = M + EB sin M, M = MA0 + MA1 ET
(naif0012.tls DELTET/K, EB, M, as burn_reference.py).
"""
import hashlib
import math
import os
import mpmath as mp

HERE = os.path.dirname(os.path.abspath(__file__))
mp.mp.dps = 40
I1, I2, I3 = mp.mpf(100), mp.mpf(150), mp.mpf(200)
DEG = math.pi / 180.0  # f64, as Rust's to_radians
CASES = {"tumble": (0.8 * DEG, 0.6 * DEG), "separatrix": (0.8 * DEG, 0.009873083068980677)}
EPOCH_ET = mp.mpf(10) ** 8
K, EB, MA0, MA1 = mp.mpf("1.657e-3"), mp.mpf("1.671e-2"), mp.mpf("6.239996"), mp.mpf("1.99096871e-7")


def tt_elapsed(t):
    def et_minus_tt(et):
        m = MA0 + MA1 * et
        return K * mp.sin(m + EB * mp.sin(m))

    return t - (et_minus_tt(EPOCH_ET + t) - et_minus_tt(EPOCH_ET))


def top(a, c):
    a, c = mp.mpf(a), mp.mpf(c)
    h2, e2 = I1**2 * a**2 + I3**2 * c**2, I1 * a**2 + I3 * c**2
    lam = mp.sqrt((I3 - I2) * (h2 - e2 * I1) / (I1 * I2 * I3))
    m = (I2 - I1) * (e2 * I3 - h2) / ((I3 - I2) * (h2 - e2 * I1))
    amp = [mp.sqrt((e2 * I3 - h2) / (I1 * (I3 - I1))), mp.sqrt((e2 * I3 - h2) / (I2 * (I3 - I2))), mp.sqrt((h2 - e2 * I1) / (I3 * (I3 - I1)))]

    def omega(t):
        return [amp[i] * mp.ellipfun(f, lam * t, m=m) for i, f in enumerate(("cn", "sn", "dn"))]

    def psidot(t):
        w1, w2, _ = omega(t)
        return mp.sqrt(h2) * (I1 * w1**2 + I2 * w2**2) / (I1**2 * w1**2 + I2**2 * w2**2)

    return omega, psidot


def main():
    sha = hashlib.sha256(open(__file__, "rb").read()).hexdigest()
    lines = [
        "# Torque-free rigid body I = diag(100, 150, 200) kg m^2, omega in body axes rad/s, psi rad; t_et the ET offset from the test's epoch, t_tt its TT elapsed (ADR 0043)",
        f"# tool: mpmath {mp.__version__}, 40 digits, ellipfun and quad (Landau and Lifshitz, Mechanics, section 37); command: python torque_free.py; generator sha256 {sha}",
        "case,t_et,t_tt,w1,w2,w3,psi",
    ]
    for name, (a, c) in CASES.items():
        omega, psidot = top(a, c)
        psi, previous = mp.mpf(0), mp.mpf(0)
        for k in range(25):
            t = mp.mpf(3600 * k)
            tt = tt_elapsed(t)
            psi += mp.quad(psidot, mp.linspace(previous, tt, 41)) if k else 0
            previous = tt
            w = omega(tt)
            lines.append(",".join([name, repr(float(t)), repr(float(tt)), *(repr(float(x)) for x in w), repr(float(psi))]))
    open(f"{HERE}/torque_free.csv", "w").write("\n".join(lines) + "\n")


main()
