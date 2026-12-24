"""Reference data for tests/control_loop.rs (ADR 0053, "Amendment: the loop", item 4), independent of Apsis.

Run: python control_loop.py   (mpmath 1.4.1 on Python 3.14; writes control_loop.csv next to this file).
40-digit mpmath on the exact f64 inputs, taken as exact; every frame advances in ET. Rows: case,k,t,values.
"slew": theta, w, wheel speed about z at sample k. J' theta'' = -u, u the law's torque -tau, tau = J'(a_r - 2 wn
(wn sin((theta - theta_r) / 2) + zeta (w - w_r))), clamped to u_max and the wheel's speed limit, held over T.
"pulses": theta, w, the z couples' on-time (signed) and the propellant after sample k. The pulse is min(1, |tau|) s
floored to ns, 0 under min_on, at the start of the hold: theta += T w + a t (T - t / 2), w += a t, a = sign(tau) / J.
"small": x, x' of x'' = -(wn^2 x + 2 zeta wn x'), the right side held over T, from (1, 0).
"gyrostat", "torqued": J' = diag(a, a, c), wheels h along z with motor torque u (h' = u), external torque l along z.
H3 = c w3 + h, H3' = l, w3' = (l - u) / c, and w1 + i w2 turns at H3 / a - w3: w1 + i w2 = w0 exp(i f(t)). For
l = 0 the momentum H = (a w0, 0, H3) is fixed in the frame (the body's at t = 0) and the attitude is the turn |H| t / a
about H, then -f about body z. Values w1, w2, w3 and, for "gyrostat", the quaternion (x, y, z, w), body to frame.
"""
import hashlib
import os
import mpmath as mp

HERE = os.path.dirname(os.path.abspath(__file__))
mp.mp.dps = 40
f = mp.mpf
WN, ZETA = f(0.05), f(0.7)
rows = []


def row(case, k, t, *values):
    rows.append(",".join([case, str(k), repr(float(t)), *(repr(float(v)) for v in values)]))


def slew():
    T, D, T0, P, js = f(0.5), f(90), f(10), mp.pi / 2, f(0.05)
    J, u_max, w_max = f(200) - js, f(0.2), f(628)
    th = w = h = f(0)
    for k in range(401):
        t, om = k * T, h / js - w
        row("slew", k, t, th, w, om)
        s = (t - T0) / D
        if s <= 0:
            r, wr, ar = f(0), f(0), f(0)
        elif s >= 1:
            r, wr, ar = P, f(0), f(0)
        else:
            x = 2 * mp.pi * s
            r, wr, ar = P * (s - mp.sin(x) / (2 * mp.pi)), P * (1 - mp.cos(x)) / D, 2 * mp.pi * P * mp.sin(x) / D**2
        tau = J * (ar - 2 * WN * (WN * mp.sin((th - r) / 2) + ZETA * (w - wr)))
        u = max(-u_max, min(u_max, -tau))
        u = min(max(u, min(f(0), -w_max - om) * js / T), max(f(0), w_max - om) * js / T)
        a = -u / J
        th, w, h = th + T * w + T * T * a / 2, w + T * a, h + u * T


def pulses():
    J, T, min_on, ns = f(200), f(1), f(0.02), f(10) ** 9
    mdot = 1 / (f(200) * f(9.80665))  # 2 |F| / (isp g0), |F| = 0.5 N
    th, w, m = f(0.1), f(0), f(1)
    for k in range(401):
        tau = J * (-2 * WN * (WN * mp.sin(th / 2) + ZETA * w))
        on = mp.floor(min(f(1), abs(tau)) * ns) / ns  # d = 1 N m
        if on < min_on:
            on = f(0)
        m -= mdot * on
        row("pulses", k, k * T, th, w, mp.sign(tau) * on, m)
        a = mp.sign(tau) / J
        th, w = th + T * w + a * on * (T - on / 2), w + a * on


def small():
    x, v, T = f(1), f(0), f(1)
    for k in range(401):
        row("small", k, k * T, x, v)
        a = -(WN**2 * x + 2 * ZETA * WN * v)
        x, v = x + T * v + T * T * a / 2, v + T * a


def product(p, q):
    """Hamilton product of (w, x, y, z)."""
    a0, a1, a2, a3 = p
    b0, b1, b2, b3 = q
    return (a0 * b0 - a1 * b1 - a2 * b2 - a3 * b3, a0 * b1 + a1 * b0 + a2 * b3 - a3 * b2,
            a0 * b2 - a1 * b3 + a2 * b0 + a3 * b1, a0 * b3 + a1 * b2 - a2 * b1 + a3 * b0)


def turn(axis, angle):
    return (mp.cos(angle / 2), *(mp.sin(angle / 2) * x for x in axis))


def gyrostat(case, torque):
    a, c, h0, u, w0, w30, l = f(150), f(195), f(20), f(0.02), f(0.02), f(0.03), f(torque)
    H0 = c * w30 + h0
    for k in range(1, 13):
        t = f(50 * k)
        phase = (H0 * t + l * t * t / 2) / a - w30 * t - (l - u) * t * t / (2 * c)
        values = [w0 * mp.cos(phase), w0 * mp.sin(phase), w30 + (l - u) * t / c]
        if l == 0:
            H = mp.sqrt((a * w0) ** 2 + H0**2)
            q = product(turn((a * w0 / H, 0, H0 / H), H * t / a), turn((0, 0, 1), -phase))
            values += [q[1], q[2], q[3], q[0]]
        row(case, k, t, *values)


slew()
pulses()
small()
gyrostat("gyrostat", 0)
gyrostat("torqued", 0.1)

with open(__file__, "rb") as me:
    digest = hashlib.sha256(me.read()).hexdigest()
header = [
    "# Reference for tests/control_loop.rs (ADR 0053, the loop): sampled recurrences and gyrostat closed forms",
    f"# tool: mpmath {mp.__version__}, 40 digits; command: python control_loop.py; generator sha256 {digest}",
    "case,k,t,values",
]
with open(os.path.join(HERE, "control_loop.csv"), "w") as out:
    out.write("\n".join(header + rows) + "\n")
