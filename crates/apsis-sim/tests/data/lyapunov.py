"""Reference data for tests/filter.rs: the covariance of a free orbit with white-acceleration process noise, by RK4.

Run: python lyapunov.py   (numpy; writes lyapunov.csv next to this file)

Orbit: 6878 km at 1.0005 times circular speed (mu 3.986004418e14), inclination 51.6 deg, at +x with the velocity
(0, v cos i, v sin i), Earth-centred inertial axes; acceleration of a point mass and the zonal J2 (1.08262668e-3,
equatorial radius 6378137 m; Vallado 5e eq. 8-29).
Covariance: dP/dt = A P + P A^T + G q G^T, G = [0; I3], q = 1e-8 m^2/s^3, P(0) = diag(1 m, 1 mm/s)^2. A = [0 I; da/dr 0],
da/dr by central differences of the acceleration, step 1 m (truncation (1 / 6.9e6)^2 relative, rounding 1e-9 relative).
The orbit and P are integrated together by classical RK4 at 1 s, to 21600 s.
Rows: the upper triangle of P, row by row, at 300, 6120 and 21600 s, SI, repr of the float.
"""
import os
import numpy as np

MU, J2, RE, Q = 3.986004418e14, 1.08262668e-3, 6378137.0, 1e-8


def accel(r):
    n, z2 = np.linalg.norm(r), r[2] ** 2
    k = -1.5 * J2 * MU * RE**2 / n**5
    f = 5 * z2 / n**2
    return -MU * r / n**3 + k * np.array([r[0] * (1 - f), r[1] * (1 - f), r[2] * (3 - f)])


def deriv(y, p):
    a = np.zeros((6, 6))
    a[:3, 3:] = np.eye(3)
    for j in range(3):
        d = np.zeros(3)
        d[j] = 1.0
        a[3:, j] = (accel(y[:3] + d) - accel(y[:3] - d)) / 2.0
    g = np.zeros((6, 3))
    g[3:] = np.eye(3)
    return np.concatenate([y[3:], accel(y[:3])]), a @ p + p @ a.T + Q * g @ g.T


def step(y, p):
    k1 = deriv(y, p)
    k2 = deriv(y + k1[0] / 2, p + k1[1] / 2)
    k3 = deriv(y + k2[0] / 2, p + k2[1] / 2)
    k4 = deriv(y + k3[0], p + k3[1])
    return (y + (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]) / 6, p + (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]) / 6)


r0, inc = 6.878e6, np.radians(51.6)
v0 = 1.0005 * np.sqrt(MU / r0)
y = np.array([r0, 0.0, 0.0, 0.0, v0 * np.cos(inc), v0 * np.sin(inc)])
p = np.diag([1.0, 1.0, 1.0, 1e-3, 1e-3, 1e-3]) ** 2
rows = []
for t in range(1, 21601):
    y, p = step(y, p)
    if t in (300, 6120, 21600):
        rows.append([float(t)] + [p[i, j] for i in range(6) for j in range(i, 6)])
here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, "lyapunov.csv"), "w") as f:
    f.write("# P(t) of dP/dt = A P + P A^T + G q G^T, q = 1e-8, P(0) = diag(1 m, 1 mm/s)^2, RK4 at 1 s: orbit and A in lyapunov.py\n")
    f.write(f"# tools: numpy {np.__version__}; command: python lyapunov.py\n")
    f.write("t," + ",".join(f"p{i}{j}" for i in range(6) for j in range(i, 6)) + "\n")
    for row in rows:
        f.write(",".join(repr(float(v)) for v in row) + "\n")
