"""Reference for tests/filter.rs (ADR 0045), independent of Apsis: the information-form EKF update and the two-way range.

Run: python filter_linear.py   (mpmath 1.4.1 only, 40 digits; writes filter_linear.csv next to this file).
Update: P+ = (P^-1 + H^T R^-1 H)^-1, x+ = x + P+ H^T R^-1 nu, nis = nu^T (H P H^T + R)^-1 nu, nu = z - h(x). The prior is
estimate.rs's tridiagonal (4 on the diagonal, 1 beside it) times 1e6, so that sqrt(P_ii) = 2e3 exceeds the rounding of an
Earth-radius coordinate (4.7e-10 m below 4.2e6 m). Fix: h = r, H = [I 0]. Range: h and H are the ADR's light-time model
with its three fixed-point steps each from 0 (what the tests' `range` is specified to compute); the converged solution
(200 steps, geometries below) is the reference of `range` itself, and H there is the central difference of the converged
h (step 1e-3 m, 1e-3 m/s: truncation about 1e-17 relative, 40-digit rounding far below).
Light time: downleg c tau_d = |r - v tau_d - s|; bounce r_b = r - v tau_d; upleg c tau_u = |r_b - s + w (tau_d + tau_u)|
(the station moves back from its state at reception); h = c (tau_d + tau_u) / 2; H = [g, -tau_d g], g the mean of the unit
vectors of the two legs (station to spacecraft). Rows: key,numbers (matrices by rows).
"""
import os
import mpmath as mp

HERE = os.path.dirname(os.path.abspath(__file__))
mp.mp.dps = 40
C = mp.mpf(299792458)
OMEGA = 7.2921159e-5  # rad/s about z: a station's w in the geometries below is OMEGA x s plus its own motion
P = [[1e6 * [4, 1, 0][min(abs(i - j), 2)] for j in range(6)] for i in range(6)]


def vec(*a):
    return mp.matrix([mp.mpf(x) for x in a])


def norm(a):
    return mp.sqrt(sum(x * x for x in a))


def lightpath(y, st, steps):
    r, v, s, w = y[:3], y[3:], st[:3], st[3:]
    td = tu = mp.mpf(0)
    for _ in range(steps):
        td = norm(r - v * td - s) / C
    rb = r - v * td
    for _ in range(steps):
        tu = norm(rb - s + w * (td + tu)) / C
    ud, uu = r - v * td - s, rb - s + w * (td + tu)
    g = ud / norm(ud) / 2 + uu / norm(uu) / 2
    return C * (td + tu) / 2, [*g, *(-td * g)]


def h_of(y, st, steps=200):
    return lightpath(y, st, steps)[0]


def difference(y, st):
    out = []
    for k in range(6):
        e = mp.matrix(6, 1)
        e[k] = mp.mpf("1e-3")
        out.append((h_of(y + e, st) - h_of(y - e, st)) / (2 * e[k]))
    return out


def station(lat, lon, alt, moving=(0, 0, 0)):
    """[s; w] and the up, east, north unit vectors, on a spherical Earth of radius 6378137 + alt, inertial axes at reception."""
    la, lo = mp.radians(lat), mp.radians(lon)
    up = [mp.cos(la) * mp.cos(lo), mp.cos(la) * mp.sin(lo), mp.sin(la)]
    east = [-mp.sin(lo), mp.cos(lo), 0]
    north = [-mp.sin(la) * mp.cos(lo), -mp.sin(la) * mp.sin(lo), mp.cos(la)]
    s = [(6378137.0 + alt) * u for u in up]
    return [*s, -OMEGA * s[1] + moving[0], OMEGA * s[0] + moving[1], moving[2]], (up, east, north)


def sighted(st, frame, elevation, azimuth, rho, v):
    """A spacecraft rho m from the station at the given elevation and azimuth (from north towards east), deg, moving at v."""
    up, east, north = frame
    el, az = mp.radians(elevation), mp.radians(azimuth)
    d = [mp.sin(el) * up[i] + mp.cos(el) * (mp.cos(az) * north[i] + mp.sin(az) * east[i]) for i in range(3)]
    return vec(*[float(st[i] + rho * d[i]) for i in range(3)], *v), d


def update(x, p, hmat, z, h, sigma2):
    """Information form, returns (x+, P+, nis); R = sigma2 I of the measurement's dimension."""
    hm, pm = mp.matrix(hmat), mp.matrix(p)
    nu = mp.matrix(z) - mp.matrix(h)
    info = pm**-1 + hm.T * hm / sigma2
    pp = info**-1
    xp = mp.matrix(x) + pp * hm.T * nu / sigma2
    s = hm * pm * hm.T + mp.eye(len(z)) * sigma2
    return xp, pp, (nu.T * s**-1 * nu)[0]


def put(f, key, values):
    f.write(key + "," + ",".join(repr(float(v)) for v in values) + "\n")


def flat(m):
    return [m[i, j] for i in range(m.rows) for j in range(m.cols)]


with open(os.path.join(HERE, "filter_linear.csv"), "w") as f:
    f.write("# Reference for tests/filter.rs: information-form EKF updates and converged two-way range, 40-digit mpmath.\n")
    f.write("# tools: mpmath 1.4.1, command: python filter_linear.py; no external data, nothing fetched.\n")
    # Fix: sigma 10 m, innovation (1500, -900, 700) m.
    x = [3.0e6, 2.5e6, -3.2e6, -2400.0, 4100.0, 6000.0]
    z = [x[0] + 1500.0, x[1] - 900.0, x[2] + 700.0]
    xp, pp, nis = update(x, P, [[int(i == j) for j in range(6)] for i in range(3)], z, x[:3], 100)
    for k, v in [("fix.x", x), ("fix.z", z), ("fix.xp", xp), ("fix.pp", flat(pp)), ("fix.nis", [nis])]:
        put(f, k, v)
    put(f, "p", [v for row in P for v in row])
    # Range from Turin (45 N, 7.5 E, 300 m) to a spacecraft 1.5e6 m away at 30 deg elevation, sigma 5 m, nu = 700 m.
    st, frame = station(45.0, 7.5, 300.0)
    ym, _ = sighted(st, frame, 30.0, 100.0, 1.5e6, (-4200.0, 5600.0, 2700.0))
    y = [float(a) for a in ym]
    h, hrow = lightpath(ym, vec(*st), 3)
    zr = float(h) + 700.0
    xp, pp, nis = update(y, P, [hrow], [zr], [h], 25)
    for k, v in [("rng.x", y), ("rng.station", st), ("rng.z", [zr]), ("rng.xp", xp), ("rng.pp", flat(pp)), ("rng.nis", [nis])]:
        put(f, k, v)
    # Geometries of `range`: y, station, converged h, H by central differences of it.
    geo_st, geo_frame = station(0.0, 36.9, 0.0)
    leo = lambda s, fr: sighted(s, fr, 30.0, 100.0, 1.5e6, (-4200.0, 5600.0, 2700.0))[0]
    moving, moving_frame = station(45.0, 7.5, 10000.0, (250.0, -100.0, 30.0))
    _, d = sighted(st, frame, 45.0, 10.0, 1e6, (0, 0, 0))
    geometries = {
        "leo": (leo(st, frame), st),
        "geo": (vec(4.2164e7 * mp.cos(mp.radians(60)), 4.2164e7 * mp.sin(mp.radians(60)), 0, -3074.7 * mp.sin(mp.radians(60)), 3074.7 * mp.cos(mp.radians(60)), 0), geo_st),
        "zenith": (sighted(st, frame, 90.0, 0.0, 5e5, (-4000.0, 5000.0, 4000.0))[0], st),
        "horizon": (sighted(st, frame, 0.0, 270.0, 2.5e6, (3000.0, 4000.0, 5000.0))[0], st),
        "moving": (leo(moving, moving_frame), moving),
        "receding": (sighted(st, frame, 45.0, 10.0, 1e6, tuple(7000.0 * a for a in d))[0], st),
    }
    for name, (gy, gs) in geometries.items():
        put(f, f"geo.{name}", [*gy, *gs, h_of(gy, vec(*gs)), *difference(gy, vec(*gs))])
