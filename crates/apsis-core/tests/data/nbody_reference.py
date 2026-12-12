"""Reference data for tests/nbody.rs: third-body force and N-body trajectories, independent of Apsis and anise.

Run: python nbody_reference.py   (spiceypy 8.4.0 = CSPICE N0067, mpmath, numpy; writes nbody_force.csv,
nbody_earth.csv, nbody_sun.csv next to this file). Kernels from the pinned dataset cache (ADR 0007).
Bodies come from spkezr(J2000, NONE) in double precision, km times 1e3; GM from the text of gm_de440.tpc.
ADR 0043: an Earth-centred orbit advances in TT, so nbody_earth.csv integrates the state's whole derivative times
dTT/dET = 1 - dE/dET of ET - TT = K sin E, E = M + EB sin M, M = M0 + M1 ET (naif0012.tls DELTET/K, EB, M), in 50 digits, at
the ET of each stage; the rows' t stay ET seconds. The Sun-centred nbody_sun.csv is unchanged, bit for bit.
"""
import glob, hashlib, os, sys
import mpmath as mp
import numpy as np
import spiceypy as sp

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
SPK = glob.glob(CACHE + "c1c7feeab882*/de440s.bsp")[0]
TPC = glob.glob(CACHE + "924ddf4fb9ea*/gm_de440.tpc")[0]
LSK = glob.glob(CACHE + "678e32bdb5a7*/naif0012.tls")[0]
sp.furnsh(SPK)
mp.mp.dps = 50
LD = np.longdouble
AU = 1.495978707e11


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def header(what):
    return (f"# {what}\n# tools: spiceypy {sp.__version__} (CSPICE {sp.tkvrsn('TOOLKIT')}), mpmath {mp.__version__}, "
            f"numpy {np.__version__}; command: python nbody_reference.py\n"
            f"# de440s.bsp sha256 {sha(SPK)}\n# gm_de440.tpc sha256 {sha(TPC)}\n")


def gm(body):
    """GM in m^3/s^2 (mpf) from the printed digits of gm_de440.tpc, km^3/s^2 times 1e9."""
    for line in open(TPC):
        if line.split("=")[0].strip() == f"BODY{body}_GM":
            return mp.mpf(line.split("(")[1].split(")")[0].strip().replace("D", "E")) * 10**9
    raise KeyError(body)


def deltet(key):
    """The numbers of `DELTET/key = x` or `( x y )` in the LSK (mpf), Fortran exponents read."""
    for line in open(LSK):
        if line.split("=")[0].strip() == f"DELTET/{key}":
            return [mp.mpf(x.replace("D", "e")) for x in line.split("=")[1].strip("() \n").split()]
    raise KeyError(key)


(K,), (EB,), (M0, M1) = deltet("K"), deltet("EB"), deltet("M")


def tt_rate(centre, et):
    """dTT/dET of an Earth-centred segment at ET `et` (ADR 0043), else 1, as an extended-precision float."""
    if centre != 399:
        return LD(1)
    m = M0 + M1 * mp.mpf(float(et))
    return LD(str(1 - K * M1 * mp.cos(m + EB * mp.sin(m)) * (1 + EB * mp.cos(m))))


def pos(body, centre, et):
    """Position of body from centre, m, J2000 geometric (double, as CSPICE returns it)."""
    return np.array(sp.spkezr(str(body), float(et), "J2000", "NONE", str(centre))[0][:3]) * 1e3


def fmt(x):
    return repr(float(x))


def unit(v):
    v = np.array(v, dtype=float)
    return v / np.linalg.norm(v)


def third_body_mp(r, s, mu, centre):
    """Extended-precision a = mu ((s - r)/|s - r|^3 - s/|s|^3) from the double inputs taken as exact."""
    r, s = [mp.matrix([mp.mpf(float(c)) for c in v]) for v in (r, s)]
    d = s - r
    a = d / mp.norm(d) ** 3
    if centre != 0:
        a -= s / mp.norm(s) ** 3
    return [mu * c for c in a], mu / mp.norm(s) ** 2


def force_csv():
    leo, geo = 7.0e6 * unit([0.6, -0.5, 0.62]), 4.2164e7 * unit([-0.3, 0.8, 0.5])
    cases = [  # label, centre, body, ET, position of the spacecraft from the centre, m
        ("moon_leo", 399, 301, 802051200.0, leo), ("moon_geo", 399, 301, 300000000.0, geo),
        ("sun_leo", 399, 10, 802051200.0, leo), ("sun_geo", 399, 10, 1200000000.0, geo),
        ("jupiter_1au", 10, 5, 802051200.0, AU * unit([0.2, -0.9, 0.3])),
        ("jupiter_1au_b", 10, 5, 300000000.0, AU * unit([-0.7, 0.1, 0.4])),
        ("ssb_jupiter", 0, 5, 802051200.0, 1.2e11 * unit([0.4, 0.4, -0.2])),
        ("ssb_sun", 0, 10, 1200000000.0, 3.0e8 * unit([-1.0, 0.5, 0.1])),
    ]
    out = header("Third-body acceleration at a spacecraft position r (m) from the frame centre, J2000: a = mu_b "
                 "((s - r)/|s - r|^3 - s/|s|^3), or the direct term only for centre 0; extended precision (50 digits) "
                 "from CSPICE positions s and gm_de440.tpc GM. scale = mu_b/|s|^2 m/s^2, the size of the cancelling terms.")
    out += "label,centre,body,et,rx,ry,rz,ax,ay,az,scale\n"
    for label, centre, body, et, r in cases:
        a, scale = third_body_mp(r, pos(body, centre, et), gm(body), centre)
        out += ",".join([label, str(centre), str(body), fmt(et)] + [fmt(c) for c in r] + [fmt(c) for c in a]
                        + [fmt(scale)]) + "\n"
    open(os.path.join(HERE, "nbody_force.csv"), "w").write(out)


def gauss_legendre(s=4):
    """Nodes c, matrix a, weights b of the s-stage Gauss-Legendre method (order 2s), computed in 50 digits."""
    poly = mp.taylor(lambda x: mp.legendre(s, 2 * x - 1), 0, s)[::-1]
    c = sorted(x.real for x in mp.polyroots(poly, maxsteps=500, extraprec=200))
    def lagrange(t, j):
        return mp.fprod((t - c[m]) / (c[j] - c[m]) for m in range(s) if m != j)
    a = [[LD(str(mp.quad(lambda t: lagrange(t, j), [0, ci]))) for j in range(s)] for ci in c]
    b = [LD(str(mp.quad(lambda t: lagrange(t, j), [0, 1]))) for j in range(s)]
    return np.array([LD(str(x)) for x in c]), np.array(a), np.array(b)


C, A, B = gauss_legendre()


def propagate(y0, mu0, mub, centre, et0, h, nsteps, every):
    """y = [r; v] in m, m/s from `centre` at ET et0 under GM mu0 at the origin and third bodies mub {id: GM}."""
    y = np.array(y0, dtype=LD)

    def acc(r, et):
        a = -LD(mu0) * r / np.sqrt((r * r).sum()) ** 3
        for b, mu in mub.items():
            s = pos(b, centre, et).astype(LD)
            d = s - r
            a += LD(mu) * (d / np.sqrt((d * d).sum()) ** 3 - s / np.sqrt((s * s).sum()) ** 3)
        return a

    out = [y.copy()]
    for n in range(nsteps):
        t = LD(n) * h
        k = np.array([y[3:]] * 4)
        kv = np.array([acc(y[:3], float(et0 + t))] * 4)
        rate = np.array([tt_rate(centre, float(et0 + t + C[i] * h)) for i in range(4)])[:, None]
        for _ in range(60):
            rs = y[:3] + h * (A @ k)
            k_new = rate * (y[3:] + h * (A @ kv))
            kv_new = rate * np.array([acc(rs[i], float(et0 + t + C[i] * h)) for i in range(4)])
            done = max(np.abs(k_new - k).max(), np.abs(kv_new - kv).max() * h) <= 2e-19 * np.abs(y).max()
            k, kv = k_new, kv_new
            if done:
                break
        else:
            raise RuntimeError("stage iteration did not converge")
        y = np.concatenate([y[:3] + h * (B @ k), y[3:] + h * (B @ kv)])
        if (n + 1) % every == 0:
            out.append(y.copy())
    return np.array(out)


def trajectory(name, what, y0, centre, bodies, et0, span, sample, h):
    mu0, mub = float(gm(centre)), {b: float(gm(b)) for b in bodies}
    runs = [propagate(y0, mu0, mub, centre, et0, LD(h / k), int(span * k / h), int(sample * k / h)) for k in (1, 2)]
    err = [float(np.abs(runs[0][:, :3] - runs[1][:, :3]).max()), float(np.abs(runs[0][:, 3:] - runs[1][:, 3:]).max())]
    print(f"{name}: step {h} s vs {h / 2} s, max difference {err[0]:.3e} m, {err[1]:.3e} m/s", file=sys.stderr)
    out = header(f"{what}. Frame centre {centre} J2000, ET {et0}; rows t (s from ET), x y z (m), vx vy vz (m/s), "
                 f"Gauss-Legendre 4 stages order 8 in 80-bit extended precision{', advancing in TT (ADR 0043), naif0012.tls sha256 ' + sha(LSK) if centre == 399 else ''}, step {h / 2} s; step {h} s differs by "
                 f"at most {err[0]:.1e} m and {err[1]:.1e} m/s over the rows.")
    out += "t,x,y,z,vx,vy,vz\n"
    for i, row in enumerate(runs[1]):
        out += ",".join([fmt(i * sample)] + [fmt(x) for x in row]) + "\n"
    open(os.path.join(HERE, name), "w").write(out)


def main():
    force_csv()
    et0, day = 802051200.0, 86400.0
    r, i = 4.2164e7, np.radians(5.0)  # GEO radius, inclined 5 deg to the J2000 equator
    v = np.sqrt(float(gm(399)) / r)
    trajectory("nbody_earth.csv", "Earth-centred GEO-radius orbit under Earth, Sun and Moon point masses, 7 days, "
               "daily rows", [r, 0, 0, 0, v * np.cos(i), v * np.sin(i)], 399, [10, 301], et0, 7 * day, day, 150.0)
    earth = np.array(sp.spkezr("399", et0, "J2000", "NONE", "10")[0]) * 1e3
    rhat = -unit(earth[:3])
    vhat = unit(np.cross(np.cross(earth[:3], earth[3:]), rhat))  # prograde about the orbit normal of Earth
    r = AU
    trajectory("nbody_sun.csv", "Sun-centred state at 1 au opposite Earth under Sun, Earth-Moon barycentre (3), Mars (4) "
               "and Jupiter (5) barycentres, 200 days, 20-day rows",
               list(r * rhat) + list(np.sqrt(float(gm(10)) / r) * vhat), 10, [3, 4, 5], et0, 200 * day, 20 * day, 7200.0)


if __name__ == "__main__":
    main()
