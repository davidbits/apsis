"""Reference data for tests/summary.rs (ADR 0039): the statistics of a Monte Carlo campaign, independent of the Rust.

Run (Python 3.14.10, numpy 2.5.5, mpmath 1.4.1, in a venv with only those two):

    python crates/apsis-sim/tests/data/summary_reference.py

writes summary_outcomes.csv and summary_expected.csv beside this file, byte for byte the same each run.

Outcomes: n = 1000 branches from numpy.random.default_rng(2026), 3 inputs (standard normals z0, z1, z2) and 16 outputs:
2 spacecraft x (x, y, z, vx, vy, vz, propellant), then 2 event columns. Every spacecraft output is
base + scale (a0 z0 + a1 z1 + a2 z2 + 0.1 e) with a = (0.9, 0.1, -0.5) up to a per-column sign on a0 and e standard
normal, so r with the inputs is about +-0.87, +-0.10, -+0.48. Positions are near 7e6 m with a spread of 3 m, so an
unshifted or single-precision sum fails. Event 0 is a time near 3000 s, NaN in a random 30 % of the rows; event 1 is
NaN in every row. Values are written with repr, so every double reads back exactly.

Expected values are computed with mpmath at 40 digits over the non-NaN rows of each column and rounded once to a double:
mean, sd (ddof=1), quantile type 7 (numpy.quantile's default), Pearson r with each input, cov (ddof=1) of each
spacecraft's six state columns, the Wilson 95 % interval from ADR 0039's formula with z = 1.959963985. numpy 2.5.5 on
numpy.longdouble (80-bit) computes mean, std, quantile, corrcoef and cov too and the script fails unless it agrees with
mpmath to 1e-14 relative (to the largest |covariance| for cov), which is why mpmath's values are the ones written.
NaN is written as NaN: no value (mean and quantiles of no values, sd of fewer than two, r with a constant column).
"""
import pathlib
import platform

import mpmath as mp
import numpy as np

mp.mp.dps = 40
N, SEED, Z = 1000, 2026, mp.mpf("1.959963985")
P = [0, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99, 1]
HERE = pathlib.Path(__file__).parent
TOOLS = f"Python {platform.python_version()}, numpy {np.__version__}, mpmath {mp.__version__}"
COMMAND = "python crates/apsis-sim/tests/data/summary_reference.py"
NAN = float("nan")


def outcomes():
    rng = np.random.default_rng(SEED)
    z = rng.standard_normal((N, 3))
    cols = []
    for i, (base, scale) in enumerate([(7e6, 3.0), (7e6 + 2e5, 3.0), (7e6 - 3e5, 4.0), (7.5e3, 0.004), (-1.2e3, 0.004),
                                        (3.0e2, 0.005), (50.0, 0.5)] * 2):
        s = -1.0 if i % 3 == 2 else 1.0
        e = rng.standard_normal(N)
        cols.append(base + scale * (s * 0.9 * z[:, 0] + 0.1 * z[:, 1] - 0.5 * z[:, 2] + s * 0.1 * e))
    ev = 3000.0 + 400.0 * (0.9 * z[:, 0] + 0.1 * z[:, 1] - 0.5 * z[:, 2]) + 40.0 * rng.standard_normal(N)
    ev[rng.random(N) < 0.3] = NAN
    return z, np.column_stack(cols + [ev, np.full(N, NAN)])


def num(x):
    return "NaN" if x != x else repr(float(x))


def quantile(v, p):
    """Type 7 of the sorted v: h = (len - 1) p, linear between the neighbours; p = 1 is the maximum."""
    h = (len(v) - 1) * mp.mpf(p)
    lo = min(int(mp.floor(h)), len(v) - 2)
    return v[lo] + (h - lo) * (v[lo + 1] - v[lo])


def mean(v):
    return mp.fsum(v) / len(v)


def cov(a, b):
    ma, mb = mean(a), mean(b)
    return mp.fsum((x - ma) * (y - mb) for x, y in zip(a, b)) / (len(a) - 1)


def column(x, z):
    """valid, mean, sd, 9 quantiles, fraction, low, high and r per input of one output column."""
    idx = [k for k in range(N) if not np.isnan(x[k])]
    v = [mp.mpf(float(x[k])) for k in idx]
    f = mp.mpf(len(v)) / N
    half = Z * mp.sqrt(f * (1 - f) / N + Z * Z / (4 * N * N))
    wilson = [float(f)] + [float((f + Z * Z / (2 * N) + s * half) / (1 + Z * Z / N)) for s in (-1, 1)]
    if len(v) < 2:
        return [len(v), float(v[0]) if v else NAN] + [NAN] * 10 + wilson + [NAN] * 3
    zs = [[mp.mpf(float(z[k, j])) for k in idx] for j in range(3)]
    sd = mp.sqrt(cov(v, v))
    r = [float(cov(v, zj) / (sd * mp.sqrt(cov(zj, zj)))) for zj in zs]
    s = sorted(v)
    return [len(v), float(mean(v)), float(sd)] + [float(quantile(s, p)) for p in P] + wilson + r


def check_numpy(x, z, row):
    """numpy on longdouble must agree with mpmath to 1e-14."""
    ld = np.longdouble
    ok = ~np.isnan(x)
    v = x[ok].astype(ld)
    if not len(v):
        return
    checks = [(np.mean(v), row[1])]
    if len(v) > 1:
        checks += [(np.std(v, ddof=1), row[2])]
        checks += [(np.quantile(v, p), row[3 + i]) for i, p in enumerate(P)]
        checks += [(np.corrcoef(v, z[ok, j].astype(ld))[0, 1], row[15 + j]) for j in range(3)]
    for got, want in checks:
        assert abs(float(got) - want) <= 1e-14 * max(abs(want), 1e-300), (got, want)


def main():
    z, out = outcomes()
    head = f"# {TOOLS}; command: {COMMAND}; numpy.random.default_rng({SEED}), n = {N}\n"
    names = [f"s{i}.{c}" for i in range(2) for c in ("x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "propellant_kg")]
    names += ["event0.first_s", "event1.first_s"]
    with open(HERE / "summary_outcomes.csv", "w", newline="\n") as f:
        f.write("# Outcomes of a synthetic campaign: inputs z0..z2, then 2 spacecraft x 7 outputs, then 2 event columns; NaN: no event\n" + head)
        f.write(",".join(["z0", "z1", "z2"] + names) + "\n")
        for k in range(N):
            f.write(",".join(num(v) for v in [*z[k], *out[k]]) + "\n")
    with open(HERE / "summary_expected.csv", "w", newline="\n") as f:
        f.write("# Expected statistics of summary_outcomes.csv: mpmath 40 digits, rounded to a double; numpy longdouble agrees to 1e-14\n" + head)
        f.write("# column rows: output index, valid, mean, sd, q0..q1 (type 7), fraction, wilson_low, wilson_high, r with z0..z2;"
                " covariance rows: spacecraft, i, j, cov (ddof=1)\n")
        f.write("column,index,valid,mean,sd,q0,q0.01,q0.05,q0.25,q0.5,q0.75,q0.95,q0.99,q1,fraction,fraction_low,fraction_high,r_z0,r_z1,r_z2\n")
        for c in range(out.shape[1]):
            row = column(out[:, c], z)
            check_numpy(out[:, c], z, row)
            f.write(f"{names[c]},{c}," + ",".join(str(row[0]) if i == 0 else num(w) for i, w in enumerate(row)) + "\n")
        f.write("covariance,spacecraft,i,j,value\n")
        for s in range(2):
            cols = [[mp.mpf(float(v)) for v in out[:, 7 * s + i]] for i in range(6)]
            c = np.cov(out[:, 7 * s:7 * s + 6].astype(np.longdouble), rowvar=False, ddof=1)
            scale = float(np.abs(c).max())
            for i in range(6):
                for j in range(6):
                    value = cov(cols[i], cols[j])
                    assert abs(float(c[i, j]) - float(value)) <= 1e-14 * scale
                    f.write(f"covariance,{s},{i},{j},{num(value)}\n")


main()
