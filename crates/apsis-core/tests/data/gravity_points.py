"""Shared by gravity_reference_mpmath.py and gravity_reference_orekit.py: the 20 body-fixed points and the four
truncations of tests/gravity.rs. Radii are metres from the geocentre: 6478 km (below LEO) to GEO."""
import math

CASES = [(4, 0), (4, 4), (20, 20), (70, 70)]
# (radius, latitude deg, longitude deg); latitude +-90 is exactly on the pole axis (x = y = 0).
SPEC = [(6578137, 0, 0), (6578137, 90, 0), (6578137, -90, 0), (6878137, 51.6, 37), (6878137, -51.6, -123),
        (6878137, 0, 90), (6878137, 89.9, 10), (7078137, 28.5, -80.6), (7078137, -45, 170), (7378137, 81, -160),
        (7378137, 0, -45), (8378137, 63.4, 120), (12000000, -30, 60), (20000000, 10, -10), (26560000, 55, 0),
        (26560000, -90, 0), (42164137, 0, 75), (42164137, 0, -105), (42164137, 90, 0), (6478137, -89.99, 45)]


def points():
    out = []
    for r, lat, lon in SPEC:
        if abs(lat) == 90:
            out.append((0.0, 0.0, math.copysign(float(r), lat)))
        else:
            la, lo = math.radians(lat), math.radians(lon)
            out.append((r * math.cos(la) * math.cos(lo), r * math.cos(la) * math.sin(lo), r * math.sin(la)))
    return out


def csv_path(here, n, m):
    return f"{here}/gravity_{n}x{m}.csv"
