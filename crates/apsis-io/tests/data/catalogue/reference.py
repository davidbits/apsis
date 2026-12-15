"""Prints the TEME state at the element epoch of a CelesTrak GP JSON reply, from python-sgp4 2.27.

Usage: python reference.py <25544.json>   (python-sgp4 2.27 in a venv)
Output: r_m and v_m_s, the reference of tests/catalogue.rs (ADR 0047).
"""
import json
import sys

from sgp4 import omm
from sgp4.api import Satrec

fields = json.load(open(sys.argv[1]))[0]
sat = Satrec()
omm.initialize(sat, fields)
err, r, v = sat.sgp4(sat.jdsatepoch, sat.jdsatepochF)
assert err == 0
print("r_m", *[f"{x * 1e3:.6f}" for x in r])
print("v_m_s", *[f"{x * 1e3:.9f}" for x in v])
