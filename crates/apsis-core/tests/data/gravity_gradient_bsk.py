"""Reference data for tests/attitude.rs: a tumbling craft under the gravity gradient, from Basilisk (ADR 0049, case 5).

Run: python gravity_gradient_bsk.py   (Basilisk 2.12.2 (ISC), numpy 2.4.6, Python 3.14, in a venv under
<scratch>/apsis-T-0265/bsk; writes gravity_gradient_bsk.csv next to this file).
Spacecraft hub 750 kg, I = diag(100, 150, 200) kg m^2 about the centre of mass, Earth point mass mu = 3.986004418e14
(no harmonics), GravityGradientEffector, RK4 at 0.05 s (Basilisk's default integrator). r = 6878 km along x, speed
1.005 circular along (0, cos i, sin i), i = 51.6 deg; sigma_BN = 0, omega_BN_B = 1 deg/s along (1, 1, 1) / sqrt 3.
Rows hourly over 24 h: r_N, omega_B and [BN] (row-major). Basilisk's seconds are TT (ADR 0043), so each row also
holds t_et, the ET offset from EPOCH_ET (the epoch of the test) with that TT elapsed, from TT - ET = -K sin E,
E = M + EB sin M, M = MA0 + MA1 ET (naif0012.tls DELTET/K, EB, M, as burn_reference.py).
"""
import hashlib
import math
import os
import numpy as np
from Basilisk.simulation import spacecraft, GravityGradientEffector
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeGravBody, RigidBodyKinematics as rbk

HERE = os.path.dirname(os.path.abspath(__file__))
MU = 3.986004418e14
EPOCH_ET = 1e8
K, EB, MA0, MA1 = 1.657e-3, 1.671e-2, 6.239996, 1.99096871e-7


def et_minus_tt(et):
    m = MA0 + MA1 * et
    return K * math.sin(m + EB * math.sin(m))


def et_offset(tt):
    t = tt
    for _ in range(4):  # a contraction of rate 3e-10
        t = tt + et_minus_tt(EPOCH_ET + t) - et_minus_tt(EPOCH_ET)
    return t


def rows():
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("p").addTask(sim.CreateNewTask("t", macros.sec2nano(0.05)))
    sc = spacecraft.Spacecraft()
    sc.ModelTag = "sc"
    sc.hub.mHub = 750.0
    sc.hub.r_BcB_B = [[0.0], [0.0], [0.0]]
    sc.hub.IHubPntBc_B = [[100.0, 0, 0], [0, 150.0, 0], [0, 0, 200.0]]
    grav = simIncludeGravBody.gravBodyFactory()
    earth = grav.createEarth()
    earth.isCentralBody = True
    earth.mu = MU
    grav.addBodiesTo(sc)
    gg = GravityGradientEffector.GravityGradientEffector()
    gg.ModelTag = "gg"
    gg.addPlanetName(earth.planetName)
    sc.addDynamicEffector(gg)
    r, inc = 6878e3, np.radians(51.6)
    v = np.sqrt(MU / r) * 1.005
    sc.hub.r_CN_NInit = [[r], [0.0], [0.0]]
    sc.hub.v_CN_NInit = [[0.0], [v * np.cos(inc)], [v * np.sin(inc)]]
    sc.hub.sigma_BNInit = [[0.0], [0.0], [0.0]]
    sc.hub.omega_BN_BInit = (np.radians(1.0) * np.ones(3) / np.sqrt(3.0)).reshape(3, 1).tolist()
    sim.AddModelToTask("t", sc)
    sim.AddModelToTask("t", gg)
    rec = sc.scStateOutMsg.recorder(macros.sec2nano(3600.0))
    sim.AddModelToTask("t", rec)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(86400.0))
    sim.ExecuteSimulation()
    for k, t in enumerate(rec.times()):
        tt = t * 1e-9
        c = rbk.MRP2C(rec.sigma_BN[k])
        yield [tt, et_offset(tt), *rec.r_BN_N[k], *rec.omega_BN_B[k], *np.ravel(c)]


def main():
    sha = hashlib.sha256(open(__file__, "rb").read()).hexdigest()
    names = ["t_tt", "t_et", "rx", "ry", "rz", "wx", "wy", "wz"] + [f"c{i}{j}" for i in range(3) for j in range(3)]
    lines = [
        "# Basilisk tumble under the gravity gradient: r_N in m, omega_B in rad/s, [BN] row-major; t_tt Basilisk's seconds taken as TT, t_et the ET offset from the test's epoch (ADR 0043)",
        f"# tool: Basilisk 2.12.2 (ISC), numpy {np.__version__}, RK4 0.05 s; command: python gravity_gradient_bsk.py; generator sha256 {sha}",
        ",".join(names),
    ]
    lines += [",".join(repr(float(x)) for x in row) for row in rows()]
    open(f"{HERE}/gravity_gradient_bsk.csv", "w").write("\n".join(lines) + "\n")


main()
