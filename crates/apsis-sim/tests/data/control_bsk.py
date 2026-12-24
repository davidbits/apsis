"""Reference for tests/control.rs, `regulated_wheels_match_basilisk`: three wheels under the regulator, from Basilisk
(ADR 0053, "Amendment: the loop", item 4).

Run: <scratch>/apsis-T-0265/bsk/venv/bin/python control_bsk.py [dynamics step, s; 0.01]   (Basilisk 2.12.2 (ISC),
numpy 2.4.6, Python 3.14; writes control_bsk.csv next to this file, another step control_bsk_<step>.csv).

Models: `spacecraft` (750 kg, inertia I, RK4 at the dynamics step) about a point-mass Earth of mu 3.986004418e14 with
`GravityGradientEffector`; `reactionWheelStateEffector` with three balanced frictionless wheels on body x, y, z (the hub
inertia includes their spin inertia). No kernel and no time scale: Basilisk's time is the run's ET from its start.
The flight software is this file's own `SysModel`, ADR 0053's law and wheel allocation in Python, run every 0.5 s
after the dynamics of that instant; its torque holds until the next sample. So the reference checks the dynamics, the
hold and the order at a sample, not the law (`apsis-core/tests/control_law.rs` checks that by hand).
The orbit, the target (the RTN axes) and the start (30 deg about (1, 1, 1) from them, at rest, wheels at h / Js) are
the amendment's. Columns: seconds from the start; body rate, rad/s; wheel speeds, rad/s; [BN] (frame to body) by rows.
"""
import hashlib
import math
import os
import sys

import numpy as np
from Basilisk.architecture import messaging, sysModel
from Basilisk.simulation import GravityGradientEffector, reactionWheelStateEffector, spacecraft
from Basilisk.utilities import RigidBodyKinematics as rbk
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeGravBody, simIncludeRW

HERE = os.path.dirname(os.path.abspath(__file__))
MU = 3.986004418e14
I = np.array([[100.0, 3.0, -2.0], [3.0, 150.0, 4.0], [-2.0, 4.0, 200.0]])
JS, UMAX, WMAX, T, WN, ZETA = 0.05, 0.1, 628.0, 0.5, 0.05, 0.7
JP = I - JS * np.eye(3)
H0 = (5.0, -2.5, 2.5)
END, EVERY = 3000.0, 50.0


def rtn(r, v):
    """[RN]: the radial, transverse and normal unit vectors by rows."""
    n = np.cross(r, v)
    radial, normal = r / np.linalg.norm(r), n / np.linalg.norm(n)
    return np.array([radial, np.cross(normal, radial), normal])


class Law(sysModel.SysModel):
    def __init__(self, sc, rw):
        super().__init__()
        self.sc = sc.scStateOutMsg.addSubscriber()
        self.rw = rw.rwSpeedOutMsg.addSubscriber()
        self.out = messaging.ArrayMotorTorqueMsg()
        self.at_limit = 0

    def Reset(self, now):
        self.UpdateState(now)

    def UpdateState(self, now):
        s = self.sc()
        w, r, v = np.array(s.omega_BN_B), np.array(s.r_BN_N), np.array(s.v_BN_N)
        om, bn = np.array(self.rw().wheelSpeeds[:3]), rbk.MRP2C(s.sigma_BN)
        sg = np.array(rbk.C2MRP(bn @ rtn(r, v).T))
        dq = 2 * sg / (1 + sg @ sg) * (1 if sg @ sg <= 1 else -1)  # vector part, scalar part >= 0
        wo = np.cross(r, v) / (r @ r)
        wr, ar = bn @ wo, bn @ (-2 * (r @ v) / (r @ r) * wo)
        h = JS * (om + w)  # g . w is the body rate on the wheel's axis
        tau = (-2 * WN**2 * JP @ dq - 2 * ZETA * WN * JP @ (w - wr) + np.cross(w, JP @ w + h)
               + JP @ (ar - np.cross(w, wr)))
        u = np.clip(-tau, -UMAX, UMAX)
        self.at_limit += bool(np.any(np.abs(u) == UMAX))
        u = np.minimum(np.maximum(u, np.minimum(0, -WMAX - om) * JS / T), np.maximum(0, WMAX - om) * JS / T)
        m = messaging.ArrayMotorTorqueMsgPayload()
        m.motorTorque = u.tolist()
        self.out.write(m, now, self.moduleID)


def run(step):
    sim = SimulationBaseClass.SimBaseClass()
    process = sim.CreateNewProcess("p")
    process.addTask(sim.CreateNewTask("dyn", macros.sec2nano(step)), 10)
    process.addTask(sim.CreateNewTask("fsw", macros.sec2nano(T)), 1)
    sc = spacecraft.Spacecraft()
    sc.ModelTag = "sc"
    sc.hub.mHub = 750.0
    sc.hub.r_BcB_B = [[0.0]] * 3
    sc.hub.IHubPntBc_B = I.tolist()
    grav = simIncludeGravBody.gravBodyFactory()
    earth = grav.createEarth()
    earth.isCentralBody = True
    earth.mu = MU
    grav.addBodiesTo(sc)
    gg = GravityGradientEffector.GravityGradientEffector()
    gg.ModelTag = "gg"
    gg.addPlanetName(earth.planetName)
    sc.addDynamicEffector(gg)
    wheels = simIncludeRW.rwFactory()
    for axis, h in zip(np.eye(3), H0):
        wheels.create("custom", axis.tolist(), Omega=h / JS / macros.RPM, Js=JS, u_max=1e3, Omega_max=1e6,
                      RWModel=messaging.BalancedWheels, useRWfriction=False)
    rw = reactionWheelStateEffector.ReactionWheelStateEffector()
    wheels.addToSpacecraft("rw", rw, sc)
    radius, inc = 6878e3, math.radians(51.6)
    speed = math.sqrt(MU / radius) * 1.005
    r, v = np.array([radius, 0, 0]), np.array([0, speed * math.cos(inc), speed * math.sin(inc)])
    sc.hub.r_CN_NInit = r.reshape(3, 1).tolist()
    sc.hub.v_CN_NInit = v.reshape(3, 1).tolist()
    bn = rbk.PRV2C(math.radians(30) * np.ones(3) / math.sqrt(3)) @ rtn(r, v)
    sc.hub.sigma_BNInit = np.array(rbk.C2MRP(bn)).reshape(3, 1).tolist()
    sc.hub.omega_BN_BInit = [[0.0]] * 3
    law = Law(sc, rw)
    law.ModelTag = "law"
    rw.rwMotorCmdInMsg.subscribeTo(law.out)
    sim.AddModelToTask("dyn", rw, 30)
    sim.AddModelToTask("dyn", gg, 20)
    sim.AddModelToTask("dyn", sc, 10)
    sim.AddModelToTask("fsw", law)
    states = sc.scStateOutMsg.recorder(macros.sec2nano(EVERY))
    speeds = rw.rwSpeedOutMsg.recorder(macros.sec2nano(EVERY))
    sim.AddModelToTask("dyn", states, 1)
    sim.AddModelToTask("dyn", speeds, 1)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(END))
    sim.ExecuteSimulation()
    rows = [[t * 1e-9, *states.omega_BN_B[k], *speeds.wheelSpeeds[k][:3], *np.ravel(rbk.MRP2C(states.sigma_BN[k]))]
            for k, t in enumerate(states.times())]
    return rows, law.at_limit


def main():
    step = float(sys.argv[1]) if len(sys.argv) > 1 else 0.01
    rows, at_limit = run(step)
    with open(__file__, "rb") as source:
        digest = hashlib.sha256(source.read()).hexdigest()
    name = "control_bsk.csv" if step == 0.01 else f"control_bsk_{step}.csv"
    with open(os.path.join(HERE, name), "w") as f:
        f.write(f"# Basilisk: three wheels holding the RTN axes over {END:g} s, a row each {EVERY:g} s (ADR 0053)\n")
        f.write(f"# tool: Basilisk 2.12.2 (ISC), numpy {np.__version__}, RK4 {step:g} s; command: python control_bsk.py; "
                f"written for T-0393, 2026-12-24; generator sha256 {digest}\n")
        f.write("t_s,wx,wy,wz,o1,o2,o3," + ",".join(f"c{i}{j}" for i in range(3) for j in range(3)) + "\n")
        for row in rows:
            f.write(",".join(repr(float(x)) for x in row) + "\n")
    print(f"{name}: {len(rows)} rows, {at_limit} samples at the torque limit")


main()
