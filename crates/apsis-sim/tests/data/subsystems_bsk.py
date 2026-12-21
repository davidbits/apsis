"""Reference data for tests/subsystems.rs: power and temperature over an orbit with eclipses, from Basilisk (ADR 0050).

Run: python subsystems_bsk.py   (Basilisk 2.12.2 (ISC), numpy 2.4.6, Python 3.14, in a venv under
<scratch>/apsis-T-0265/bsk/venv; writes subsystems_bsk.csv next to this file; kernels from the pinned dataset cache
~/.cache/apsis/, ADR 0007: de440s.bsp, naif0012.tls, pck00011.tpc, gm_de440.tpc).
Models: spacecraft (point-mass Earth, mu of gm_de440.tpc, RK4 at the task step) on ADR 0018's LEO (6878 km circular,
51.6 deg, at the x axis, the Sun along it: beta 0) from ET0 (2025-03-20T00:00:00 UTC); `eclipse` (conical Earth shadow
from SPICE positions, no light time); `simpleSolarPanel` (nodePowerOut = area efficiency S cos shadow, S the 1/d^2
flux); `simplePowerSink` (-150 W); `simpleBattery` (1e6 J of 4e6 J); `sensorThermal` (10 kg at 2000 J/kg/K, 1.5 m^2,
150 W inside, 290 K). Basilisk's sensors integrate by Euler at the task step, so each quantity is run at 0.1 s and 0.05 s
and extrapolated linearly in the step: x = 2 x(0.05) - x(0.1).
Basilisk's constants differ from Apsis's, so inputs are scaled to give Apsis's physics (ADR 0050 "eta 1, flux to L"):
 - the panel's flux at 1 au is 1361.0 W/m^2 (measured), the area is scaled by L / (4 pi au^2) / 1361.0, L = 3.828e26 W;
 - `sensorThermal` absorbs a constant 1366.0 W/m^2 at any distance and radiates with 5.76051e-8 W/m^2/K^4 (both
   constants found in its binary and measured): absorptivity is scaled by S(d0) / 1366.0, d0 the Sun's distance at ET0
   (it varies 1e-4 over the run: 6e-6 K), emissivity by the CODATA 2018 sigma / 5.76051e-8;
 - temperatures are in Celsius in Basilisk (T_0, the output, 273.15 added in the binary): converted here.
The panel and the sensor face the Sun's direction at ET0 + 3000 s (it turns 1.2e-3 rad in 6000 s: 0.6 J, 1e-6 K).
"""
import glob
import hashlib
import os
import re
import numpy as np
from Basilisk.simulation import spacecraft, spiceInterface, eclipse, simpleSolarPanel, simplePowerSink, simpleBattery, sensorThermal
from Basilisk.utilities import SimulationBaseClass, macros, simIncludeGravBody

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.expanduser("~/.cache/apsis/")
AU = 149597870700.0
LUMINOSITY = 3.828e26  # W, apsis_core::radiation::SOLAR_LUMINOSITY
SIGMA = 5.670374419e-8  # CODATA 2018
BSK_FLUX, BSK_THERMAL_FLUX, BSK_SIGMA = 1361.0, 1366.0, 5.76051e-8
END, EVERY = 6000.0, 60.0
LOAD, AREA, SENSOR_AREA, ALPHA, EPS, T0 = 150.0, 0.3, 1.5, 0.3, 0.8, 290.0
HEAT_CAPACITY, CAPACITY, CHARGE0 = 2e4, 4e6, 1e6
LEO = ([6878000.0, 0.0, 0.0], [0.0, 4728.601724414744, 5966.010587791389])


def kernel(prefix, name):
    return glob.glob(f"{CACHE}{prefix}*/{name}")[0]


def run(dt, nhat=(1.0, 0.0, 0.0), scales=(1.0, 1.0)):
    sim = SimulationBaseClass.SimBaseClass()
    sim.CreateNewProcess("p").addTask(sim.CreateNewTask("t", macros.sec2nano(dt)))
    spice = spiceInterface.SpiceInterface()
    spice.ModelTag = "spice"
    for prefix, name in [("c1c7feeab882", "de440s.bsp"), ("678e32bdb5a7", "naif0012.tls"), ("3dff7b1dbeceaa", "pck00011.tpc")]:
        path = kernel(prefix, name)
        assert spice.loadSpiceKernel(os.path.basename(path), os.path.dirname(path) + "/") == 0
    spice.SPICELoaded = True
    spice.addPlanetNames(["earth", "sun"])
    spice.UTCCalInit = "2025 MAR 20 00:00:00.000"
    spice.zeroBase = "earth"
    gm = re.search(r"BODY399_GM\s*=\s*\(\s*([0-9.D+]+)", open(kernel("924ddf4fb9ea", "gm_de440.tpc")).read()).group(1)
    sc = spacecraft.Spacecraft()
    sc.ModelTag = "sc"
    sc.hub.mHub = 10.0
    gravity = simIncludeGravBody.gravBodyFactory()
    earth = gravity.createEarth()
    earth.isCentralBody = True
    earth.mu = float(gm.replace("D", "E")) * 1e9
    gravity.addBodiesTo(sc)
    sc.hub.r_CN_NInit = [[x] for x in LEO[0]]
    sc.hub.v_CN_NInit = [[x] for x in LEO[1]]
    shadow = eclipse.Eclipse()
    shadow.ModelTag = "eclipse"
    shadow.sunInMsg.subscribeTo(spice.planetStateOutMsgs[1])
    shadow.addPlanetToModel(spice.planetStateOutMsgs[0])
    shadow.addSpacecraftToModel(sc.scStateOutMsg)
    panel = simpleSolarPanel.SimpleSolarPanel()
    panel.ModelTag = "panel"
    panel.setPanelParameters(list(nhat), AREA * scales[0], 1.0)
    sink = simplePowerSink.SimplePowerSink()
    sink.ModelTag = "sink"
    sink.powerStatus = 1
    sink.nodePowerOut = -LOAD
    battery = simpleBattery.SimpleBattery()
    battery.ModelTag = "battery"
    battery.storageCapacity, battery.storedCharge_Init = CAPACITY, CHARGE0
    battery.addPowerNodeToModel(panel.nodePowerOutMsg)
    battery.addPowerNodeToModel(sink.nodePowerOutMsg)
    thermal = sensorThermal.SensorThermal()
    thermal.ModelTag = "thermal"
    thermal.nHat_B, thermal.T_0 = list(nhat), T0 - 273.15
    thermal.sensorArea, thermal.sensorAbsorptivity = SENSOR_AREA, ALPHA * scales[1]
    thermal.sensorEmissivity = EPS * SIGMA / BSK_SIGMA
    thermal.sensorMass, thermal.sensorSpecificHeat = 10.0, HEAT_CAPACITY / 10.0
    thermal.sensorPowerDraw = LOAD
    for user in (panel, thermal):
        user.stateInMsg.subscribeTo(sc.scStateOutMsg)
        user.sunInMsg.subscribeTo(spice.planetStateOutMsgs[1])
        user.sunEclipseInMsg.subscribeTo(shadow.eclipseOutMsgs[0])
    every = macros.sec2nano(EVERY)
    records = dict(
        energy=battery.batPowerOutMsg.recorder(every), temperature=thermal.temperatureOutMsg.recorder(every),
        sun=spice.planetStateOutMsgs[1].recorder(every), craft=sc.scStateOutMsg.recorder(every))
    for model in (spice, sc, shadow, panel, sink, battery, thermal, *records.values()):
        sim.AddModelToTask("t", model)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(END))
    sim.ExecuteSimulation()
    return records, spice.J2000ETInit


def main():
    records, et0 = run(1.0)
    sun, craft = records["sun"].PositionVector, records["craft"].r_BN_N
    to_sun = sun[int(3000.0 / EVERY)] - craft[int(3000.0 / EVERY)]
    nhat = to_sun / np.linalg.norm(to_sun)
    scales = (LUMINOSITY / (4 * np.pi * AU**2) / BSK_FLUX, LUMINOSITY / (4 * np.pi * np.linalg.norm(sun[0] - craft[0]) ** 2) / BSK_THERMAL_FLUX)
    coarse, fine = (run(dt, nhat, scales)[0] for dt in (0.1, 0.05))
    pick = lambda r: (r["energy"].storageLevel, r["temperature"].temperature + 273.15)
    (e1, t1), (e2, t2) = pick(coarse), pick(fine)
    digest = hashlib.sha256(open(__file__, "rb").read()).hexdigest()
    with open(os.path.join(HERE, "subsystems_bsk.csv"), "w") as f:
        f.write("# Basilisk power and temperature over ADR 0018's LEO, 6000 s: energy in J, temperature in K, each 2 x(0.05 s) - x(0.1 s) (Euler step extrapolated to 0), rows every 60 s from et0\n")
        f.write(f"# tool: Basilisk 2.12.2 (ISC), numpy {np.__version__}, Euler 0.1 s and 0.05 s; command: python subsystems_bsk.py; generator sha256 {digest}\n")
        f.write(f"# et0 {float(et0)!r}\n")
        f.write("t_s,energy_j,temperature_k\n")
        for k in range(len(e1)):
            f.write(f"{k * EVERY},{float(2 * e2[k] - e1[k])!r},{float(2 * t2[k] - t1[k])!r}\n")


if __name__ == "__main__":
    main()
