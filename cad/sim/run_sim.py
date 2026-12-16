#!/usr/bin/env python3
"""Zero-gap 3-jaw gripper v6 - MuJoCo demo. Run from this folder:  python3 run_sim.py
Cycles: open -> close to zero gap -> lift -> lower -> open. Add your own test object to the XML if needed."""
import time, mujoco, mujoco.viewer
m = mujoco.MjModel.from_xml_path("gripper_v6.xml"); d = mujoco.MjData(m)
def cmd(t):
    t %= 8.0
    if t < 1.5: return 0.0, 0.0, "OPEN  (76 mm)"
    if t < 3.5: return 2.0, 0.0, "CLOSE (0 mm)"
    if t < 5.5: return 2.0, 0.06, "LIFT"
    if t < 6.5: return 2.0, 0.0, "LOWER"
    return 0.0, 0.0, "RELEASE"
with mujoco.viewer.launch_passive(m, d) as v:
    t0 = time.time(); last = 0
    while v.is_running():
        c0, c1, ph = cmd(time.time() - t0); d.ctrl[:] = (c0, c1)
        mujoco.mj_step(m, d); v.sync()
        if time.time() - last > 0.5:
            s = d.sensordata
            print(f"[{ph:14s}] cam={s[4]:.2f} rad  aperture={76-2*19*s[4]:5.1f} mm  CS1={s[0]:.2f} CS2={s[1]:.2f} CS3={s[2]:.2f} N  torque={s[3]:+.2f} Nm")
            last = time.time()
        time.sleep(0.001)
