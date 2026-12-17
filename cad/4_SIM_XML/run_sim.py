#!/usr/bin/env python3
"""Zero-gap 3-jaw gripper v11 - MuJoCo demo. Run from this folder:
   python3 run_sim.py          viewer: open -> close on the 40 mm test cylinder -> lift -> lower -> release
   python3 run_sim.py --test   headless check (no window), prints pass/fail"""
import sys, time, mujoco
m = mujoco.MjModel.from_xml_path("gripper_v11.xml"); d = mujoco.MjData(m)
def cmd(t):
    t %= 9.0
    if t < 1.5: return 0.0, 0.0, "OPEN  (76 mm)"
    if t < 3.5: return 2.0, 0.0, "CLOSE"
    if t < 5.5: return 2.0, 0.06, "LIFT"
    if t < 7.0: return 2.0, 0.0, "LOWER"
    return 0.0, 0.0, "RELEASE"
def status(ph):
    s = d.sensordata
    return (f"[{ph:14s}] cam={s[4]:.2f} rad  CS1={s[0]:.1f} CS2={s[1]:.1f} CS3={s[2]:.1f} N  torque={s[3]:+.2f} Nm  "
            f"object z={1000*d.body('test_object').xpos[2]:.1f} mm")
if "--test" in sys.argv:
    t = 0.0; peak = 0.0
    while t < 9.0:
        d.ctrl[:] = cmd(t)[:2]; mujoco.mj_step(m, d); t += m.opt.timestep
        if 3.5 < t < 5.5: peak = max(peak, d.body('test_object').xpos[2])
        if abs(t % 1.0) < m.opt.timestep: print(status(cmd(t)[2]))
    lifted = 1000*(peak - 0.025)
    print(f"object lifted {lifted:.1f} mm -> {'PASS' if lifted > 40 else 'FAIL'}"); sys.exit(0)
import mujoco.viewer
with mujoco.viewer.launch_passive(m, d) as v:
    t0 = time.time(); last = 0
    while v.is_running():
        c0, c1, ph = cmd(time.time() - t0); d.ctrl[:] = (c0, c1)
        mujoco.mj_step(m, d); v.sync()
        if time.time() - last > 0.5: print(status(ph)); last = time.time()
        time.sleep(0.001)
