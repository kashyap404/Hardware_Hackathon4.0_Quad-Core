#!/usr/bin/env python3
"""
HH4 V6 Pro Adaptive Cartesian Gripper — MuJoCo Physics & Friction Demo
Run:
    python3 spawn_mujoco.py
"""
import time
import mujoco
import mujoco.viewer

model = mujoco.MjModel.from_xml_path("hh4_adaptive_gripper_v6_pro.xml")
data = mujoco.MjData(model)

with mujoco.viewer.launch_passive(model, data) as viewer:
    t0 = time.time()
    while viewer.is_running():
        t = (time.time() - t0) % 10.0
        if t < 2.0:
            # 1. Open wide (76 mm) & lower fingers around 48 mm block
            data.ctrl[0] = 0.0
            data.ctrl[1] = -0.015
            data.ctrl[2] = -0.015
        elif t < 4.5:
            # 2. Clamp block (high-friction rubber pads engage)
            data.ctrl[0] = 1.45
            data.ctrl[1] = -0.015
            data.ctrl[2] = -0.015
        elif t < 6.5:
            # 3. Lift block vertically in-hand using Z1+Z2 slides (tests friction!)
            data.ctrl[0] = 1.45
            data.ctrl[1] = 0.015
            data.ctrl[2] = 0.015
        elif t < 8.5:
            # 4. In-hand Cartesian twist (Z1 up, Z2 down)
            data.ctrl[0] = 1.45
            data.ctrl[1] = 0.018
            data.ctrl[2] = -0.012
        else:
            # 5. Open & release
            data.ctrl[0] = 0.0
            data.ctrl[1] = 0.0
            data.ctrl[2] = 0.0

        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(0.001)
