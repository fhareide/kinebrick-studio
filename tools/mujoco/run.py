"""Runs a Kinebrick MJCF export in MuJoCo and writes each body's turn about Z every 1/40 s.

usage: mj_run.py <dir with model.xml and drive.json> <seconds> <out.csv>
"""
import json
import math
import sys

import mujoco

d, seconds, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
model = mujoco.MjModel.from_xml_path(f"{d}/model.xml")
data = mujoco.MjData(model)
drive = json.load(open(f"{d}/drive.json"))
n = drive["bodies"]
ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"b{i}") for i in range(n)]
acts = {}
for j, speeds in drive["joints"].items():
    a = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "d" + j[1:])
    acts[a] = speeds
dt = model.opt.timestep
rows = []
every = round(1 / 40 / dt)
steps = round(seconds / dt)
for s in range(steps):
    t = s * dt
    for a, speeds in acts.items():
        data.ctrl[a] = speeds[min(int(t / drive["dt"]), len(speeds) - 1)]
    mujoco.mj_step(model, data)
    if (s + 1) % every == 0:
        angles = []
        for b in ids:
            if b < 0:
                angles.append("nan")
                continue
            r = data.xmat[b]
            angles.append(f"{math.degrees(math.atan2(r[3], r[0])):.3f}")
        rows.append(f"{(s + 1) * dt:.4f}," + ",".join(angles))
open(out, "w").write("\n".join(rows) + "\n")
print(f"mujoco: {model.nbody - 1} bodies, {model.ngeom} geoms, {steps} steps; contacts now {data.ncon}")
