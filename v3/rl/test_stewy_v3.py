"""Checks the Python port against the browser sim's JavaScript (fixtures.json from export.mjs),
then runs the physics. python v3/rl/test_stewy_v3.py   (needs numpy and mujoco)"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stewy_v3 as S  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FX = json.load(open(os.path.join(HERE, "fixtures.json")))
fails = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail else ""))
    if not cond: fails.append(name)


g = S.make_geometry()
zh = S.home_height(g)
check("home height matches the JS", abs(zh - FX["home_height_mm"]) < 1e-6, f"{zh:.4f} mm")

# IK
worst = 0.0; flags = True
for r in FX["ik"]:
    p = r["pose"]; ik = S.solve_ik(g, p["x"], p["y"], p["z"], p["roll"], p["pitch"], p["yaw"])
    flags &= ik.ok == r["ok"] and ik.in_limit == r["inLimit"]
    if ik.ok: worst = max(worst, max(abs(a - b) for a, b in zip(ik.angles, r["angles_deg"])))
check("IK angles match the JS", worst < 1e-9 and flags, f"worst {worst:.1e}°, {len(FX['ik'])} poses")

# self-collision
col = S.SelfCollision(g, zh)
agree = 0; n = 0
for r in FX["ik"]:
    if r["collision_ok"] is None: continue
    p = r["pose"]; c = col.check(p["x"], p["y"], p["z"], p["roll"], p["pitch"], p["yaw"], all_hits=True)
    same = c.ok == r["collision_ok"] and sorted(map(tuple, c.hits)) == sorted(map(tuple, r["hits"])) and (c.joint is None) == (r["joint"] is None)
    agree += same; n += 1
check("collision results match the JS", agree == n, f"{agree}/{n} poses, {sum(1 for r in FX['ik'] if r['collision_ok'] is False)} of them blocked")

# V2 walker
worst = 0.0
for key, seq in FX["v2_walker_goals_rad"].items():
    k, m = key.split(","); w = S.V2Walker(); w.k = int(k); w.mirror = m == "1"
    for i, ref in enumerate(seq):
        out = w.step(dict(x=3, y=-2, z=-5, roll=4, pitch=-3, yaw=6) if i >= FX["walk_offset_from_step"] else None)
        worst = max(worst, float(np.max(np.abs(out - np.array(ref)))))
check("V2 walker goals match the JS", worst < 1e-4, f"worst {math.degrees(worst):.1e}°")

# physics
sim = S.StewySim()
p0, _ = sim.base_pose()
sim.step(1.0)
p1, _ = sim.base_pose()
check("stands still on its feet", np.linalg.norm(p1 - p0) < 0.001, f"moved {np.linalg.norm(p1 - p0) * 1000:.2f} mm")

ik = S.solve_ik(g, 0, 0, zh, 12, -8, 15)
sim.set_goals(np.radians(ik.angles)); sim.step(1.0)
pos, R = sim.head_in_base()
want = np.array([0, 0, zh])
err_ang = math.degrees(math.acos(min(1, (np.trace(R.T @ S.pose_matrix(12, -8, 15)) - 1) / 2)))
check("head reaches an IK pose", np.linalg.norm(pos - want) < 2 and err_ang < 1.5, f"{np.linalg.norm(pos - want):.2f} mm, {err_ang:.2f}°")

sim.reset(); w = S.V2Walker(); w.k, w.mirror = 2, True
sim.step(0.3); start = None
for n in range(250):          # 5 s at 50 Hz
    sim.set_goals(w.step()); sim.step(w.dt)
    if n == 50: start = sim.base_pose()[0]
d = np.linalg.norm((sim.base_pose()[0] - start)[:2]) * 1000
check("V2 walker walks (baseline)", d > 60, f"{d:.0f} mm in 4 s = {d / 4:.0f} mm/s")

print("\nall passed" if not fails else f"\n{len(fails)} failed: {fails}")
sys.exit(1 if fails else 0)
