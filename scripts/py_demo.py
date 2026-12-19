"""Small tour of the Python bindings: FK, IK round-trip, RNEA, RRT-Connect and one gate veto.

Run from the repo root after building with -DKINGUARD_PYTHON=ON:
    .venv/bin/python scripts/py_demo.py
"""
import os
import pathlib
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(pathlib.Path(os.environ.get("KINGUARD_BUILD_DIR", ROOT / "build")) / "python"))
import kinguard as kg  # noqa: E402

q = np.array([0.0, 0.4, -0.6, 0.0, 0.2, 0.0])
T = kg.fk(q)
print("EE position (m):", np.round(T[:3, 3], 6))

ik = kg.ik(T, q + 0.1)
print("IK converged:", ik["converged"], "iters:", ik["iters"], "err:", f"{ik['err']:.2e}")
print("IK pose error (m):", f"{np.linalg.norm(kg.fk(ik['q']) - T):.2e}")

print("RNEA tau at rest (N m):", np.round(kg.rnea(q, np.zeros(6), np.zeros(6)), 6))

path = kg.rrt_connect(np.zeros(6), np.array([0.5, -0.3, 0.4, 0.0, 0.2, 0.0]), floor_z=-10.0,
                      q_min=np.full(6, -1.5), q_max=np.full(6, 1.5), seed=3)
print("RRT path waypoints:", None if path is None else len(path))

gate = kg.SafetyGate(kg.Limits())
jump = np.tile(q, (4, 1))
jump[0, 0] += 1.0  # 1 rad step, far above step_jump_max = 0.3 rad
v = gate.evaluate(q, jump, t_stamp=1.0, now=1.0, last_heartbeat=1.0)
print("gate verdict for 1 rad step:", v["verdict"], v["triggered"])
