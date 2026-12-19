"""Export lerobot/svla_so101_pickplace parquet to data/so101_traj.csv.

Columns: episode,t,q0..q5 (observation.state), a0..a5 (action), all converted from degrees to radians.
Joint order is the dataset order: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper.
The gripper (index 5) is written as an ordinary joint in radians like the others; it is not a joint angle.
Run: /Users/pimp_juice/Documents/Miko/symbiont-data/.venv/bin/python scripts/export_trajectories.py
Missing input exits 0 with a message.
"""
import math
import os
import sys

import pandas as pd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "data", "svla_so101_pickplace", "data", "chunk-000", "file-000.parquet")
DST = os.path.join(ROOT, "data", "so101_traj.csv")


def main() -> int:
    if not os.path.exists(SRC):
        print(f"export_trajectories: input not found: {SRC}; nothing exported")
        return 0
    df = pd.read_parquet(SRC).sort_values(["episode_index", "timestamp"])
    rows = []
    for _, r in df.iterrows():
        s = [math.radians(float(x)) for x in r["observation.state"]]
        a = [math.radians(float(x)) for x in r["action"]]
        rows.append([int(r["episode_index"]), f"{float(r['timestamp']):.6f}"]
                    + [f"{x:.9f}" for x in s] + [f"{x:.9f}" for x in a])
    with open(DST, "w") as f:
        f.write("episode,t," + ",".join(f"q{i}" for i in range(6)) + "," + ",".join(f"a{i}" for i in range(6)) + "\n")
        for row in rows:
            f.write(",".join(str(x) for x in row) + "\n")
    print(f"export_trajectories: wrote {len(rows)} frames to {DST}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
