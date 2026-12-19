"""Export LeRobot parquet datasets to replay CSVs plus a manifest.

Each CSV has columns episode,t,q0..q5,a0..a5 (6 arm joints; state and action). Rows are sorted by
episode and timestamp. The manifest data/manifest.csv lists one row per CSV: name,csv,fps,dims,episodes,
frames,unit,note. C++ replay (bench/replay.cpp) reads the manifest.

Units are UNCONFIRMED for every dataset; the manifest says so per row.
  - svla_so101_pickplace: values converted degrees -> radians (the brief's assumption; the data looks like
    LeRobot's -100..100 normalized range, so this conversion is probably wrong).
  - koch_pick_place_1_lego: raw values, no conversion (range about -107..119, not radians).
  - aloha_sim_insertion_human: raw values, no conversion (range about -1..1.2, consistent with radians, not
    confirmed). 14-dim bimanual is split into two 6-DoF arms: aloha_left = dims 0..5, aloha_right = dims 7..12.
    The gripper dims (6 and 13) are dropped because the gate models 6 arm joints (kArmDof = 6).
Run: /Users/pimp_juice/Documents/Miko/symbiont-data/.venv/bin/python scripts/export_trajectories.py
Missing input dataset: printed and skipped (exit 0).
"""
import glob
import math
import os
import sys

import pandas as pd

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data")
DATASETS = "/Users/pimp_juice/Documents/Miko/datasets"
MANIFEST = os.path.join(DATA, "manifest.csv")

# name, dataset dir, arm dims taken from observation.state/action, degrees->radians?, fps, unit note
SPECS = [
    ("svla_so101_pickplace", "svla_so101_pickplace", list(range(6)), True,
     "unconfirmed; deg->rad applied (brief assumption); data looks like -100..100 normalized"),
    ("koch_pick_place_1_lego", "koch_pick_place_1_lego", list(range(6)), False,
     "unconfirmed; raw values; no conversion; range about -107..119"),
    ("aloha_left", "aloha_sim_insertion_human", list(range(0, 6)), False,
     "unconfirmed; raw values; range about -1..1.2; left arm; gripper dim 6 dropped"),
    ("aloha_right", "aloha_sim_insertion_human", list(range(7, 13)), False,
     "unconfirmed; raw values; range about -1..1.2; right arm; gripper dim 13 dropped"),
]


def load_frames(dataset: str) -> pd.DataFrame:
    files = sorted(glob.glob(os.path.join(DATASETS, dataset, "data", "chunk-*", "file-*.parquet")))
    df = pd.concat([pd.read_parquet(f, columns=["observation.state", "action", "episode_index", "timestamp"])
                    for f in files], ignore_index=True)
    return df.sort_values(["episode_index", "timestamp"], kind="stable").reset_index(drop=True)


def export_one(name, dataset, dims, to_rad, fps_hint, note, df_cache):
    if dataset not in df_cache:
        df_cache[dataset] = load_frames(dataset)
    df = df_cache[dataset]
    conv = (lambda x: math.radians(float(x))) if to_rad else float
    rows = []
    for _, r in df.iterrows():
        s = [conv(r["observation.state"][j]) for j in dims]
        a = [conv(r["action"][j]) for j in dims]
        rows.append([int(r["episode_index"]), f"{float(r['timestamp']):.6f}"]
                    + [f"{x:.9f}" for x in s] + [f"{x:.9f}" for x in a])
    csv = os.path.join(DATA, name + ".csv")
    with open(csv, "w") as f:
        f.write("episode,t," + ",".join(f"q{i}" for i in range(6)) + "," + ",".join(f"a{i}" for i in range(6)) + "\n")
        for row in rows:
            f.write(",".join(str(x) for x in row) + "\n")
    episodes = df["episode_index"].nunique()
    return (f"{name},{name}.csv,{fps_hint},{len(dims)},{episodes},{len(rows)},"
            f"{'rad_from_deg' if to_rad else 'raw_unconfirmed'},{note}")


def main() -> int:
    os.makedirs(DATA, exist_ok=True)
    cache, lines = {}, ["name,csv,fps,dims,episodes,frames,unit,note"]
    for name, dataset, dims, to_rad, note in SPECS:
        if not os.path.isdir(os.path.join(DATASETS, dataset)):
            print(f"export_trajectories: dataset not found: {dataset}; skipped")
            continue
        fps = int(pd.read_json(os.path.join(DATASETS, dataset, "meta", "info.json"), typ="series")["fps"])
        line = export_one(name, dataset, dims, to_rad, fps, note, cache)
        lines.append(line)
        print(f"export_trajectories: wrote {name}.csv (fps {fps}): {line.split(',')[5]} frames")
    with open(MANIFEST, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"export_trajectories: manifest {MANIFEST}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
