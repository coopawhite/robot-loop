"""Writes sim/expected_poses.json: joint poses and where the URDF puts the flange and cup in fanuc_world."""

import json
from pathlib import Path

import numpy as np
import yourdfpy

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "vendor/lr_mate_starter/cell_model/urdf/lrmate200ic5l_cell.urdf"
POSES = [
    [0, 0, 0, 0, 0, 0],
    [0.5, 0, 0, 0, 0, 0],
    [0, 0.3, -0.2, 0, 0, 0],
    [-0.4, 0.2, 0.1, 0.8, -0.6, 1.0],
    [0.3, -0.3, 0.4, -0.5, 0.9, -1.2],
]


def main():
    robot = yourdfpy.URDF.load(str(URDF))
    rows = []
    for pose in POSES:
        robot.update_cfg(np.array(pose, dtype=float))
        rows.append(
            {
                "joints": pose,
                "flange": robot.get_transform("flange", "fanuc_world")[:3, 3].round(6).tolist(),
                "cup_tip": robot.get_transform("cup_tip", "fanuc_world")[:3, 3].round(6).tolist(),
            }
        )
    out = ROOT / "sim/expected_poses.json"
    out.write_text(json.dumps({"joint_names": robot.actuated_joint_names, "poses": rows}, indent=2) + "\n")
    print(f"wrote {len(rows)} poses to {out}")


if __name__ == "__main__":
    main()
