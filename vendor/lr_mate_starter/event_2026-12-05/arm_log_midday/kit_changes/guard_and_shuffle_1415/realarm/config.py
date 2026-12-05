"""The cell as realarm sees it: config/cell.json + config/hackathon_cell.json (read only) + realarm/settings.json.

The layout, command box, plate, zones and TOUCH's limits come from lab.hackathon.load_cfg (one source of truth),
so the laptop-side checks (lab/precheck.py) are the kit's own and never a stale copy.

  cfg = load()                       # cube set and profile from realarm/settings.json
  cfg["realarm"]                     # the settings
  cfg_hash(cfg)                      # sha256 of everything that changes what a plan does (for the proof)
"""
from __future__ import annotations

import copy
import hashlib
import json
import os
from typing import Optional

from lab import cell as cellmod

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SETTINGS = os.path.join(HERE, "settings.json")
HK_PATH = os.path.join(ROOT, "config", "hackathon_cell.json")
RUNS = os.path.join(ROOT, "runs", "realarm")


def load_settings(path: Optional[str] = None) -> dict:
    with open(path or SETTINGS) as f:
        return json.load(f)


def load(cube_set: Optional[str] = None, profile: Optional[str] = None, tool_z: Optional[float] = None,
         settings: Optional[dict] = None, cup_mm: Optional[float] = None, layout: Optional[str] = None,
         touch_v2: Optional[bool] = None) -> dict:
    """The kit's hackathon cell through lab.hackathon.load_cfg (layout, command box, plate, zones, tool, TOUCH's
    limits: one source of truth, no stale copy here) + realarm settings.

    layout: "front_pr21" (default: the table in front of the robot round PR[21]) or "legacy_photo".
    touch_v2: plan for the DRAFTED TOUCH with R[14] cup and R[15] wrist angle (not on the robot yet)."""
    from lab import hackathon as H
    st = copy.deepcopy(settings) if settings is not None else load_settings()
    with open(HK_PATH) as f:
        hk = json.load(f)
    name = cube_set or st.get("cube_set") or hk.get("cube_set", "original")
    prof = profile or st.get("profile", "touch")
    lay = layout or st.get("layout") or hk.get("layout", "front_pr21")
    cfg = H.load_cfg(cup=cup_mm, tool_z=tool_z, cube_set=name, profile=prof, layout=lay)
    cfg["hackathon"]["profile"] = prof
    cfg["cell_tool_z"] = cellmod.load()["tool"]["cup_offset_z"]     # what config/cell.json says (for the sheet)
    st["layout"] = cfg["hackathon"].get("layout", lay)
    st["touch_v2"] = bool(touch_v2 if touch_v2 is not None else st.get("touch_v2", False))
    cfg["realarm"] = st
    return cfg


def touch_limits(cfg) -> dict:
    """TOUCH's box and height window (config/hackathon_cell.json controller_limits.touch, read back 2 Dec) and
    PR[21] as realarm assumes it (pr21_mm; orientation from realarm/settings.json)."""
    hk = cfg["hackathon"]
    t = hk["controller_limits"]["touch"]
    plate = float(cfg["plate"]["top_z"])
    pr = hk.get("pr21_mm") or {}
    xy = [float(pr["x"]), float(pr["y"])] if pr.get("x") is not None else \
        [float(v) for v in cfg["realarm"]["touch"].get("pr21_xy", [0.0, 0.0])]
    v2 = bool(cfg["realarm"].get("touch_v2"))
    return {"box": {k: [float(v) for v in t["box"][k]] for k in ("x", "y", "z")},
            "r13_min": float(t.get("r13_min_mm", 0.0)), "r13_max": float(t["r13_max_mm"]),
            "pr21_z": plate + float(t.get("pr21_z_above_plate_mm", 0.0)),
            "pr21_wpr": [float(v) for v in cfg["realarm"]["touch"]["pr21_wpr"]],
            "pr21_xy": xy, "speed_mm_s": float(t.get("speed_mm_s", cfg["realarm"]["touch"]["pretend_speed_mm_s"])),
            "v2": v2, "program": str(cfg["realarm"]["touch"].get("v2_program" if v2 else "program",
                                                               "TOUCH2" if v2 else "TOUCH")),
            "angle_max": float(cfg["realarm"]["touch"].get("v2_angle_max_deg", 90.0)),
            "robot_has_vacuum": bool(t.get("has_vacuum", False)),
            "robot_has_wrist_angle": bool(t.get("has_wrist_angle", False)),
            "real_z_offset": float(t.get("real_z_offset_mm", 0.0))}


def cfg_hash(cfg) -> str:
    """Hash of the numbers that decide what a plan does on the arm (tool, plate, limits, settings)."""
    tool = {k: v for k, v in cfg["tool"].items() if k not in ("cup_lip_diameter", "status")}   # cup size: sim only
    keep = {"tool": tool, "plate": cfg["plate"], "limits": cfg["limits"], "layout": cfg["hackathon"].get("layout"),
            "pr21_mm": cfg["hackathon"].get("pr21_mm"),
            "controller_limits": cfg["hackathon"]["controller_limits"], "profile": cfg["hackathon"]["profile"],
            "realarm": {k: v for k, v in cfg["realarm"].items() if not k.startswith("_") and k != "collide"}}
    # "collide" (the collision guard's switches) is left out: it only refuses, it never changes a move
    return hashlib.sha256(json.dumps(keep, sort_keys=True, default=str).encode()).hexdigest()[:16]
