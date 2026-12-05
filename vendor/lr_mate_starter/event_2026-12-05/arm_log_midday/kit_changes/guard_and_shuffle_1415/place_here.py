"""T1: put the held brick down where the arm is now, at the wrist angle it has now, let go, then straight up to
300 mm and park (120, 440, 300) with the wrist turning back to 0 only at 300 mm.  Records the brick's new pose for
the brick shuffle.  Reads the live position (read only), writes runs/realarm/place_here.json, checks it with the
collision guard, then dry run + REAL run via tools/run_plan_t1.py.  Usage: place_here.py [KIND]"""
import json, os, subprocess, sys, time
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from lab.robots import WebRegisterRobot

SHEET_Z = -325.0          # cup-tip WORLD Z of the sheet surface (kit frame)
FLANGE_TO_CUP = 250.283   # the robot reports the flange (tool 1)
PR21_R = 39.125           # TOUCH2: R = PR[21] R + R[15]
PRESS = 10.0              # the cup sits this far below the brick's top when gripping
PARK = (120.0, 440.0, 300.0)
TOPS = {"yellow_2x4": 37.34, "khaki_tall_2x4": 76.8}
kind = sys.argv[1] if len(sys.argv) > 1 else "yellow_2x4"
top = TOPS[kind]
pose = WebRegisterRobot("192.168.1.10", 80, timeout=5).state()["pose"]
x, y, zf, r = round(pose[0], 1), round(pose[1], 1), pose[2], pose[5]
yaw = round((r - PR21_R + 180.0) % 360.0 - 180.0, 1)
print(f"cup now at X {x} Y {y}, {zf - FLANGE_TO_CUP - SHEET_Z:.1f} mm above the sheet, wrist angle {yaw}")
if abs(yaw) > 90.0:
    sys.exit(f"!! wrist angle {yaw} is outside TOUCH2's -90..90")
place_z = SHEET_Z + top - PRESS + 1.0
steps = [{"op": "place", "xyz_mm": [x, y, round(place_z, 2)], "yaw_deg": yaw, "speed_pct": 20.0, "approach_mm": 50.0,
          "retreat_mm": 60.0, "part": kind, "note": f"put the held {kind} down here"},
         {"op": "move", "xyz_mm": [x, y, SHEET_Z + PARK[2]], "yaw_deg": yaw, "speed_pct": 20.0,
          "note": "straight up to 300 mm"},
         {"op": "move", "xyz_mm": [PARK[0], PARK[1], SHEET_Z + PARK[2]], "yaw_deg": 0.0, "speed_pct": 20.0,
          "note": "park off the sheet's +X side, wrist back to 0 at 300 mm"}]
plan = os.path.join(ROOT, "runs", "realarm", "place_here.json")
with open(plan, "w") as f:
    json.dump({"name": "place here", "source": "claude", "frame": "LR Mate world frame, mm, cup tip",
               "made_by": "tools/place_here.py from the live position", "steps": steps}, f, indent=1)
try:
    from collide.guard import check_plan
    g = check_plan(plan, start=list(pose))
    if not g["ok"]:
        sys.exit("!! the collision guard refuses this plan; nothing was sent:\n" + "\n".join(g["refusals"]))
    print("collision guard: clear")
except ImportError:
    print("(collision guard not installed: dry run only)")
rc = subprocess.call([sys.executable, os.path.join(ROOT, "tools", "run_plan_t1.py"), plan, "place_here"], cwd=ROOT)
if rc == 0:
    d = os.path.join(ROOT, "runs", "brick_shuffle")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "placed_here.json"), "w") as f:
        json.dump({"t": time.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, "top_mm": top, "x": x, "y": y,
                   "angle": yaw, "how": "put down by tools/place_here.py at the live flange x, y and wrist angle"},
                  f, indent=1)
    print(f"brick put down at X {x} Y {y} angle {yaw}: for the shuffle, brick_shuffle.py --at {x} {y} {yaw}")
sys.exit(rc)
