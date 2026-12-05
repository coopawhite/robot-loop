"""Switch the suction cup off where the arm is now: one TOUCH2 move of 0 mm to the live pose with R[14] = 0.
Reads the live position (read only), writes runs/realarm/cup_off.json, then dry run + REAL run via run_plan_t1.py."""
import json, os, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from lab.robots import WebRegisterRobot

SHEET_Z = -325.0          # cup-tip WORLD Z of the sheet surface (kit frame)
FLANGE_TO_CUP = 250.283   # the robot reports the flange (tool 1)
PR21_R = 39.125           # TOUCH2: R = PR[21] R + R[15]
pose = WebRegisterRobot("192.168.1.10", 80, timeout=5).state()["pose"]
x, y, zf, r = pose[0], pose[1], pose[2], pose[5]
cup_z = zf - FLANGE_TO_CUP
yaw = (r - PR21_R + 180.0) % 360.0 - 180.0
print(f"cup now at X {x:.1f} Y {y:.1f}, {cup_z - SHEET_Z:.1f} mm above the sheet, wrist angle {yaw:.1f}")
if abs(yaw) > 90.0:
    sys.exit(f"!! wrist angle {yaw:.1f} is outside TOUCH2's -90..90, so TOUCH2 would refuse. Switch RO[3] off on the "
             "pendant instead (MENU > I/O > Robot).")
print("This switches the suction OFF without moving. Anything the cup holds will drop.")
steps = [{"op": "move", "xyz_mm": [round(x, 3), round(y, 3), round(cup_z, 3)], "yaw_deg": round(yaw, 2),
          "speed_pct": 10.0, "note": "stay where it is (0 mm) and switch the cup off (R[14] = 0)"}]
plan = os.path.join(ROOT, "runs", "realarm", "cup_off.json")
with open(plan, "w") as f:
    json.dump({"name": "cup off", "source": "claude", "frame": "LR Mate world frame, mm, cup tip",
               "made_by": "tools/cup_off.py from the live position", "steps": steps}, f, indent=1)
sys.exit(subprocess.call([sys.executable, os.path.join(ROOT, "tools", "run_plan_t1.py"), plan, "cup_off"], cwd=ROOT))
