"""Turn the real-robot logs into flat tables for analysis and sim tuning.
Inputs: realarm/ and realcam/ next to this script (copied from the cell PC). Outputs: data/*.csv, data/summary.json"""
import csv, glob, json, math, os
HERE = os.path.dirname(os.path.abspath(__file__))
import sys
SNAP = sys.argv[1] if len(sys.argv) > 1 else HERE   # folder holding realarm/ and realcam/
runs = sorted(glob.glob(os.path.join(SNAP, "realarm", "*REAL*")))
run_rows, move_rows, servo_rows = [], [], []
for d in runs:
    name = os.path.basename(d)
    logf = os.path.join(d, "log.jsonl")
    if not os.path.isfile(logf):
        continue
    res = json.load(open(os.path.join(d, "result.json"))) if os.path.isfile(os.path.join(d, "result.json")) else {}
    plan = json.load(open(os.path.join(d, "plan.json"))) if os.path.isfile(os.path.join(d, "plan.json")) else {}
    ev = [json.loads(l) for l in open(logf) if l.strip()]
    last_send, prev_pos = None, None
    for e in ev:
        k = e.get("kind")
        if k == "live_precheck":
            prev_pos = e["pose"][:3]
        if k in ("send", "servo_send"):
            last_send = e
        if k == "readback" and last_send is not None:
            tgt = e["readback"][:3]
            dist = math.dist(prev_pos, tgt) if prev_pos else None
            move_rows.append({"run": name, "step": e.get("step"), "servo_it": e.get("servo_it", ""),
                              "label": last_send.get("label", "servo nudge"),
                              "t_send": last_send["t"], "t_arrive": e["t"], "duration_s": round(e["t"] - last_send["t"], 3),
                              "dist_mm": None if dist is None else round(dist, 2),
                              "x": tgt[0], "y": tgt[1], "z_flange": tgt[2],
                              "readback_err_mm": e.get("err_mm"), "R13": e.get("R13"), "cup_R14": e.get("R14"),
                              "expected_joints": last_send.get("expected_joints", "")})
            prev_pos = tgt
            last_send = None
        if k == "servo_look":
            servo_rows.append({"run": name, "step": e["step"], "it": e["it"], "err_mm": e["err_mm"],
                               "corr_x": e["corr_mm"][0], "corr_y": e["corr_mm"][1],
                               "total_x": e["total_mm"][0], "total_y": e["total_mm"][1],
                               "source": e.get("source"), "how": e.get("how"), "t": e["t"]})
    run_rows.append({"run": name, "ok": res.get("ok"), "completed": res.get("completed"), "total": res.get("total"),
                     "reason": res.get("reason"), "max_readback_err_mm": res.get("max_readback_err_mm"),
                     "n_steps_planned": len(plan.get("steps", [])) if isinstance(plan, dict) else ""})
finds = []
for f in sorted(glob.glob(os.path.join(SNAP, "realcam", "find_*", "find.json"))):
    d = json.load(open(f))
    for c in d.get("cubes", []):
        pc = {p["cam"]: p for p in c.get("per_cam", [])}
        finds.append({"find": os.path.basename(os.path.dirname(f)), "kind": c["kind"], "size_mm": c["size_mm"],
                      "robot_x": c.get("x"), "robot_y": c.get("y"), "angle": c.get("angle"),
                      "confidence": c.get("confidence"), "n_cams": c.get("n_cams"), "disagree_mm": c.get("disagree_mm"),
                      "A_sheet_xy": [pc["A"]["sheet_x"], pc["A"]["sheet_y"]] if "A" in pc else "",
                      "B_sheet_xy": [pc["B"]["sheet_x"], pc["B"]["sheet_y"]] if "B" in pc else "",
                      "A_iou": pc.get("A", {}).get("iou"), "B_iou": pc.get("B", {}).get("iou"),
                      "flags": ";".join(c.get("flags", []))})
def write(name, rows):
    if not rows:
        return
    with open(os.path.join(HERE, name), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
write("real_runs.csv", run_rows); write("real_moves.csv", move_rows); write("servo_looks.csv", servo_rows); write("cube_finds.csv", finds)
# simple timing model: duration = a + dist / v
pts = [(m["dist_mm"], m["duration_s"]) for m in move_rows if m["dist_mm"] and m["dist_mm"] > 1]
if len(pts) >= 3:
    n = len(pts); sx = sum(p[0] for p in pts); sy = sum(p[1] for p in pts)
    sxx = sum(p[0] ** 2 for p in pts); sxy = sum(p[0] * p[1] for p in pts)
    b = (n * sxy - sx * sy) / (n * sxx - sx ** 2); a = (sy - b * sx) / n
    timing = {"n_moves": n, "overhead_s": round(a, 3), "s_per_mm": round(b, 5), "effective_mm_per_s": round(1 / b, 1) if b > 0 else None}
else:
    timing = {}
summary = {"runs": run_rows, "move_timing_fit": timing, "n_moves": len(move_rows), "n_servo_looks": len(servo_rows), "n_finds": len(finds)}
json.dump(summary, open(os.path.join(HERE, "summary.json"), "w"), indent=1)
print(json.dumps(summary, indent=1))
