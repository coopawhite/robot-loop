"""Turn a buildloop session folder into the team's robot-loop episode rows (exporter agent, 5 Dec).

    python -m buildloop.export SESSION_DIR OUT_DIR [--source fake|robot|sim] [--realarm-runs DIR]

Reads runs/buildloop/<session>/steps.jsonl (and the plan files it names) and writes, inside OUT_DIR:

  runs/<source>/<YYYY-MM-DD>.jsonl   one robot-loop Episode row per step (the team's `runs/robot/<date>.jsonl`
                                     format, UTC date, sort_keys).  robot_loop.adapters.local.read_rows(OUT_DIR/runs)
                                     reads them; their converter turns them into telemetry bundles.
  kit/<session>/log.jsonl            the session's own events as a kit run log ("t" seconds from the start, "wall"
                                     local time), plus log.txt and summary.csv, so the team's importer
                                     (uv run python -m robot_loop.cmd.import_kit OUT_DIR/kit/<session> [real run
                                     folders]) makes one session recording from it.
  README.txt                         one line per export: what went out, what was skipped and why.

The team's reader is strict (docs/specs/episode-log.md, /home/claude/reports/github_compat.md): exactly their keys,
their outcome and cause words, their block names.  So:
  * kit D7 (or D7_end) tan/khaki -> khaki_tall_2x4 "khaki"; D2 yellow -> yellow_2x4 "yellow".  Any other brick
    (tan D2, arches, caps, baseplate, figure) has no team block: the step is skipped and counted.
  * our outcome -> theirs with evaluate.to_robot_loop (their 10 mm / 5 mm numbers) and evaluate.TEAMLOOP_CAUSE.
    not_seen (no picture, no verdict) and refused (nothing moved) are skipped.  Our own word goes in `note`.
  * angles are the brick's long side in robot WORLD, folded to -90..90; heights are mm above PR[21] (the sheet).
  * task "stack" (with one stack_id per tower) ONLY for a 4-high tower in the team's order (khaki tall, khaki
    tall, yellow, yellow).  Walls, arches, houses, shorter towers and practice go as task "place", so the team's
    stack rate only counts real towers.
  * source "robot" only for steps that really ran on the arm (execute said "real run"); pretend-cell steps go
    out as "fake".  Dry-mode steps are never exported: their "after" picture was predicted, not seen.
Re-exporting the same session is safe: row ids come from the session and step, and rows already in the file are
not written twice.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import shutil
import sys
import time
import uuid
from collections import Counter
from datetime import datetime, timezone
from typing import Dict, List, Optional, Tuple

from . import evaluate as E
from .types import StepResult

SOURCES = ("robot", "sim", "fake")
OUTCOMES = ("placed", "not_lifted", "dropped", "not_seated", "move_failed")       # robot_loop.domain.model
CAUSES = ("", "vision_miss", "cup_offset", "seal_fail", "drop_in_carry", "place_offset", "move_rejected",
          "out_of_reach", "operator_stop", "unknown")
TEAM_ORDER = ("khaki_tall_2x4", "khaki_tall_2x4", "yellow_2x4", "yellow_2x4")    # robot_loop.domain.stack.ORDER
SHEET_Z = -325.0          # WORLD z of PR[21] / the sheet: cup-tip WORLD z + 325 = height above PR[21]
NS = uuid.UUID("6f1f3a52-8a0e-4c55-9d4b-0b9e1d5c7a11")                        # row ids: uuid5(NS, session/step)

# kit kind + colour -> (robot-loop kind, robot-loop colour).  D7_end is the same body as D7.
TEAM_BLOCKS = {("D7", "khaki"): ("khaki_tall_2x4", "khaki"), ("D7", "tan"): ("khaki_tall_2x4", "khaki"),
               ("D7_end", "khaki"): ("khaki_tall_2x4", "khaki"), ("D7_end", "tan"): ("khaki_tall_2x4", "khaki"),
               ("D2", "yellow"): ("yellow_2x4", "yellow")}
# a placement that names no colour: D7 can only be khaki on the day; D2 could be tan or yellow, so it needs one
PLACEMENT_DEFAULT = {"D7": "khaki", "D7_end": "khaki"}


def team_block(kind: Optional[str], colour: Optional[str]) -> Optional[Tuple[str, str]]:
    return TEAM_BLOCKS.get((str(kind), str(colour or "").lower()))


def fold(a: float) -> float:
    """A long-side angle folded to -90..90 (a 2x4 looks the same turned 180 degrees)."""
    a = (float(a) + 90.0) % 180.0 - 90.0
    return round(90.0 if a == -90.0 else a, 2) + 0.0


def utc(t: float) -> str:
    return datetime.fromtimestamp(float(t), timezone.utc).isoformat()


def _r(v, n=2) -> float:
    return round(float(v), n) + 0.0


def _read_jsonl(path: str) -> List[dict]:
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            if line.strip():
                try:
                    out.append(json.loads(line))
                except ValueError:
                    pass
    return out


def _read_json(path: str) -> Optional[dict]:
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError, TypeError):
        return None


# ------------------------------------------------------------------ the steps in a session
def _steps(events: List[dict]) -> List[dict]:
    """Group the event stream into steps: plan -> execute -> looks -> result, with the look before the plan, the
    blueprint the step belongs to (None for practice) and the prompt."""
    steps, bp, goal, last_look, cur = [], None, None, None, None
    for e in events:
        k = e.get("kind")
        if k == "goal":
            goal = e
        elif k == "blueprint":
            bp = e.get("blueprint")
            bp = dict(bp, _t=e.get("t"), _goal=goal) if isinstance(bp, dict) else None
        elif k in ("structure", "practice_task", "practice_done"):
            bp = None
        elif k == "look":
            if cur is not None and cur.get("execute") is not None:
                cur["after"] = e if e.get("ok") else cur.get("after")
            last_look = e if e.get("ok") else last_look
        elif k == "plan":
            name = str(((e.get("spec") or {}).get("name")) or "")
            mine = bp if (bp is not None and f"{bp.get('name')}:" in name) else None
            cur = {"plan": e, "before": last_look, "bp": mine, "goal": (mine or {}).get("_goal") or goal,
                   "execute": None, "after": None}
        elif k == "execute" and cur is not None and cur["execute"] is None and \
                e.get("placement") == cur["plan"].get("placement"):
            cur["execute"] = e
        elif k == "result":
            if cur is not None and cur["plan"].get("placement") == e.get("placement") and \
                    cur["plan"].get("attempt") == e.get("attempt"):
                cur["result"] = e
                steps.append(cur)
            else:
                steps.append({"plan": None, "result": e, "before": last_look, "bp": None, "goal": goal,
                              "execute": None, "after": None})
            cur = None
    return steps


def _result(e: dict) -> StepResult:
    f = StepResult.__dataclass_fields__
    return StepResult(**{k: e[k] for k in f if k in e})


def _brick(scene_event: Optional[dict], bid: str) -> Optional[dict]:
    for b in (scene_event or {}).get("bricks") or []:
        if b.get("id") == bid:
            return b
    return None


def _team_dict(b: dict) -> Optional[dict]:
    tb = team_block(b.get("kind"), b.get("colour"))
    if tb is None:
        return None
    return {"colour": tb[1], "kind": tb[0], "x": _r(b["x"]), "y": _r(b["y"]), "angle": fold(b.get("yaw", 0.0)),
            "top": _r(b.get("top", 0.0))}


def _placement(step: dict) -> Optional[dict]:
    bp, plan = step.get("bp"), step.get("plan") or {}
    i = (step.get("result") or {}).get("placement")
    if bp:
        for p in bp.get("placements") or []:
            if p.get("index") == i:
                return p
    return None


def _target(step: dict, plan_file: Optional[dict]) -> Optional[dict]:
    """Where the brick should go: the loop's `want` (target + how far the bricks under it were off) when it has
    one, else the blueprint placement, else the plan's spec and plan file.  WORLD x, y, folded long-side angle,
    surface = mm above the sheet its bottom rests on (Placement.base already includes a baseplate)."""
    plan = step.get("plan") or {}
    p, bp = _placement(step), step.get("bp")
    base = None
    if p is not None:
        base = float(p.get("base", 0.0))
    if base is None and plan_file:
        mv = ((plan_file.get("bricks") or {}).get("moves") or [])
        if mv and mv[-1].get("base") is not None:
            base = float(mv[-1]["base"])
    want = plan.get("want")
    if want:
        x, y, a = float(want[0]), float(want[1]), float(want[2])
    elif p is not None and bp is not None:
        ox, oy, oyaw = bp["origin"]
        r = math.radians(oyaw)
        x = ox + math.cos(r) * p["u"] - math.sin(r) * p["v"]
        y = oy + math.sin(r) * p["u"] + math.cos(r) * p["v"]
        a = oyaw + p["yaw"]
    else:
        spec = plan.get("spec") or {}
        o, pl = spec.get("origin") or {}, (spec.get("placements") or [None])[-1]
        if not o or not pl:
            return None
        r = math.radians(float(o.get("yaw", 0.0)))
        u, v = pl.get("at", [0.0, 0.0])
        x = float(o["x"]) + math.cos(r) * u - math.sin(r) * v
        y = float(o["y"]) + math.sin(r) * u + math.cos(r) * v
        a = float(o.get("yaw", 0.0)) + float(pl.get("yaw", 0.0))
    if base is None:
        return None
    return {"x": _r(x), "y": _r(y), "angle": fold(a), "surface": _r(base)}


def _corr(c: Optional[dict], press: bool) -> dict:
    c = c or {}
    return {"dx": _r(c.get("dx", 0.0)), "dy": _r(c.get("dy", 0.0)), "angle": _r(c.get("dyaw", 0.0)),
            "press": _r(c.get("press", 0.0)) if press else 0.0}


# ------------------------------------------------------------------ moves
def _plan_moves(plan_file: Optional[dict], ok: bool) -> List[dict]:
    """The moves a plan file asks for, in the team's [x, y, height above PR[21], cup, R[15]] form.  Used when no
    real run log is there (pretend cell): answers are 'arrived' only when the whole plan ran."""
    out = []
    if not plan_file:
        return out
    z0 = float((plan_file.get("bricks") or {}).get("sheet_z", SHEET_Z))
    for s in plan_file.get("steps") or []:
        op, xyz = s.get("op"), s.get("xyz_mm")
        if not xyz or op not in ("pick", "place", "move"):
            continue
        x, y, h, a = _r(xyz[0]), _r(xyz[1]), _r(float(xyz[2]) - z0), _r(s.get("yaw_deg", 0.0))
        if op == "move":
            seq = [(h, 0, "move")]
        else:
            up = _r(h + float(s.get("approach_mm", 0.0)))
            down_cup, after_cup = (1, 1) if op == "pick" else (2, 0)
            seq = [(up, 0 if op == "pick" else 1, f"{op} hover"), (h, down_cup, op),
                   (_r(h + float(s.get("retreat_mm", 0.0))), after_cup, f"{op} retreat")]
        for hh, cup, what in seq:
            m = {"to": [x, y, hh, cup, a], "op": what, "from": "plan", "state": {}}
            if ok:
                m["answer"] = "arrived"
            out.append(m)
    return out


def _log_moves(lines: List[dict]) -> Tuple[List[dict], str]:
    """Moves from a realarm run log (send -> readback pairs) and how it ended ('' ok, else the reason)."""
    out, start, sent = [], None, None
    for e in lines:
        if start is None and e.get("wall") is not None and e.get("t") is not None:
            try:
                start = time.mktime(time.strptime(e["wall"], "%Y-%m-%d %H:%M:%S")) - float(e["t"])
            except (ValueError, OverflowError):
                start = None
        k = e.get("kind")
        at = utc(start + float(e.get("t", 0.0))) if start is not None else ""
        if k == "send":
            sent = (e, at)
        elif k == "readback":
            cup = int(e.get("R14", 0) or 0)
            out.append({"to": [_r(e.get("R11", 0.0)), _r(e.get("R12", 0.0)), _r(e.get("R13", 0.0)), cup,
                               _r(e.get("R15", 0.0))], "answer": "arrived", "sent_at": sent[1] if sent else "",
                        "done_at": at, "label": (sent[0].get("label", "") if sent else ""),
                        "err_mm": e.get("err_mm"), "state": {"tool": dict(zip("xyzwpr", e.get("readback") or []))}})
            sent = None
    summ = next((e for e in reversed(lines) if e.get("kind") == "summary"), {})
    why = "" if summ.get("ok", True) else str(summ.get("reason", "stopped"))
    if sent is not None:                                 # sent but never read back: refused or timed out
        e, at = sent
        t = e.get("target") or [0, 0, 0]
        ans = "timeout" if "time" in why.lower() else "rejected"
        out.append({"to": [_r(e.get("R11", t[0])), _r(e.get("R12", t[1])), _r(e.get("R13", float(t[2]) - SHEET_Z)),
                           0, 0.0], "answer": ans, "sent_at": at, "done_at": "", "label": e.get("label", ""),
                    "state": {}})
    return out, why


def _real_log(execute: dict, realarm_runs: Optional[str]) -> Optional[str]:
    """The realarm run log of a real step: named by the execute event (`run_log`/`run_dir`, if core adds it), else
    the realarm run folder whose start falls inside the step's execute time."""
    for key in ("run_log", "run_dir"):
        p = execute.get(key)
        if p:
            p = os.path.join(p, "log.jsonl") if os.path.isdir(p) else p
            if os.path.isfile(p):
                return p
    if not realarm_runs or not os.path.isdir(realarm_runs):
        return None
    t1 = float(execute.get("t", 0.0))
    t0 = t1 - float(execute.get("secs", 0.0) or 0.0) - 2.0
    best = None
    for p in glob.glob(os.path.join(realarm_runs, "*", "log.jsonl")):
        try:
            with open(p, encoding="utf-8") as f:
                first = json.loads(f.readline())
            ts = time.mktime(time.strptime(first["wall"], "%Y-%m-%d %H:%M:%S"))
        except (OSError, ValueError, KeyError):
            continue
        if first.get("mode") == "real" and t0 <= ts <= t1 + 2.0 and (best is None or ts > best[0]):
            best = (ts, p)
    return best[1] if best else None


# ------------------------------------------------------------------ one row
def _cause(r: StepResult, team: str, reason: str) -> str:
    if team == "placed":
        return ""
    if team == "move_failed":
        low = reason.lower()
        if "time" in low and "out" in low:
            return "out_of_reach"
        if any(w in low for w in ("operator", "deadman", "stop file", "e-stop", "released")):
            return "operator_stop"
        return "move_rejected"
    if r.outcome == "knocked":
        return "unknown"
    c = E.TEAMLOOP_CAUSE.get(r.outcome) or "unknown"
    return c if c in CAUSES else "unknown"


def _row(step: dict, session: str, source: str, batch_id: str, realarm_runs: Optional[str], n_placements: int):
    """(row, None) or (None, why skipped)."""
    res = step.get("result") or {}
    r = _result(res)
    plan, ex = step.get("plan"), step.get("execute")
    if r.outcome == "not_seen":
        return None, "not_seen: no usable picture after the step, so no verdict"
    if plan is None or not plan.get("ok") or ex is None:
        return None, "refused before anything moved (plan or checks said no)"
    reason = str(ex.get("reason") or "")
    real = reason.startswith(("real run", "the real run"))
    if "dry mode" in reason:
        return None, "dry mode: the after picture was predicted, not seen"
    if source == "robot" and not real:
        return None, "not a real-arm run (pretend cell or dry run) but exported as robot"
    if source != "robot" and real:
        return None, "a real-arm run: export it with --source robot"
    lines, why = [], ""
    log = _real_log(ex, realarm_runs) if real else None
    if log:
        lines = _read_jsonl(log)
    if r.outcome == "refused" and not any(e.get("kind") == "send" for e in lines):
        return None, "refused: the dry run or TOUCH2 checks said no, nothing moved"
    team = "move_failed" if r.outcome == "refused" else E.to_robot_loop(r)
    if team not in OUTCOMES:
        return None, f"{r.outcome}: no team outcome"
    before = _brick(step.get("before"), r.brick_id or plan.get("brick", ""))
    if before is None:
        return None, "the picked brick is not in the look before the step"
    block = _team_dict(before)
    if block is None:
        return None, f"{before.get('colour')} {before.get('kind')}: no team block of that kind"
    plan_file = _read_json(ex.get("plan") or res.get("plan_path") or "")
    target = _target(step, plan_file)
    if target is None:
        return None, "no target (no blueprint and no plan file)"
    if lines:
        moves, why = _log_moves(lines)
    else:
        moves = _plan_moves(plan_file, bool(ex.get("ok")))
    p = _placement(step)
    level = int(res.get("level", p.get("level", 0) if p else 0) or 0)
    seen = [d for d in (_team_dict(b) for b in ((step.get("after") or {}).get("bricks") or [])) if d]
    goal = step.get("goal") or {}
    text = ((goal.get("goal") or {}).get("text") or "").replace('"', "'")
    bp = step.get("bp") or {}
    errs = ", ".join(f"{k} {res[k]}" for k in ("err_xy", "err_yaw", "err_top") if res.get(k) is not None)
    note = "; ".join(x for x in (
        f"buildloop session {session}",
        f"prompt '{text}'" if text else "",
        f"{bp.get('name')}" if bp else "practice or repair step",
        f"placement {r.placement + 1} of {n_placements}" if n_placements else f"placement {r.placement}",
        f"attempt {r.attempt}",
        f"buildloop outcome {r.outcome}" + (f" ({errs})" if errs else ""),
        "knocked another brick" if r.outcome == "knocked" else "",
        f"kit brick {before.get('kind')} {before.get('colour')} {before.get('id')}",
        f"run stopped: {why}" if why else "",
        "moves from the plan (pretend cell)" if not lines else "moves from the realarm run log",
        "camera WORLD offset (issue #58) not corrected",
        r.note[:160] if r.note else "") if x)
    t_end = float(res.get("t", 0.0))
    t_start = float(plan.get("t", t_end - float(r.secs or 0.0)))
    rid = uuid.uuid5(NS, f"{session}/{r.placement}/{r.attempt}/{res.get('t')}").hex
    row = {"id": rid, "source": source, "policy_version": 0, "time": utc(t_start), "ended_at": utc(t_end),
           "batch_id": batch_id, "block": block, "target": target,
           "correction": _corr(plan.get("pick_corr"), press=False), "place": _corr(plan.get("corr"), press=True),
           "outcome": team, "cause": _cause(r, team, reason + " " + why + " " + r.note), "labelled_by": "judge",
           "note": note, "moves": moves, "seen": seen, "truth": None, "before_image": "", "after_image": "",
           "task": "place", "level": level, "stack_id": ""}
    return row, None


def _tower_ok(bp: dict) -> bool:
    """A 4-high tower in the team's order, one brick per level, all on one spot."""
    if not bp or ((bp.get("goal") or {}).get("shape")) != "tower":
        return False
    ps = sorted(bp.get("placements") or [], key=lambda p: p.get("level", 0))
    if len(ps) != 4 or [p.get("level") for p in ps] != [0, 1, 2, 3]:
        return False
    names = []
    for p in ps:
        tb = team_block(p.get("kind"), p.get("colour") or PLACEMENT_DEFAULT.get(p.get("kind"), ""))
        names.append(tb[0] if tb else None)
    if tuple(names) != TEAM_ORDER:
        return False
    u0, v0 = ps[0].get("u", 0.0), ps[0].get("v", 0.0)
    return all(math.hypot(p.get("u", 0.0) - u0, p.get("v", 0.0) - v0) < 1.0 for p in ps)


# ------------------------------------------------------------------ the export
def export_session(session_dir: str, out_dir: str, source: str = "fake",
                   realarm_runs: Optional[str] = None) -> dict:
    """Export one buildloop session folder.  Returns {"rows", "files", "skipped": {why: n}, "stack_ids", ...}."""
    if source not in SOURCES:
        raise ValueError(f"source must be one of {SOURCES}, not {source!r}")
    session_dir = os.path.abspath(session_dir)
    session = os.path.basename(session_dir.rstrip(os.sep))
    events = _read_jsonl(os.path.join(session_dir, "steps.jsonl"))
    if realarm_runs is None:
        from realarm import config as C
        realarm_runs = C.RUNS
    steps = _steps(events)
    t0 = float(events[0]["t"]) if events else time.time()
    skipped: Counter = Counter()
    rows: List[dict] = []
    stacks: Dict[int, List[dict]] = {}
    bad_tower: set = set()
    for st in steps:
        bp = st.get("bp")
        g = st.get("goal") or {}
        stamp = datetime.fromtimestamp(float(g.get("t", t0)), timezone.utc).strftime("%Y%m%d-%H%M%S")
        n = len((bp or {}).get("placements") or [])
        row, why = _row(st, session, source, f"{source}-{stamp}", realarm_runs, n)
        if row is None:
            skipped[why] += 1
            if bp is not None and why.endswith("no team block of that kind"):
                bad_tower.add(id(bp))
            continue
        rows.append(row)
        if bp is not None and _tower_ok(bp):
            stacks.setdefault(id(bp), []).append(row)
    stack_ids = []
    for key, rs in stacks.items():
        if key in bad_tower:
            continue
        sid = uuid.uuid5(NS, f"{session}/stack/{rs[0]['id']}").hex
        stack_ids.append(sid)
        for row in rs:
            row["task"], row["stack_id"] = "stack", sid
    # write: one file per UTC date, rows already there (same id) are not written again
    files = []
    by_date: Dict[str, List[dict]] = {}
    for row in rows:
        by_date.setdefault(row["time"][:10], []).append(row)
    folder = os.path.join(out_dir, "runs", source)
    new = 0
    for date, rs in sorted(by_date.items()):
        path = os.path.join(folder, f"{date}.jsonl")
        os.makedirs(folder, exist_ok=True)
        have = {json.loads(l).get("id") for l in open(path, encoding="utf-8") if l.strip()} \
            if os.path.isfile(path) else set()
        with open(path, "a", encoding="utf-8") as f:
            for row in rs:
                if row["id"] not in have:
                    f.write(json.dumps(row, sort_keys=True) + "\n")
                    new += 1
        files.append(path)
    kit_dir = write_kit_log(session_dir, out_dir, events)
    n_stack = sum(1 for r in rows if r["task"] == "stack")
    line = (f"{time.strftime('%Y-%m-%d %H:%M:%S')} {session} -> runs/{source}: {len(rows)} rows "
            f"({n_stack} stack in {len(stack_ids)} tower(s), {len(rows) - n_stack} place, {new} new). "
            + ("Skipped " + str(sum(skipped.values())) + ": " + "; ".join(f"{n} x {w}" for w, n in skipped.items())
               if skipped else "Nothing skipped") + ".")
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "README.txt"), "a", encoding="utf-8") as f:
        f.write(line + "\n")
    return {"rows": rows, "files": files, "skipped": dict(skipped), "stack_ids": stack_ids, "new": new,
            "kit_dir": kit_dir, "readme": line}


def write_kit_log(session_dir: str, out_dir: str, events: Optional[List[dict]] = None) -> Optional[str]:
    """The session's events as a kit run log the team's import_kit reads (kit/<session>/log.jsonl: "t" seconds
    from the first event, "wall" local time, like realarm/runlog.py), with log.txt and summary.csv beside it.
    (Point import_kit here, not at the session folder: a wall's steps.jsonl looks like a broken run log to it.)"""
    events = events if events is not None else _read_jsonl(os.path.join(session_dir, "steps.jsonl"))
    if not events:
        return None
    session = os.path.basename(os.path.abspath(session_dir).rstrip(os.sep))
    d = os.path.join(out_dir, "kit", session)
    os.makedirs(d, exist_ok=True)
    t0 = float(events[0]["t"])
    with open(os.path.join(d, "log.jsonl"), "w", encoding="utf-8") as f:
        for e in events:
            t = float(e.get("t", t0))
            rec = {"t": round(t - t0, 4), "wall": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)),
                   "kind": f"buildloop_{e.get('kind')}", "t_epoch": t}
            rec.update({k: v for k, v in e.items() if k not in ("t", "kind")})
            f.write(json.dumps(rec) + "\n")
    for name in ("log.txt", "summary.csv"):
        src = os.path.join(session_dir, name)
        if os.path.isfile(src):
            shutil.copy2(src, os.path.join(d, name))
    return d


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m buildloop.export",
                                 description="Turn a buildloop session folder into robot-loop episode rows.")
    ap.add_argument("session_dir")
    ap.add_argument("out_dir")
    ap.add_argument("--source", default="fake", choices=SOURCES,
                    help="robot = real-arm steps only; fake = pretend-cell steps (default)")
    ap.add_argument("--realarm-runs", default=None, help="where realarm run folders are (default runs/realarm)")
    a = ap.parse_args(argv)
    out = export_session(a.session_dir, a.out_dir, a.source, a.realarm_runs)
    print(out["readme"])
    for p in out["files"]:
        print("wrote", p)
    if out["kit_dir"]:
        print(f"session log for the team's importer: {out['kit_dir']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
