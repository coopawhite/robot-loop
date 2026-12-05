"""Issue #21: turn issue21/session.json and the pictures folder into issue21/answers/section_N.md and
issue21/answers/positions.json.  Writes files only; posts nothing.  section_4.md is hand-written and left alone.

python issue21/build_answers.py [--session FILE] [--pictures DIR] [--out DIR]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import i21common as C  # noqa: E402

DRAFT = "**DRAFT for Alastair to OK before anything is posted to issue #21.**\n\n"
SPOTS = ("stack", "free1", "free2", "free3", "free4")
SUCTION_KEYS = ("lifts", "holds_fast_move", "cup_room_long_mm", "cup_room_across_mm", "seat_press_mm", "seats",
                "mass_g")


def jblock(obj) -> str:
    return "```json\n" + json.dumps(obj, indent=1) + "\n```\n"


def warn_lines(entries) -> str:
    ws = [f"- {name}: {w}" for name, e in entries if e for w in (e.get("warnings") or [])]
    return ("\nWarnings when recorded:\n" + "\n".join(ws) + "\n") if ws else ""


def section_1(ses, cfg, pics) -> str:
    return (DRAFT + "## 1. Setup\n\nNot covered by this pack: the repo clone, `uv sync` and `pytest` are done (or not) "
            "separately with the arm-update skill. Nothing recorded here.\n")


def section_2(ses, cfg, pics) -> str:
    h = ses.get("hover300")
    ans = {"touch2_line9_mm": int(cfg["height_limit_mm"])}
    if h:
        ans["hover_300_clear"] = bool(h["clear"])
    s = DRAFT + "## 2. The TOUCH2 height limit\n\n" + jblock(ans)
    s += (f"\nLine 9 of TOUCH2 is `IF R[13]>{cfg['height_limit_mm']},JMP LBL[90]`, read back from the controller "
          "at 12:06 on 5 Dec (40 of 40 lines matching), so the controller's ceiling is "
          f"{cfg['height_limit_mm']} mm above the sheet, not the {cfg['repo_height_limit_mm']} mm in "
          "`calibration/robot.json`. ")
    bx, by = cfg["touch2_box"]["x"], cfg["touch2_box"]["y"]
    rx, ry = cfg["repo_box"]["x"], cfg["repo_box"]["y"]
    s += (f"The box changed at the same time: lines 4-7 now allow X {bx[0]:g} to {bx[1]:g} and Y {by[0]:g} to "
          f"{by[1]:g} (the issue and `calibration/robot.json` still say X {rx[0]:g} to {rx[1]:g}, "
          f"Y {ry[0]:g} to {ry[1]:g}).\n\n")
    if h:
        s += (f"Hover: the cup was jogged to {h['height_mm']:.0f} mm above the sheet at X {h['x']:.0f}, "
              f"Y {h['y']:.0f}; it {'clears' if h['clear'] else 'does NOT clear'} both cameras and the light "
              f"frame ({h['t']}).\n")
        s += warn_lines([("hover", h)])
    else:
        s += ("`hover_300_clear` is left out on purpose: the 300 mm hover has NOT been tested yet. It will be "
              "added once Alastair has jogged the cup there.\n")
    s += ("\nNotes for the sim: the robot's tool 1 reports the flange, so with the cup tip on the sheet the pendant "
          f"reads Z {C.sheet_z(cfg):g} (PR[21]), while the repo's frame puts the sheet at WORLD z -325 (cup tip); "
          "the difference is the 250.283 mm tool. R[13] is the height above PR[21] either way, the same as the "
          "repo's `height`. The 500 mm ceiling is a box, not a promise: the robot_lab kit's reach scan (cup down) "
          "gets about 500-625 mm over the sheet but only about 320 mm at the far -X corner, so the arm itself "
          "refuses some high targets the box allows.\n")
    return s


def _snap_log(pics: Path):
    p = pics / "snap_log.jsonl"
    if not p.exists():
        return []
    out = []
    for line in p.read_text(encoding="utf-8").splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


def section_3(ses, cfg, pics) -> str:
    log = [r for r in _snap_log(pics) if r.get("backend") != "FAKE" or cfg.get("_include_fake")]
    head = DRAFT + "## 3. Which camera is which, and focus\n\n"
    if not log:
        return head + "Nothing recorded yet: run SNAP_ids (three times) first.\n"
    ans, notes = {}, []
    hunts = []
    for role in ("cam_a", "cam_b"):
        dev = int(cfg["cameras"][role])
        recs = [r for r in log if r["device"] == dev]
        if not recs:
            ans[role] = {"device": dev, "backend": None, "autofocus_off": None, "focus_set": None}
            notes.append(f"{role}: device {dev} has no picture yet.")
            continue
        last = recs[-1]
        ans[role] = {"device": dev, "backend": last["backend"], "autofocus_off": bool(last["autofocus_off"]),
                     "focus_set": bool(last["focus_set"])}
        ids = [r["sharpness"] for r in recs if r["shot"] == "ids"]
        if len(ids) >= 3:
            mean = sum(ids) / len(ids)
            spread = (max(ids) - min(ids)) / mean if mean else 0.0
            hunts.append(spread > 0.15)
            notes.append(f"{role}: sharpness over {len(ids)} ids pictures {min(ids):.0f}..{max(ids):.0f} "
                         f"({spread * 100:.0f}% spread).")
        else:
            hunts.append(None)
            notes.append(f"{role}: only {len(ids)} ids picture(s), 3 are needed to judge focus hunting.")
        if last.get("focus_read") is not None:
            notes.append(f"{role}: focus asked {last['focus_asked']}, reads back {last['focus_read']}.")
    ans["focus_hunts"] = None if None in hunts or not hunts else any(hunts)
    a, b = cfg["cameras"]["cam_a"], cfg["cameras"]["cam_b"]
    focus = cfg["focus"]
    s = head + jblock(ans)
    s += (f"\nCamera A is device {a} and camera B is device {b}, as in the robot_lab kit's `cams.json` and the "
          "repo's `calibration/cameras/`; the kit's camera poses (fitted 10:48) put A at about x 44 and B at "
          "about x -421, which matches. Alastair should still glance at the ids pictures, because a replug can "
          "renumber the devices.\n\n")
    s += (f"Focus: these pictures were taken with focus **{focus:g}**, not the 20 in the issue's `snap.py` and "
          "the repo's `body.py` (`FOCUS = 20`). Focus 0 is what the kit locks and what its camera poses were "
          "fitted at, so the pictures match that calibration. If the repo keeps 20, its pictures will be focused "
          "differently from these (and the focal length shifts a little with focus); one of the two should "
          "change so they agree. `autofocus_off` and `focus_set` are what the driver answered to `cap.set`; "
          "DirectShow can answer True and still ignore it, so the sharpness numbers below are the better "
          "check (a heuristic: something moving in view also changes them).\n\n")
    s += "\n".join(f"- {n}" for n in notes) + "\n"
    return s


def section_5(ses, cfg, pics) -> str:
    head = DRAFT + "## 5. The suction test\n\n"
    su = ses.get("suction") or {}
    if not su:
        return head + "Nothing recorded yet.\n"
    ans = {}
    for kind in ("yellow_2x4", "khaki_tall_2x4"):
        if kind in su:
            ans[kind] = {k: su[kind].get(k) for k in SUCTION_KEYS}
    missing = [k for k in ("yellow_2x4", "khaki_tall_2x4") if k not in su]
    s = head + jblock(ans)
    s += ("\nAlastair did every move from the pendant. Cup room is the largest tested offset (long side 5/10/15/20, "
          "across 5/10 mm) that still lifted and held. ")
    for kind, v in su.items():
        how = v.get("seat_measured")
        if isinstance(how, dict):
            s += (f"{kind}: seat press read from the arm's position (Z {how['z_first_touch']} at first touch, "
                  f"{how['z_seated']} seated). ")
        elif how == "did not seat":
            s += f"{kind}: the studs never seated, so `seat_press_mm` is null. "
    if missing:
        s += f"\n\nNot done yet: {', '.join(missing)}."
    s += "\n" + warn_lines(list(su.items()))
    return s


def section_6(ses, cfg, pics) -> str:
    head = DRAFT + "## 6. The stack spot and the free spots\n\n"
    sp = ses.get("spots") or {}
    if not sp:
        return head + "Nothing recorded yet.\n"

    def xyr(e):
        return None if e is None else {"x": e["x"], "y": e["y"], "r": e["r"]}

    ans = {"stack": xyr(sp.get("stack")), "free": [xyr(sp.get(f"free{i}")) for i in range(1, 5)]}
    s = head + jblock(ans)
    s += (f"\nX and Y were read from the controller (tool 1) with the cup tip touching the sheet; R is the taught "
          f"R ({C.taught_r(cfg):g}) plus the brick's angle, folded into -90..90 degrees because a brick looks the "
          "same turned half a turn (TOUCH2 only turns the wrist 90 degrees each way). ")
    bx, by = cfg["touch2_box"]["x"], cfg["touch2_box"]["y"]
    s += (f"Spots are checked against TOUCH2's box today (X {bx[0]:g}..{bx[1]:g}, Y {by[0]:g}..{by[1]:g}) and "
          "the issue's older box, and for at least 40 mm between brick edges (worst case over which way the long "
          "side points).")
    missing = [n for n in SPOTS if n not in sp]
    if missing:
        s += f"\n\nNot recorded yet (null above): {', '.join(missing)}."
    s += "\n" + warn_lines([(n, sp.get(n)) for n in SPOTS])
    return s


def shot_status(ses, cfg, pics):
    """{shot: (complete, entries, why)}"""
    out = {}
    for shot, slots in cfg["shots"].items():
        rec = (ses.get("bricks") or {}).get(shot, {})
        why = []
        pics_ok = all((pics / f"{shot}_{r}.jpg").exists() for r in ("cam_a", "cam_b"))
        if not pics_ok:
            why.append("pictures missing")
        miss = [str(i + 1) for i in range(len(slots)) if str(i + 1) not in rec]
        if miss:
            why.append("bricks not recorded: " + ", ".join(miss))
        entries = [{"kind": rec[str(i + 1)]["kind"], "x": rec[str(i + 1)]["x"], "y": rec[str(i + 1)]["y"],
                    "r": rec[str(i + 1)]["r"], "level": rec[str(i + 1)]["level"]}
                   for i in range(len(slots)) if str(i + 1) in rec]
        out[shot] = (not why, entries, why)
    return out


def positions(ses, cfg, pics):
    st = shot_status(ses, cfg, pics)
    return {"cameras": {"cam_a": int(cfg["cameras"]["cam_a"]), "cam_b": int(cfg["cameras"]["cam_b"])},
            "shots": {shot: e for shot, (ok, e, _) in st.items() if ok}}


def section_7(ses, cfg, pics) -> str:
    head = DRAFT + "## 7. Pictures for perception\n\n"
    st = shot_status(ses, cfg, pics)
    done = [s for s, (ok, _, _) in st.items() if ok]
    if not done and not ses.get("bricks"):
        return head + "Nothing recorded yet.\n"
    s = head + jblock(positions(ses, cfg, pics))
    s += (f"\n{len(done)} of {len(st)} shots are complete (both pictures and every brick); only those are in "
          "`positions.json`. Each brick's X, Y and R were read from the controller with the cup touching the "
          "centre of its top; tower bricks were recorded one at a time as the tower was built. ")
    if "yellow_2x4" in cfg["kinds"]:
        s += ("Kinds use the issue's names (`yellow_2x4`); the repo's code calls that brick `off_white_2x4`. ")
    s += f"The `touching` shot used {' and '.join(k for k, _ in cfg['shots'].get('touching', []))}.\n"
    todo = [f"- {shot}: {'; '.join(why)}" for shot, (ok, _, why) in st.items() if not ok]
    if todo:
        s += "\nStill to do:\n" + "\n".join(todo) + "\n"
    s += warn_lines([(f"{shot} brick {n}", e) for shot, rec in (ses.get("bricks") or {}).items()
                     for n, e in sorted(rec.items())])
    return s


BUILDERS = {1: section_1, 2: section_2, 3: section_3, 5: section_5, 6: section_6, 7: section_7}


def build(session=None, pictures=None, out=None, config=None, include_fake=False):
    cfg = C.load_config(config)
    cfg["_include_fake"] = include_fake          # tests only: count snap.py --fake pictures in section 3
    ses = C.load_session(session)
    pics = Path(pictures) if pictures else Path.home() / "arm_pictures"
    outd = Path(out) if out else C.HERE / "answers"
    outd.mkdir(parents=True, exist_ok=True)
    written = []
    for n, fn in BUILDERS.items():
        p = outd / f"section_{n}.md"
        p.write_text(fn(ses, cfg, pics), encoding="utf-8")
        written.append(p.name)
    p = outd / "positions.json"
    p.write_text(json.dumps(positions(ses, cfg, pics), indent=1) + "\n", encoding="utf-8")
    written.append(p.name)
    return written


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--session")
    ap.add_argument("--pictures")
    ap.add_argument("--out")
    ap.add_argument("--config")
    ap.add_argument("--include-fake", action="store_true", help="tests: use snap.py --fake pictures in section 3")
    a = ap.parse_args(argv)
    w = build(a.session, a.pictures, a.out, a.config, a.include_fake)
    print("Answers written: " + ", ".join(w) + " (section_4.md is hand-written).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
