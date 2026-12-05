"""Writes the double-click launchers in issue21/bat/ from issue21/config.json (CRLF, Windows batch).

python issue21/make_bats.py      (re-run after changing cameras, focus or shots in config.json)
Each launcher: cd to the robot_lab folder, run one command, close by itself after a few seconds on success,
stay open on a warning or an error (exit code not 0).
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import i21common as C  # noqa: E402

PY = r".venv\Scripts\python.exe"
TEMPLATE = """@echo off
rem {desc}
rem Made by issue21\\make_bats.py from issue21\\config.json; edit the config and re-run it rather than this file.
cd /d "%~dp0..\\.."
title {title}
{cmd}
set RC=%errorlevel%
{py} issue21\\build_answers.py >nul 2>&1
if not "%RC%"=="0" goto stay
timeout /t {wait} /nobreak >nul 2>&1
exit /b 0
:stay
echo.
echo Window stays open: check the line above, then press any key to close.
pause >nul
exit /b 1
"""


def bat(cmd_args, title, desc, wait=4):
    return TEMPLATE.format(desc=desc, title=title, cmd=f"{PY} {cmd_args}", py=PY, wait=wait)


def all_bats(cfg) -> dict:
    a, b = cfg["cameras"]["cam_a"], cfg["cameras"]["cam_b"]
    focus = cfg.get("focus", 0)
    fopt = f" --focus {'auto' if focus is None else f'{focus:g}'}" + ("" if cfg.get("mjpg", True) else " --no-mjpg")
    ids = ",".join(str(d) for d in cfg.get("ids_devices", [0, 1, 2, 3]))
    out = {"SNAP_ids.bat": bat(f"issue21\\snap.py ids {ids}{fopt}", "SNAP ids",
                               "Section 3: one picture per webcam (devices " + ids + ") to %USERPROFILE%\\arm_pictures.",
                               wait=6)}
    for shot in cfg["shots"]:
        out[f"SNAP_{shot}.bat"] = bat(f"issue21\\snap.py {shot} cam_a:{a},cam_b:{b}{fopt}", f"SNAP {shot}",
                                      f"Section 7: shot {shot}, arm clear of the sheet first.", wait=5)
    for s in ("stack", "free1", "free2", "free3", "free4"):
        out[f"SPOT_{s}.bat"] = bat(f"issue21\\record.py spot {s}", f"SPOT {s}",
                                   f"Section 6: cup tip touching the sheet at the {s} spot's centre. Reads the arm only.")
    out["HOVER300.bat"] = bat("issue21\\record.py hover300", "HOVER 300",
                              "Section 2: cup about 300 mm above the sheet. Reads the arm, asks one y/n.")
    for short, kind in (("yellow", "yellow_2x4"), ("khaki", "khaki_tall_2x4")):
        out[f"SUCTION_{short}.bat"] = bat(f"issue21\\record.py suction {kind}", f"SUCTION {short}",
                                          f"Section 5: guided y/n and number prompts for one {kind}.")
    for shot, slots in cfg["shots"].items():
        for i, (kind, level) in enumerate(slots, 1):
            out[f"BRICK_{shot}_{i}.bat"] = bat(f"issue21\\record.py brick {shot} {kind} {level} --n {i}",
                                               f"BRICK {shot} {i}",
                                               f"Section 7: cup on the top centre of {shot} brick {i} ({kind}, level {level}).")
    towers = [s for s in cfg["shots"] if s.startswith("tower_")]
    for prev, nxt in zip(towers, towers[1:]):
        out[f"SAME_{nxt}.bat"] = bat(f"issue21\\record.py same {prev} {nxt}", f"SAME {nxt}",
                                     f"Section 7: {nxt} starts as {prev}: copy those bricks (they are covered now).")
    out["SHOW.bat"] = bat("issue21\\record.py show", "SHOW", "What is recorded and what is missing.", wait=10)
    out["BUILD_ANSWERS.bat"] = bat("issue21\\build_answers.py", "BUILD ANSWERS",
                                   "Writes issue21\\answers\\ from session.json and the pictures.", wait=5)
    return out


def main():
    cfg = C.load_config()
    d = C.HERE / "bat"
    d.mkdir(exist_ok=True)
    for old in d.glob("*.bat"):
        old.unlink()
    bats = all_bats(cfg)
    for name, text in bats.items():
        with open(d / name, "w", encoding="ascii", newline="\r\n") as f:
            f.write(text)
    print(f"{len(bats)} launchers written to {d}")


if __name__ == "__main__":
    main()
