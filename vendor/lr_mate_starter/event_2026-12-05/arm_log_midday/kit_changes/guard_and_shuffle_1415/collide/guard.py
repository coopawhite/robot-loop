"""collide/guard.py: the one object the run loop talks to (agent GUARD, collide/SPEC.md part 4).

ON A PLAN FILE (the stable public interface; no robot, no cameras, about 5-15 ms a move):

    from collide.guard import check_plan
    r = check_plan("runs/brick_shuffle/step_07.json", start=[120.0, 440.0, -25.0, -180.0, 0.0, 39.125])
    r["ok"]            # False = do not run it: realarm validation (every dry run / real run) refuses it too
    r["refusals"]      # plain words, one per refused move: "#6 place: hover ...: the wrist camera would hit ..."
    r["moves"]         # per move: i, label, ok, problems, warnings, min_clearance_mm, from/to [x, y, h, angle]
    # start: where the arm is (realarm pose [x, y, z, w, p, r] kit cup-tip frame as in the log's live_precheck,
    #        or a cup pose [x, y, h above the sheet, wrist angle]); None = the first move's path is not checked.
    # closest=True adds per move the closest approach to each thing (poles, cameras, handrail, robot itself).
    python -m collide check PLAN.json [--start x,y,h,angle]     # the same from the command line

INSIDE THE RUN LOOP (realarm/runner.py run_prims(guard=...)):

    g = Guard(cfg)                                      # static model only (poles, base, handrail, the arm itself)
    g = make_guard(cfg, cameras=True)                   # + pole cameras A/B (World), wrist camera, live watch
    why = g.before_move(row, cur_pose, target_pose, log)    # None = go; a string = refuse this move (plain words)
    why = g.after_move(row, target_pose, t_arrived, cup_now, log)   # a string = end the run (the cameras saw something)
    g.after_cup(row, switched, log); g.between_steps(row, log); g.close()
    static_check(rows, cfg, start_pose)                 # the check realarm/validate.py runs on every plan

What it does before each move: checks the straight TOUCH2 move from the live pose to the target with
collide/model.py check_move against a World = the static obstacles (camera poles, robot base, the trolley
handrail from collide/config.json) + what the pole cameras see (when the guard has cameras and the pictures are
fresh) + what the plan itself put down, with the held brick from the cup state, and the target ignored for the
cup / held brick on pick and place contact moves.  It also refuses a move whose wrist turns more than 90 deg low
over the table (the 5 Dec 13:17 near miss), checks the wrist camera's view before a descend, and arms the live
watch (collide/monitor.py) for the move.  Every verdict is logged with timings (collide_guard.jsonl in the run's
log folder).

What it cannot do: stop a move under way (TOUCH2 has no skip condition: an event seen during a move ends the run
when that move is over), or replace the deadman, T1, the e-stop or the cordon in AUTO.  Webcams are not a safety
device.  Nothing here writes a register or commands the robot: it only answers the run loop.
"""
from __future__ import annotations

import copy
import dataclasses
import json
import math
import os
import re
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from . import model as M
from .types import SHEET_Z_WORLD, Capsule, MoveCheck, Obstacle, World

HERE = os.path.dirname(os.path.abspath(__file__))
KIT = os.path.dirname(HERE)
CONFIG = os.path.join(HERE, "config.json")

FALLBACK = {      # used only if collide/config.json cannot be read (keep in step with it)
    "static_check": True, "clearance_mm": 15.0, "step_mm": 10.0, "unseen_policy": "refuse", "unseen_safe_h": 150.0,
    "wrist_turn": {"max_deg": 90.0, "below_h": 200.0, "policy": "refuse"}, "bar_yaw_world_deg": -174.2,
    "check_both_bar_ends": False, "tool": {"camera": {"u": 210.0, "d": 160.0, "width": 94.0, "r": 42.0},
                                           "held_yaw_world_deg": 139.1}, "held_grow_mm": 5.0,
    "rails": [{"enabled": True, "label": "trolley handrail", "axis": [[-304.0, 711.2, 342.4], [-44.0, 713.2, 347.7]],
               "x_range": [-560.0, 210.0], "dia": 31.1, "unc_h_mm": 6.0, "unc_y_mm": 5.0, "extra_below_mm": 40.0,
               "seg_mm": 100.0},
              {"enabled": True, "label": "handrail clamp",
               "box": {"x": [-350.0, -170.0], "y": [665.0, 725.0], "h": [281.0, 365.0]}}],
    "model": {"place_allow_mm": 20.0},
    "held_sizes": {"khaki": [128.0, 64.0, 76.8], "tall": [128.0, 64.0, 76.8], "yellow": [128.0, 64.0, 38.4],
                   "cube": [60.0, 60.0, 60.0]},
    "held_default": [128.0, 64.0, 60.0], "press_guess_mm": 10.0, "target_tol_mm": 30.0,
    "cameras": False, "auto_cameras": False, "no_cameras": "refuse", "fresh_timeout_s": 1.5, "settle_s": 0.15,
    "refresh_s": 20.0, "max_world_age_s": 60.0, "carry_unseen_s": 120.0, "wrist": True, "wrist_policy": "refuse",
    "live_watch": True, "check_start": [120.0, 440.0, 300.0, 0.0], "log_name": "collide_guard.jsonl",
}

NOT_TARGETS = ("pole", "camera", "plate", "base", "rail", "handle", "compressor")
KINEMATIC = re.compile(r"^(the arm cannot do this move|the wrist would be nearly straight|move (start|end): |"
                       r"nothing reachable|J\d would )")


class GuardError(Exception):
    """The guard cannot start (cameras missing with no_cameras = refuse, a static problem in the plan, ...)."""


def _merge(dst: dict, src: dict) -> dict:
    for k, v in (src or {}).items():
        if k.startswith("_"):
            continue
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)
    return dst


def load_cfg(settings_block: Optional[dict] = None, path: Optional[str] = None) -> dict:
    """collide/config.json "guard", overlaid with realarm/settings.json "collide" (minus the on/off keys)."""
    c = copy.deepcopy(FALLBACK)
    try:
        with open(path or CONFIG, encoding="utf-8") as f:
            _merge(c, json.load(f).get("guard", {}))
    except (OSError, ValueError, AttributeError):
        c.setdefault("notes", []).append("collide/config.json not readable: built-in defaults")
    sb = {k: v for k, v in (settings_block or {}).items() if k not in ("enabled", "auto_mode")}
    return _merge(c, sb)


def settings_block(kit_cfg) -> dict:
    return dict(((kit_cfg or {}).get("realarm") or {}).get("collide") or {})


# ------------------------------------------------------------------ static obstacles
def rail_obstacles(gcfg: dict) -> List[Obstacle]:
    """The trolley handrail (and anything else fixed beside the cell) from the config "rails" list: an axis box
    ("box": {x, y, h ranges}) or a bar (p0, p1, top_h / top_h0 / top_h1, under_h / under_h0 / under_h1 or dia) with
    optional uprights (vertical boxes).  All kind "rail", source "static"."""
    out = []
    for n, r in enumerate(gcfg.get("rails") or []):
        if not r.get("enabled", True):
            continue
        label = r.get("label") or f"rail {n + 1}"
        conf = 0.3 if r.get("placeholder") else 0.8
        if r.get("axis"):
            # a straight tube given by two points on its centre line [x, y, h]; boxes seg_mm long along X, each from
            # its own lowest underside to its highest top, grown by the measurement uncertainty
            (ax, ay, ah), (bx_, by_, bh) = [[float(v) for v in q] for q in r["axis"]]
            xr = sorted(float(v) for v in r.get("x_range", [ax, bx_]))
            rad = float(r.get("dia", 32.0)) / 2.0
            uh, uy = float(r.get("unc_h_mm", 0.0)), float(r.get("unc_y_mm", 0.0))
            below = float(r.get("extra_below_mm", 0.0))
            seg = max(10.0, float(r.get("seg_mm", 100.0)))

            def at(x):
                t = (x - ax) / (bx_ - ax)
                return ay + t * (by_ - ay), ah + t * (bh - ah)
            n = max(1, int(math.ceil((xr[1] - xr[0]) / seg)))
            yaw = math.degrees(math.atan2(by_ - ay, bx_ - ax))
            for k in range(n):
                x0 = xr[0] + k * (xr[1] - xr[0]) / n
                x1 = xr[0] + (k + 1) * (xr[1] - xr[0]) / n
                (y0, h0), (y1, h1) = at(x0), at(x1)
                L = math.hypot(x1 - x0, y1 - y0)
                out.append(Obstacle("rail", (x0 + x1) / 2.0, (y0 + y1) / 2.0, (L, 2.0 * (rad + uy)),
                                    min(h0, h1) - rad - uh - below, max(h0, h1) + rad + uh, yaw_deg=yaw,
                                    label=f"{label} [X {x0:.0f}..{x1:.0f}]", source="static", confidence=conf))
        elif r.get("box"):
            bx = r["box"]
            (x0, x1), (y0, y1), (h0, h1) = (sorted(map(float, bx[k])) for k in ("x", "y", "h"))
            out.append(Obstacle("rail", (x0 + x1) / 2.0, (y0 + y1) / 2.0, (x1 - x0, y1 - y0), h0, h1, label=label,
                                source="static", confidence=conf))
        elif r.get("p0") is not None:
            (x0, y0), (x1, y1) = r["p0"], r["p1"]
            d = float(r.get("dia", 40.0))
            t0 = float(r.get("top_h0", r.get("top_h")))
            t1 = float(r.get("top_h1", r.get("top_h")))
            u0 = float(r.get("under_h0", r.get("under_h", t0 - d)))
            u1 = float(r.get("under_h1", r.get("under_h", t1 - d)))
            L = math.hypot(x1 - x0, y1 - y0)
            out.append(Obstacle("rail", (x0 + x1) / 2.0, (y0 + y1) / 2.0, (L + d, d), min(u0, u1), max(t0, t1),
                                yaw_deg=math.degrees(math.atan2(y1 - y0, x1 - x0)), label=label, source="static",
                                confidence=conf))
        for k, u in enumerate(r.get("uprights") or []):
            h0, h1 = sorted(map(float, u["h"]))
            out.append(Obstacle("rail", float(u["x"]), float(u["y"]), tuple(float(v) for v in u["size"]), h0, h1,
                                yaw_deg=float(u.get("yaw_deg", 0.0)), label=f"{label} upright {k + 1}",
                                source="static", confidence=conf))
    return out


def static_obstacles(gcfg: dict, mcfg: Optional[dict] = None) -> List[Obstacle]:
    return M.static_obstacles(cfg=mcfg) + rail_obstacles(gcfg)


def model_cfg(gcfg: dict) -> dict:
    mc = M.load_cfg()
    _merge(mc, gcfg.get("model") or {})
    mc["unseen_policy"] = gcfg["unseen_policy"]
    mc["unseen_safe_h"] = float(gcfg["unseen_safe_h"])
    return mc


def _geoms(gcfg: dict) -> List[Tuple[Optional[float], dict]]:
    """Tool geometries to check: model.py's TOOL_GEOM with the config's "tool" overrides (RAIL: the camera 210 mm
    out along the bar) at the measured bar direction; also the opposite end with check_both_bar_ends, or both
    ends (0 and 180) when the direction is null (not measured).  The tag is None when only one is checked."""
    by = gcfg.get("bar_yaw_world_deg")
    if by is None:
        yaws = [0.0, 180.0]
    else:
        yaws = [float(by)] + ([_angle_wrap(float(by) + 180.0)] if gcfg.get("check_both_bar_ends") else [])
    out = []
    for y in yaws:
        g = copy.deepcopy(M.TOOL_GEOM)
        _merge(g, gcfg.get("tool") or {})
        g["bar_yaw_world_deg"] = y
        out.append((None if len(yaws) == 1 else y, g))
    return out


def _inside(o: Obstacle, x: float, y: float, grow: float) -> bool:
    dx, dy = x - o.x, y - o.y
    if o.shape == "cyl":
        return math.hypot(dx, dy) <= o.size[0] / 2.0 + grow
    c, s = math.cos(math.radians(o.yaw_deg)), math.sin(math.radians(o.yaw_deg))
    return abs(c * dx + s * dy) <= o.size[0] / 2.0 + grow and abs(-s * dx + c * dy) <= o.size[1] / 2.0 + grow


def _angle_wrap(a: float) -> float:
    return (float(a) + 180.0) % 360.0 - 180.0


@dataclasses.dataclass
class _State:
    held: Optional[dict] = None              # {"size": [l, w, h]} while the cup holds something
    held_part: str = ""
    last_contact: Optional[dict] = None      # the contact point the arm is at (for the rise after it)
    remembered: List[Obstacle] = dataclasses.field(default_factory=list)   # what the plan put down
    n_put: int = 0


# ------------------------------------------------------------------ the guard
class Guard:
    """See the module docstring.  cams: realcam.cameras.FreshCams-like (fresh_frames(after, timeout), readers);
    looker(after, cup_pose, held) -> World replaces the camera look (tests); watch: LiveWatch-like; wrist:
    WristGuard-like.  With none of them it checks against the static model only."""

    def __init__(self, kit_cfg, gcfg: Optional[dict] = None, *, cams=None, models_fn=None, s2r=None,
                 looker: Optional[Callable] = None, watch=None, wrist=None, static: Optional[list] = None,
                 out: Optional[Callable] = None, log_path: Optional[str] = None, name: str = "guard"):
        from realarm.config import touch_limits
        self.kc = kit_cfg
        self.c = gcfg if gcfg is not None else load_cfg(settings_block(kit_cfg))
        tl = touch_limits(kit_cfg)
        self.z_ref, self.r_ref, self.v2 = float(tl["pr21_z"]), float(tl["pr21_wpr"][2]), bool(tl["v2"])
        self.mcfg = model_cfg(self.c)
        self.geoms = _geoms(self.c)
        self.static = list(static) if static is not None else static_obstacles(self.c, self.mcfg)
        self.cams, self.models_fn, self.s2r = cams, models_fn, s2r
        self.looker = looker if looker is not None else (self._camera_look if cams is not None else None)
        self.watch, self.wrist = watch, wrist
        self.out = out or (lambda *a: None)
        self.log_path = log_path
        self.name = name
        self.st = _State()
        self.world: Optional[World] = None
        self.world_t: Optional[float] = None
        self.dirty = True
        self.t_arrived: Optional[float] = None
        self.last_cup: Optional[List[float]] = None
        self._ctx: Optional[dict] = None
        self._frames: Tuple[Optional[float], dict] = (None, {})
        self._mem = None                         # per-cell memory for cells the arm hides (camera World)
        self._watch_on = False
        self._reported = None
        self.records: List[dict] = []
        self.counts = {"checked": 0, "refused": 0, "stopped": 0}
        self.lock = threading.Lock()

    # -------------------------------------------------------------- frames and poses
    def cup(self, pose) -> List[float]:
        """realarm pose [x, y, z, w, p, r] (kit cup-tip frame) -> cup pose [x, y, h, angle]."""
        p = [float(v) for v in pose]
        ang = _angle_wrap(p[5] - self.r_ref) if len(p) > 5 else 0.0
        return [p[0], p[1], p[2] - self.z_ref, ang]

    def held_spec(self, part: str) -> dict:
        """{"size": [l, w, h]} of what the cup lifts, grown by held_grow_mm on every side (the cup is a few mm off
        the flange axis and the model has no tool XY offset)."""
        p = (part or "").lower()
        size = next((v for k, v in (self.c.get("held_sizes") or {}).items() if k in p), self.c["held_default"])
        g = 2.0 * float(self.c.get("held_grow_mm", 0.0))
        return {"size": [float(size[0]) + g, float(size[1]) + g, float(size[2])]}

    @property
    def held_yaw(self) -> float:
        """World yaw of the held brick's long side at R[15] = 0 (the model adds R[15])."""
        return float(self.geoms[0][1].get("held_yaw_world_deg", 0.0))

    # -------------------------------------------------------------- logging
    def _record(self, rec: dict, log=None) -> None:
        rec = {"t": round(time.time(), 3), "wall": time.strftime("%H:%M:%S"), "guard": self.name, **rec}
        self.records.append(rec)
        if len(self.records) > 2000:
            del self.records[:-1000]
        path = None
        if log is not None and getattr(log, "folder", None):
            path = os.path.join(log.folder, self.c.get("log_name", "collide_guard.jsonl"))
        elif self.log_path:
            path = self.log_path
        if path:
            try:
                with open(path, "a", encoding="utf-8") as f:
                    f.write(json.dumps(rec, default=_jdefault) + "\n")
            except OSError:
                pass

    # -------------------------------------------------------------- the check itself
    def check(self, p0, p1, world: World, held=None, ignore=(), contact=None) -> MoveCheck:
        """check_move for every tool geometry in play (both bar ends while the bar direction is not measured) + the
        wrist-turn rule.  ok False = refuse.  Kinematic notes from the model (reach, J5, joint limits) are kept as
        warnings: realarm/validate.py is the authority on those."""
        refuse, warn, hits, mins = [], [], [], []
        per = []
        for tag, g in self.geoms:
            mc = M.check_move(p0, p1, world, held=held, clearance_mm=float(self.c["clearance_mm"]), ignore=ignore,
                              step_mm=float(self.c["step_mm"]), contact=contact, cfg=self.mcfg, geom=g)
            mins.append(mc.min_clearance_mm)
            hits += mc.hits
            per.append((tag, mc))
        for tag, mc in per:
            # the same words from every bar direction need no note; otherwise say which end it was
            sfx = "" if tag is None else f" [tool bar camera end at {tag:.0f} deg: both ends checked]"
            for p in mc.problems:
                s = "" if all(p in m.problems for _, m in per) else sfx
                (warn if KINEMATIC.match(p) else refuse).append(p + s)
            warn += [w + ("" if all(w in m.warnings for _, m in per) else sfx) for w in mc.warnings]
        wt = self.c.get("wrist_turn") or {}
        turn = abs(float(p1[3]) - float(p0[3]))
        low = min(float(p0[2]), float(p1[2]))
        if wt and turn > float(wt.get("max_deg", 90.0)) and low < float(wt.get("below_h", 200.0)):
            t = (f"the wrist turns {turn:.0f} deg in one move only {low:.0f} mm above the sheet (limit "
                 f"{float(wt['max_deg']):.0f} deg below {float(wt['below_h']):.0f} mm; 5 Dec 13:17 near miss): turn "
                 f"it high up first")
            (refuse if wt.get("policy", "refuse") == "refuse" else warn).append(t)
        refuse = list(dict.fromkeys(refuse))
        warn = list(dict.fromkeys(warn))
        hits.sort(key=lambda h: h.clearance_mm)
        return MoveCheck(not refuse, min(mins) if mins else M.INF, refuse, warn, hits)

    def closest(self, p0, p1, world: World, held=None, ignore=(), contact=None) -> Dict[str, dict]:
        """For people and logs: the closest approach of the robot to each thing (poles, cameras, rail, the robot's
        own base / shoulder, the table for parts other than the cup and held brick), whatever the verdict."""
        mc = copy.deepcopy(self.mcfg)
        mc["self_clearance_mm"] = 400.0
        out: Dict[str, dict] = {}
        for tag, g in self.geoms:
            r = M.check_move(p0, p1, world, held=held, clearance_mm=400.0, ignore=ignore,
                             step_mm=float(self.c["step_mm"]), contact=contact, cfg=mc, geom=g)
            for h in r.hits:
                if h.obstacle == "the table" and (h.part == "cup" or h.part.startswith("held")):
                    continue
                if h.obstacle in ignore:
                    continue
                key = re.sub(r" \[X [-\d.]+\.\.[-\d.]+\]$", "", re.sub(r" #\d+$", "", h.obstacle))
                if key not in out or h.clearance_mm < out[key]["clearance_mm"]:
                    out[key] = {"clearance_mm": round(h.clearance_mm, 1), "part": h.part,
                                "at": [round(v, 1) for v in h.at], "s": round(h.s, 3),
                                **({} if tag is None else {"bar_end_deg": tag})}
        return dict(sorted(out.items(), key=lambda kv: kv[1]["clearance_mm"]))

    # -------------------------------------------------------------- what is the move doing?
    def _assemble(self, base: World, extra: Sequence[Obstacle] = ()) -> World:
        obs, seen = [], {}
        for o in list(base.obstacles) + list(self.st.remembered) + list(extra):
            lab = o.label or o.kind
            n = seen.get(lab, 0)
            seen[lab] = n + 1
            if n or not o.label:
                o = dataclasses.replace(o, label=lab if not n else f"{lab} #{n + 1}")
            obs.append(o)
        return World(obstacles=obs, heightmap=base.heightmap, stamp=base.stamp, notes=list(base.notes))

    def _target(self, mode: str, p1, part: str, world: World) -> Tuple[List[str], Optional[Obstacle], dict]:
        """The thing a contact move may touch: the brick being picked (pick) or the surface under the held brick
        (place).  Returns (labels to ignore, a box from the plan that stands for it in the height map, info)."""
        if mode == "pick":
            l, w, hh = M.held_size(self.held_spec(part))
            top_exp = p1[2] + float(self.c["press_guess_mm"])
            top_box = p1[2] + float(self.mcfg["press_allow_mm"])
        else:
            l, w, hh = M.held_size(self.st.held)
            top_exp = p1[2] - hh
            top_box = top_exp + float(self.mcfg["place_allow_mm"])
        yaw = p1[3] + self.held_yaw
        labels = []
        for o in world.obstacles:
            if o.kind in NOT_TARGETS:
                continue
            if _inside(o, p1[0], p1[1], 15.0) and abs(o.h1 - top_exp) <= float(self.c["target_tol_mm"]):
                labels.append(o.label)
        synth = None
        if world.heightmap is not None:
            synth = Obstacle("target", p1[0], p1[1], (l, w), -5.0, max(0.0, top_box), yaw_deg=yaw,
                             label="the target (from the plan)", source="plan")
            labels.append(synth.label)
        return labels, synth, {"size": [l, w, hh], "yaw": yaw, "top_expected": round(top_exp, 1)}

    def _context(self, row: dict, p0, p1, world: World) -> dict:
        side = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        vert = side <= float(self.mcfg["contact_max_sideways_mm"])
        held = self.st.held
        ctx = {"held": held, "contact": None, "ignore": [], "extra": [], "kind": "travel", "target": None}
        lc = self.st.last_contact
        if row.get("contact") and vert and p1[2] < p0[2] - 0.5:
            mode = "place" if held else "pick"
            labels, synth, info = self._target(mode, p1, row.get("part", ""), self._assemble(world))
            ctx.update(contact=mode, ignore=labels, extra=[synth] if synth else [], kind="descend",
                       target={"mode": mode, "x": p1[0], "y": p1[1], "h": p1[2], "angle": p1[3], "labels": labels,
                               "synth": synth, **info})
        elif (lc is not None and vert and p1[2] >= p0[2] - 0.5 and math.hypot(p0[0] - lc["x"], p0[1] - lc["y"]) <= 5.0
              and p0[2] <= lc["h"] + 1.0):
            ctx.update(contact="place" if held else "pick", ignore=list(lc["labels"]),
                       extra=[lc["synth"]] if lc.get("synth") else [], kind="rise", target=lc)
        return ctx

    # -------------------------------------------------------------- the camera World
    def _camera_look(self, after: float, cup, held) -> World:
        frames, info = self.cams.fresh_frames(after=after, timeout=float(self.c["fresh_timeout_s"]))
        self._frames = (after, frames)
        poles = {r: frames[r] for r in ("A", "B") if frames.get(r) is not None}
        miss = [r for r in ("A", "B") if r not in poles]
        if miss:
            raise GuardError(f"no fresh picture from pole camera {', '.join(miss)} "
                             f"({'; '.join(str((info.get(r) or {}).get('note', 'no frame')) for r in miss)})")
        models = self.models_fn(poles) or {}
        miss = [r for r in ("A", "B") if r not in models]
        if miss:
            raise GuardError(f"pole camera {', '.join(miss)} has no pose (realcam/poses.json): run realcam locate")
        caps = M.capsules_at(cup, held)
        from .scene import build_world
        return build_world(poles, models, self.s2r, robot_caps=caps, static=self.static)

    def _remember(self, w: World, now: float) -> World:
        """Cells the arm hides now keep what a look up to carry_unseen_s ago saw there; what the plan put down
        stays until a look really sees its place."""
        hm = w.heightmap
        if hm is None:
            return w
        m = self._mem
        if m is None or m["h"].shape != hm.h.shape or m["x0"] != hm.x0 or m["y0"] != hm.y0:
            m = self._mem = {"h": np.zeros(hm.h.shape), "t": np.full(hm.h.shape, -1e18), "x0": hm.x0, "y0": hm.y0}
        seen = np.asarray(hm.seen, bool)
        m["h"][seen] = np.asarray(hm.h, float)[seen]
        m["t"][seen] = now
        carry = ~seen & (now - m["t"] <= float(self.c["carry_unseen_s"]))
        H = np.asarray(hm.h, float).copy()
        S = seen.copy()
        H[carry] = m["h"][carry]
        S[carry] = True
        keep = []
        for o in self.st.remembered:
            cells = self._cells(hm, o, 0.0)
            if cells is not None and cells.any() and seen[cells].all():
                continue                         # the cameras see its place now: the map has it
            keep.append(o)
        self.st.remembered = keep
        nw = World(obstacles=w.obstacles, heightmap=dataclasses.replace(hm, h=H, seen=S), stamp=w.stamp,
                   notes=list(w.notes) + ([f"{int(carry.sum())} cells hidden now (by the arm) keep the last look's "
                                           f"heights"] if carry.any() else []))
        return nw

    @staticmethod
    def _cells(hm, o: Obstacle, grow: float):
        ny, nx = hm.h.shape
        X = hm.x0 + np.arange(nx)[None, :] * hm.cell + np.zeros((ny, 1))
        Y = hm.y0 + np.arange(ny)[:, None] * hm.cell + np.zeros((1, nx))
        c, s = math.cos(math.radians(o.yaw_deg)), math.sin(math.radians(o.yaw_deg))
        dx, dy = X - o.x, Y - o.y
        return (np.abs(c * dx + s * dy) <= o.size[0] / 2.0 + grow) & (np.abs(-s * dx + c * dy) <= o.size[1] / 2.0 + grow)

    def _world_for(self, p0, held, ms: dict) -> Tuple[Optional[World], str, Optional[str]]:
        """(World, where it came from, refusal or None)."""
        static = World(obstacles=list(self.static), notes=["static obstacles only (no camera look)"])
        if self.looker is None:
            return static, "static", None
        now = time.monotonic()
        age = None if self.world_t is None else now - self.world_t
        if not (self.world is None or self.dirty or age > float(self.c["refresh_s"])):
            return self.world, f"cameras ({age:.1f} s old)", None
        t = time.perf_counter()
        try:
            after = (self.t_arrived if self.t_arrived is not None else now) + float(self.c["settle_s"])
            w = self.looker(after=max(after, now - 0.0) if self.t_arrived is None else after, cup=p0, held=held)
            ms["look"] = round((time.perf_counter() - t) * 1000.0, 1)
            self.world, self.world_t, self.dirty = self._remember(w, time.monotonic()), time.monotonic(), False
            return self.world, "cameras (fresh look)", None
        except Exception as e:                      # noqa: BLE001 -- no look = fail closed by policy
            ms["look"] = round((time.perf_counter() - t) * 1000.0, 1)
            why = f"{type(e).__name__}: {e}" if not isinstance(e, GuardError) else str(e)
            if self.world is not None and not self.dirty and age is not None and age <= float(self.c["max_world_age_s"]):
                return self.world, f"cameras (last look, {age:.0f} s old: new look failed: {why})", None
            if self.c.get("no_cameras", "refuse") == "static":
                return static, f"static (camera look failed: {why})", None
            return None, "none", (f"collision guard: the pole cameras gave no usable look ({why}): move refused "
                                  f"(collide no_cameras = refuse)")

    # -------------------------------------------------------------- wrist camera before a descend
    def _wrist_frame(self):
        if self.cams is None:
            return None
        after = (self.t_arrived or time.monotonic()) + float(self.c["settle_s"])
        t_f, fr = self._frames
        if t_f is not None and t_f >= after and fr.get("wrist") is not None:
            return fr["wrist"]
        if "wrist" not in (getattr(self.cams, "readers", None) or {"wrist": 1}):
            return None
        frames, _ = self.cams.fresh_frames(after=after, timeout=float(self.c["fresh_timeout_s"]))
        self._frames = (after, frames)
        return frames.get("wrist")

    def _wrist_check(self, ctx: dict, p0, ms: dict) -> Tuple[Optional[str], Optional[dict]]:
        if self.wrist is None or ctx["kind"] != "descend" or not self.c.get("wrist", True):
            return None, None
        frame = self._wrist_frame()
        if frame is None:
            return None, {"skipped": "no wrist picture"}
        tg = ctx["target"]
        held = self.st.held
        part = (self.st.held_part if held else "") or ""
        if tg["mode"] == "pick":
            pk = str(ctx.get("part") or "").lower()
            colour = next((c for c in ("yellow", "khaki", "green", "orange", "white", "tan") if c in pk), None)
            expect = {"what": "cube" if "cube" in pk else "brick", "colour": colour, "held": False,
                      "hover_h": max(10.0, p0[2] - tg["top_expected"])}
            if "cube" not in pk:
                expect["footprint_mm"] = tg["size"][:2]
        else:
            expect = {"what": "tower_top" if tg["labels"] and tg["labels"] != ["the target (from the plan)"]
                      else "bare_sheet", "held": True, "held_colour": next(
                          (c for c in ("yellow", "khaki", "green", "orange") if c in part.lower()), None),
                      "hover_h": max(10.0, p0[2] - tg["top_expected"])}
        t = time.perf_counter()
        r = self.wrist.check_below(frame, expect)
        ms["wrist"] = round((time.perf_counter() - t) * 1000.0, 1)
        res = {k: r.get(k) for k in ("ok", "reason", "score", "offset_mm", "unsure")}
        res["expect"] = expect
        if not r.get("ok", False) and self.c.get("wrist_policy", "refuse") == "refuse":
            return (f"collision guard: the wrist camera does not see what the plan expects under the cup "
                    f"({r.get('reason', '?')}): descend refused"), res
        return None, res

    # -------------------------------------------------------------- live watch
    def _caps_along(self, p0, p1, held):
        cache: Dict[float, list] = {}
        seed = [None]

        def f(s: float) -> List[Capsule]:
            s = round(float(s), 4)
            if s not in cache:
                pose = [a + s * (b - a) for a, b in zip(p0, p1)]
                j = M.joints_for(pose, seed[0])
                if j is not None:
                    seed[0] = j
                cache[s] = [] if j is None else M.robot_capsules(j, held)
            return cache[s]
        return f

    def _watch_reason(self) -> Optional[str]:
        if self.watch is None or not self._watch_on:
            return None
        try:
            if getattr(self.watch, "_th", None) is None:
                self.watch.poll()
            ev = self.watch.tripped()
        except Exception as e:                      # noqa: BLE001 -- a broken watcher fails closed
            return f"collision guard: the live watch failed ({type(e).__name__}: {e}): run stopped"
        if ev is None or getattr(ev, "severity", "stop") != "stop":
            return None
        return (f"the cameras saw something: {ev.text} (camera {ev.cam}, {ev.kind}); run stopped between moves "
                f"(nothing can stop a move under way)")

    def _arm_watch(self, p0, p1, held, world, ms: dict) -> Optional[str]:
        if self.watch is None or not self.c.get("live_watch", True):
            return None
        t = time.perf_counter()
        try:
            self.watch.stop()
            self.watch.arm(p0, p1, self._caps_along(p0, p1, held), world)
            self.watch.start()
            self._watch_on = True
        except Exception as e:                      # noqa: BLE001
            ms["watch_arm"] = round((time.perf_counter() - t) * 1000.0, 1)
            return f"collision guard: the live watch could not start ({type(e).__name__}: {e}): move refused"
        ms["watch_arm"] = round((time.perf_counter() - t) * 1000.0, 1)
        ev = self.watch.tripped()
        if ev is not None and getattr(ev, "severity", "stop") == "stop":
            return f"collision guard: the cameras are not ready for this move ({ev.text}, camera {ev.cam}): refused"
        return None

    # -------------------------------------------------------------- the run loop's hooks
    def between_steps(self, row: dict, log=None) -> Optional[str]:
        why = self._watch_reason()
        if why and self._reported != why:
            self._reported = why
            self.counts["stopped"] += 1
            self._record({"kind": "watch_stop", "step": row.get("i"), "reason": why}, log)
            if log is not None:
                log.event("collide_stop", step=row.get("i"), reason=why)
        return why

    def before_move(self, row: dict, cur, pose, log=None) -> Optional[str]:
        """None = the move may go.  A string = refuse it (the run loop ends the run, nothing is sent)."""
        t0 = time.perf_counter()
        ms: dict = {}
        try:
            why = self.between_steps(row, log)
            if why:
                return why
            p0, p1 = self.cup(cur), self.cup(pose)
            held = self.st.held
            base, src, why = self._world_for(p0, held, ms)
            rec = {"kind": "move", "step": row.get("i"), "label": row.get("label"),
                   "from": [round(v, 1) for v in p0], "to": [round(v, 1) for v in p1], "world": src,
                   "held": None if held is None else held["size"]}
            if why:
                return self._refuse(rec, why, ms, t0, log)
            ctx = self._context(row, p0, p1, base)
            ctx["part"] = row.get("part", "")
            world = self._assemble(base, ctx["extra"])
            t = time.perf_counter()
            mc = self.check(p0, p1, world, held=held, ignore=ctx["ignore"], contact=ctx["contact"])
            ms["check"] = round((time.perf_counter() - t) * 1000.0, 1)
            self.counts["checked"] += 1
            rec.update({"contact": ctx["contact"], "ignore": ctx["ignore"], "move_kind": ctx["kind"],
                        "ok": mc.ok, "min_clearance_mm": round(float(mc.min_clearance_mm), 1),
                        "problems": mc.problems, "warnings": mc.warnings,
                        "hits": [dataclasses.asdict(h) for h in mc.hits[:5]],
                        "n_obstacles": len(world.obstacles),
                        "unseen_cells": None if world.heightmap is None else int((~np.asarray(
                            world.heightmap.seen, bool)).sum())})
            self._ctx = {**ctx, "p0": p0, "p1": p1}
            if not mc.ok:
                return self._refuse(rec, "collision guard: " + "; ".join(mc.problems[:3]), ms, t0, log)
            why, wres = self._wrist_check(ctx, p0, ms)
            if wres is not None:
                rec["wrist"] = wres
            if why:
                return self._refuse(rec, why, ms, t0, log)
            why = self._arm_watch(p0, p1, held, world, ms)
            if why:
                return self._refuse(rec, why, ms, t0, log)
            ms["total"] = round((time.perf_counter() - t0) * 1000.0, 1)
            rec["ms"] = ms
            self._record(rec, log)
            if log is not None:
                log.event("collide_ok", step=row.get("i"), min_clearance_mm=rec["min_clearance_mm"],
                          world=src, ms=ms["total"], warnings=mc.warnings[:2])
            return None
        except Exception as e:                      # noqa: BLE001 -- a guard crash fails closed
            return self._refuse({"kind": "move", "step": row.get("i"), "label": row.get("label")},
                                f"collision guard error ({type(e).__name__}: {e}): move refused", ms, t0, log)

    def _refuse(self, rec: dict, why: str, ms: dict, t0: float, log) -> str:
        ms["total"] = round((time.perf_counter() - t0) * 1000.0, 1)
        rec.update({"ok": False, "reason": why, "ms": ms})
        self.counts["refused"] += 1
        self._record(rec, log)
        if log is not None:
            log.event("collide_refused", step=rec.get("step"), reason=why)
        return why

    def after_move(self, row: dict, pose, t_arrived: float, cup_now: Optional[int] = None, log=None) -> Optional[str]:
        """The move was read back.  cup_now: R[14] sent with it (1 grip, 2 let go).  A string = end the run."""
        self.t_arrived = t_arrived
        p = self.cup(pose)
        self.last_cup = p
        ctx = self._ctx or {}
        self._ctx = None
        self.st.last_contact = ctx.get("target") if ctx.get("kind") == "descend" else None
        if cup_now is not None:
            self._cup_change(cup_now == 1, row, p, log)
        why = self._watch_reason()
        if why:
            self.counts["stopped"] += 1
            self._reported = why
            self._record({"kind": "watch_stop", "step": row.get("i"), "reason": why}, log)
            if log is not None:
                log.event("collide_stop", step=row.get("i"), reason=why)
        return why

    def after_cup(self, row: dict, switched: bool, log=None) -> None:
        """A vacuum step that did switch the cup (TOUCH2 R[14] or the operator)."""
        if switched and self.last_cup is not None:
            self._cup_change(bool(row.get("vacuum")), row, self.last_cup, log)

    def _cup_change(self, on: bool, row: dict, p, log) -> None:
        tg = self.st.last_contact
        if on and self.st.held is None:
            spec = self.held_spec(row.get("part", ""))
            if tg is not None and tg.get("mode") == "pick":
                # what the cup lifted stood on something (h >= 0) with its top at most press_allow above the cup:
                # it cannot be taller than that, whatever the plan calls it
                cap = max(5.0, float(tg["h"]) + float(self.mcfg["press_allow_mm"]) - 1.0)   # 1 mm: not a tie
                spec = {"size": [spec["size"][0], spec["size"][1], min(float(spec["size"][2]), cap)]}
            self.st.held = spec
            self.st.held_part = row.get("part", "")
            if tg is not None:                      # the picked thing is on the cup now: forget it on the table
                self.st.remembered = [o for o in self.st.remembered if o.label not in tg.get("labels", [])
                                      and not _inside(o, tg["x"], tg["y"], 10.0)]
                if self._mem is not None and self.world is not None and self.world.heightmap is not None:
                    box = Obstacle("picked", tg["x"], tg["y"], tuple(tg["size"][:2]), 0.0, 1.0, yaw_deg=tg["yaw"])
                    cells = self._cells(self.world.heightmap, box, 15.0)
                    self._mem["h"][cells] = 0.0
                    self._mem["t"][cells] = time.monotonic()
            self.dirty = True
        elif not on and self.st.held is not None:
            l, w, hh = M.held_size(self.st.held)
            top = p[2] + float(self.c["press_guess_mm"])      # its top is where the pressed cup let go of it
            self.st.n_put += 1
            self.st.remembered.append(Obstacle(
                "brick", p[0], p[1], (l, w), max(0.0, top - hh), top,
                yaw_deg=p[3] + self.held_yaw,
                label=f"what the plan just put down #{self.st.n_put}", source="plan"))
            if tg is not None:
                tg = dict(tg)
                tg["labels"] = list(tg.get("labels", [])) + [self.st.remembered[-1].label]
                self.st.last_contact = tg
            self.st.held, self.st.held_part = None, ""
            self.dirty = True
        self._record({"kind": "cup", "step": row.get("i"), "on": on,
                      "held": None if self.st.held is None else self.st.held["size"]}, log)

    def close(self) -> None:
        if self.watch is not None:
            try:
                self.watch.stop()
            except Exception:                       # noqa: BLE001
                pass
        self._watch_on = False
        if getattr(self, "_own_cams", False) and self.cams is not None:
            try:
                self.cams.close()
            except Exception:                       # noqa: BLE001
                pass

    # -------------------------------------------------------------- a whole plan, offline
    def preflight(self, rows: List[dict], start_pose=None, cup_switches: Optional[bool] = None,
                  closest: bool = False) -> List[dict]:
        """Run the plan's moves through this guard in order (cup state followed as run_prims does), without a
        robot.  start_pose None: the first move's path is not checked (only where it ends).  Returns one dict per
        move: {"i", "label", "ok", "problems", "warnings", "min_clearance_mm", "closest"?}."""
        cup_switches = True if cup_switches is None else cup_switches
        out, merged = [], set()
        cur = list(start_pose) if start_pose is not None else None
        for k, row in enumerate(rows):
            if row.get("kind") == "move" and row.get("pose") is not None:
                pose = list(row["pose"])
                first = cur is None
                frm = pose if first else cur
                p0, p1 = self.cup(frm), self.cup(pose)
                ctx = self._context(row, p0, p1, World(obstacles=list(self.static)))
                world = self._assemble(World(obstacles=list(self.static)), ctx["extra"])
                mc = self.check(p0, p1, world, held=self.st.held, ignore=ctx["ignore"], contact=ctx["contact"])
                r = {"i": row.get("i"), "label": row.get("label"), "ok": mc.ok, "problems": mc.problems,
                     "warnings": mc.warnings + (["the path of the first move is not checked (where the arm starts is "
                                                 "not known here): only where it ends"] if first else []),
                     "min_clearance_mm": round(float(mc.min_clearance_mm), 1), "from": [round(v, 1) for v in p0],
                     "to": [round(v, 1) for v in p1], "held": self.st.held is not None, "contact": ctx["contact"]}
                if closest:
                    r["closest"] = self.closest(p0, p1, world, self.st.held, ctx["ignore"], ctx["contact"])
                out.append(r)
                self._ctx = {**ctx, "p0": p0, "p1": p1}
                cup_now = None
                nxt = rows[k + 1] if k + 1 < len(rows) else None
                if (self.v2 and row.get("contact") and nxt is not None and nxt.get("kind") == "vacuum"
                        and nxt.get("ok", True)):
                    cup_now = 1 if nxt.get("vacuum") else 2
                    merged.add(nxt.get("i"))
                self.after_move(row, pose, time.monotonic(), cup_now, None)
                cur = pose
            elif row.get("kind") == "vacuum" and row.get("i") not in merged:
                self.after_cup(row, cup_switches, None)
        return out


def _jdefault(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if dataclasses.is_dataclass(o):
        return dataclasses.asdict(o)
    return str(o)


# ------------------------------------------------------------------ the check every realarm plan gets
def static_check(rows: List[dict], kit_cfg, start_pose=None, gcfg: Optional[dict] = None) -> dict:
    """realarm/validate.py calls this for every plan (dry run, real run, AUTO attempt, practice): the moves
    against the static model (poles, base, handrail, the arm itself, the held brick, the wrist-turn rule).
    {"ok", "per_row": {i: {"problems", "warnings", "min_clearance_mm"}}, "ms"} ."""
    t0 = time.perf_counter()
    g = Guard(kit_cfg, gcfg, name="static")
    res = g.preflight(rows, start_pose)
    per = {r["i"]: r for r in res}
    return {"ok": all(r["ok"] for r in res), "per_row": per, "ms": round((time.perf_counter() - t0) * 1000.0, 1),
            "bar_yaw": g.c.get("bar_yaw_world_deg"),
            "rails": [o.label for o in rail_obstacles(g.c)]}


def check_plan(plan, start=None, cfg=None, gcfg: Optional[dict] = None, closest: bool = False) -> dict:
    """A plan (file path or dict, realarm plan JSON) against the static collision model, expanded exactly as
    realarm expands it (hover / descend / rise, TOUCH2 cup).  See the module docstring.  Never touches a robot."""
    from realarm import config as RC
    from realarm import plan as RP
    from realarm.validate import validate
    cfg = cfg or RC.load()
    if isinstance(plan, (str, os.PathLike)):
        plan = RP.load(str(plan))
    st = cfg["realarm"]
    norm = RP.normalise(plan, st)
    tl = RC.touch_limits(cfg)
    start_pose = None
    if start is not None:
        s = [float(v) for v in start]
        start_pose = s if len(s) == 6 else [s[0], s[1], s[2] + float(tl["pr21_z"]), -180.0, 0.0,
                                             float(tl["pr21_wpr"][2]) + (s[3] if len(s) > 3 else 0.0)]
    cfg2 = copy.deepcopy(cfg)
    cfg2["realarm"]["collide"] = dict(cfg2["realarm"].get("collide") or {}, static_check=False)
    rep = validate(plan, cfg2, profile="touch", start_pose=start_pose)        # expansion only (+ its own checks)
    t0 = time.perf_counter()
    g = Guard(cfg, gcfg, name="check_plan")
    moves = g.preflight(rep["prims"], start_pose, closest=closest)
    return {"ok": all(m["ok"] for m in moves), "refusals": [f"#{m['i'] + 1} {m['label']}: {p}" for m in moves
                                                          for p in m["problems"]],
            "moves": moves, "ms": round((time.perf_counter() - t0) * 1000.0, 1), "plan_problems": norm["problems"],
            "validation_problems": rep["problems"], "bar_yaw_world_deg": g.c.get("bar_yaw_world_deg"),
            "rails": [o.label for o in rail_obstacles(g.c)], "start": start_pose}


# ------------------------------------------------------------------ a guard with the real cameras
def guard_wanted(kit_cfg, flag: Optional[bool], mode: str = "t1") -> bool:
    """--guard / --no-guard win; else realarm/settings.json collide.enabled; AUTO: on unless collide.auto_mode
    is false."""
    if flag is not None:
        return bool(flag)
    sb = settings_block(kit_cfg)
    if mode == "auto":
        return bool(sb.get("auto_mode", True)) or bool(sb.get("enabled", False))
    return bool(sb.get("enabled", False))


def make_guard(kit_cfg, *, cameras: Optional[bool] = None, mode: str = "t1", cams=None, out=print,
               gcfg: Optional[dict] = None) -> Guard:
    """The live guard.  cameras None: collide config 'cameras' (or 'auto_cameras' in AUTO).  cams: reuse an
    already open FreshCams-like (practice: the eyes' cameras).  Raises GuardError when cameras are wanted but
    the pole cameras will not open and no_cameras is refuse."""
    c = gcfg or load_cfg(settings_block(kit_cfg))
    use = cameras if cameras is not None else bool(c.get("auto_cameras" if mode == "auto" else "cameras", True))
    if not use:
        out("collision guard: ON, static model only (poles, robot base, handrail, held brick, wrist turns); "
            "no cameras")
        return Guard(kit_cfg, c, out=out)
    own = cams is None
    from realcam.calib import Sheet2Robot
    from realcam import paths as rpaths
    from realcam.cameras import FreshCams, cam_models, cams_cfg, open_role
    d = rpaths.load("sheet2robot.json")
    if d is None:
        raise GuardError("no realcam/sheet2robot.json (python -m realcam sheet2robot)")
    s2r = Sheet2Robot(d)
    if own:
        cc = cams_cfg()
        caps, bad = {}, []
        for r in ("A", "B", "wrist"):
            if r not in cc:
                (bad.append(f"{r}: not in realcam/cams.json") if r != "wrist" else None)
                continue
            try:
                caps[r] = open_role(r, cc)[0]
            except (Exception, SystemExit) as e:   # noqa: BLE001
                if r != "wrist":
                    bad.append(f"{r}: {e}")
        if bad:
            for cap in caps.values():
                try:
                    cap.release()
                except Exception:                   # noqa: BLE001
                    pass
            if c.get("no_cameras", "refuse") == "static":
                out("collision guard: cameras did not open (" + "; ".join(bad) + "): static model only")
                return Guard(kit_cfg, c, out=out)
            raise GuardError("the guard needs pole cameras A and B but " + "; ".join(bad) + " (is realcam record or "
                             "another program holding them?  Or set collide cameras false in realarm/settings.json "
                             "for the static-only guard)")
        cams = FreshCams(caps)
    from .monitor import LiveWatch
    watch = LiveWatch(cams, cam_models, s2r) if c.get("live_watch", True) else None
    wrist = None
    if c.get("wrist", True) and "wrist" in (getattr(cams, "readers", None) or {}):
        from .wrist import WristGuard
        wrist = WristGuard()
    g = Guard(kit_cfg, c, cams=cams, models_fn=cam_models, s2r=s2r, watch=watch, wrist=wrist, out=out)
    g._own_cams = own
    out(f"collision guard: ON with cameras {', '.join(sorted(getattr(cams, 'readers', {}) or {}))} (World every "
        f"{float(c['refresh_s']):.0f} s and after each pick / place; live watch {'on' if watch else 'off'}; wrist "
        f"check {'on' if wrist else 'off'})")
    return g


def refusal_text(res: dict, limit: int = 3) -> str:
    """Plain words for a static_check result."""
    bad = [r for r in res["per_row"].values() if not r["ok"]]
    return "; ".join(f"#{r['i'] + 1} {r['label']}: {r['problems'][0]}" for r in bad[:limit]) + \
        (f" (+{len(bad) - limit} more)" if len(bad) > limit else "")
