"""Where the suction cup goes on a brick's top.

The cup's lip is a 42 mm circle.  It seals on flat top surface only: it must stay off every stud (19.2 mm
circles, kept at least 1 mm away) and inside the top face (1 mm in from the edges, more for the chamfered end
face of a standing D7).  Candidate cup centres are tried on a 1 mm grid over the top; each gets a seal score
(the share of the lip circle that lies on flat top, 1.0 = full seal) and a lever penalty (distance from the
centre of the top: the brick hangs off-centre and swings or peels).  Neighbours taller than the brick next to
the cup take candidates near them away (the cup body would hit them), and something stacked on the brick makes
it unpickable (score 0).

Numbers for the 5 Dec bricks (lip 42, studs 19.2 at u +-48, v +-16, 1 mm clearance, 1 mm in from the edges):
  D2 / D7 lying flat (128 x 64 top, 4 end studs, flat band u -38.4..38.4 between the stud pairs): full seal
      with the cup centre up to 20.6 mm off centre along the length (on the centre line) and 10.0 mm across;
      at the centre the lip is 20.0 mm clear of the nearest stud.  Best grip: the centre (0, 0), score 1.0.
  D7 standing on end (76.8 x 64 end face, no studs; bricks.json cup_room_mm 9): full seal up to 15.4 mm along
      and 9.0 mm across.  Best grip (0, 0).
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .types import Grip, SeenBrick

STUD_D = 19.2
CLEAR = 1.0           # lip kept this far from a stud
EDGE = 1.0            # lip kept this far in from the top's edges
RING_N = 180          # points on the lip circle for the seal score


def _wrap(a: float, p: float) -> float:
    v = (float(a) + p / 2.0) % p - p / 2.0
    return p / 2.0 if abs(v + p / 2.0) < 1e-9 else v


def top_face(kind_cfg: dict) -> Tuple[float, float]:
    """(length, width) of the face the cup lands on (for a standing D7: its end face)."""
    return float(kind_cfg["L"]), float(kind_cfg["W"])


def seal(du: float, dv: float, kind_cfg: dict, cup_lip_mm: float = 42.0, clear: float = CLEAR,
         edge: Optional[float] = None) -> float:
    """Share (0..1) of the lip circle centred (du, dv) on the top face that lies on flat top: inside the face
    (edge mm in) and off every stud (stud radius + clear)."""
    L, W = top_face(kind_cfg)
    r = cup_lip_mm / 2.0
    e = _edge(kind_cfg, cup_lip_mm) if edge is None else edge
    th = np.linspace(0, 2 * math.pi, RING_N, endpoint=False)
    pu, pv = du + r * np.cos(th), dv + r * np.sin(th)
    ok = (np.abs(pu) <= L / 2 - e) & (np.abs(pv) <= W / 2 - e)
    rs = STUD_D / 2.0 + clear
    for su, sv in kind_cfg.get("studs", []):
        ok &= np.hypot(pu - su, pv - sv) >= rs
    # a stud fully inside the lip leaks too (the lip seals, but the stud keeps the cup off the face)
    for su, sv in kind_cfg.get("studs", []):
        if math.hypot(du - su, dv - sv) < r - STUD_D / 2.0 - clear:
            return 0.0
    return float(ok.mean())


def _edge(kind_cfg: dict, cup_lip_mm: float) -> float:
    """Edge margin: 1 mm, or what bricks.json's cup_room_mm allows for a face without studs (the standing D7's
    chamfered end face: 9 mm room = the cup centre at most 9 mm off the face centre)."""
    if not kind_cfg.get("studs") and kind_cfg.get("cup_room_mm") is not None:
        L, W = top_face(kind_cfg)
        room = float(kind_cfg["cup_room_mm"])
        return max(EDGE, min(L, W) / 2.0 - cup_lip_mm / 2.0 - room)
    return EDGE


def candidates(kind_cfg: dict, cup_lip_mm: float = 42.0, step: float = 1.0, clear: float = CLEAR) -> List[tuple]:
    """[(du, dv, seal)] on a step grid over the top face (brick frame, mm from the top's centre)."""
    L, W = top_face(kind_cfg)
    out = []
    us = np.arange(0.0, L / 2 + 1e-6, step)
    vs = np.arange(0.0, W / 2 + 1e-6, step)
    us, vs = np.unique(np.r_[-us, us]), np.unique(np.r_[-vs, vs])        # symmetric, centre included
    for du in us:
        for dv in vs:
            out.append((float(du), float(dv), seal(du, dv, kind_cfg, cup_lip_mm, clear)))
    return out


def full_seal_region(kind_cfg: dict, cup_lip_mm: float = 42.0, step: float = 0.2) -> dict:
    """How far the cup centre may go from the top's centre and still seal fully: along u (on v = 0), along v
    (on u = 0), and the closest a stud edge comes to the lip at the centre."""
    def reach(dx, dy):
        d = 0.0
        while seal((d + step) * dx, (d + step) * dy, kind_cfg, cup_lip_mm) >= 1.0 and d < 200:
            d += step
        return round(d, 1)
    r = cup_lip_mm / 2.0
    gaps = [math.hypot(su, sv) - r - STUD_D / 2.0 for su, sv in kind_cfg.get("studs", [])]
    return {"u_max": reach(1, 0), "v_max": reach(0, 1), "centre_seal": seal(0, 0, kind_cfg, cup_lip_mm),
            "stud_gap_at_centre_mm": round(min(gaps), 2) if gaps else None}


def _brick_frame(b: SeenBrick, x: float, y: float) -> Tuple[float, float]:
    a = math.radians(b.yaw)
    dx, dy = x - b.x, y - b.y
    return math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy


def _robot(b: SeenBrick, du: float, dv: float) -> Tuple[float, float]:
    a = math.radians(b.yaw)
    return b.x + math.cos(a) * du - math.sin(a) * dv, b.y + math.sin(a) * du + math.cos(a) * dv


def _footprint_dist(n: SeenBrick, n_cfg: Optional[dict], x: float, y: float) -> float:
    """Distance (mm) from a point to a neighbour's footprint rectangle (0 inside)."""
    L = float((n_cfg or {}).get("L", 128.0))
    W = float((n_cfg or {}).get("W", 64.0))
    u, v = _brick_frame(n, x, y)
    du, dv = max(0.0, abs(u) - L / 2), max(0.0, abs(v) - W / 2)
    return math.hypot(du, dv)


def choose_grip(brick: SeenBrick, kind_cfg: dict, neighbours: Sequence[SeenBrick] = (), cup_lip_mm: float = 42.0,
                kinds: Optional[dict] = None, cup_body_mm: float = 50.0, step: float = 1.0) -> Grip:
    """The best cup position on a brick's top (Grip.du, dv: mm from the top's centre along the brick's length
    and width), the wrist angle to suggest (R[15] = the brick's yaw folded into -90..90 by its symmetry, so the
    tool lines up with the brick and the turn stays small), and a 0..1 score.

    Score = seal x (1 - 0.4 x distance from centre / half the length).  Neighbours whose top is higher than this
    brick's (+2 mm) block cup centres within cup_body_mm / 2 + 3 mm of their footprint; a neighbour standing ON
    this brick (higher, centre within the footprint) makes it unpickable."""
    L, W = top_face(kind_cfg)
    sym = float(kind_cfg.get("sym_deg", 180.0))
    wrist = round(_wrap(brick.yaw, sym if sym < 360 else 360.0), 1)
    if sym >= 360:
        wrist = round(_wrap(brick.yaw, 360.0), 1)
    kcf = (kinds or {}).get("kinds", kinds or {})
    for n in neighbours:
        if n.id == brick.id:
            continue
        u, v = _brick_frame(brick, n.x, n.y)
        if n.top > brick.top + 5.0 and abs(u) < L / 2 and abs(v) < W / 2:
            return Grip(0.0, 0.0, wrist, 0.0, f"{n.id} stands on it: take that one off first")
    tall = [n for n in neighbours if n.id != brick.id and n.top > brick.top + 2.0]
    best = None
    half = max(L, W) / 2.0
    for du, dv, s in candidates(kind_cfg, cup_lip_mm, step):
        if s <= 0.0:
            continue
        x, y = _robot(brick, du, dv)
        blocked = [n for n in tall if _footprint_dist(n, kcf.get(n.kind), x, y) < cup_body_mm / 2.0 + 3.0]
        if blocked:
            continue
        d = math.hypot(du, dv)
        score = s * (1.0 - 0.4 * d / half)
        key = (round(score, 6), -d)
        if best is None or key > best[0]:
            best = (key, du, dv, s, score)
    if best is None:
        return Grip(0.0, 0.0, wrist, 0.0, "no room for the cup: a taller neighbour is too close on every side")
    _, du, dv, s, score = best
    if s >= 1.0 and abs(du) < 1e-9 and abs(dv) < 1e-9:
        reason = "flat middle of the top, full seal"
    elif s >= 1.0:
        reason = f"full seal {math.hypot(du, dv):.0f} mm off centre (a taller neighbour is near the middle)"
    else:
        reason = f"partial seal ({s * 100:.0f} % of the lip on flat top): expect a weak grip"
    return Grip(du=round(du, 2) + 0.0, dv=round(dv, 2) + 0.0, wrist=wrist, score=round(score, 3), reason=reason)


def grip_xy(brick: SeenBrick, grip: Grip) -> Tuple[float, float]:
    """Robot x, y of the cup centre for a grip."""
    return _robot(brick, grip.du, grip.dv)
