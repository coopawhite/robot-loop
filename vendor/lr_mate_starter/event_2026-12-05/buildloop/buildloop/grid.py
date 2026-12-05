"""Stud grids: the D5 baseplate's (found by the pole cameras), or a virtual one on the sheet, and snapping a
brick's pose so its studs sit on grid points.

Grid frame: u along grid.yaw (robot degrees), v 90 degrees anticlockwise from u, origin (grid.x, grid.y) is a
stud.  Grid points are origin + pitch * (i, j).  extent = u_min, u_max, v_min, v_max in mm (grid frame) of the
stud centres a brick may use.
"""
from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

import numpy as np

from .types import Grid

PITCH = 32.0
PLATE_TOP = 9.6


def _rot(a_deg: float, u: float, v: float) -> Tuple[float, float]:
    a = math.radians(a_deg)
    return math.cos(a) * u - math.sin(a) * v, math.sin(a) * u + math.cos(a) * v


def to_grid(grid: Grid, x: float, y: float) -> Tuple[float, float]:
    return _rot(-grid.yaw, x - grid.x, y - grid.y)


def from_grid(grid: Grid, u: float, v: float) -> Tuple[float, float]:
    du, dv = _rot(grid.yaw, u, v)
    return grid.x + du, grid.y + dv


def _wrap(a: float, p: float) -> float:
    return (float(a) + p / 2.0) % p - p / 2.0


def sheet_grid(s2r, pr21_xy, pitch: float = PITCH, margin: float = 0.0) -> Grid:
    """A virtual stud grid on the sheet, square to the sheet's edges (so builds line up with the sheet), placed
    so that a 2 x N brick (even stud counts both ways) centred on PR[21] sits on it: grid points are half a
    pitch off PR[21] in both directions.  extent: the sheet's area (A3, 420 x 297) in grid mm."""
    from realcam.calib import Sheet2Robot
    from realcam.sheet import SHEET_H, SHEET_W
    s2r = s2r if isinstance(s2r, Sheet2Robot) else Sheet2Robot(s2r)
    yaw = _wrap(math.degrees(s2r.phi), 90.0)
    ox, oy = _rot(yaw, pitch / 2.0, pitch / 2.0)
    g = Grid(x=float(pr21_xy[0]) + ox, y=float(pr21_xy[1]) + oy, yaw=round(yaw, 4), pitch=pitch, surface=0.0,
             source="sheet", conf=1.0)
    uv = [to_grid(g, *s2r.to_robot(sx, sy)) for sx, sy in ((0, 0), (SHEET_W, 0), (SHEET_W, SHEET_H), (0, SHEET_H))]
    us, vs = [p[0] for p in uv], [p[1] for p in uv]
    return Grid(x=g.x, y=g.y, yaw=g.yaw, pitch=pitch, surface=0.0, source="sheet", conf=1.0,
                extent=(min(us) + margin, max(us) - margin, min(vs) + margin, max(vs) - margin))


def grid_from_pose(x: float, y: float, yaw: float, plate: Optional[dict] = None, conf: float = 1.0) -> Grid:
    """The baseplate's grid from its centre pose (robot x, y, yaw of its long side), e.g. typed in a build file
    when the cameras cannot see the plate (a white plate on the white sheet)."""
    L = float((plate or {}).get("L", 192.0))
    W = float((plate or {}).get("W", 128.0))
    H = float((plate or {}).get("H", PLATE_TOP))
    pitch = PITCH
    nu, nv = int(round(L / pitch)), int(round(W / pitch))
    u0, v0 = -(nu - 1) * pitch / 2.0, -(nv - 1) * pitch / 2.0          # corner stud, plate frame
    yaw = _wrap(yaw, 180.0)
    ox, oy = _rot(yaw, u0, v0)
    return Grid(x=x + ox, y=y + oy, yaw=round(yaw, 3), pitch=pitch, surface=H, source="baseplate", conf=conf,
                extent=(0.0, (nu - 1) * pitch, 0.0, (nv - 1) * pitch))


def detect_baseplate(frames: Dict[str, np.ndarray], cams: Dict[str, dict], s2r, kinds_cfg: Optional[dict] = None,
                     table: Optional[dict] = None, colours: Optional[list] = None, min_conf: float = 0.5,
                     pr21_z: Optional[float] = None) -> Optional[Grid]:
    """The D5 baseplate (6 x 4 studs, 192 x 128, top 9.6 mm) from the pole cameras: a large flat box of that
    footprint in one of the plate's colours (bricks.json "baseplate" -> "colours", ranges from the buildloop
    table, else realcam's).  Its grid: origin at a corner stud, u along the plate's long side.  None if no
    plate is seen well enough (a white plate on the white sheet cannot be seen: use grid_from_pose)."""
    from realcam.calib import Sheet2Robot
    from realcam.find import bricks_cfg, find_bricks_in_camera, fuse_bricks
    from .colour import load_table, ranges_for
    cfg = kinds_cfg or bricks_cfg()
    s2r = s2r if isinstance(s2r, Sheet2Robot) else Sheet2Robot(s2r)
    plate = dict(cfg.get("baseplate") or {"L": 192.0, "W": 128.0, "H": PLATE_TOP, "colours": ["white"]})
    table = table or load_table(cfg)
    want = list(colours or plate.get("colours") or [])
    allc = []
    for cam, img in frames.items():
        if img is None or cam not in cams:
            continue
        rs = dict(cfg.get("colours") or {})
        rs.update(ranges_for(table, cam))
        on = [c for c in want if c in rs]
        if not on:
            continue
        kd = {"D5": dict(plate, colours=on, sym_deg=180.0)}
        c = cams[cam]
        allc += find_bricks_in_camera(img, c["K"], c["dist"], c["R"], c["t"], kd, rs, on, 60.0,
                                      min_area=4 * float(cfg.get("_min_area_px", 400)), cam=cam)
    fused = [b for b in fuse_bricks(allc) if b["confidence"] >= min_conf]
    if not fused:
        return None
    b = max(fused, key=lambda b: b["confidence"])
    X, Y = s2r.to_robot(b["sheet_x"], b["sheet_y"])
    return grid_from_pose(X, Y, s2r.yaw_to_robot(b["sheet_yaw"]), plate, conf=float(b["confidence"]))


def studs_along(length: float, pitch: float = PITCH) -> int:
    return max(1, int(round(length / pitch)))


def snap(grid: Grid, x: float, y: float, yaw: float, L: float, W: float) -> Tuple[float, float, float]:
    """Nearest pose (robot x, y, yaw) for an L x W brick whose studs / sockets sit on the grid's points: yaw
    turned to the nearest grid direction (grid.yaw + k * 90), and the centre on a grid point for an odd stud
    count along that side, or halfway between two for an even count (a 2 x 4's centre sits between studs both
    ways).  The returned yaw is the snapped grid direction nearest the asked yaw."""
    k = round((yaw - grid.yaw) / 90.0)
    syaw = grid.yaw + 90.0 * k
    nl, nw = studs_along(L, grid.pitch), studs_along(W, grid.pitch)
    nu, nv = (nl, nw) if k % 2 == 0 else (nw, nl)
    u, v = to_grid(grid, x, y)
    p = grid.pitch

    def sn(val, n):
        off = 0.0 if n % 2 == 1 else p / 2.0
        return round((val - off) / p) * p + off

    su, sv = sn(u, nu), sn(v, nv)
    X, Y = from_grid(grid, su, sv)
    return round(X, 3), round(Y, 3), round(syaw, 3)


def on_grid(grid: Grid, x: float, y: float, yaw: float, L: float, W: float, tol_mm: float = 0.5,
            tol_deg: float = 0.5) -> bool:
    sx, sy, syaw = snap(grid, x, y, yaw, L, W)
    return math.hypot(sx - x, sy - y) <= tol_mm and abs(_wrap(syaw - yaw, 90.0)) <= tol_deg


def inside(grid: Grid, x: float, y: float, yaw: float, L: float, W: float) -> bool:
    """Do all the brick's stud centres fall inside the grid's extent (on the baseplate)?"""
    u, v = to_grid(grid, x, y)
    a = math.radians(yaw - grid.yaw)
    hl = (studs_along(L, grid.pitch) - 1) * grid.pitch / 2.0
    hw = (studs_along(W, grid.pitch) - 1) * grid.pitch / 2.0
    for su in (-hl, hl):
        for sv in (-hw, hw):
            cu = u + math.cos(a) * su - math.sin(a) * sv
            cv = v + math.sin(a) * su + math.cos(a) * sv
            if not (grid.extent[0] - 0.5 <= cu <= grid.extent[1] + 0.5 and grid.extent[2] - 0.5 <= cv <= grid.extent[3] + 0.5):
                return False
    return True
