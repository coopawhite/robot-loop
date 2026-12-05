"""The arm, its suction tool and a held brick as capsules, the cell's fixed things, and the check of each straight move.

A pose is what TOUCH2 takes: x, y (R[11], R[12]), the cup lip's height above the sheet at WORLD z -325 (R[13]) and the wrist angle (R[15]), which is the kit collide/ cup pose [x, y, h, angle] with WORLD z = h - 325."""

import math
from dataclasses import dataclass

from robot_loop.domain.moves import CUP_GRIP, TURN_HEIGHT_MM, TURN_MAX_DEG

A1, A2, A3, D4, D6 = 75.0, 400.0, 75.0, 410.0, 80.0  # LR Mate 200iC/5L links, mm
J2_HEIGHT = 325.0  # the J2 axis is WORLD z 0
JOINT_LIMITS = ((-170.0, 170.0), (-90.0, 140.0), (-148.0, 230.0), (-120.0, 120.0))  # J1, J2, J2 + J3, J5
LIMIT_MARGIN_DEG = 5.0
J5_MIN_DEG = 8.0
JOINT_STEP_DEG = 25.0
STEP_MM = 10.0
TURN_REACH_MM = 120.0  # how far the tool bar's ends and a held brick's corners reach from the tool axis
BRICK_CELL_MM = 22.0
RESTS_ON_PLATE = ("suction cup", "held brick")
BAR_YAWS_UNKNOWN = (0.0, 180.0)
SHEET_Z = -325.0  # the sheet's WORLD z, where heights start
DOWN_TOLERANCE_DEG = 1.0
TAUGHT_CONFIG = "NUT"  # FANUC: wrist not flipped, elbow up, arm towards the front, as PR[21] was taught


@dataclass(frozen=True)
class Capsule:
    """A segment from a to b grown by r, in (x, y, height) mm, or in a tool's (along, across, down) mm."""

    a: tuple[float, float, float]
    b: tuple[float, float, float]
    r: float
    name: str


@dataclass(frozen=True)
class Cell:
    """The tool as pieces below the flange, along the bar's camera end and across it, and the fixed things around the arm."""

    tool: tuple[Capsule, ...]
    obstacles: tuple[Capsule, ...]
    bar_yaws: tuple[float, ...]  # the camera end's direction at angle 0 from WORLD +x; every one is checked
    tool_length: float
    clearance: float
    self_clearance: float
    plate_top: float = 0.0
    unmeasured: tuple[str, ...] = ()  # what the cell file marks as a placeholder


@dataclass(frozen=True)
class Verdict:
    ok: bool
    clearance: float  # mm, the smallest gap found to the cell, the plate or the arm itself
    reasons: tuple[str, ...]


ARM_BASE = Capsule((0.0, 0.0, 100.0), (0.0, 0.0, 265.0), 105.0, "robot base")
ARM_RADII = {"shoulder": 115.0, "upper arm": 65.0, "elbow": 70.0, "forearm": 55.0, "wrist": 50.0}
ARM_PARTS = (ARM_BASE.name, *ARM_RADII)
SHOULDER_HALF_WIDTH = 60.0


def outside_model(w: float, p: float, config: str) -> str:
    """Why a pose the controller reports is not one the model can stand for, or '' when it is straight down in the taught configuration."""
    if abs(w % 360.0 - 180.0) > DOWN_TOLERANCE_DEG or abs(p) > DOWN_TOLERANCE_DEG:
        return f"the tool is not straight down (W {w:.1f}, P {p:.1f} deg; the guard needs W 180 and P 0 within {DOWN_TOLERANCE_DEG:.0f} deg)"
    if not config:
        return f"the controller does not report the arm's configuration, so it cannot be checked against {TAUGHT_CONFIG}"
    if config != TAUGHT_CONFIG:
        return f"the arm is in configuration {config}, and the guard knows only {TAUGHT_CONFIG}"
    return ""


def camera_mount(name: str, centre: tuple[float, float, float], pole_r: float, camera_r: float) -> tuple[Capsule, Capsule]:
    """The pole straight under a camera, from the sheet up to its centre at WORLD `centre`, and the camera and clamp as a ball."""
    x, y, z = centre
    top = (x, y, z - SHEET_Z)
    return Capsule((x, y, 0.0), top, pole_r, f"pole of {name}"), Capsule(top, top, camera_r, name)


def joints(x: float, y: float, height: float, tool_length: float) -> tuple[float, float, float, float] | None:
    """Pendant J1, J2, J3 and J5 with the tool straight down in the taught configuration, or None out of reach.

    J4 stays 0 and J6 is the tool's R less J1, so neither comes near its limit."""
    rr, z = math.hypot(x, y) - A1, height + tool_length + D6 - J2_HEIGHT
    l3 = math.hypot(D4, A3)
    c = (rr * rr + z * z - A2 * A2 - l3 * l3) / (2 * A2 * l3)
    if abs(c) > 1.0:
        return None
    delta = -math.acos(c)
    a = math.atan2(z, rr) - math.atan2(l3 * math.sin(delta), A2 + l3 * math.cos(delta))
    j3 = math.degrees(a + delta - math.atan2(A3, D4))
    return math.degrees(math.atan2(y, x)), 90.0 - math.degrees(a), j3, -j3 - 90.0


def arm(j: tuple[float, float, float, float]) -> list[Capsule]:
    """The base column, shoulder, upper arm, elbow, forearm and wrist down to the flange."""
    c1, s1 = math.cos(math.radians(j[0])), math.sin(math.radians(j[0]))
    j2, j3 = math.radians(j[1]), math.radians(j[2])

    def at(r: float, z: float) -> tuple[float, float, float]:
        return (r * c1, r * s1, z)

    shoulder = (A1, J2_HEIGHT)
    elbow = (shoulder[0] + A2 * math.sin(j2), shoulder[1] + A2 * math.cos(j2))
    forearm = (elbow[0] - A3 * math.sin(j3), elbow[1] + A3 * math.cos(j3))
    centre = (forearm[0] + D4 * math.cos(j3), forearm[1] + D4 * math.sin(j3))
    side = (-s1 * SHOULDER_HALF_WIDTH, c1 * SHOULDER_HALF_WIDTH, 0.0)
    j2_axis = at(*shoulder)
    links = [
        ("shoulder", add(j2_axis, side, -1), add(j2_axis, side)),
        ("upper arm", j2_axis, at(*elbow)),
        ("elbow", at(*elbow), at(*forearm)),
        ("forearm", at(*forearm), at(*centre)),
        ("wrist", at(*centre), at(centre[0], centre[1] - D6)),
    ]
    return [ARM_BASE, *(Capsule(a, b, ARM_RADII[name], name) for name, a, b in links)]


def brick(held: tuple[float, float, float]) -> list[Capsule]:
    """A held brick (long side, short side, height) as rows of capsules along its long side, below the cup lip."""
    long, short, tall = held
    across, up = math.ceil(short / BRICK_CELL_MM), math.ceil(tall / BRICK_CELL_MM)
    w, h = short / across, tall / up
    r = math.hypot(w, h) / 2
    rows = [(-short / 2 + (i + 0.5) * w, (k + 0.5) * h) for i in range(across) for k in range(up)]
    return [Capsule((-long / 2, v, d), (long / 2, v, d), r, "held brick") for v, d in rows]


def placed(pieces, x: float, y: float, top: float, yaw: float, suffix: str = "") -> list[Capsule]:
    """Pieces given along, across and down from (x, y, top), turned to yaw degrees from WORLD +x."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))

    def at(p):
        return (x + p[0] * c - p[1] * s, y + p[0] * s + p[1] * c, top - p[2])

    return [Capsule(at(p.a), at(p.b), p.r, p.name + suffix) for p in pieces]


def robot(cell: Cell, pose: tuple, j: tuple, held: tuple[float, float, float] | None) -> list[Capsule]:
    """Every capsule of the arm, the tool at each bar direction and the held brick, at a pose with joints j."""
    x, y, height, angle = pose
    flange = height + cell.tool_length
    several = len(cell.bar_yaws) > 1
    tools = [
        c
        for yaw in cell.bar_yaws
        for c in placed(cell.tool, x, y, flange, yaw + angle, f" (camera end at {yaw:.0f} deg)" if several else "")
    ]
    return [*arm(j), *tools, *(placed(brick(held), x, y, height, angle) if held else [])]


def along(start: tuple, end: tuple) -> list[tuple]:
    """Poses every STEP_MM along a straight move, counting a wrist turn by how far the tool's ends travel."""
    length = math.dist(start[:3], end[:3])
    turn = math.radians(abs(end[3] - start[3])) * TURN_REACH_MM
    n = max(1, math.ceil(max(length, turn) / STEP_MM))
    return [tuple(s + (e - s) * i / n for s, e in zip(start, end)) for i in range(n + 1)]


def check_move(cell: Cell, start: tuple, end: tuple, held: tuple[float, float, float] | None = None) -> Verdict:
    """One straight move of the cup lip from start to end (x, y, height, angle), turning the wrist evenly on the way."""
    reasons, worst = [], {}
    turn, low = abs(end[3] - start[3]), min(start[2], end[2])
    if turn > TURN_MAX_DEG and low < TURN_HEIGHT_MM:
        reasons.append(
            f"the wrist would turn {turn:.0f} deg with the cup {low:.0f} mm above the sheet;"
            f" turns over {TURN_MAX_DEG:.0f} deg happen only at {TURN_HEIGHT_MM:.0f} mm or higher"
        )
    poses = along(start, end)
    path = [(p, joints(*p[:3], cell.tool_length)) for p in poses]
    for i, (p, j) in enumerate(path):
        if j is None:
            reasons.append(f"the arm cannot reach {where(p, i, len(poses))}")
            return Verdict(False, -math.inf, tuple(reasons))
        reasons += joint_problems(j, path[i - 1][1] if i else None, where(p, i, len(poses)))
    shapes = [robot(cell, p, j, held) for p, j in path]
    for i, caps in enumerate(shapes):
        grown = [growth(shapes, i, k) for k in range(len(caps))]
        for value, need, part, thing, point in gaps(cell, caps, grown):
            if value < worst.get(thing, (math.inf,))[0]:
                worst[thing] = (value, need, part, point, i)
    for thing, (value, need, part, point, i) in sorted(worst.items(), key=lambda kv: kv[1][0]):
        gap = f"hit {thing} ({-value:.0f} mm into it)" if value < 0 else f"pass {value:.0f} mm from {thing} (needs {need:.0f} mm)"
        if value < need:
            reasons.append(f"the {part} would {gap} {where(point, i, len(poses))}")
    clearance = min((v[0] for v in worst.values()), default=math.inf)
    return Verdict(not reasons, clearance, tuple(dict.fromkeys(reasons)))


def check_moves(cell: Cell, start: tuple, holding: bool, moves: list[tuple], held: tuple[float, float, float]) -> Verdict:
    """Each move (x, y, height, cup, angle) from start in turn; the cup holds `held` from a grip's arrival to the next arrival."""
    clearance = math.inf
    for n, (x, y, height, cup, angle) in enumerate(moves, 1):
        v = check_move(cell, start, (x, y, height, angle), held if holding else None)
        if not v.ok:
            return Verdict(False, v.clearance, tuple(f"move {n}: {r}" for r in v.reasons))
        clearance, start, holding = min(clearance, v.clearance), (x, y, height, angle), cup == CUP_GRIP
    return Verdict(True, clearance, ())


def joint_problems(j: tuple, before: tuple | None, at: str) -> list[str]:
    names = ("J1", "J2", "J3", "J5")
    values = (j[0], j[1], j[1] + j[2], j[3])
    out = [
        f"{n} would come within {LIMIT_MARGIN_DEG:.0f} deg of its limit {at}"
        for n, v, (lo, hi) in zip(names, values, JOINT_LIMITS)
        if not lo + LIMIT_MARGIN_DEG <= v <= hi - LIMIT_MARGIN_DEG
    ]
    if j[3] > -J5_MIN_DEG:
        out.append(f"the wrist would be nearly straight (J5 {j[3]:.0f} deg) {at}")
    if before is not None:
        out += [
            f"{n} would swing {abs(a - b):.0f} deg between two points {STEP_MM:.0f} mm apart {at}"
            for n, a, b in zip(names, j, before)
            if abs(a - b) > JOINT_STEP_DEG
        ]
    return out


def growth(shapes: list[list[Capsule]], i: int, k: int) -> float:
    """Half the farthest an end of capsule k moves to a neighbouring pose, so the gaps between poses are covered."""
    moved = [
        max(math.dist(shapes[i][k].a, shapes[n][k].a), math.dist(shapes[i][k].b, shapes[n][k].b))
        for n in (i - 1, i + 1)
        if 0 <= n < len(shapes)
    ]
    return max(moved, default=0.0) / 2 + 0.5


def gaps(cell: Cell, caps: list[Capsule], grown: list[float]):
    """(gap, gap needed, part, thing, nearest point) for every part against the cell, the plate and the arm itself."""
    for c, g in zip(caps, grown):
        if c.name == ARM_BASE.name:
            continue
        for o in cell.obstacles:
            d, point = segment_distance(c.a, c.b, o.a, o.b)
            yield d - c.r - o.r - g, cell.clearance, c.name, f"the {o.name}", point
        if not c.name.startswith(RESTS_ON_PLATE):
            bottom = min(c.a, c.b, key=lambda p: p[2])
            yield bottom[2] - c.r - g - cell.plate_top, cell.clearance, c.name, "the plate", bottom
    for k, c in enumerate(caps):
        near = ("robot base",) if c.name == "forearm" else ("robot base", "shoulder", "upper arm") if c.name == "wrist" or c.name not in ARM_PARTS else ()
        for m, o in enumerate(caps):
            if o.name in near:
                d, point = segment_distance(c.a, c.b, o.a, o.b)
                yield d - c.r - o.r - grown[k] - grown[m], cell.self_clearance, c.name, f"the robot's own {o.name}", point


def segment_distance(p1, q1, p2, q2) -> tuple[float, tuple[float, float, float]]:
    """The distance between segments p1-q1 and p2-q2 and the nearest point on the first (Ericson, 5.1.9)."""
    d1, d2, r = sub(q1, p1), sub(q2, p2), sub(p1, p2)
    a, e, f = dot(d1, d1), dot(d2, d2), dot(d2, r)
    s = t = 0.0
    if a > 1e-9 and e > 1e-9:
        b, c = dot(d1, d2), dot(d1, r)
        denom = a * e - b * b
        s = clamp((b * f - c * e) / denom) if denom > 1e-9 else 0.0
        t = (b * s + f) / e
        if t < 0.0:
            t, s = 0.0, clamp(-c / a)
        elif t > 1.0:
            t, s = 1.0, clamp((b - c) / a)
    elif a > 1e-9:
        s = clamp(-dot(d1, r) / a)
    elif e > 1e-9:
        t = clamp(f / e)
    c1, c2 = add(p1, d1, s), add(p2, d2, t)
    return math.dist(c1, c2), c1


def where(p, i: int, n: int) -> str:
    return f"near X {p[0]:.0f} Y {p[1]:.0f}, {p[2]:.0f} mm above the sheet, {100 * i / max(1, n - 1):.0f}% of the way"


def sub(p, q):
    return (p[0] - q[0], p[1] - q[1], p[2] - q[2])


def add(p, d, k: float = 1.0):
    return (p[0] + k * d[0], p[1] + k * d[1], p[2] + k * d[2])


def dot(p, q) -> float:
    return p[0] * q[0] + p[1] * q[1] + p[2] * q[2]


def clamp(v: float) -> float:
    return min(1.0, max(0.0, v))
