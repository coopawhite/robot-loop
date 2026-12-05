"""Real-arm steps as sim setups (the same bricks, the same commanded flange poses, what really happened), and the gaps
between what the sim then predicts and what the real arm did."""

import math
import statistics
from dataclasses import dataclass

from robot_loop.domain.kit import Message
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF
from robot_loop.domain.tool import turned

WRIST_ZERO_DEG = 39.125  # the arm's tool R when R[15] is 0
SHEET_Z = -325.0  # WORLD z of the sheet's top, where a TOUCH height is 0

Move = tuple[float, float, float, int, float]  # Body.move's x, y, height, cup, angle


@dataclass(frozen=True)
class Step:
    """One real pick and place, as a sim setup and what really happened."""

    id: str
    brick: str  # the sim brick the step moves, named as in blocks.json
    bricks: tuple[tuple[str, float, float, float], ...]  # set_scene's name, x, y, angle: where the real bricks were
    moves: tuple[Move, ...]  # cup targets that send the sim's flange where the real flange went, with the measured cup
    grip: tuple[float, float, float]  # the real flange's x, y and angle when the suction came on
    place: tuple[float, float, float] | None  # the same when it went off, if it did
    answers: tuple[str, ...]  # the real controller's answer to each move
    lifted: bool  # whether the real brick left where it stood
    seen: tuple[float, float] | None  # where the real cameras saw the brick after the step


def cup_target(flange: tuple[float, float], angle: float, cup: tuple[float, float]) -> tuple[float, float]:
    """The cup target that `flange_for` turns back into this flange."""
    cx, cy = turned(cup, angle)
    return round(flange[0] + cx, 3), round(flange[1] + cy, 3)


def cups(suction: list[bool | None]) -> list[int]:
    """Each move's cup state from whether the suction came on (True) or went off (False) when it arrived."""
    out, on = [], False
    for change in suction:
        if change is True:
            on = True
            out.append(CUP_GRIP)
        elif change is False and on:
            on = False
            out.append(CUP_LET_GO)
        else:
            out.append(CUP_GRIP if on else CUP_OFF)
    return out


def shuffle_steps(
    messages: list[Message], seen: dict[str, tuple[float, float, float]], cup: tuple[float, float], brick: str
) -> list[Step]:
    """The brick shuffle's finished steps from a session's /moves, /arm/io and /label messages.

    `seen` holds where the cameras saw the brick in each shot, as x, y and angle; a step starts the brick where the
    shot before it saw it, or for the first, where its label's flange and the cup put it."""
    runs, step = [], None
    for topic, t, m in sorted(messages, key=lambda msg: msg[1]):
        if topic == "/moves":
            if m["index"] == 0:
                step = {"moves": [], "io": {}, "label": None}
                runs.append(step)
            step["moves"].append((t, m))
        elif topic == "/arm/io" and step is not None and m.get("output") == "suction":
            step["io"][t] = m["on"]
        elif topic == "/label" and step is not None and "step" in m:
            step["label"] = m
    turn = statistics.median(
        (s[2] - b["angle"] + 90) % 180 - 90
        for r in runs if r["label"] and r["label"]["shot"] in seen
        for b, s in [(r["label"]["bricks"][0], seen[r["label"]["shot"]])]
    ) if seen else 0.0
    out, before = [], None
    for r in runs:
        label = r["label"]
        if not label or label["run_exit"] != 0 or not label["bricks"]:
            before = None
            continue
        flanges = [(m["to"][0], m["to"][1], m["to"][5] - WRIST_ZERO_DEG) for _, m in r["moves"]]
        states = cups([r["io"].get(t) for t, _ in r["moves"]])
        moves = tuple(
            (*cup_target((x, y), a, cup), round(m["to"][2] - SHEET_Z, 3), c, round(a, 3))
            for (x, y, a), c, (_, m) in zip(flanges, states, r["moves"])
        )
        if before is None:
            f = label["from"]
            before = (*cup_target((f["x"], f["y"]), f["angle"], cup), f["angle"] + turn)
        after = seen.get(label["shot"])
        place = next((f for f, c in zip(flanges, states) if c == CUP_LET_GO), None)
        put = cup_target(place[:2], place[2], cup) if place else None
        out.append(Step(
            id=label["shot"] or f"step-{label['step']}",
            brick=brick,
            bricks=((brick, *before),),
            moves=moves,
            grip=flanges[states.index(CUP_GRIP)],
            place=place,
            answers=tuple(m.get("answer", "") for _, m in r["moves"]),
            lifted=bool(after and put and math.dist(after[:2], put) < math.dist(after[:2], before[:2])),
            seen=after[:2] if after else None,
        ))
        before = after
    return out


def episode_step(ep: dict, names: dict[str, list[str]], cup: tuple[float, float]) -> Step:
    """A robot_loop attempt as a step: its seen bricks as the scene, and its moves, whose targets were the flange's.

    `names` gives the sim's brick names for each kind."""
    pool = {k: list(v) for k, v in names.items()}
    bricks = [(pool[b["kind"]].pop(0), b["x"], b["y"], b["angle"]) for b in ep["seen"]]
    block = ep["block"]
    moved = min(bricks, key=lambda b: math.dist(b[1:3], (block["x"], block["y"])))[0]
    moves = tuple((*cup_target(m["to"][:2], m["to"][4], cup), *m["to"][2:]) for m in ep["moves"])
    grips = [m["to"] for m in ep["moves"] if m["to"][3] == CUP_GRIP]
    lets = [m["to"] for m in ep["moves"] if m["to"][3] == CUP_LET_GO]
    return Step(
        id=ep["id"],
        brick=moved,
        bricks=tuple(bricks),
        moves=moves,
        grip=(grips[0][0], grips[0][1], grips[0][4]) if grips else (block["x"], block["y"], block["angle"]),
        place=(lets[0][0], lets[0][1], lets[0][4]) if lets else None,
        answers=tuple(m["answer"] for m in ep["moves"]),
        lifted=ep["outcome"] not in ("not_lifted", "move_failed"),
        seen=None,
    )


def steps_from(data: dict) -> list[Step]:
    """The steps of a setups file, as `asdict` wrote them."""
    return [
        Step(**{k: tuple(map(tuple, v)) if k in ("bricks", "moves") else tuple(v) if isinstance(v, list) else v
                for k, v in s.items()})
        for s in data["steps"]
    ]


def summary(values: list[float]) -> dict:
    if not values:
        return {"n": 0}
    return {
        "n": len(values),
        "mean": round(statistics.fmean(values), 2),
        "sd": round(statistics.stdev(values), 2) if len(values) > 1 else 0.0,
        "max": round(max(values, key=abs), 2),
    }


def gaps(steps: list[Step], results: list[dict], cup: tuple[float, float]) -> dict:
    """Each quantity's mean, sd and max difference between the sim's replay and the real step, over every draw.

    A result is one step in one draw: its `step` id, `answers`, `cup` (where the lip landed at the grip), `lifted`,
    and `after` and `seen` (where the moved brick truly was afterwards, and where the sim's cameras saw it)."""
    by_id = {s.id: s for s in steps}
    q = {k: [] for k in ("cup_mm", "cup_x", "cup_y", "seen_mm", "seen_x", "seen_y", "sim_camera_mm", "real_camera_mm", "landing_mm")}
    agree = {"lifted": [], "answers": []}
    for r in results:
        s = by_id[r["step"]]
        real_cup = cup_target(s.grip[:2], s.grip[2], cup)
        if r.get("cup"):
            q["cup_x"].append(r["cup"][0] - real_cup[0])
            q["cup_y"].append(r["cup"][1] - real_cup[1])
            q["cup_mm"].append(math.dist(r["cup"], real_cup))
        if r.get("seen") and s.seen:
            q["seen_x"].append(r["seen"][0] - s.seen[0])
            q["seen_y"].append(r["seen"][1] - s.seen[1])
            q["seen_mm"].append(math.dist(r["seen"], s.seen))
        if r.get("seen") and r.get("after"):
            q["sim_camera_mm"].append(math.dist(r["seen"], r["after"]))
        if r.get("after") and s.seen:
            q["landing_mm"].append(math.dist(r["after"], s.seen))
        agree["lifted"].append(r["lifted"] == s.lifted)
        agree["answers"].append(tuple(r["answers"]) == tuple(a if a != "done" else "arrived" for a in s.answers))
    for s in steps:
        if s.seen and s.place:
            q["real_camera_mm"].append(math.dist(s.seen, cup_target(s.place[:2], s.place[2], cup)))
    out = {k: summary(v) for k, v in q.items()}
    out |= {f"{k}_agree": f"{sum(v)}/{len(v)}" for k, v in agree.items()}
    return out


def fit_cup(points: list[tuple[float, float, float, float, float]]) -> dict:
    """The fixed WORLD shift b and the cup offset c, at angle 0 and turning with it, that best explain where the cameras
    saw each placed brick: seen = flange + b + turned(c, angle). A point is flange x, y, angle and seen x, y.

    Also gives the rms left and the standard error of c per axis."""
    d = [complex(sx - fx, sy - fy) for fx, fy, _, sx, sy in points]
    u = [complex(math.cos(math.radians(a)), math.sin(math.radians(a))) for _, _, a, _, _ in points]
    n, su, sd, sud = len(d), sum(u), sum(d), sum(v.conjugate() * w for v, w in zip(u, d))
    det = n * n - abs(su) ** 2
    b = (n * sd - su * sud) / det
    c = (n * sud - su.conjugate() * sd) / det
    left = [w - b - v * c for v, w in zip(u, d)]
    rms = math.sqrt(sum(abs(e) ** 2 for e in left) / n)
    sigma = rms / math.sqrt(2) * math.sqrt(2 * n / max(1, 2 * n - 4))  # per axis, for the 4 fitted numbers
    return {
        "b": (round(b.real, 2), round(b.imag, 2)),
        "c": (round(c.real, 2), round(c.imag, 2)),
        "rms_mm": round(rms, 2),
        "c_se_mm": round(sigma * math.sqrt(n / det), 2),
    }
