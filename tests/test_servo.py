import json
import math
import random
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.fake.body import FakeBody
from robot_loop.adapters.fake.world import World
from robot_loop.adapters.robot import calibration, cameras, tool
from robot_loop.adapters.robot.body import FrameReader
from robot_loop.adapters.robot.calibration import ToolMarkers
from robot_loop.application.attempt import attempt
from robot_loop.application.stack_run import stack_run
from robot_loop.cmd.run_robot import servo_for
from robot_loop.domain import log, stack
from robot_loop.domain.model import Block, Target
from robot_loop.domain.policy import Policy
from robot_loop.domain.servo import (
    BLIND,
    DONE,
    GIVE_UP,
    NUDGE,
    Settings,
    Sighting,
    decide,
    place_aim,
    shift,
)
from tests.test_robot import controller  # noqa: F401

S = Settings()
AIM = (0.0, 0.0)
KINDS = block_file.load()
KHAKI, YELLOW = "khaki_tall_2x4", "yellow_2x4"
SPOT = Target(-200.0, 440.0)
FREE = (Target(-400.0, 280.0), Target(0.0, 280.0), Target(-400.0, 600.0), Target(0.0, 600.0))


def at(x, y):
    return Sighting(x, y)


@pytest.mark.parametrize(
    ("cup", "nudges", "errors", "verdict", "move"),
    [
        (at(1.0, 1.0), [], [], DONE, (0.0, 0.0)),
        (at(-8.0, 6.0), [], [], NUDGE, (8.0, -6.0)),
        (at(-18.0, 0.0), [], [], NUDGE, (15.0, 0.0)),
        (at(-3.0, 0.0), [(15.0, 0.0)], [18.0], NUDGE, (3.0, 0.0)),
        (None, [], [], BLIND, (0.0, 0.0)),
        (at(-21.0, 0.0), [], [], GIVE_UP, (0.0, 0.0)),
        (at(-6.0, 0.0), [(4.0, 0.0)], [5.0], GIVE_UP, (0.0, 0.0)),
        (at(-3.0, 0.0), [(1.0, 0.0)] * 3, [9.0, 6.0, 4.0], GIVE_UP, (0.0, 0.0)),
        (at(-6.0, 0.0), [(15.0, 0.0)], [19.0], GIVE_UP, (0.0, 0.0)),
    ],
    ids=["within tolerance", "nudge", "nudge capped", "second nudge", "blind", "first error too big",
         "not improving", "out of nudges", "total over the cap"],
)
def test_the_rule_nudges_toward_the_aim_within_its_caps(cup, nudges, errors, verdict, move):
    d = decide(cup, AIM, nudges, errors, S)
    assert (d.verdict, round(d.dx, 6), round(d.dy, 6)) == (verdict, *move)


def test_the_rule_converges_on_a_cup_that_moves_as_nudged():
    cup, nudges, errors = (-12.0, 9.0), [], []
    while (d := decide(at(*cup), AIM, nudges, errors, S)).verdict == NUDGE:
        cup = (cup[0] + d.dx, cup[1] + d.dy)
        nudges.append((d.dx, d.dy))
        errors.append(d.error)
    assert d.verdict == DONE and len(nudges) == 1


def test_shift_moves_only_the_rest_of_the_stage():
    moves = [(float(i), 10.0, 50.0, 0, 30.0) for i in range(7)]
    shifted = shift(moves, 1, 3, 2.0, -1.0)
    assert shifted[1:3] == [(3.0, 9.0, 50.0, 0, 30.0), (4.0, 9.0, 50.0, 0, 30.0)]
    assert shifted[:1] + shifted[3:] == moves[:1] + moves[3:]


@pytest.mark.parametrize(
    ("grip", "turn", "aim"),
    [((1.0, -0.5), 0.0, (99.0, 50.5)), ((1.4, 0.0), 90.0, (100.0, 48.6)), ((1.4, 0.0), 179.0, (101.4, 50.0)),
     (None, 90.0, (100.0, 50.0))],
)
def test_the_place_aim_takes_off_the_block_offset_in_the_cup_turned_with_the_wrist(grip, turn, aim):
    assert place_aim((100.0, 50.0), grip, turn) == pytest.approx(aim, abs=0.03)


class Scripted:
    """A body that goes where it is sent and sees the cup `off` from there at the first look, then where it is."""

    def __init__(self, off):
        self.at, self.off, self.looks = None, off, 0

    def move(self, x, y, height, cup, angle):
        self.at = (x, y)
        return "arrived"

    def cup_seen(self):
        self.looks += 1
        off = self.off if self.looks == 1 else (0.0, 0.0)
        return Sighting(self.at[0] + off[0], self.at[1] + off[1])

    def look(self):
        return []

    def snapshot(self):
        return ""

    def state(self):
        return {}


def test_the_block_offset_measured_at_the_pick_turns_with_the_wrist_to_the_place():
    brick = Block("yellow", YELLOW, 0.0, 280.0, -89.5, 38.4)
    target = Target(-200.0, 440.0, 89.5)
    ep = attempt(Scripted((-1.4, 0.0)), Policy(version=0), brick, target, "fake", servo=S)
    pick, place = ep.servo[0], ep.servo[1]
    assert (pick["verdict"], pick["error"]) == (DONE, 1.4)
    assert place["aim"] == pytest.approx([-200.0 + 1.4, 440.0], abs=0.03)


def level_one(controller, servo, markers=True, base_off=(0.0, 0.0)):  # noqa: F811
    """One step that puts a yellow brick onto a khaki brick standing base_off from the stack spot."""
    rng = random.Random(4)
    base = Block("khaki", KHAKI, SPOT.x + base_off[0], SPOT.y + base_off[1], 0.0, 76.8)
    loose = Block("yellow", YELLOW, 0.0, 280.0, 0.0, 38.4)
    world = World(blocks=[base, loose], bias=(6.0, 0.0), noise_mm=0.2, rng=rng, tool_markers=markers)
    tower = stack.Tower((KHAKI, YELLOW), SPOT, FREE, KINDS)
    steps, _, _ = stack_run(
        FakeBody(world, controller), Policy(version=0), tower, "stack", (KHAKI,), "fake", lambda t: None, rng,
        say=lambda _: None, max_failures=1, servo=servo,
    )
    placed = world.blocks[1]
    return steps[0], math.dist((placed.x, placed.y), (base.x, base.y))


def test_a_camera_6_mm_off_unseats_the_brick_open_loop_and_the_loop_seats_it(controller):  # noqa: F811
    open_loop, off = level_one(controller, None)
    assert (open_loop.outcome, round(off)) == ("not_seated", 6)
    closed, off = level_one(controller, S)
    assert closed.outcome == "placed" and off < 1.5
    looks = [(lk["stage"], lk["verdict"]) for lk in closed.servo]
    assert looks == [("pick", NUDGE), ("pick", DONE), ("place", DONE)]
    assert [m.get("servo") for m in closed.moves] == [None, None, "pick", None, None, None, None, None]
    assert log.from_line(log.to_line(closed)).servo == closed.servo


@pytest.mark.parametrize("servo", [None, S])
def test_the_place_hover_aims_at_the_brick_under_it_not_the_spot(controller, servo):  # noqa: F811
    ep, off = level_one(controller, servo, base_off=(0.0, 7.0))
    assert ep.outcome == ("placed" if servo else "not_seated")
    if servo:
        assert off < 1.5 and ("place", NUDGE) in [(lk["stage"], lk["verdict"]) for lk in ep.servo]


def test_without_tool_markers_the_attempt_runs_open_loop_and_says_so(controller):  # noqa: F811
    ep, _ = level_one(controller, S, markers=False)
    assert ep.outcome == "not_seated" and len(ep.moves) == 7
    assert [(lk["stage"], lk["verdict"]) for lk in ep.servo] == [("pick", BLIND), ("place", BLIND)]


CAL = calibration.load(Path(__file__).resolve().parents[1] / "calibration/fake.json")
SETUPS = [cameras.load(Path(__file__).resolve().parents[1] / cameras.path_for(n)) for n in ("cam_a", "cam_b")]
AXIS, YAW, TIP, ABOVE = (-150.0, 450.0), 25.0, 100.0, 30.0
CUP = (-12.0, 3.0)  # from the midpoint, in the bar's frame
MARKER_YAW = {48: YAW + 180.0, 49: YAW}  # 48 is mounted turned half a turn on the bar
OFF_BAR = {48: (-40.0, 0.0), 49: (40.0, 0.0)}  # each marker's centre from the midpoint, in the bar's frame


def turned(deg: float) -> tuple[np.ndarray, np.ndarray]:
    """A frame's x and y axes in WORLD: y is x turned 90 degrees clockwise seen from above."""
    ex = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
    return ex, np.array([ex[1], -ex[0]])


def centre(i: int) -> np.ndarray:
    bx, by = turned(YAW)
    middle = np.array(AXIS) - CUP[0] * bx - CUP[1] * by
    return middle + OFF_BAR[i][0] * bx + OFF_BAR[i][1] * by


def middle_in_own_frame(i: int) -> tuple[float, float]:
    bx, by = turned(YAW)
    d = np.array(AXIS) - CUP[0] * bx - CUP[1] * by - centre(i)
    mx, my = turned(MARKER_YAW[i])
    return float(d @ mx), float(d @ my)


TOOL = ToolMarkers({i: middle_in_own_frame(i) for i in (48, 49)}, 22.5, CUP, ABOVE)


def square(i: int, size: float) -> np.ndarray:
    """A tool marker's corners TL, TR, BR, BL in WORLD, face up, ABOVE the cup tip."""
    mx, my = turned(MARKER_YAW[i])
    z = CAL.plate_z + TIP + ABOVE
    return np.array([(*(centre(i) + (u * mx - v * my) * size / 2), z) for u, v in ((-1, 1), (1, 1), (1, -1), (-1, -1))])


def rendered(setup, ids, n=4) -> np.ndarray:
    """What the pinhole camera sees of the markers on a grey table, drawn n times larger and shrunk to blend edges."""
    w, h = setup.width * n, setup.height * n
    img = np.full((h, w, 3), 120, np.uint8)
    r, t = tool.projection(setup)
    k = np.array([[n, 0, (n - 1) / 2], [0, n, (n - 1) / 2], [0, 0, 1]]) @ cameras.lens_matrix(setup.intrinsics)
    texture = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i in ids:
        quiet, _ = cv2.projectPoints(square(i, 36.0), cv2.Rodrigues(r)[0], t, k, None)
        cv2.fillConvexPoly(img, np.round(quiet.reshape(-1, 2)).astype(np.int32), (255, 255, 255))
        px, _ = cv2.projectPoints(square(i, TOOL.size_mm), cv2.Rodrigues(r)[0], t, k, None)
        to_px = cv2.getPerspectiveTransform(
            np.float32([[0, 0], [240, 0], [240, 240], [0, 240]]), px.reshape(-1, 2).astype(np.float32)
        )
        face = cv2.cvtColor(cv2.aruco.generateImageMarker(texture, i, 240), cv2.COLOR_GRAY2BGR)
        warped = cv2.warpPerspective(face, to_px, (w, h), flags=cv2.INTER_NEAREST)
        inside = cv2.warpPerspective(np.full((240, 240), 255, np.uint8), to_px, (w, h), flags=cv2.INTER_NEAREST)
        img[inside > 0] = warped[inside > 0]
    return cv2.resize(img, (setup.width, setup.height), interpolation=cv2.INTER_AREA)


@pytest.mark.parametrize(
    ("cams", "ids", "above", "how", "within_mm"),
    [
        ((0, 1), (48, 49), None, "48 triangulated, 49 triangulated", 0.5),
        ((0,), (48, 49), 30.0, "48 one camera at a known height, 49 one camera at a known height", 0.5),
        ((1,), (49,), 30.0, "49 one camera at a known height", 0.5),
        ((0,), (48,), 30.0, "48 one camera at a known height", 0.5),
        ((0,), (48, 49), None, "48 one camera, marker pose, 49 one camera, marker pose", 5.0),
    ],
    ids=["two cameras", "one camera and the height", "marker 49 and its offset", "marker 48 and its offset",
         "one camera, no height"],
)
def test_the_cup_is_found_from_the_tool_markers_through_the_camera_model(cams, ids, above, how, within_mm):
    cal = replace(CAL, tool=replace(TOOL, above_cup_tip_mm=above))
    frames = [rendered(SETUPS[c], ids) for c in cams]
    seen = tool.cup_sighting(frames, [SETUPS[c] for c in cams], cal, CAL.plate_z + TIP)
    assert seen.how == how
    assert math.dist((seen.x, seen.y), AXIS) < within_mm
    assert abs(seen.yaw - YAW) < (1.0 if len(ids) == 2 else 2.0)


def test_no_sighting_without_a_marker_in_view_or_a_measured_cup_offset():
    blank = np.full((1080, 1920, 3), 120, np.uint8)
    assert tool.cup_sighting([blank, None], SETUPS, replace(CAL, tool=TOOL), CAL.plate_z + TIP) is None
    unmeasured = replace(CAL, tool=replace(TOOL, cup=None))
    assert tool.cup_sighting([rendered(SETUPS[0], (48, 49))], SETUPS[:1], unmeasured, CAL.plate_z + TIP) is None


class Webcam:
    """A capture whose every grab takes a frame period and holds the time it ended; `dead` grabs nothing."""

    def __init__(self, dead=False):
        self.dead, self.stamp = dead, 0.0

    def grab(self):
        time.sleep(1 / 30)
        self.stamp = time.monotonic()
        return not self.dead

    def retrieve(self):
        return True, np.full((2, 2), self.stamp)


def test_a_webcam_frame_is_taken_after_the_moment_asked_for():
    live, dead = FrameReader(Webcam()), FrameReader(Webcam(dead=True))
    try:
        time.sleep(0.2)
        moment = time.monotonic() + 0.1
        assert live.after(moment, 1.0)[0, 0] >= moment
        assert dead.after(moment, 0.3) is None
    finally:
        live.stop()
        dead.stop()


@pytest.mark.parametrize(
    ("choice", "markers", "measured", "setups", "on"),
    [("auto", True, True, True, True), ("auto", False, False, True, False), ("auto", True, False, True, False),
     ("auto", True, True, False, False), ("off", True, True, True, False), ("on", False, False, False, True)],
)
def test_the_correction_is_on_by_default_only_when_the_cup_can_be_seen(choice, markers, measured, setups, on):
    d = json.loads((Path(__file__).resolve().parents[1] / "calibration/fake.json").read_text())
    d["tool_markers"]["cup_from_middle_mm"] = [-12.0, 3.0] if measured else None
    if not markers:
        d.pop("tool_markers")
    cal = calibration.from_dict(d)
    assert (servo_for(choice, cal, SETUPS if setups else []) is not None) == on
