import io
import json
import math
import random
from dataclasses import replace
from pathlib import Path
from statistics import fmean

import pytest

from robot_loop.adapters import block_file
from robot_loop.domain import camera, kit, log, perception, physics
from robot_loop.domain.foundation import train_foundation
from robot_loop.domain.judge import judge, near_miss, pick_margin, place_margins
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import CUP_LET_GO, plan
from robot_loop.domain.policy import Policy, Slope, from_json, to_json
from robot_loop.domain.tool import flange_for

CUBE = Block("red", "cube", -200.0, 300.0, 0.0, 60.0)
TARGET = Target(-200.0, 600.0)
ZERO = Correction()


def episode(outcome="placed", correction=ZERO):
    return Episode(
        "id", "fake", 0, "2026-12-05T00:00:00+00:00", CUBE, TARGET, correction, outcome
    )


def test_v0_policy_applies_no_correction():
    assert Policy(version=0).correction(CUBE) == Correction()


def test_policy_file_round_trips():
    p = Policy(
        version=3,
        corrections={"cube": Correction(1.5, -2.0, 0.0), "*": Correction(-4.0, 3.0)},
        slopes={
            "cube": Slope((-200.0, 300.0), (0.02, -0.01), (0.0, 0.03)),
            "*": Slope((-205.0, 310.0), (0.02, 0.0), (0.0, 0.025)),
        },
        shared=("red",),
    )
    assert from_json(to_json(p)) == p


def test_episode_row_round_trips():
    ep = episode()
    assert log.from_line(log.to_line(ep)) == ep


def test_unknown_outcome_is_rejected():
    with pytest.raises(ValueError):
        episode(outcome="exploded")


@pytest.mark.parametrize(
    ("after", "outcome"),
    [
        ([Block("red", "cube", -203.0, 604.0, 0.0, 60.0)], "placed"),
        ([Block("red", "cube", -203.0, 604.0, 0.0, 90.0)], "not_seated"),
        ([Block("red", "cube", -203.0, 604.0, 0.0, 40.0)], "dropped"),
        ([Block("red", "cube", -201.0, 302.0, 0.0, 60.0)], "not_lifted"),
        ([Block("red", "cube", -100.0, 450.0, 0.0, 60.0)], "dropped"),
        ([], "dropped"),
    ],
)
def test_judge(after, outcome):
    assert judge(CUBE, TARGET, after, height=60.0) == outcome


@pytest.mark.parametrize(
    ("lip", "yaw", "along", "across", "margin", "room"),
    [
        ((0.0, 0.0), 0.0, 10.2, 10.2, 10.2, 10.2),
        ((3.0, 4.0), 0.0, 10.2, 10.2, 5.2, 10.2),
        ((12.0, 0.0), 0.0, 10.2, 10.2, -1.8, 10.2),
        ((8.0, 0.0), 0.0, 10.0, 5.0, 2.0, 10.0),
        ((8.0, 0.0), 90.0, 10.0, 5.0, -3.0, 5.0),
    ],
)
def test_pick_margin(lip, yaw, along, across, margin, room):
    assert pick_margin(lip, (0.0, 0.0), yaw, along, across) == pytest.approx((margin, room))


@pytest.mark.parametrize(
    ("after", "margins"),
    [
        ([Block("red", "cube", -203.0, 604.0, 0.0, 62.0)], (5.0, 3.0)),
        ([Block("red", "cube", -203.0, 604.0, 0.0, 54.0)], (5.0, -1.0)),
        ([Block("red", "cube", -200.0, 612.0, 0.0, 60.0)], (-2.0, None)),
        ([], (None, None)),
    ],
)
def test_place_margins(after, margins):
    assert place_margins(CUBE, TARGET, after, height=60.0) == pytest.approx(margins)


@pytest.mark.parametrize(("margin", "room", "near"), [(1.0, 10.0, True), (2.0, 10.0, False), (-0.5, 10.0, False)])
def test_near_miss(margin, room, near):
    assert near_miss(margin, room) is near


def test_learner_moves_towards_the_corrections_that_worked():
    rng = random.Random(0)
    eps = []
    for _ in range(200):
        c = Correction(rng.uniform(-12, 12), rng.uniform(-12, 12))
        hit = abs(c.dx + 6) <= 4 and abs(c.dy - 3) <= 4
        eps.append(episode("placed" if hit else "not_lifted", c))
    learned = train(eps, Policy(version=0)).correction(CUBE)
    assert learned.dx == pytest.approx(-6, abs=1.5)
    assert learned.dy == pytest.approx(3, abs=1.5)


def seen_at(x, y, error, source="fake", outcome="not_lifted", correction=ZERO, truth=True):
    """An attempt on a cube seen at (x, y) whose camera was off by error(x, y)."""
    ex, ey = error(x, y)
    true = {"x": x - ex, "y": y - ey} if truth else None
    return Episode("id", source, 0, "2026-12-05T00:00:00+00:00", replace(CUBE, x=x, y=y), TARGET, correction,
                   outcome, truth=true)


GRID = [(x, y) for x in (-320.0, -250.0, -180.0, -100.0) for y in (230.0, 310.0, 390.0)]


@pytest.mark.parametrize(
    "error",
    [
        lambda x, y: (6.0, -3.0),
        lambda x, y: (-8.0 + 0.02 * (x + 205) + 0.02 * (y - 310), -6.0 - 0.015 * (x + 205) + 0.025 * (y - 310)),
        lambda x, y: (0.05 * x, -0.03 * y),
    ],
)
def test_learner_fits_the_camera_error_from_true_poses_where_the_block_is(error):
    policy = train([seen_at(x, y, error) for x, y in GRID], Policy(version=0))
    for x, y in [(-300.0, 250.0), (-205.0, 310.0), (-90.0, 400.0)]:
        c = policy.correction(replace(CUBE, x=x, y=y))
        assert (c.dx, c.dy) == pytest.approx((-error(x, y)[0], -error(x, y)[1]), abs=1e-6)


OLD = Policy(version=1, corrections={"cube": Correction(1.0, 2.0, 3.0)})
SLOPED = lambda x, y: (0.05 * x, -0.03 * y)


@pytest.mark.parametrize(
    ("episodes", "slope", "dx"),
    [
        ([seen_at(x, y, SLOPED) for x, y in GRID[:9]], False, fmean(-0.05 * x for x, _ in GRID[:9])),
        ([seen_at(-200.0 + i, 300.0 + 2 * i, SLOPED) for i in range(20)], False, fmean(-0.05 * (-200 + i) for i in range(20))),
        ([seen_at(x, y, SLOPED) for x, y in GRID[:2]], False, 1.0),
        ([seen_at(x, y, SLOPED) for x, y in GRID], True, None),
    ],
    ids=["too few to fit a slope", "all on one line", "too few for a mean", "enough"],
)
def test_learner_falls_back_to_the_mean_then_the_old_correction(episodes, slope, dx):
    policy = train(episodes, OLD)
    assert ("cube" in policy.slopes) == slope
    if dx is not None:
        assert policy.correction(CUBE).dx == pytest.approx(dx)


@pytest.mark.parametrize(("real", "sim"), [(12, 120), (12, 12), (24, 60)])
def test_real_attempts_outweigh_simulated_ones(real, sim):
    """Real wins carry no true pose and teach the correction they used; simulated ones teach true minus seen."""
    spots = lambda n: [GRID[i % len(GRID)] for i in range(n)]
    eps = [seen_at(x, y, lambda *_: (0.0, 0.0), "robot", "placed", Correction(10.0), truth=False) for x, y in spots(real)]
    eps += [seen_at(x, y, lambda *_: (0.0, 0.0), "sim") for x, y in spots(sim)]
    assert train(eps, Policy(version=0)).correction(CUBE).dx == pytest.approx(10 * real / (real + 0.2 * sim))


def sim_step(kind, x, y, outcome="not_lifted", correction=ZERO):
    """A sim step on a kind seen 6, -3 mm off, with the scene as SimBody.truth records it: two khaki twins and a yellow brick."""
    scene = {
        "khaki_tall_2x4_1": (x, y) if kind == "khaki_tall_2x4" else (-150.0, 560.0),
        "khaki_tall_2x4_2": (-280.0, 600.0),
        "yellow_2x4_1": (x, y) if kind == "yellow_2x4" else (-120.0, 620.0),
    }
    truth = {
        name: {"colour": "", "kind": name.rsplit("_", 1)[0], "x": bx, "y": by, "angle": 0.0, "top": 38.4}
        for name, (bx, by) in scene.items()
    }
    return Episode("id", "sim", 0, "2026-12-05T00:00:00+00:00", Block("", kind, x + 6.0, y - 3.0, 0.0, 38.4), TARGET,
                   correction, outcome, truth=truth)


def labelled(kind, x, y, error):
    """An attempt on `kind` seen at (x, y) whose camera was off by error(x, y)."""
    ex, ey = error(x, y)
    return Episode(
        "id", "sim", 0, "2026-12-05T00:00:00+00:00", Block(kind, kind, x, y, 0.0, 60.0), TARGET, ZERO,
        "not_lifted", truth={"x": x - ex, "y": y - ey},
    )


def test_an_unseen_kind_takes_the_camera_correction_shared_by_the_others():
    yellow = [labelled("yellow", x, y, lambda *_: (6.0, -3.0)) for x, y in GRID]
    red = [labelled("red", x, y, lambda *_: (2.0, -3.0)) for x, y in GRID]
    policy = train_foundation(yellow + red, Policy(version=0))
    blue = Block("blue", "blue", -200.0, 300.0, 0.0, 60.0)
    assert (policy.correction(blue).dx, policy.correction(blue).dy) == pytest.approx((-4.0, 3.0))
    assert policy.place("blue", 0) == Correction()
    assert policy.correction(Block("yellow", "yellow", -200.0, 300.0, 0.0, 60.0)).dx == pytest.approx(-6.0)
    assert policy.correction(Block("red", "red", -200.0, 300.0, 0.0, 60.0)).dx == pytest.approx(-2.0)


def test_a_kind_with_too_few_points_follows_the_slope_the_others_taught():
    error = lambda x, y: (0.05 * x, -0.03 * y)
    yellow = [labelled("yellow", x, y, error) for x, y in GRID]
    red = [labelled("red", x, y, error) for x, y in GRID[:4]]
    policy = train_foundation(yellow + red, Policy(version=0))
    want = (-error(-90.0, 400.0)[0], -error(-90.0, 400.0)[1])
    for kind in ("red", "blue"):
        got = policy.correction(Block(kind, kind, -90.0, 400.0, 0.0, 60.0))
        assert (got.dx, got.dy) == pytest.approx(want)


def camera_line(x, y):
    return (-(5.0 + 0.1 * x + 0.02 * y), 0.0)


@pytest.mark.parametrize("kept", [0, 1, 2])
def test_a_second_foundation_fit_keeps_a_residual_kind_across_a_shifted_centre(kept):
    near = [(x, y) for x in (0.0, 40.0, 80.0, 120.0) for y in (0.0, 50.0, 100.0)]
    far = [(x, y) for x in (200.0, 240.0, 280.0, 320.0) for y in (200.0, 250.0, 300.0)]
    khaki = [(10.0, 10.0), (20.0, 30.0), (30.0, 20.0)]
    first = [labelled("yellow", x, y, camera_line) for x, y in near]
    first += [labelled("khaki", x, y, camera_line) for x, y in khaki]
    shared = train_foundation(first, Policy(version=0))
    spot = Block("khaki", "khaki", 100.0, 100.0, 0.0, 60.0)
    assert shared.correction(spot).dx == pytest.approx(17.0)
    second = [labelled("yellow", x, y, camera_line) for x, y in far]
    second += [labelled("khaki", x, y, camera_line) for x, y in khaki[:kept]]
    again = train_foundation(second, shared)
    assert again.correction(spot).dx == pytest.approx(17.0)
    assert again.correction(spot).dy == pytest.approx(0.0)


def landed_at(kind, level, error, outcome="placed"):
    """A stack landing whose cameras saw the brick `error` mm from the target."""
    target = Target(-200.0, 440.0, surface=38.4 * level)
    seen = [{
        "colour": kind, "kind": kind, "x": target.x + error[0], "y": target.y + error[1],
        "angle": 0.0, "top": target.surface + 38.4,
    }]
    return Episode(
        "id", "sim", 0, "t", Block(kind, kind, -100.0, 300.0, 0.0, 38.4), target, ZERO, outcome,
        task="stack", level=level, stack_id="s", seen=seen,
    )


def test_a_level_with_too_few_landings_takes_the_place_correction_the_others_taught():
    kind = "yellow_2x4"
    low = [landed_at(kind, 0, (4.0, -2.0)) for _ in range(4)]
    high = [landed_at(kind, 2, (0.0, 0.0)) for _ in range(4)]
    policy = train_foundation(low + high, Policy(version=0))
    assert (policy.place(kind, 0).dx, policy.place(kind, 0).dy) == pytest.approx((-4.0, 2.0))
    assert policy.place(kind, 2) == Correction()
    assert (policy.place(kind, 1).dx, policy.place(kind, 1).dy) == pytest.approx((-2.0, 1.0))
    assert train(low + high, Policy(version=0)).place(kind, 1) == Correction()


def test_a_level_with_no_landings_takes_the_press_the_others_needed():
    kind = "yellow_2x4"
    steps = [landed_at(kind, 0, (0.0, 0.0), "not_seated") for _ in range(4)]
    policy = train_foundation(steps, Policy(version=0))
    assert policy.place(kind, 0).press == 1.0
    assert policy.place(kind, 1).press == 1.0
    assert train(steps, Policy(version=0)).place(kind, 1).press == 0.0


def test_a_second_foundation_fit_keeps_the_shared_place_correction():
    kind = "yellow_2x4"
    steps = [landed_at(kind, 0, (4.0, -2.0)) for _ in range(4)]
    first = train_foundation(steps, Policy(version=0))
    picks = [labelled("yellow", x, y, lambda *_: (0.0, 0.0)) for x, y in GRID[:4]]
    again = train_foundation(picks, first)
    assert (again.place(kind, 3).dx, again.place(kind, 3).dy) == pytest.approx((-4.0, 2.0))
    plain = train(picks, first)
    assert plain.place(kind, 3) == Correction()
    assert (plain.place(kind, 0).dx, plain.place(kind, 0).dy) == pytest.approx((-4.0, 2.0))
    assert "@" not in plain.corrections


def test_foundation_ignores_a_placed_angle_the_cameras_do_not_see():
    """Three backed placements at angle 0 and three stale marks at 90. Both trainers stay on the pooled fit."""
    kind = "yellow_2x4"
    block = Block("yellow", kind, 0.0, 280.0, 0.0, 38.4)
    target = Target(-200.0, 440.0)
    on_spot = {"colour": "yellow", "kind": kind, "x": -200.0, "y": 440.0, "angle": 0.0, "top": 38.4}
    at_pick = {"colour": "yellow", "kind": kind, "x": 0.0, "y": 280.0, "angle": 0.0, "top": 38.4}
    good = [
        Episode("i", "robot", 0, "t", block, target, Correction(angle=0.0), "placed", seen=[on_spot])
        for _ in range(3)
    ]
    stale = [
        Episode("i", "robot", 0, "t", block, target, Correction(angle=90.0), "placed", seen=[at_pick])
        for _ in range(3)
    ]
    eps = good + stale
    assert train(eps, Policy(0)).correction(block).angle == pytest.approx(0.0)
    assert train_foundation(eps, Policy(0)).correction(block).angle == pytest.approx(0.0)


def test_a_later_fit_keeps_the_shared_slope_on_a_kind_it_does_not_see():
    error = lambda x, y: (0.05 * x, -0.03 * y)
    yellow = [labelled("yellow", x, y, error) for x, y in GRID]
    red = [labelled("red", x, y, error) for x, y in GRID[:4]]
    shared = train_foundation(yellow + red, Policy(version=0))
    later = train(yellow, shared)
    want = (-error(-90.0, 400.0)[0], -error(-90.0, 400.0)[1])
    got = later.correction(Block("red", "red", -90.0, 400.0, 0.0, 60.0))
    assert (got.dx, got.dy) == pytest.approx(want)
    assert "*" not in later.corrections
    assert later.correction(Block("blue", "blue", -90.0, 400.0, 0.0, 60.0)) == Correction()


@pytest.mark.parametrize(
    ("kind", "outcome", "correction", "want"),
    [
        ("yellow_2x4", "not_lifted", ZERO, (-6.0, 3.0)),
        ("khaki_tall_2x4", "not_lifted", ZERO, (-6.0, 3.0)),
        ("khaki_tall_2x4", "placed", Correction(4.0, 1.0), (-6.0, 3.0)),
    ],
    ids=["the only one of its kind", "the nearest twin", "a placed twin still teaches true minus seen"],
)
def test_learner_reads_the_picked_blocks_pose_from_a_sim_scene(kind, outcome, correction, want):
    policy = train([sim_step(kind, x, y, outcome, correction) for x, y in GRID], Policy(version=0))
    c = policy.correction(Block("", kind, -200.0, 300.0, 0.0, 38.4))
    assert (kind in policy.corrections) == (want is not None)
    if want is not None:
        assert (c.dx, c.dy) == pytest.approx(want, abs=1e-6)


OLD_FILE = {
    "version": 4,
    "trained_on": [],
    "hover_mm": 50.0,
    "default": {"dx": 0.5, "dy": 0.0, "angle": 0.0},
    "corrections": {"cube": {"dx": 1.5, "dy": -2.0, "angle": 3.0}, "cube@2": {"dx": 1.0, "press": 2.0}},
}


@pytest.mark.parametrize("text", [(Path(__file__).parents[1] / "policies/v0.json").read_text(), json.dumps(OLD_FILE)])
def test_policy_files_without_slopes_load_and_correct_the_same_everywhere(text):
    d = json.loads(text)
    policy = from_json(text)
    want = Correction(**d["corrections"].get("cube", d["default"]))
    for x, y in GRID:
        assert policy.correction(replace(CUBE, x=x, y=y)) == want
    assert policy.place("cube", 2) == Correction(**d["corrections"].get("cube@2", d["default"]))


def test_labels_are_appended_and_the_newest_wins():
    from robot_loop.domain.labels import apply, first_label, newest, relabel

    judged = episode("not_lifted")
    first = first_label(judged)
    later = relabel(first, "operator", "2026-12-05T00:05:00+00:00", cause="seal_fail")
    assert newest([later, first])[judged.id] == later
    assert apply(judged, later).cause == "seal_fail"


def test_unknown_cause_is_rejected():
    with pytest.raises(ValueError):
        Episode(
            "id",
            "fake",
            0,
            "t",
            CUBE,
            TARGET,
            Correction(),
            "not_lifted",
            cause="gremlins",
        )


def test_telemetry_bundle_ends_with_its_manifest():
    from robot_loop.domain.bundle import Telemetry, files

    keys = [k for k, _, _ in files(Telemetry(episode(), {"before-cam_a.jpg": b"jpg"}))]
    assert keys == [
        "raw/fake/2026-12-05/id/episode.json",
        "raw/fake/2026-12-05/id/episode.mcap",
        "raw/fake/2026-12-05/id/images/before-cam_a.jpg",
        "raw/fake/2026-12-05/id/manifest.json",
    ]


CAM_A = camera.from_dict(json.loads((Path(__file__).parents[1] / "calibration/cameras/cam_a.json").read_text()))


def jpeg(width: int, height: int) -> bytes:
    """A JPEG's start, an APP0 segment and a baseline frame header: enough to read its size."""
    sof = b"\xff\xc0\x00\x11\x08" + height.to_bytes(2, "big") + width.to_bytes(2, "big") + b"\x03" + bytes(9)
    return b"\xff\xd8\xff\xe0\x00\x04\x00\x00" + sof


@pytest.mark.parametrize(
    ("body", "width"),
    [(jpeg(640, 360), 640), (jpeg(1920, 1080), 1920), (b"\xff\xd8\xff\xe0\x00\x04\x00\x00", None), (b"j", None)],
)
def test_a_jpeg_width_comes_from_its_frame_header(body, width):
    from robot_loop.domain.mcap_episode import jpeg_width

    assert jpeg_width(body) == width


@pytest.mark.parametrize(
    "pose",
    [
        camera.Pose((55.7, 724.1, 458.1), (-56.2, 302.0, -325.0), 2.82),
        camera.Pose((-410.4, 717.2, 472.5), (-201.0, 327.9, -325.0), -0.04),
        camera.Pose((-200.0, 300.0, 400.0), (-200.0, 300.0, -330.0), -30.0),
        camera.Pose((0.0, 0.0, 400.0), (0.0, 0.0, -330.0), 180.0),
        camera.Pose((0.0, 0.0, 400.0), (0.0, 0.0, -330.0), 90.0),
    ],
)
def test_a_camera_frame_turns_world_axes_onto_the_camera_axes(pose):
    from robot_loop.domain.mcap_episode import camera_frame

    setup = replace(CAM_A, pose=pose)
    frame = camera_frame(setup, 0)
    q = frame["rotation"]
    x, y, z, w = (q[k] for k in "xyzw")

    def turn(v):
        t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])]
        return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2],
                v[2] + w * t[2] + x * t[1] - y * t[0]]

    for axis, expected in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), camera.axes(pose)):
        assert turn(axis) == pytest.approx(list(expected), abs=1e-9)
    assert frame["translation"] == pytest.approx({k: v / 1000 for k, v in zip("xyz", pose.position)})
    assert (frame["parent_frame_id"], frame["child_frame_id"]) == ("world", "cam_a")


@pytest.mark.parametrize(
    ("start", "end", "times"),
    [(0, 0, [0]), (0, 2_500_000_000, [0, 10**9, 2 * 10**9, 2_500_000_000]), (5, 10**9 + 5, [5, 10**9 + 5])],
)
def test_camera_frames_repeat_each_second_and_at_the_end(start, end, times):
    from robot_loop.domain.mcap_episode import camera_frames

    assert [t for t, _ in camera_frames((CAM_A,), start, end)] == times
    assert camera_frames((), start, end) == []


@pytest.mark.parametrize(("width", "expected"), [(None, (1920, 1080, 1400.0)), (640, (640, 360, 1400 / 3))])
def test_calibration_scales_the_lens_to_the_pictures_width(width, expected):
    from robot_loop.domain.mcap_episode import calibration

    lens = calibration(CAM_A, 0, width)
    assert (lens["width"], lens["height"], lens["K"][0]) == pytest.approx(expected)
    assert lens["K"][2] == pytest.approx(960 * lens["width"] / 1920)


@pytest.mark.parametrize(("fps", "expected"), [(None, {}), (30.0, {"fps": 30.0})])
def test_calibration_carries_the_fps_a_webcam_granted(fps, expected):
    from robot_loop.domain.mcap_episode import calibration

    lens = calibration(replace(CAM_A, fps=fps), 0)
    assert {k: v for k, v in lens.items() if k == "fps"} == expected


@pytest.mark.parametrize(
    ("meta", "record"),
    [
        ({"outcome": "placed", "level": 2}, {"outcome": "placed", "level": "2"}),
        ({"block": {"kind": "2x4", "colour": "red"}}, {"block.kind": "2x4", "block.colour": "red"}),
    ],
)
def test_metadata_records_hold_flat_strings(meta, record):
    from robot_loop.domain.mcap_episode import flat

    assert flat(meta) == record


def test_mcap_holds_every_move_its_state_what_was_seen_the_label_and_pictures():
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    from robot_loop.domain.mcap_episode import encode

    moves = [{"to": [1, 2, 3, 0, 0], "answer": "arrived", "sent_at": "2026-12-05T00:00:01+00:00",
              "done_at": "2026-12-05T00:00:02+00:00",
              "state": {"holding": True, "tool": {"x": 500.0, "y": -150.0, "z": 40.0, "w": 180.0, "p": 0.0, "r": 0.0},
                        "joints": {"name": ["joint_1", "joint_2"], "position": [0.1, -0.2]}}}]
    seen = [{"colour": "red", "kind": "cube", "x": 1.0, "y": 2.0, "angle": 0.0, "top": 30.0}]
    ep = Episode(**{**episode("placed").__dict__, "moves": moves, "seen": seen, "ended_at": "2026-12-05T00:00:03+00:00"})
    data = encode(ep, {"before-cam_a.jpg": jpeg(640, 360), "after-cam_a.jpg": jpeg(640, 360)}, (CAM_A,))
    messages = {}
    for schema, ch, msg in make_reader(io.BytesIO(data)).iter_messages():
        if ch.message_encoding == "json":
            messages.setdefault(ch.topic, []).append((schema.name, json.loads(msg.data)))
    assert sorted(messages) == ["/arm/tool_pose", "/camera/cam_a", "/camera/cam_a/calibration", "/episode", "/label",
                                "/moves", "/seen", "/tf"]
    [(_, lens)] = messages["/camera/cam_a/calibration"]
    assert (lens["frame_id"], lens["width"], lens["K"][0]) == ("cam_a", 640, pytest.approx(CAM_A.intrinsics.fx / 3))
    children = [f["child_frame_id"] for name, m in messages["/tf"] for f in m["transforms"]]
    assert {n for n, _ in messages["/tf"]} == {"foxglove.FrameTransforms"}
    assert children.count("cam_a") == 4 and children.count("tool") == 1
    name, pose = messages["/arm/tool_pose"][0]
    assert name == "foxglove.PoseInFrame" and pose["pose"]["position"] == {"x": 0.5, "y": -0.15, "z": 0.04}
    [(_, _, _, joints)] = make_reader(io.BytesIO(data), decoder_factories=[DecoderFactory()]).iter_decoded_messages(
        topics=["/arm/joints"]
    )
    assert (list(joints.name), list(joints.position)) == (["joint_1", "joint_2"], [0.1, -0.2])
    assert len(messages["/camera/cam_a"]) == 2
    assert messages["/moves"][0] == ("robot_loop.Move", {"index": 0, **moves[0]})
    assert messages["/seen"][0][1] == {"blocks": seen}


def test_upload_sends_each_manifest_last(tmp_path):
    from robot_loop.adapters.local import bundle_files

    b = tmp_path / "raw/robot/2026-12-05/e1"
    (b / "images").mkdir(parents=True)
    for name in ("episode.json", "manifest.json", "images/after-cam_a.jpg"):
        (b / name).write_bytes(b"x")
    [files] = bundle_files(tmp_path)
    assert files[-1].name == "manifest.json"
    assert len(files) == 3


def test_a_label_saved_inside_an_attempt_is_its_own_bundle(tmp_path):
    from robot_loop.adapters.local import bundle_files

    b = tmp_path / "raw/robot/2026-12-05/e1"
    (b / "labels/t1").mkdir(parents=True)
    for name in ("episode.json", "manifest.json", "labels/t1/label.json", "labels/t1/manifest.json"):
        (b / name).write_bytes(b"x")
    bundles = {tuple(p.relative_to(b).as_posix() for p in files) for files in bundle_files(tmp_path)}
    assert bundles == {("episode.json", "manifest.json"), ("labels/t1/label.json", "labels/t1/manifest.json")}


def test_upload_skips_the_bundles_already_published(tmp_path):
    from robot_loop.adapters.local import Folder, upload

    saved = tmp_path / "saved"
    for eid in ("e1", "e2"):
        for name in ("episode.json", "manifest.json"):
            Folder(saved).put(f"raw/robot/2026-12-05/{eid}/{name}", b"x", "")
    remote = Folder(tmp_path / "r2")
    assert upload(saved, remote, {"raw/robot/2026-12-05/e1/manifest.json"}) == (1, 0)
    assert remote.keys("raw/", "manifest.json") == ["raw/robot/2026-12-05/e2/manifest.json"]


def test_query_table_aligns_columns():
    from robot_loop.cmd.query import table

    out = table([{"outcome": "placed", "n": 46}, {"outcome": "not_lifted", "n": 136}]).splitlines()
    assert out[0].split() == ["outcome", "n"]
    assert out[3].split() == ["not_lifted", "136"]


@pytest.mark.parametrize(
    ("wpr", "quat"),
    [((0, 0, 0), (0, 0, 0, 1)), ((180, 0, 0), (1, 0, 0, 0)), ((0, 0, 90), (0, 0, 0.7071, 0.7071)), ((0, 90, 0), (0, 0.7071, 0, 0.7071))],
)
def test_fanuc_wpr_becomes_a_quaternion(wpr, quat):
    from robot_loop.domain.mcap_episode import quaternion

    q = quaternion(*wpr)
    assert tuple(round(q[k], 4) for k in "xyzw") == pytest.approx(quat, abs=1e-4)


def test_c920_lens_matches_its_published_field_of_view():
    lens = camera.c920("cam_a", 0, camera.Pose((0, 0, 0), (0, 0, -1))).intrinsics
    assert round(lens.fx) == round(lens.fy) == 1361
    assert (lens.cx, lens.cy) == (960.0, 540.0)


@pytest.mark.parametrize(
    "pose",
    [
        camera.Pose((80.0, 670.0, 570.0), (-175.0, 450.0, -330.0), 0.0),
        camera.Pose((-430.0, 670.0, 570.0), (-175.0, 450.0, -330.0), 12.5),
        camera.Pose((-200.0, 300.0, 400.0), (-200.0, 300.0, -330.0), -30.0),
    ],
)
def test_a_pose_survives_its_axes(pose):
    right, down, forward = camera.axes(pose)
    assert abs(sum(r * f for r, f in zip(right, forward))) < 1e-9
    assert abs(sum(d * f for d, f in zip(down, forward))) < 1e-9
    again = camera.pose_from_axes(pose.position, right, forward, -330.0)
    assert math.dist(again.look_at, pose.look_at) < 1e-6
    assert abs(again.roll_deg - pose.roll_deg) < 1e-6


@pytest.mark.parametrize("height", [0.0, 19.2, 38.4])
def test_lift_puts_a_point_seen_on_the_plate_back_at_its_height(height):
    eye, plate_z, top = (80.0, 670.0, 570.0), -330.0, (-200.0, 320.0)
    s = (eye[2] - plate_z) / (eye[2] - plate_z - height)
    seen = (eye[0] + (top[0] - eye[0]) * s, eye[1] + (top[1] - eye[1]) * s)
    assert math.dist(camera.lift(seen, eye, plate_z, height), top) < 1e-9


@pytest.mark.parametrize(("surface", "let_go"), [(0.0, 36.4), (153.6, 190.0 + 6.8 + 1.0)])
def test_the_cup_lets_a_brick_go_1_mm_above_the_studs_it_lands_on(surface, let_go):
    brick = Block("yellow", "yellow_2x4", 0, 280, 0.0, 38.4)
    moves = plan(brick, Target(-200, 440, surface=surface), 38.4, Correction(), Correction(press=2.0), 50, 240)
    assert next(m[2] for m in moves if m[3] == CUP_LET_GO) == pytest.approx(let_go)


@pytest.mark.parametrize(("seen", "target"), [(-38.5, 0.0), (-38.5, 90.0), (89.0, -89.0), (170.0, 10.0), (0.0, 0.0)])
def test_the_held_brick_turns_from_its_seen_angle_to_the_target_angle(seen, target):
    brick = Block("yellow", "yellow_2x4", 0, 280, seen, 38.4)
    moves = plan(brick, Target(-200, 440, target), 38.4, Correction(), Correction(), 50, 240)
    a, ta = moves[2][4], next(m[4] for m in moves if m[3] == CUP_LET_GO)
    assert (seen + ta - a - target) % 180.0 == pytest.approx(0.0, abs=1e-9) or (seen + ta - a - target) % 180.0 == pytest.approx(180.0)


KIT = Path(__file__).parent / "fixtures/kit"
T0 = 1796428434_000_000_000
POSE = [1, 2, 3, 180, 0, 39]


@pytest.mark.parametrize(
    "line,topics",
    [
        ({"kind": "send", "step": 1, "target": POSE, "R11": 1.0}, ["/kit/log", "/arm/registers"]),
        ({"kind": "readback", "step": 1, "readback": POSE, "R11": 1.0}, ["/kit/log", "/arm/registers", "/arm/tool_pose"]),
        ({"kind": "live_precheck", "pose": POSE, "R10": 0.0}, ["/kit/log", "/arm/registers", "/arm/tool_pose"]),
        ({"kind": "cup_v2_merged", "step": 3, "on": True}, ["/kit/log", "/arm/io"]),
        ({"kind": "servo_look", "step": 1, "corr_mm": [6.2, 4.7]}, ["/kit/log", "/servo"]),
        ({"kind": "approved", "by": "T1 deadman start"}, ["/kit/log"]),
    ],
)
def test_each_run_log_line_lands_on_its_topics(line, topics):
    assert [m[0] for m in kit.run_messages([{"t": 1.5, **line}], T0)] == topics


def test_a_move_runs_from_its_send_to_the_next_readback():
    lines = [
        {"t": 1.0, "kind": "send", "step": 1, "label": "hover", "target": POSE, "R11": 1.0},
        {"t": 2.0, "kind": "servo_send", "step": 1, "it": 0, "target": [4, 5, 6, 180, 0, 39]},
        {"t": 3.0, "kind": "readback", "step": 1, "readback": [4, 5, 6, 180, 0, 39], "err_mm": 0.0},
    ]
    moves = [(t, m) for topic, t, m in kit.run_messages(lines, T0) if topic == "/moves"]
    assert len(moves) == 1
    t, move = moves[0]
    assert t == T0 + 3 * 10**9
    assert move["to"] == [4, 5, 6, 180, 0, 39] and move["state"]["tool"]["z"] == 6
    assert move["sent_at"].startswith("2026-12-05T10:53:56") and move["done_at"].startswith("2026-12-05T10:53:57")


def test_a_run_starts_at_the_latest_whole_second_wall_time_less_its_offset():
    lines = [{"t": 0.2, "wall": "2026-12-05 10:00:00"}, {"t": 1.9, "wall": "2026-12-05 10:00:02"}]
    assert kit.run_start(lines) == kit.local_ns("2026-12-05 10:00:02") - 1_900_000_000


def test_a_read_out_gives_the_tool_pose_joints_in_radians_and_registers():
    out = {topic: msg for topic, _, msg in kit.readout_messages((KIT / "from_robot/robot_readout_1220.txt").read_text())}
    assert out["/arm/tool_pose"]["z"] == pytest.approx(31.671)
    assert out["/arm/joints"]["position"][0] == pytest.approx(math.radians(111.8072))
    assert out["/arm/registers"]["registers"]["R13"] == pytest.approx(106.4)
    assert out["/arm/registers"]["registers"]["PR21"][2] == pytest.approx(-74.717)


def test_a_step_folder_labels_the_commanded_pose_and_times_each_picture():
    positions = json.loads((KIT / "shuffle_02/positions.json").read_text())
    out = kit.step_messages(positions, {"cam_a": b"a", "cam_b": b"b"})
    assert [(topic, t) for topic, t, _ in out] == [
        ("/label", kit.local_ns("2026-12-05 13:12:33")),
        ("/camera/cam_a", kit.local_ns("2026-12-05 13:12:39")),
        ("/camera/cam_b", kit.local_ns("2026-12-05 13:12:45")),
    ]
    assert out[0][2]["bricks"][0]["x"] == -250


@pytest.mark.parametrize(
    "topics,missing",
    [
        ({"/camera/cam_a", "/camera/cam_a/calibration", "/label"},
         ["/arm/joints", "/arm/tool_pose", "/arm/registers", "/arm/io", "/moves", "/servo", "/frame_timing", "/operator"]),
        ({"/kit/log"}, list(kit.TOPICS_61)),
    ],
)
def test_a_session_names_the_61_topics_it_has_no_message_on(topics, missing):
    assert kit.missing_topics(topics) == missing


@pytest.mark.parametrize(
    "record,bricks,shot",
    [
        ({"t": "2026-12-05 13:12:33", "k": 2, "run_exit": 0, "shot": "shuffle_02", "truth": {"x": -250}}, [{"x": -250}],
         "shuffle_02"),
        ({"t": "2026-12-05 13:18:29", "k": 7, "run_exit": 2, "note": "stopped early"}, [], ""),
    ],
)
def test_a_shuffle_record_labels_its_step_with_the_commanded_pose(record, bricks, shot):
    [(topic, t, label)] = kit.shuffle_messages([record])
    assert (topic, t) == ("/label", kit.local_ns(record["t"]))
    assert (label["step"], label["bricks"], label["shot"]) == (record["k"], bricks, shot)


def test_a_shuffle_record_replaces_the_step_folder_label_for_its_shot():
    folder = [("/label", 1, {"shot": "shuffle_02", "bricks": []}), ("/label", 2, {"shot": "shuffle_05", "bricks": []})]
    record = [("/label", 3, {"step": 2, "shot": "shuffle_02", "bricks": []})]
    assert kit.one_label_per_shot(folder + record) == [folder[1], record[0]]


def test_a_session_sits_under_its_local_date_and_start_time():
    assert kit.session_key(kit.local_ns("2026-12-05 09:05:07")) == "raw/robot/2026-12-05/session-090507/session.mcap"


@pytest.mark.parametrize(("angle", "flange"), [(0.0, (99.0, 200.0)), (90.0, (100.0, 199.0)), (-90.0, (100.0, 201.0))])
def test_flange_for_moves_the_flange_back_by_the_cup_offset_turned_counter_clockwise_with_the_angle(angle, flange):
    assert flange_for(100.0, 200.0, angle, (1.0, 0.0)) == pytest.approx(flange)


YELLOW_TRUE = Block("yellow", "yellow_2x4", -100.0, 300.0, 10.0, 38.4)
KHAKI_TRUE = Block("khaki", "khaki_tall_2x4", -250.0, 400.0, 90.0, 76.8)


@pytest.mark.parametrize(
    "seen, found, missed, extra",
    [
        ([replace(YELLOW_TRUE, x=-97.0, y=304.0, angle=-168.0)], 1, 0, 0),
        ([replace(YELLOW_TRUE, x=-50.0)], 0, 1, 1),
        ([replace(YELLOW_TRUE, kind="khaki_tall_2x4", colour="khaki")], 0, 1, 1),
        ([], 0, 1, 0),
    ],
    ids=["near", "too_far", "wrong_kind", "unseen"],
)
def test_match_pairs_a_true_block_with_a_near_report_of_its_kind(
    seen, found, missed, extra
):
    sightings, extras = perception.match([YELLOW_TRUE], seen, 40.0)
    yellow = next(
        e for e in perception.summarise(sightings, extras) if e.kind == "yellow_2x4"
    )
    assert (yellow.found, yellow.missed, len(extras)) == (found, missed, extra)


def test_summarise_reports_the_bias_and_the_folded_angle_error():
    seen = replace(
        YELLOW_TRUE,
        x=YELLOW_TRUE.x + 3.0,
        y=YELLOW_TRUE.y + 4.0,
        angle=YELLOW_TRUE.angle - 178.0,
        top=76.8,
    )
    (errors,) = perception.summarise(*perception.match([YELLOW_TRUE], [seen], 40.0))
    assert errors.bias == (3.0, 4.0)
    assert errors.xy_max == 5.0
    assert errors.top_max == pytest.approx(seen.top - YELLOW_TRUE.top)
    assert errors.angle_max == pytest.approx(2.0)


def test_match_gives_each_report_to_the_closest_true_block():
    near = replace(YELLOW_TRUE, x=YELLOW_TRUE.x + 30.0)
    seen = replace(YELLOW_TRUE, x=YELLOW_TRUE.x + 25.0)
    sightings, extras = perception.match([YELLOW_TRUE, near], [seen], 40.0)
    assert [s.seen for s in sightings] == [None, seen] and extras == []


def test_noise_of_leaves_the_bias_out_of_the_scatter_and_counts_misses():
    e = perception.Errors("yellow_2x4", 3, 1, 0, (3.0, 4.0), 13.0, 13.0, 0.0, 0.0)
    noise = perception.noise_of(e)
    assert noise.bias == (3.0, 4.0)
    assert noise.sigma == pytest.approx(math.sqrt((13.0**2 - 5.0**2) / 2))
    assert noise.miss == pytest.approx(1 / 4)
    assert perception.from_dict(perception.to_dict({e.kind: noise})) == {e.kind: noise}


KINDS = block_file.load()


@pytest.mark.parametrize("seed", range(20))
def test_random_physics_stays_within_its_ranges(seed):
    p = physics.draw("random", seed, KINDS)
    for n, k in KINDS.items():
        assert 0.85 * k.mass <= p.mass_g[n] <= 1.15 * k.mass
        assert 0.8 * k.cup_room_along - 0.01 <= p.cup_room_along_mm[n] <= k.cup_room_along
        assert 0.8 * k.cup_room_across - 0.01 <= p.cup_room_across_mm[n] <= k.cup_room_across
    assert 0.8 * 0.45 <= p.static_friction <= 1.2 * 0.45
    assert 0.8 * 0.35 <= p.dynamic_friction <= min(1.2 * 0.35, p.static_friction)


def test_each_grip_draws_its_own_minimum_press_and_most_seal_at_the_planned_press():
    from robot_loop.domain.moves import GRIP_PRESS_MM

    p = physics.draw("random", 7, KINDS)
    presses = [physics.min_press(p, i) for i in range(400)]
    assert presses == [physics.min_press(p, i) for i in range(400)]
    assert all(0.0 <= m <= 6.0 for m in presses)
    assert 0.7 < sum(m <= GRIP_PRESS_MM for m in presses) / len(presses) < 0.95


@pytest.mark.parametrize("seed", [1, 7, 11])
def test_random_physics_is_the_same_for_a_seed_and_differs_between_seeds(seed):
    assert physics.draw("random", seed, KINDS) == physics.draw("random", seed, KINDS)
    assert physics.draw("random", seed, KINDS) != physics.draw("random", seed + 1, KINDS)


@pytest.mark.parametrize("seed", [1, 7, 11])
def test_nominal_physics_draws_nothing_and_leaves_the_kinds_as_they_are(seed):
    assert physics.draw("nominal", seed, KINDS) is None
    assert physics.with_physics(KINDS, None) is KINDS


def test_drawn_physics_reaches_the_kinds_the_suction_rule_reads():
    p = physics.draw("random", 7, KINDS)
    for n, k in physics.with_physics(KINDS, p, 4.5).items():
        assert (k.mass, k.cup_room_along, k.cup_room_across, k.min_press) == (
            p.mass_g[n], p.cup_room_along_mm[n], p.cup_room_across_mm[n], 4.5
        )


def test_an_unknown_physics_mode_is_refused():
    with pytest.raises(ValueError, match="physics"):
        physics.draw("wild", 1, KINDS)
