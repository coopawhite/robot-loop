import io
import json
import math
import random
from dataclasses import replace
from pathlib import Path
from statistics import fmean

import pytest

from robot_loop.domain import camera, kit, log, replay
from robot_loop.domain.judge import judge
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import CUP_LET_GO, plan
from robot_loop.domain.policy import Policy, Slope, from_json, to_json
from robot_loop.domain.tool import CUP_OFFSET_SIGMA_MM, flange_for, real_cup, turned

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
        corrections={"cube": Correction(1.5, -2.0, 0.0)},
        slopes={"cube": Slope((-200.0, 300.0), (0.02, -0.01), (0.0, 0.03))},
    )
    assert from_json(to_json(p)) == p


@pytest.mark.parametrize("name", ["", "khaki_tall_2x4_2"])
def test_episode_row_round_trips(name):
    ep = replace(episode(), block=replace(CUBE, name=name))
    assert log.from_line(log.to_line(ep)) == ep


def test_an_episode_row_from_before_block_names_reads_with_no_name():
    line = json.loads(log.to_line(episode()))
    del line["block"]["name"]
    assert log.from_line(json.dumps(line)).block.name == ""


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


def sim_step(kind, x, y, outcome="not_lifted", correction=ZERO, name=""):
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
    return Episode("id", "sim", 0, "2026-12-05T00:00:00+00:00", Block("", kind, x + 6.0, y - 3.0, 0.0, 38.4, name), TARGET,
                   correction, outcome, truth=truth)


@pytest.mark.parametrize(
    ("kind", "outcome", "correction", "name", "want"),
    [
        ("yellow_2x4", "not_lifted", ZERO, "", (-6.0, 3.0)),
        ("khaki_tall_2x4", "not_lifted", ZERO, "", None),
        ("khaki_tall_2x4", "placed", Correction(4.0, 1.0), "", (4.0, 1.0)),
        ("khaki_tall_2x4", "not_lifted", ZERO, "khaki_tall_2x4_1", (-6.0, 3.0)),
    ],
    ids=[
        "the only one of its kind",
        "an unnamed twin teaches nothing when it fails",
        "an unnamed twin teaches its correction when placed",
        "a named twin teaches from its own true pose",
    ],
)
def test_learner_reads_the_picked_blocks_pose_from_a_sim_scene(kind, outcome, correction, name, want):
    policy = train([sim_step(kind, x, y, outcome, correction, name) for x, y in GRID], Policy(version=0))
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


CAMS = [
    camera.c920("cam_a", 1, camera.Pose((44.4, 726.9, 458.1), (-67.5, 304.8, -325.0), 2.82)),
    camera.c920("cam_b", 2, camera.Pose((-421.7, 720.0, 472.5), (-212.3, 330.7, -325.0), -0.04)),
]
MARKS = [(float(x), float(y)) for x in range(-390, 30, 60) for y in range(300, 600, 40)]
FAR = (1000.0, 1000.0, 1000.0)
BRICKS = [(-300.0, 330.0, 38.4), (-60.0, 520.0, 76.8), (-190.0, 440.0, 230.4)]


def seen_error(sight, x, y, top, cup=FAR):
    sx, sy = camera.see(sight, x, y, top, cup, random.Random(0))
    return sx - x, sy - y


@pytest.mark.parametrize("k1", [-0.1, 0.0, 0.1])
def test_projection_puts_the_aim_point_at_the_image_centre_and_bends_the_rest_by_k1(k1):
    c = replace(CAMS[0], intrinsics=replace(CAMS[0].intrinsics, distortion=(k1, 0, 0, 0, 0)))
    i = c.intrinsics
    assert camera.project(c, c.pose.look_at) == pytest.approx((i.cx, i.cy))
    corner = (-300.0, 330.0, -325.0)
    bent, straight = camera.project(c, corner), camera.project(CAMS[0], corner)
    out = math.dist(bent, (i.cx, i.cy)) - math.dist(straight, (i.cx, i.cy))
    assert (out > 1.0, out < -1.0) == (k1 > 0, k1 < 0)


@pytest.mark.parametrize(
    "h", [((1.0, 0.0, 5.0), (0.0, 1.0, -3.0), (0.0, 0.0, 1.0)), ((0.3, -0.1, -250.0), (0.05, -0.4, 600.0), (1e-5, 2e-4, 1.0))]
)
def test_a_homography_is_recovered_from_its_point_pairs(h):
    pts = [(float(u), float(v)) for u in range(0, 1920, 320) for v in range(0, 1080, 270)]
    fitted = camera.homography([(p, camera.apply(h, p)) for p in pts])
    assert math.dist(camera.apply(fitted, (777.0, 333.0)), camera.apply(h, (777.0, 333.0))) < 1e-6


@pytest.mark.parametrize("brick", BRICKS)
def test_cameras_as_calibrated_see_each_brick_where_its_top_is(brick):
    assert math.hypot(*seen_error(camera.calibrated(CAMS, MARKS, -325.0), *brick)) < 1e-6


@pytest.mark.parametrize("top", [0.0, 38.4, 230.4])
def test_a_camera_off_its_file_pose_sees_a_brick_off_by_the_shift_scaled_by_its_top(top):
    shift = (6.0, -4.0, 0.0)
    pose = CAMS[0].pose
    real = replace(CAMS[0], pose=replace(
        pose,
        position=tuple(p + d for p, d in zip(pose.position, shift)),
        look_at=tuple(p + d for p, d in zip(pose.look_at, shift)),
    ))
    sight = camera.calibrated([real], MARKS, -325.0)
    sight = replace(sight, cameras=(replace(sight.cameras[0], eye=pose.position),))
    scale = top / (CAMS[0].pose.position[2] + 325.0)
    assert seen_error(sight, -200.0, 420.0, top) == pytest.approx((-shift[0] * scale, -shift[1] * scale), abs=1e-6)
@pytest.mark.parametrize(
    ("shift", "turn", "scale"), [((8.0, -5.0), 0.0, 1.0), ((0.0, 0.0), 0.2, 1.0), ((0.0, 0.0), 0.0, 0.994)]
)
@pytest.mark.parametrize("brick", BRICKS)
def test_a_misregistered_sheet_moves_each_brick_by_its_shift_turn_and_scale(shift, turn, scale, brick):
    sight = replace(camera.calibrated(CAMS, MARKS, -325.0), shift=shift, turn_deg=turn, scale=scale)
    (cx, cy), (x, y, _), a = sight.centre, brick, math.radians(turn)
    want = (
        cx + scale * (math.cos(a) * (x - cx) - math.sin(a) * (y - cy)) + shift[0] - x,
        cy + scale * (math.sin(a) * (x - cx) + math.cos(a) * (y - cy)) + shift[1] - y,
    )
    assert seen_error(sight, *brick) == pytest.approx(want, abs=1e-6)


@pytest.mark.parametrize(("biases", "want"), [(((3.0, 1.0), (3.0, 1.0)), (3.0, 1.0)), (((3.0, 1.0), (-3.0, -1.0)), (0.0, 0.0))])
def test_the_two_cameras_are_averaged(biases, want):
    sight = camera.calibrated(CAMS, MARKS, -325.0)
    sight = replace(sight, cameras=tuple(replace(c, bias=b) for c, b in zip(sight.cameras, biases)))
    assert seen_error(sight, -190.0, 440.0, 38.4) == pytest.approx(want, abs=1e-6)


TOP = (-190.0, 440.0, -325.0 + 38.4)
EYE = CAMS[0].pose.position


@pytest.mark.parametrize(
    ("cup", "want"),
    [
        (tuple((e + t) / 2 for e, t in zip(EYE, TOP)), 20.0),
        ((TOP[0], TOP[1], TOP[2] + 100.0), 0.0),
        ((120.0, 440.0, -25.0), 0.0),
    ],
    ids=["cup between the camera and the brick", "cup at carry height straight above the brick", "cup parked"],
)
def test_a_brick_is_seen_far_off_only_when_the_cup_blocks_the_cameras_view(cup, want):
    sight = replace(camera.calibrated(CAMS[:1], MARKS, -325.0), outlier_p=1.0, outlier_mm=(20.0, 20.0))
    assert math.hypot(*seen_error(sight, *TOP[:2], 38.4, cup)) == pytest.approx(want, abs=1e-6)


NOISE = json.loads((Path(__file__).parents[1] / "vendor/lr_mate_starter/event_2026-12-05/cell/noise_model.json").read_text())


@pytest.mark.parametrize(("a", "b", "same"), [(3, 3, True), (3, 4, False)])
def test_one_seed_draws_one_sight(a, b, same):
    draw = lambda seed: camera.draw(random.Random(seed), CAMS, MARKS, -325.0, NOISE)
    assert (draw(a) == draw(b)) == same


@pytest.mark.parametrize("angle", [-90.0, -21.0, 0.0, 45.0, 90.0])
def test_a_flange_aimed_for_the_measured_cup_puts_that_cup_on_the_target(angle):
    cup = (0.53, -4.47)
    fx, fy = flange_for(-200.0, 400.0, angle, cup)
    cx, cy = turned(cup, angle)
    assert (fx + cx, fy + cy) == pytest.approx((-200.0, 400.0))


def test_the_real_cup_sits_within_the_measured_offsets_uncertainty():
    measured = (0.53, -4.47)
    errors = [r - m for seed in range(400) for r, m in zip(real_cup(random.Random(seed), measured), measured)]
    assert abs(fmean(errors)) < 0.1
    assert math.sqrt(fmean(e * e for e in errors)) == pytest.approx(CUP_OFFSET_SIGMA_MM, rel=0.15)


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


CUP = (0.53, -4.47)


def shuffle_run(t, start, put, shot, run_exit=0):
    """One kit run of the shuffle: hover, contact with suction on, rise, place hover, contact with suction off, park."""
    (sx, sy, sa), (px, py, pa) = start, put
    poses = [(sx, sy, -247.66, sa), (sx, sy, -297.66, sa), (sx, sy, -237.66, sa),
             (px, py, -246.66, pa), (px, py, -296.66, pa), (120.0, 440.0, -25.0, 0.0)]
    out = [("/moves", t + i, {"index": i, "to": [x, y, z, -180.0, 0.0, a + replay.WRIST_ZERO_DEG], "answer": "done"})
           for i, (x, y, z, a) in enumerate(poses)]
    out += [("/arm/io", t + 1, {"output": "suction", "on": True}), ("/arm/io", t + 4, {"output": "suction", "on": False})]
    brick = {"kind": "yellow_2x4", "x": px, "y": py, "angle": pa}
    label = {"step": t, "run_exit": run_exit, "from": {"x": sx, "y": sy, "angle": sa}, "shot": shot,
             "bricks": [brick] if run_exit == 0 else []}
    return [*out, ("/label", t + 6, label)]


@pytest.mark.parametrize(
    ("suction", "cups"),
    [
        ([None, True, None, None, False, None], [0, 1, 1, 1, 2, 0]),
        ([None, None], [0, 0]),
        ([False, True, False], [0, 1, 2]),
    ],
)
def test_a_real_runs_suction_becomes_each_moves_cup_state(suction, cups):
    assert replay.cups(suction) == cups


def test_a_shuffle_step_sends_the_sims_flange_where_the_real_one_went_from_where_the_brick_was_seen():
    messages = (shuffle_run(0, (-166.4, 436.9, 0.0), (-300.0, 360.0, 30.0), "s0")
                + shuffle_run(100, (-300.0, 360.0, 30.0), (-80.0, 520.0, 90.0), "", run_exit=2)
                + shuffle_run(200, (-300.0, 360.0, 30.0), (-80.0, 520.0, 90.0), "s1"))
    seen = {"s0": (-299.0, 356.0, -10.0), "s1": (-76.0, 520.0, 50.0)}
    first, second = replay.shuffle_steps(messages, seen, CUP, "yellow_2x4_1")
    assert (first.id, second.id) == ("s0", "s1")
    for (x, y, _, _, angle), (_, _, m) in zip(first.moves, messages[:6]):
        assert flange_for(x, y, angle, CUP) == pytest.approx(m["to"][:2], abs=1e-3)
    assert [m[2] for m in first.moves] == pytest.approx([77.34, 27.34, 87.34, 78.34, 28.34, 300.0])
    assert [m[3] for m in first.moves] == [0, 1, 1, 1, 2, 0]
    cx, cy = turned(CUP, 0.0)
    assert first.bricks[0][1:3] == pytest.approx((-166.4 + cx, 436.9 + cy), abs=1e-3)
    assert first.bricks[0][3] == pytest.approx(-40.0)  # the angle the cameras see less the wrist's, over the shots
    third, = replay.shuffle_steps(messages[:9] + messages[18:], seen, CUP, "yellow_2x4_1")[1:]
    assert third.bricks == (("yellow_2x4_1", -299.0, 356.0, -10.0),)
    cx, cy = turned(CUP, 30.0)
    assert second.bricks[0][1:] == pytest.approx((-300.0 + cx, 360.0 + cy, -10.0), abs=1e-3)  # after a stopped run
    assert first.lifted and second.lifted and first.seen == (-299.0, 356.0)
    assert first.grip == (-166.4, 436.9, 0.0) and second.place == (-80.0, 520.0, 90.0)


NAMES = {"yellow_2x4": ["yellow_2x4_1", "yellow_2x4_2"], "khaki_tall_2x4": ["khaki_tall_2x4_1", "khaki_tall_2x4_2"]}


def attempt(outcome, seen, targets="cup"):
    """A yellow pick from (-200, 400) to (-100, 450), with tool readbacks as the arm gave them for `targets`."""
    tos = [[-200.0, 400.0, 100.0, 0, 0.0], [-200.0, 400.0, 28.4, 1, 0.0], [-100.0, 450.0, 28.4, 2, 30.0]]
    flange = (lambda x, y, a: flange_for(x, y, a, CUP)) if targets == "cup" else (lambda x, y, a: (x, y))
    moves = [{"to": t, "answer": "arrived", "state": {"tool": dict(zip("xy", flange(t[0], t[1], t[4])))}} for t in tos]
    return {"id": "e", "outcome": outcome, "block": {"kind": "yellow_2x4", "x": -200.0, "y": 400.0, "angle": 0.0},
            "target": {"x": -100.0, "y": 450.0}, "seen": seen, "moves": moves}


YELLOW_PLACED = {"kind": "yellow_2x4", "x": -101.0, "y": 449.0, "angle": 30.0}
KHAKI_BY_PICK = {"kind": "khaki_tall_2x4", "x": -201.0, "y": 400.0, "angle": 0.0}


@pytest.mark.parametrize("targets", ["cup", "flange"])
def test_a_robot_attempt_sends_the_sims_flange_where_the_arm_sent_its_own(targets):
    step = replay.episode_step(attempt("placed", [YELLOW_PLACED], targets), NAMES, CUP)
    for (x, y, *_, a), m in zip(step.moves, attempt("placed", [], targets)["moves"]):
        assert flange_for(x, y, a, CUP) == pytest.approx(tuple(m["state"]["tool"].values()), abs=1e-3)
    assert step.grip == pytest.approx((*attempt("placed", [], targets)["moves"][1]["state"]["tool"].values(), 0.0))


def test_a_placed_attempt_starts_its_brick_where_it_was_picked_not_where_it_ended():
    step = replay.episode_step(attempt("placed", [YELLOW_PLACED, KHAKI_BY_PICK]), NAMES, CUP)
    assert step.brick == "yellow_2x4_1"
    assert step.bricks == (("yellow_2x4_1", -200.0, 400.0, 0.0), ("khaki_tall_2x4_1", -201.0, 400.0, 0.0))
    assert step.seen == (-101.0, 449.0) and step.lifted


@pytest.mark.parametrize(
    ("outcome", "seen", "targets"),
    [
        ("placed", [KHAKI_BY_PICK], "cup"),
        ("placed", [YELLOW_PLACED, {**YELLOW_PLACED, "x": -95.0}], "cup"),
        ("dropped", [YELLOW_PLACED], "cup"),
        ("placed", [YELLOW_PLACED, {**YELLOW_PLACED, "x": -300.0}, {**YELLOW_PLACED, "x": -50.0, "y": 300.0}], "cup"),
        ("placed", [YELLOW_PLACED], "neither"),
    ],
    ids=["missing", "ambiguous", "dropped", "more than the sim has", "readbacks tell neither"],
)
def test_a_robot_attempt_the_scene_cant_reconstruct_is_refused(outcome, seen, targets):
    ep = attempt(outcome, seen)
    if targets == "neither":
        ep["moves"][0]["state"]["tool"] = {"x": 0.0, "y": 0.0}
    with pytest.raises(ValueError):
        replay.episode_step(ep, NAMES, CUP)


def test_a_setups_file_reads_back_as_its_steps():
    from dataclasses import asdict

    step = replay.Step("s", "b", (("b", 1.0, 2.0, 3.0),), ((1.0, 2.0, 3.0, 1, 4.0),), (1.0, 2.0, 0.0), None,
                       ("done",), True, (1.0, 2.0))
    assert replay.steps_from(json.loads(json.dumps({"steps": [asdict(step)]}))) == [step]


def test_the_gaps_compare_each_draw_with_the_real_step():
    step = replay.Step("s", "b", (), (), (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), ("done", "done"), True, (11.0, 0.0))
    results = [
        {"step": "s", "answers": ["arrived", "arrived"], "cup": [1.0, 0.0], "lifted": True, "after": [10.0, 0.0],
         "seen": [14.0, 0.0]},
        {"step": "s", "answers": ["arrived", "timeout"], "cup": [3.0, 0.0], "lifted": False, "after": [10.0, 0.0],
         "seen": [12.0, 0.0]},
    ]
    g = replay.gaps([step], results, (0.0, 0.0))
    assert g["cup_mm"] == {"n": 2, "mean": 2.0, "sd": 1.41, "max": 3.0}
    assert g["seen_x"]["mean"] == 2.0 and g["sim_camera_mm"]["mean"] == 3.0
    assert g["real_camera_mm"]["mean"] == 1.0 and g["landing_mm"]["mean"] == 1.0
    assert g["lifted_agree"] == "1/2" and g["answers_agree"] == "1/2"


@pytest.mark.parametrize(("b", "c"), [((0.0, 0.0), (0.53, -4.47)), ((-11.3, 2.8), (-2.4, -3.8))])
def test_the_cup_fit_recovers_a_fixed_shift_and_an_offset_that_turns_with_the_wrist(b, c):
    points = []
    for x, y, a in [(-300, 360, 0), (-80, 520, 90), (-250, 500, 45), (-120, 360, -60), (-60, 420, -30)]:
        cx, cy = turned(c, a)
        points.append((x, y, a, x + b[0] + cx, y + b[1] + cy))
    fit = replay.fit_cup(points)
    assert fit["b"] == pytest.approx(b, abs=0.01) and fit["c"] == pytest.approx(c, abs=0.01) and fit["rms_mm"] == 0
