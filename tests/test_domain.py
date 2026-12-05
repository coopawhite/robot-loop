import io
import json
import math
import random

import pytest

from robot_loop.domain import camera, log
from robot_loop.domain.judge import judge
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.policy import Policy, from_json, to_json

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
    p = Policy(version=3, corrections={"cube": Correction(1.5, -2.0, 0.0)})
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


def test_mcap_holds_every_move_its_state_what_was_seen_the_label_and_pictures():
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    from robot_loop.domain.mcap_episode import encode

    moves = [{"to": [1, 2, 3, 0, 0], "answer": "arrived", "sent_at": "2026-12-05T00:00:01+00:00",
              "done_at": "2026-12-05T00:00:02+00:00",
              "state": {"holding": True, "tool": {"x": 500.0, "y": -150.0, "z": 40.0, "w": 180.0, "p": 0.0, "r": 0.0},
                        "joints": {"name": ["joint_1", "joint_2"], "position": [0.1, -0.2]}}}]
    seen = [{"colour": "red", "kind": "cube", "x": 1.0, "y": 2.0, "angle": 0.0, "top": 30.0}]
    look = {"stage": "pick", "look": 0, "at": "2026-12-05T00:00:01.5+00:00", "aim": [1.0, 2.0], "cup": [4.0, 2.0],
            "yaw": 3.0, "how": "fake", "error": 3.0, "verdict": "nudge", "nudge": [-3.0, 0.0], "reason": ""}
    ep = Episode(**{**episode("placed").__dict__, "moves": moves, "seen": seen, "servo": [look],
                    "ended_at": "2026-12-05T00:00:03+00:00"})
    data = encode(ep, {"before-cam_a.jpg": b"j", "after-cam_a.jpg": b"k"})
    messages = {}
    for schema, ch, msg in make_reader(io.BytesIO(data)).iter_messages():
        if ch.message_encoding == "json":
            messages.setdefault(ch.topic, []).append((schema.name, json.loads(msg.data)))
    assert sorted(messages) == ["/arm/tool_pose", "/camera/cam_a", "/episode", "/label", "/moves", "/seen", "/servo"]
    name, pose = messages["/arm/tool_pose"][0]
    assert name == "foxglove.PoseInFrame" and pose["pose"]["position"] == {"x": 0.5, "y": -0.15, "z": 0.04}
    [(_, _, _, joints)] = make_reader(io.BytesIO(data), decoder_factories=[DecoderFactory()]).iter_decoded_messages(
        topics=["/arm/joints"]
    )
    assert (list(joints.name), list(joints.position)) == (["joint_1", "joint_2"], [0.1, -0.2])
    assert len(messages["/camera/cam_a"]) == 2
    assert messages["/moves"][0] == ("robot_loop.Move", {"index": 0, **moves[0]})
    assert messages["/seen"][0][1] == {"blocks": seen}
    assert messages["/servo"] == [("robot_loop.ServoLook", look)]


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
