import io
import json
import math
import random
from dataclasses import replace
from pathlib import Path
from statistics import fmean

import pytest

from robot_loop.domain import camera, collision, kit, log
from robot_loop.domain.collision import Capsule, Cell
from robot_loop.domain.judge import judge
from robot_loop.domain.learn import train
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.moves import CUP_GRIP, CUP_LET_GO, CUP_OFF, plan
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
        corrections={"cube": Correction(1.5, -2.0, 0.0)},
        slopes={"cube": Slope((-200.0, 300.0), (0.02, -0.01), (0.0, 0.03))},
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


@pytest.mark.parametrize(
    ("kind", "outcome", "correction", "want"),
    [
        ("yellow_2x4", "not_lifted", ZERO, (-6.0, 3.0)),
        ("khaki_tall_2x4", "not_lifted", ZERO, None),
        ("khaki_tall_2x4", "placed", Correction(4.0, 1.0), (4.0, 1.0)),
    ],
    ids=["the only one of its kind", "a twin teaches nothing when it fails", "a twin teaches its correction when placed"],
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
    data = encode(ep, {"before-cam_a.jpg": b"j", "after-cam_a.jpg": b"k"})
    messages = {}
    for schema, ch, msg in make_reader(io.BytesIO(data)).iter_messages():
        if ch.message_encoding == "json":
            messages.setdefault(ch.topic, []).append((schema.name, json.loads(msg.data)))
    assert sorted(messages) == ["/arm/tool_pose", "/camera/cam_a", "/episode", "/label", "/moves", "/seen"]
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


GUARD = Cell(
    tool=(
        Capsule((-75, 0, 66), (210, 0, 66), 14, "tool bar"),
        Capsule((210, -25, 145), (210, 25, 145), 22, "wrist camera"),
        Capsule((0, 0, 220), (0, 0, 250), 21, "suction cup"),
    ),
    obstacles=(Capsule((-560, 712, 345), (210, 712, 345), 16, "rail"), Capsule((-420, 300, 0), (-420, 300, 150), 1, "wire")),
    bar_yaws=(0.0,),
    tool_length=250.0,
    clearance=15.0,
    self_clearance=10.0,
)
HELD_KHAKI = (128.0, 64.0, 76.8)


@pytest.mark.parametrize(
    ("x", "y", "height", "pendant"),
    [(-189.485, 473.568, 0.0, (111.8, 29.6, -65.6, -24.4)), (-300.0, 600.0, 120.0, None), (50.0, 300.0, 250.0, None)],
)
def test_the_arm_holds_the_tool_straight_down_over_the_cup_in_the_taught_configuration(x, y, height, pendant):
    j = collision.joints(x, y, height, 250.283)
    assert collision.arm(j)[-1].b == pytest.approx((x, y, height + 250.283))
    if pendant:
        assert j == pytest.approx(pendant, abs=0.1)


@pytest.mark.parametrize(
    ("start", "end", "held", "why"),
    [
        ((-300, 350, 150, 0), (-100, 450, 150, 30), None, ""),
        ((-200, 350, 250, 75), (-250, 400, 250, -80), None, ""),
        ((-200, 350, 63.4, 75), (-190, 540, 63.4, -80), None, "the wrist would turn 155 deg with the cup 63 mm above the sheet"),
        ((-190, 540, 63.4, 90), (-190, 540, 300, 90), None, "the tool bar would hit the rail"),
        ((-480, 360, 100, 90), (-360, 360, 100, 90), HELD_KHAKI, "the held brick would hit the wire"),
        ((-480, 360, 100, 90), (-360, 360, 100, 90), None, ""),
        ((0, 160, 50, 0), (0, 160, 50, 0), None, "would hit the robot's own shoulder"),
        ((-189, 473, 100, 0), (-510, 745, 0, 0), None, "the arm cannot reach"),
        ((-360, 620, 500, 0), (-360, 620, 500, 0), None, "J5 would come within 5 deg of its limit"),
        ((0, 240, -20, 0), (0, 240, -20, 0), None, "the wrist would be nearly straight"),
        ((60, 10, 300, 0), (-60, 10, 300, 0), None, "J1 would swing"),
        ((-200, 400, -200, 0), (-200, 400, -200, 0), None, "would hit the plate"),
    ],
)
def test_a_straight_move_is_refused_for_each_thing_it_would_hit_or_strain(start, end, held, why):
    verdict = collision.check_move(GUARD, start, end, held)
    assert verdict.ok == (not why), verdict.reasons
    assert not why or any(why in r for r in verdict.reasons), verdict.reasons


def dense_clearance(start, end, held):
    poses = [tuple(s + (e - s) * i / 400 for s, e in zip(start, end)) for i in range(401)]
    shapes = [collision.robot(GUARD, p, collision.joints(*p[:3], GUARD.tool_length), held) for p in poses]
    return min(g[0] for caps in shapes for g in collision.gaps(GUARD, caps, [0.0] * len(caps)))


@pytest.mark.parametrize(
    ("start", "end", "held"),
    [
        ((-190, 540, 260, -90), (-190, 540, 260, 90), None),
        ((-480, 330, 160, 0), (-360, 330, 100, 40), HELD_KHAKI),
        ((-250, 520, 120, 80), (-150, 560, 300, 60), None),
    ],
)
def test_the_clearance_between_checked_poses_is_never_overstated(start, end, held):
    assert collision.check_move(GUARD, start, end, held).clearance <= dense_clearance(start, end, held) + 1e-6


@pytest.mark.parametrize(("cup", "ok"), [(CUP_GRIP, False), (CUP_LET_GO, True), (CUP_OFF, True)])
def test_the_cup_holds_the_brick_from_a_grip_arriving_until_the_next_move_arrives(cup, ok):
    moves = [(-480, 360, 100, CUP_OFF, 90), (-480, 360, 100, cup, 90), (-360, 360, 100, CUP_OFF, 90)]
    verdict = collision.check_moves(GUARD, (-480, 360, 200, 90), False, moves, HELD_KHAKI)
    assert verdict.ok == ok
    assert ok or verdict.reasons[0].startswith("move 3: the held brick would hit the wire")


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


@pytest.mark.parametrize(
    ("w", "p", "config", "why"),
    [
        (-180.0, 0.0, "NUT", ""),
        (179.5, -0.5, "NUT", ""),
        (0.0, 90.0, "NUT", "the tool is not straight down"),
        (-178.0, 0.0, "NUT", "the tool is not straight down"),
        (-180.0, 0.0, "FUT", "the arm is in configuration FUT"),
        (-180.0, 0.0, "", "does not report the arm's configuration"),
    ],
)
def test_the_guard_stands_only_for_the_tool_straight_down_in_the_taught_configuration(w, p, config, why):
    found = collision.outside_model(w, p, config)
    assert (found == "") if not why else why in found


def test_a_camera_pole_runs_from_the_sheet_up_to_the_camera_centre():
    pole, body = collision.camera_mount("cam_b", (-410.4, 717.2, 472.5), 25.0, 60.0)
    assert (pole.a, pole.b, pole.r) == ((-410.4, 717.2, 0.0), (-410.4, 717.2, 797.5), 25.0)
    assert (body.a, body.b, body.r, body.name) == ((-410.4, 717.2, 797.5), (-410.4, 717.2, 797.5), 60.0, "cam_b")


@pytest.mark.parametrize(("angle", "flange"), [(0.0, (99.0, 200.0)), (90.0, (100.0, 199.0)), (-90.0, (100.0, 201.0))])
def test_flange_for_moves_the_flange_back_by_the_cup_offset_turned_counter_clockwise_with_the_angle(angle, flange):
    assert flange_for(100.0, 200.0, angle, (1.0, 0.0)) == pytest.approx(flange)
