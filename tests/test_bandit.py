import math
import random

import pytest

from robot_loop.adapters import net_policy
from robot_loop.application.train_bandit import train
from robot_loop.domain import bandit
from robot_loop.domain.model import Block, Target

TARGET = Target(-325.0, 333.0, 0.0, 76.8)


def brick(x=-200.0, y=450.0, angle=0.0, top=38.4, kind="off_white_2x4"):
    return Block("off_white", kind, x, y, angle, top)


@pytest.mark.parametrize(
    ("angle", "world"),
    [(0.0, (10.0, 0.0)), (90.0, (0.0, 10.0)), (-90.0, (0.0, -10.0)), (180.0, (-10.0, 0.0))],
)
def test_a_pick_offset_turns_with_the_brick(angle, world):
    pick, _ = bandit.corrections([1, 0, 0, 0, 0, 0, 0], angle, 0.0)
    assert (pick.dx, pick.dy) == pytest.approx(world, abs=1e-9)


@pytest.mark.parametrize(("press", "mm"), [(0.0, 0.0), (1.0, 3.0), (100.0, 10.0), (-100.0, -5.0)])
def test_press_is_scaled_and_kept_in_range(press, mm):
    assert bandit.corrections([0, 0, 0, 0, 0, 0, press], 0.0, 0.0)[1].press == mm


@pytest.mark.parametrize(
    ("lip", "spin", "lands"),
    [((-200.0, 450.0), 0.0, (-325.0, 333.0)), ((-205.0, 450.0), 0.0, (-320.0, 333.0)), ((-205.0, 450.0), 90.0, (-325.0, 338.0))],
)
def test_a_gripped_brick_keeps_its_offset_from_the_cup_and_turns_with_it(lip, spin, lands):
    x, y, turned = bandit.carried(brick(), lip, 0.0, (-325.0, 333.0), spin)
    assert (x, y) == pytest.approx(lands, abs=1e-9)
    assert turned == spin


@pytest.mark.parametrize(
    ("outcome", "after", "expected"),
    [
        ("placed", brick(-325.0, 333.0, top=115.2), 1.5),
        ("not_seated", brick(-325.0, 333.0, top=125.2), 0.25),
        ("not_lifted", brick(-200.0, 450.0), 0.0),
        ("dropped", None, 0.0),
    ],
)
def test_reward_is_one_for_placed_plus_a_share_for_ending_near_and_seated(outcome, after, expected):
    assert bandit.reward(outcome, after, TARGET, 38.4) == pytest.approx(expected)


def test_the_level_is_the_only_input_the_pick_does_not_see():
    obs = bandit.observe(brick(), 3)
    assert len(obs) == bandit.PICK_INPUTS + 1
    assert obs[-1] == 1.0


def test_an_untrained_network_policy_gives_no_correction(tmp_path):
    net_policy.save(net_policy.Gaussian(), tmp_path / "v1.pt")
    (tmp_path / "v1.json").write_text('{"version": 1, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}}')
    policy = net_policy.load(tmp_path / "v1.json")
    assert policy.correction(brick()) == net_policy.Correction()
    assert policy.place("off_white_2x4", 2) == net_policy.Correction()
    assert policy.version == 1


def test_training_moves_the_mean_toward_the_rewarded_correction():
    rng = random.Random(0)

    def episode(act):
        obs = bandit.observe(brick(angle=rng.uniform(-30, 30)), rng.randrange(4))
        action = act(obs)
        return {"obs": obs, "action": action, "reward": -math.dist(action[:2], (0.8, -0.5)), "outcome": ""}

    learner = net_policy.Learner()
    curve = train(episode, learner.act, learner.learn, 1280, 64, say=lambda line: None)
    assert curve[-1]["reward"] > curve[0]["reward"] + 0.3
    assert learner.net.mean(bandit.observe(brick(), 1))[:2] == pytest.approx([0.8, -0.5], abs=0.2)


def test_the_fast_camera_error_is_8_to_12_mm_along_the_measured_bias():
    from robot_loop.adapters.isaac.fast import measured_bias

    rng = random.Random(3)
    for _ in range(200):
        x, y = measured_bias(rng)
        assert 8.0 - 0.01 <= math.hypot(x, y) <= 12.0 + 0.01
        assert x < 0 and y < 0


def test_twins_in_the_order_get_their_own_names():
    from robot_loop.adapters.isaac.fast import names_for

    assert names_for(("khaki_tall_2x4", "khaki_tall_2x4", "off_white_2x4")) == [
        "khaki_tall_2x4_1",
        "khaki_tall_2x4_2",
        "off_white_2x4_1",
    ]


def test_a_policy_file_that_names_a_network_loads_the_network(tmp_path):
    from robot_loop.adapters import local

    net_policy.save(net_policy.Gaussian(), tmp_path / "v2.pt")
    (tmp_path / "v2.json").write_text(
        '{"version": 2, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}, "network": "v2.pt"}'
    )
    assert isinstance(local.load_policy(tmp_path / "v2.json"), net_policy.NetPolicy)
