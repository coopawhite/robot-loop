import math
import random

import pytest

from robot_loop.adapters import net_policy
from robot_loop.application.train_bandit import train
from robot_loop.domain import bandit
from robot_loop.domain.model import Block, Target

TARGET = Target(-325.0, 333.0, 0.0, 76.8)


def brick(x=-200.0, y=450.0, angle=0.0, top=38.4, kind="yellow_2x4"):
    return Block("yellow", kind, x, y, angle, top)


@pytest.mark.parametrize(
    ("angle", "world"),
    [(0.0, (10.0, 0.0)), (90.0, (0.0, 10.0)), (-90.0, (0.0, -10.0)), (180.0, (-10.0, 0.0))],
)
def test_a_pick_offset_turns_with_the_brick(angle, world):
    pick, _ = bandit.corrections([1, 0, 0, 0, 0, 0], angle, 0.0)
    assert (pick.dx, pick.dy) == pytest.approx(world, abs=1e-9)


@pytest.mark.parametrize(
    ("action", "pick"),
    [
        ([8.0, 0.0, 8.0, 0, 0, 0], (20.0, 0.0, 10.0)),
        ([3.0, 4.0, -8.0, 0, 0, 0], (12.0, 16.0, -10.0)),
        ([math.nan, 0.0, 0.0, 0, 0, 0], (0.0, 0.0, 0.0)),
        ([0.0, math.inf, 1.0, 0, 0, 0], (0.0, 0.0, 0.0)),
    ],
)
def test_corrections_are_at_most_20_mm_and_10_degrees_and_none_when_not_finite(action, pick):
    c, _ = bandit.corrections(action, 0.0, 0.0)
    assert (c.dx, c.dy, c.angle) == pytest.approx(pick)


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


@pytest.mark.parametrize(
    ("action", "cost"),
    [
        ([2, -2, 2, 0, 0, 2], 0.0),
        ([0, 0, 0, 0.3, 0.4, 0], 0.25),
        ([0, 0, 0, 3, 4, 0], 4.0),
        ([0, 0, 0, math.nan, 1, 0], 0.0),
    ],
)
def test_place_cost_uses_only_the_bounded_applied_xy_displacement(action, cost):
    assert bandit.place_cost(action) == pytest.approx(cost)


@pytest.mark.parametrize("penalty", [0.0, 1.0])
def test_training_penalizes_the_learner_reward_but_preserves_task_reward(penalty):
    raw = {"action": [0, 0, 0, 0.3, 0.4, 0], "reward": 1.5, "outcome": "placed"}
    learned, kept = [], []

    def learn(rows):
        learned.extend(rows)
        return {}

    curve = train(
        lambda act: raw, lambda obs: [], learn, 2, 2,
        keep=kept.append, say=lambda line: None, place_penalty=penalty,
    )
    assert raw["reward"] == 1.5
    assert learned == kept
    assert [r["reward"] for r in learned] == pytest.approx([1.5 - penalty * 0.25] * 2)
    assert [r["task_reward"] for r in kept] == [1.5, 1.5]
    assert curve[0]["reward"] == pytest.approx(1.5 - penalty * 0.25)
    assert curve[0]["task_reward"] == 1.5
    assert curve[0]["place_cost"] == 0.25
    assert curve[0]["placed"] == 1.0


def test_learner_seed_controls_initial_weights_and_the_first_sample():
    first = net_policy.Learner(seed=17)
    first_action = first.act(bandit.observe(brick(), 1))
    other = net_policy.Learner(seed=18)
    repeated = net_policy.Learner(seed=17)
    for a, b in zip(first.net.parameters(), repeated.net.parameters()):
        assert bool((a == b).all())
    assert first_action == repeated.act(bandit.observe(brick(), 1))
    assert any(not bool((a == b).all()) for a, b in zip(first.net.parameters(), other.net.parameters()))


def test_the_shaped_reward_ignores_a_twin_in_the_tower_below():
    twin_below = brick(-325.0, 333.0, top=76.8)
    assert bandit.placed_brick([twin_below], "yellow_2x4", TARGET) is None
    on_top = brick(-330.0, 333.0, top=115.2)
    assert bandit.placed_brick([twin_below, on_top], "yellow_2x4", TARGET) == on_top


def test_the_level_is_the_only_input_the_pick_does_not_see():
    obs = bandit.observe(brick(), 3)
    assert len(obs) == bandit.PICK_INPUTS + 1
    assert obs[-1] == 1.0


def test_an_untrained_network_policy_gives_no_correction(tmp_path):
    net_policy.save(net_policy.Gaussian(), tmp_path / "v1.pt")
    (tmp_path / "v1.json").write_text('{"version": 1, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}}')
    policy = net_policy.load(tmp_path / "v1.json")
    assert policy.correction(brick()) == net_policy.Correction()
    assert policy.place("yellow_2x4", 2) == net_policy.Correction()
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

    assert names_for(("khaki_tall_2x4", "khaki_tall_2x4", "yellow_2x4")) == [
        "khaki_tall_2x4_1",
        "khaki_tall_2x4_2",
        "yellow_2x4_1",
    ]


def test_a_policy_file_that_names_a_network_loads_the_network(tmp_path):
    from robot_loop.adapters import local

    net_policy.save(net_policy.Gaussian(), tmp_path / "v2.pt")
    (tmp_path / "v2.json").write_text(
        '{"version": 2, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}, "network": "v2.pt"}'
    )
    assert isinstance(local.load_policy(tmp_path / "v2.json"), net_policy.NetPolicy)


def test_a_last_batch_of_one_row_leaves_the_policy_finite():
    rng = random.Random(1)

    def episode(act):
        obs = bandit.observe(brick(), rng.randrange(4))
        action = act(obs)
        return {"obs": obs, "action": action, "reward": rng.random(), "outcome": ""}

    learner = net_policy.Learner()
    curve = train(episode, learner.act, learner.learn, 65, 64, say=lambda line: None)
    assert [p["episodes"] for p in curve] == [64, 65]
    assert all(bool(t.isfinite().all()) for t in learner.net.parameters())
    assert all(math.isfinite(v) for v in learner.act(bandit.observe(brick(), 0)))


def test_network_policies_stay_out_of_the_table_learner_and_its_numbering_counts_them(tmp_path):
    from robot_loop.adapters import local

    (tmp_path / "v0.json").write_text('{"version": 0, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}}')
    (tmp_path / "v1.json").write_text(
        '{"version": 1, "trained_on": [], "hover_mm": 50, "default": {}, "corrections": {}, "network": "v1.pt"}'
    )
    assert local.latest_policy(tmp_path).name == "v0.json"
    assert local.next_version(tmp_path) == 2


def test_with_no_correction_a_brick_lands_as_far_from_the_spot_as_the_camera_error():
    from types import SimpleNamespace

    from robot_loop.adapters import block_file
    from robot_loop.adapters.isaac.fast import FastStack

    spot = Target(-325.0, 333.0)
    body = SimpleNamespace(sim=SimpleNamespace(kinds=block_file.load()), noise_mm=(0.0, 0.0))
    env = FastStack(body, spot, (Target(-54.0, 333.0, 0.0),), random.Random(4))
    for _ in range(20):
        x, y, _ = env.landing(lambda obs: [0.0] * bandit.ACTIONS, "khaki_tall_2x4_1", 0, (-8.0, -6.0))
        assert math.dist((x, y), (spot.x, spot.y)) == pytest.approx(10.0, abs=1e-6)


@pytest.mark.parametrize(("name", "biased"), [("servo", True), ("look", False)])
def test_the_servo_camera_carries_the_marker_bias_and_the_look_camera_none(name, biased):
    from robot_loop.adapters.isaac.fast import camera

    bias, _ = camera(name)
    x, y = bias(random.Random(0))
    assert (math.hypot(x, y) >= 8.0) == biased
