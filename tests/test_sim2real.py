import pytest

from robot_loop.adapters.openai_image import best_model
from robot_loop.domain.model import Block, Correction, Episode, Target
from robot_loop.domain.policy import Policy
from robot_loop.domain.sim2real import (
    cost_usd,
    fidelity,
    prompt,
    real_check,
    real_labels,
    relabel,
)


def brick(kind, x, y):
    return Block("yellow" if kind == "yellow_2x4" else "khaki", kind, x, y, 0.0, 38.4)


@pytest.mark.parametrize(
    "translated, shifts, lost, added, moved",
    [
        (
            [brick("yellow_2x4", 0, 0), brick("khaki_tall_2x4", 100, 0)],
            (0.0, 0.0),
            0,
            0,
            0,
        ),
        (
            [brick("yellow_2x4", 3, 4), brick("khaki_tall_2x4", 101, 0)],
            (5.0, 1.0),
            0,
            0,
            1,
        ),
        ([brick("yellow_2x4", 0, 0)], (0.0,), 1, 0, 0),
        (
            [
                brick("yellow_2x4", 0, 0),
                brick("khaki_tall_2x4", 100, 0),
                brick("yellow_2x4", 300, 0),
            ],
            (0.0, 0.0),
            0,
            1,
            0,
        ),
    ],
)
def test_fidelity_counts_shifted_lost_and_added_bricks(
    translated, shifts, lost, added, moved
):
    f = fidelity(
        [brick("yellow_2x4", 0, 0), brick("khaki_tall_2x4", 100, 0)], translated
    )
    assert (f.shifts, f.lost, f.added, f.moved) == (shifts, lost, added, moved)


def test_cost_prices_text_image_input_and_output_tokens():
    usage = {
        "input_tokens_details": {"text_tokens": 1e6, "image_tokens": 1e6},
        "output_tokens_details": {"image_tokens": 1e6},
    }
    assert cost_usd(usage) == pytest.approx(5 + 8 + 32)


@pytest.mark.parametrize(
    "variant, want",
    [(None, "gpt-image-2.6-sunburst"), ("flare", "gpt-image-2.6-flare")],
)
def test_best_image_model_is_the_newest_undated_one(variant, want):
    ids = [
        "gpt-image-2",
        "gpt-image-2.5-flare-2026-09-08",
        "gpt-image-2.6-flare",
        "gpt-image-2.6-sunburst",
        "gpt-5",
    ]
    assert best_model(ids, variant) == want


def test_masked_prompt_changes_only_the_surroundings():
    assert "transparent area" in prompt(True) and "transparent area" not in prompt(
        False
    )


KHAKI = Block("khaki", "khaki_tall_2x4", -50.0, 500.0, 0.0, 76.8)
SPOT = Target(-325.0, 333.0, 0.0, 0.0)
NONE = Correction()


def step(block=KHAKI, outcome="placed", seen=(), moves=(), place=NONE):
    return Episode(
        "e1",
        "sim",
        0,
        "2026-12-05T00:00:00",
        block,
        SPOT,
        Correction(),
        outcome,
        moves=[{"to": list(m)} for m in moves],
        truth={"khaki_tall_2x4_1": {"x": -52.0, "y": 498.0}},
        seen=list(seen),
        task="stack",
        stack_id="s1",
        place=place,
        batch_id="sim-run",
    )


@pytest.mark.parametrize(
    "before, after, outcome",
    [
        (
            [Block("khaki", "khaki_tall_2x4", -51.0, 499.0, 0.0, 76.8)],
            [Block("khaki", "khaki_tall_2x4", -325.0, 334.0, 0.0, 76.8)],
            "placed",
        ),
        (
            [Block("khaki", "khaki_tall_2x4", -51.0, 499.0, 0.0, 76.8)],
            [Block("khaki", "khaki_tall_2x4", -51.0, 499.0, 0.0, 76.8)],
            "not_lifted",
        ),
        ([Block("khaki", "khaki_tall_2x4", -51.0, 499.0, 0.0, 76.8)], [], "dropped"),
        ([Block("khaki", "khaki_tall_2x4", -51.0, 560.0, 0.0, 76.8)], [], None),
        ([Block("yellow", "yellow_2x4", -51.0, 499.0, 0.0, 38.4)], [], None),
    ],
)
def test_relabel_takes_the_picked_brick_and_outcome_from_the_frames_looks(
    before, after, outcome
):
    ep = relabel(step(outcome="dropped"), before, after, 76.8, "sim-photoreal-run")
    if outcome is None:
        assert ep is None
        return
    assert (ep.block, ep.outcome, ep.batch_id, ep.truth) == (
        before[0],
        outcome,
        "sim-photoreal-run",
        step().truth,
    )
    assert ep.seen == [vars(b) for b in after]


def test_relabel_keeps_an_outcome_no_look_decides():
    assert (
        relabel(step(outcome="move_failed"), [KHAKI], [], 76.8, "b").outcome
        == "move_failed"
    )


LANDED = [{"kind": "khaki_tall_2x4", "x": -322.0, "y": 337.0, "top": 76.8}]


@pytest.mark.parametrize(
    "wrist, pick",
    [
        # The brick landed 3, 4 mm off the cup, so the cup gripped it as far off,
        # turned back with the wrist when it turned 90 degrees on the way.
        (0.0, (4.0, 2.0)),
        (90.0, (-3.0, 1.0)),
    ],
)
def test_real_labels_find_the_right_corrections_from_where_the_brick_landed(
    wrist, pick
):
    moves = [(-49.0, 498.0, 64.8, 1, wrist), (-325.0, 333.0, 76.8, 2, 0.0)]
    labels = real_labels(step(seen=LANDED, moves=moves, place=Correction(1.0, 1.0)))
    assert labels[0] == pytest.approx(pick) and labels[1] == pytest.approx((-2.0, -3.0))


def test_real_check_counts_corrections_nearer_the_right_one_than_none():
    ep = step(
        seen=LANDED, moves=[(-49.0, 498.0, 64.8, 1, 0.0), (-325.0, 333.0, 76.8, 2, 0.0)]
    )
    near = Policy(
        1,
        {
            "khaki_tall_2x4": Correction(4.0, 2.0),
            "khaki_tall_2x4@0": Correction(-1.0, -1.0),
        },
    )
    far = Policy(
        2,
        {
            "khaki_tall_2x4": Correction(-1.0, 2.0),
            "khaki_tall_2x4@0": Correction(3.0, 4.0),
        },
    )
    assert [(c.key, c.toward, c.residual_mm) for c in real_check([ep], near)] == [
        ("khaki_tall_2x4", 1, 0.0),
        ("khaki_tall_2x4@0", 1, 3.61),
    ]
    assert [(c.toward, c.residual_mm) for c in real_check([ep, step()], far)] == [
        (0, 5.0),
        (0, 10.0),
    ]
