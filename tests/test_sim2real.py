import pytest

from robot_loop.adapters.openai_image import best_model
from robot_loop.domain.model import Block
from robot_loop.domain.sim2real import cost_usd, fidelity, prompt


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
