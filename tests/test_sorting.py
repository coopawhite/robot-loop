from dataclasses import replace

import pytest

from robot_loop.adapters.fake.world import World
from robot_loop.domain.model import Block
from robot_loop.domain.sorting import sort_targets, sort_verdict


@pytest.mark.parametrize(
    ("case", "expected"),
    [
        ("sorted", "sorted"),
        ("swapped", "wrong_colour_zone"),
        ("missing", "inventory_mismatch"),
        ("overhang", "outside_zone"),
        ("stacked", "not_on_plate"),
    ],
)
def test_sort_verdict(case, expected):
    kinds = World([]).kinds
    blocks = [
        Block(k.colour, name, x, y, 0, k.height)
        for name, k in kinds.items()
        for x in [-325 if k.colour == "yellow" else -65]
        for y in [480, 590]
    ]
    if case == "swapped":
        blocks = [replace(b, x=-390 - b.x) for b in blocks]
    elif case == "missing":
        blocks.pop()
    elif case == "overhang":
        blocks[0] = replace(blocks[0], x=blocks[0].x + 40)
    elif case == "stacked":
        blocks[0] = replace(blocks[0], top=blocks[0].top * 2)
    assert sort_verdict(blocks, kinds) == expected


def test_sort_targets_assigns_four_distinct_places():
    world = World([])
    blocks = [
        Block(k.colour, name, 0, y, 0, k.height)
        for name, k in world.kinds.items()
        for y in (190, 325)
    ]
    steps = sort_targets(blocks)
    assert len({t for _, t in steps}) == 4
    assert (
        sort_verdict([replace(b, x=t.x, y=t.y) for b, t in steps], world.kinds)
        == "sorted"
    )
