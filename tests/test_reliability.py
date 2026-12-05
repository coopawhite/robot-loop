import json
import sys

import pytest

from robot_loop.adapters.local import Folder
from robot_loop.application.publish import publish_telemetry
from robot_loop.cmd import report
from robot_loop.domain.bundle import Telemetry
from robot_loop.domain.model import Block, Correction, Episode, Review, Target
from robot_loop.domain.reliability import snapshot
from robot_loop.domain.stack import stack_rate

KHAKI, WHITE = "khaki_tall_2x4", "off_white_2x4"


def ep(
    id,
    source="sim",
    outcome="placed",
    time="2026-12-05T01:00:00",
    kind=KHAKI,
    task="place",
    level=0,
    stack_id="",
    batch_id="",
    cause="",
    truth=None,
    x=0.0,
    y=0.0,
    version=0,
):
    colour = "khaki" if "khaki" in kind else "white"
    return Episode(
        id,
        source,
        version,
        time,
        Block(colour, kind, x, y, 0.0, 40.0),
        Target(0, 0),
        Correction(),
        outcome,
        truth=truth,
        cause=cause,
        batch_id=batch_id,
        task=task,
        level=level,
        stack_id=stack_id,
    )


def attempts():
    scene = {
        "khaki_tall_2x4_1": {"kind": KHAKI, "x": 0, "y": 0},
        "khaki_tall_2x4_2": {"kind": KHAKI, "x": 100, "y": 0},
        "off_white_2x4_1": {"kind": WHITE, "x": 50, "y": 50},
    }
    return [
        ep(
            "a0",
            task="stack",
            level=0,
            stack_id="s1",
            batch_id="late",
            time="2026-12-05T02:00:00",
            truth={"x": 3, "y": 4},
        ),
        ep(
            "a3",
            task="stack",
            level=3,
            stack_id="s1",
            batch_id="late",
            time="2026-12-05T02:01:00",
            kind=WHITE,
        ),
        ep(
            "b0",
            outcome="dropped",
            cause="drop_in_carry",
            task="stack",
            stack_id="s2",
            batch_id="early",
            time="2026-12-05T01:00:00",
        ),
        ep("c0", outcome="not_lifted", cause="seal_fail", time="2026-12-05T00:10:00"),
        ep(
            "c1",
            outcome="not_seated",
            batch_id="early",
            time="2026-12-05T01:05:00",
            truth=scene,
            x=6,
        ),
        ep(
            "c2",
            outcome="move_failed",
            kind=WHITE,
            batch_id="early",
            time="2026-12-05T01:06:00",
        ),
        ep(
            "u0",
            task="unstack",
            level=3,
            stack_id="s9",
            batch_id="late",
            time="2026-12-05T02:04:00",
        ),
        ep(
            "r0",
            source="robot",
            kind="cube",
            batch_id="robot-1",
            time="2026-12-05T03:00:00",
        ),
    ]


def test_snapshot_counts_stack_rate_steps_picks_failures_batches_and_pick_error():
    eps = attempts()
    doc = snapshot(
        eps,
        [
            Review("a0", "seal_fail"),
            Review("a0", "cup_offset"),
            Review("r0", "vision_miss"),
            Review("nope", "unknown"),
        ],
    )
    assert doc["tower_levels"] == 4
    assert doc["stack_rates"] == [
        {"source": "sim", "version": 0, "runs": 2, "stacked": 1, "rate": 0.5}
    ]
    assert doc["stack_rates"][0]["rate"] == pytest.approx(stack_rate(eps, 4))
    assert [
        (s["level"], s["kind"], s["placed"], s["attempts"]) for s in doc["steps"]
    ] == [
        (0, KHAKI, 1, 2),
        (3, WHITE, 1, 1),
    ]
    assert [
        (k["source"], k["kind"], k["placed"], k["attempts"]) for k in doc["kinds"]
    ] == [
        ("robot", "cube", 1, 1),
        ("sim", KHAKI, 2, 5),
        ("sim", WHITE, 1, 2),
    ]
    assert [
        (a["source"], a["attempts"], a["picked"], a["placed"]) for a in doc["attempts"]
    ] == [
        ("robot", 1, 1, 1),
        ("sim", 7, 5, 3),
    ]
    assert [(o["outcome"], o["n"]) for o in doc["outcomes"]] == [
        ("dropped", 1),
        ("move_failed", 1),
        ("not_lifted", 1),
        ("not_seated", 1),
    ]
    assert [(c["cause"], c["n"]) for c in doc["causes"]] == [
        ("drop_in_carry", 1),
        ("seal_fail", 1),
    ]
    assert [(r["source"], r["suggested_cause"]) for r in doc["reviews"]] == [
        ("robot", "vision_miss"),
        ("sim", "cup_offset"),
    ]
    assert [b["batch_id"] for b in doc["batches"]] == ["early", "late", "robot-1"]
    assert doc["unbatched"] == 1
    early, late, robot = doc["batches"]
    assert (early["attempts"], early["placed"], early["runs"], early["stacked"]) == (
        3,
        0,
        1,
        0,
    )
    assert (late["attempts"], late["placed"], late["stack_rate"]) == (3, 3, 1)
    assert robot["placed"] == 1 and "runs" not in robot
    assert doc["pick_errors"] == [
        {"source": "sim", "version": 0, "kind": KHAKI, "n": 2, "mean_mm": 5.5}
    ]


def test_report_json_writes_the_snapshot(tmp_path, monkeypatch, capsys):
    root = tmp_path / "in"
    out = tmp_path / "reliability.json"
    for item in (ep("a"), ep("b", outcome="not_lifted")):
        publish_telemetry(Folder(root), Telemetry(item))
    monkeypatch.setattr(
        sys,
        "argv",
        ["report", "--from", "local", "--root", str(root), "--json", "--out", str(out)],
    )
    report.main()
    doc = json.loads(out.read_text())
    assert doc["generated_at"] and doc["tower_levels"] == 4
    [row] = doc["attempts"]
    assert (row["source"], row["attempts"], row["placed"], row["picked"]) == (
        "sim",
        2,
        1,
        1,
    )
    assert f"wrote {out}" in capsys.readouterr().out
