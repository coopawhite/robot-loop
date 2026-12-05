import json
import sys
from pathlib import Path

import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.vla import CliVision
from robot_loop.application.plan import vla_order
from robot_loop.domain import planner, stack
from robot_loop.domain.model import Block, Correction, Episode, Target

KINDS = block_file.load()
SPOT = Target(-200.0, 440.0)
KHAKI, YELLOW = "khaki_tall_2x4", "yellow_2x4"
AVAILABLE = {KHAKI: 2, YELLOW: 2}


def brick(kind, x, y, top):
    return Block("khaki" if kind == KHAKI else "yellow", kind, x, y, 0.0, top)


@pytest.mark.parametrize(
    ("answer", "order"),
    [
        ('{"order": ["khaki_tall_2x4", "yellow_2x4"]}', (KHAKI, YELLOW)),
        ('Here it is:\n```json\n{"order": ["yellow_2x4", "yellow_2x4", "khaki_tall_2x4"]}\n```', (YELLOW, YELLOW, KHAKI)),
        ('{"order": ["yellow_2x4", "yellow_2x4", "yellow_2x4"]}', None),  # the table holds two yellows
        ('{"order": ["red_2x2"]}', None),
        ('{"order": []}', None),
        ("stack them all", None),
    ],
)
def test_parse_order_takes_only_orders_the_bricks_on_the_table_allow(answer, order):
    assert planner.parse_order(answer, AVAILABLE) == order


NEAR, FAR = brick(YELLOW, -150, 300, 38.4), brick(YELLOW, 0, 600, 38.4)
SEEN = [brick(KHAKI, -200, 440, 153.6), NEAR, FAR, brick(KHAKI, -400, 280, 76.8)]
RULE = stack.Step(NEAR, Target(SPOT.x, SPOT.y, 0.0, 153.6), 2)


@pytest.mark.parametrize(
    ("answer", "block", "note"),
    [
        ('{"block": 2, "reason": "clear path"}', FAR, "planner vla: brick 2: clear path"),
        ('{"block": 1}', NEAR, "planner vla: brick 1: "),
        ('{"block": 3}', NEAR, "planner rule"),  # a khaki, but the tower takes a yellow next
        ('{"block": 0}', NEAR, "planner rule"),  # the tower's own top
        ('{"block": 9}', NEAR, "planner rule"),
        ('{"block": true}', NEAR, "planner rule"),
        ("the far one", NEAR, "planner rule"),
    ],
)
def test_choose_takes_the_named_brick_only_when_the_stack_rules_would(answer, block, note):
    choice = planner.choose(answer, RULE, SEEN, SPOT, "vla")
    assert choice.step == stack.Step(block, RULE.target, RULE.level)
    assert choice.note.startswith(note)


class Answers:
    def __init__(self, *answers):
        self.answers, self.prompts = list(answers), []

    def answer(self, prompt, images):
        self.prompts.append(prompt)
        return self.answers.pop(0)


def test_vla_order_reads_the_order_and_refuses_one_the_bricks_do_not_allow():
    assert vla_order(Answers('{"order": ["yellow_2x4", "khaki_tall_2x4"]}'), "yellow first", KINDS) == (YELLOW, KHAKI)
    with pytest.raises(ValueError):
        vla_order(Answers('{"order": ["yellow_2x4", "yellow_2x4", "yellow_2x4"]}'), "three yellows", KINDS)


def step_ep(task, level, outcome, stack_id):
    return Episode("", "fake", 0, "", NEAR, SPOT, Correction(), outcome, task=task, level=level, stack_id=stack_id)


def run(stack_id, placed_levels, levels=2):
    return [step_ep("stack", lvl, "placed" if lvl < placed_levels else "not_lifted", stack_id) for lvl in range(levels)]


@pytest.mark.parametrize(
    ("candidate", "current", "beats"),
    [
        (run("a", 2) + run("b", 2), run("c", 2) + run("d", 1), True),  # more towers built
        (run("a", 1) + run("b", 1), run("c", 1) + run("d", 0), True),  # no towers either way, more steps placed
        (run("a", 2), run("b", 2), False),
        (run("a", 0), run("b", 2), False),
    ],
)
def test_a_candidate_beats_the_current_version_by_stack_rate_then_placed_steps(candidate, current, beats):
    assert stack.beats(candidate, current, 2) is beats


# A stand-in CLI: it saves its argv, stdin and working folder, then prints what OUTPUT says.
FAKE_CLI = """#!{python}
import json, os, sys
json.dump({{"argv": sys.argv[1:], "stdin": sys.stdin.read(), "cwd": os.getcwd()}}, open({seen!r}, "w"))
sys.stdout.write({output!r})
sys.exit({code})
"""
CLAUDE_OUT = json.dumps({"type": "system"}) + "\n" + json.dumps({"type": "result", "is_error": False, "result": '{"block": 1}'}) + "\n"
GROK_OUT = json.dumps({"type": "result", "subtype": "success", "is_error": False, "result": '{"block": 1}'}, indent=2)


def fake_cli(tmp_path, output, code=0):
    seen, cli = tmp_path / "seen.json", tmp_path / "cli"
    cli.write_text(FAKE_CLI.format(python=sys.executable, seen=str(seen), output=output, code=code))
    cli.chmod(0o755)
    return str(cli), seen


@pytest.mark.parametrize(("planner", "output"), [("claude", CLAUDE_OUT), ("grok", GROK_OUT)])
def test_a_cli_planner_asks_with_the_pictures_and_no_tools_from_an_empty_folder(tmp_path, planner, output):
    cli, seen = fake_cli(tmp_path, output)
    answer = CliVision(planner, "some-model", cli).answer("which brick?", {"after-cam_a.jpg": b"\xff\xd8"})
    call = json.loads(seen.read_text())
    assert answer == '{"block": 1}'
    assert not Path(call["cwd"]).exists()  # its own empty folder, removed after the call
    assert call["argv"][call["argv"].index("--model") + 1] == "some-model"
    if planner == "claude":
        assert call["argv"][call["argv"].index("--tools") + 1] == ""
        assert json.loads(call["argv"][call["argv"].index("--settings") + 1]) == {"disableAllHooks": True}
        content = json.loads(call["stdin"])["message"]["content"]
        assert content == [
            {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": "/9g="}},
            {"type": "text", "text": "which brick?"},
        ]
    else:
        assert "--no-memory" in call["argv"] and call["argv"][call["argv"].index("--tools") + 1] == ""
        blocks = json.loads(call["argv"][call["argv"].index("--prompt-json") + 1])
        assert blocks[0] == {"type": "image", "data": "/9g=", "mimeType": "image/jpeg"}
        assert blocks[1]["type"] == "text" and blocks[1]["text"].endswith("which brick?")


@pytest.mark.parametrize(
    ("output", "code", "error"),
    [
        (json.dumps({"type": "result", "is_error": True, "result": "usage limit"}), 0, ValueError),
        ("not json", 0, ValueError),
        (CLAUDE_OUT, 1, OSError),
    ],
)
def test_a_cli_that_fails_or_gives_no_answer_raises_what_the_port_names(tmp_path, output, code, error):
    cli, _ = fake_cli(tmp_path, output, code)
    with pytest.raises(error):
        CliVision("claude", "", cli).answer("which brick?", {})


def test_a_missing_cli_is_an_os_error(tmp_path):
    with pytest.raises(OSError):
        CliVision("grok", "", str(tmp_path / "no-such-cli")).answer("which brick?", {})
