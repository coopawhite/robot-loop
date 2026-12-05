import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

from robot_loop.adapters import block_file
from robot_loop.adapters.vla import ChatVision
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
    choice = planner.choose(answer, RULE, SEEN, SPOT)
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


@pytest.fixture
def chat():
    seen = {}

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            seen["path"], seen["auth"] = self.path, self.headers["Authorization"]
            seen["body"] = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            reply = seen.get("reply", {"choices": [{"message": {"content": '{"block": 1}'}}]})
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps(reply).encode())

        def log_message(self, *args):
            pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{server.server_port}/v1", seen
    server.shutdown()


def test_chat_vision_sends_the_prompt_and_pictures_and_returns_the_answer(chat):
    url, seen = chat
    answer = ChatVision("vision-model", "test-key", url).answer("which brick?", {"after-cam_a.jpg": b"\xff\xd8"})
    content = seen["body"]["messages"][0]["content"]
    assert answer == '{"block": 1}'
    assert (seen["path"], seen["auth"], seen["body"]["model"]) == ("/v1/chat/completions", "Bearer test-key", "vision-model")
    assert content == [
        {"type": "text", "text": "which brick?"},
        {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64,/9g="}},
    ]


def test_a_chat_reply_without_an_answer_is_a_value_error(chat):
    url, seen = chat
    seen["reply"] = {"error": "overloaded"}
    with pytest.raises(ValueError):
        ChatVision("vision-model", "test-key", url).answer("which brick?", {})
