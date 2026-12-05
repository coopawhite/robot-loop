"""Runs a policy version on an arm, attended or unattended, publishing every attempt.

`body` is a Body that also has `limits` (a box with `allows(x, y, height, angle)`) and `ready()`.
"""

import random
from dataclasses import replace

from robot_loop.application.attempt import (
    CameraLost,
    attempt,
    cup_of,
    now,
    planned,
)
from robot_loop.application.cell_check import cell_ready
from robot_loop.application.publish import publish_or_keep
from robot_loop.application.stack_run import (
    run_cycles,
    run_forever,
    stack_run,
)
from robot_loop.domain.bundle import with_images
from robot_loop.domain.judge import suggest_cause
from robot_loop.domain.model import CAUSES, OUTCOMES, Block, Correction, Episode, Target
from robot_loop.ports import NoSheet

CUPS = {0: "off", 1: "grip", 2: "let go"}


RETRIES = 3
RETRY_S = 2.0
READY_POLL_S = 5.0
RESEATS = 1  # times a stack run sets a brick down again when it isn't seated


class Steady:
    """A body whose look waits out a camera dropout: Enter to look again when attended, three more looks 2 s apart when not.

    When it gives up after every move since the last look arrived, `audit(record)` gets those moves, unjudged."""

    def __init__(self, body, ask, say, auto: bool, sleep, audit=lambda record: None):
        self.body, self.ask, self.say, self.auto, self.sleep, self.audit = body, ask, say, auto, sleep, audit
        self.moves, self.before_image, self.audited = [], "", 0

    def __getattr__(self, name):
        return getattr(self.body, name)

    def snapshot(self) -> str:
        self.before_image = self.body.snapshot()
        return self.before_image

    def move(self, *to) -> str:
        sent_at = now()
        answer = self.body.move(*to)
        self.moves.append({"to": [round(v, 2) for v in to], "answer": answer, "sent_at": sent_at, "done_at": now()})
        return answer

    def look(self):
        failed = 0
        while True:
            try:
                seen = self.body.look()
                self.moves, self.audited = [], 0
                return seen
            except NoSheet as e:
                failed += 1
                self.say(f"  Camera problem: {e}.")
                if self.auto and failed <= RETRIES:
                    self.sleep(RETRY_S)
                elif self.auto or self.ask("  Press Enter to look again, or q to stop: ").strip().lower() == "q":
                    raise self.give_up(e) from e

    def give_up(self, e: NoSheet) -> CameraLost:
        if len(self.moves) > self.audited and all(m["answer"].startswith("arrived") for m in self.moves):
            self.audit({"stopped_at": now(), "camera_error": str(e), "outcome": "unjudged",
                        "moves": self.moves, "before_image": self.before_image})
            self.audited = len(self.moves)
        return CameraLost(str(e), moved=bool(self.moves))


def outside_limits(moves: list[tuple], limits) -> list[int]:
    return [
        i + 1
        for i, (x, y, h, _, a) in enumerate(moves)
        if not limits.allows(x, y, h, a)
    ]


def describe_plan(
    block: Block, target: Target, c: Correction, moves: list[tuple]
) -> str:
    lines = [
        (
            f"  {block.colour} {block.kind} seen at X {block.x:.1f} Y {block.y:.1f} angle {block.angle:.1f}"
            f" -> place at X {target.x:.1f} Y {target.y:.1f} angle {target.angle:.1f}"
        ),
        f"  correction dx {c.dx:.1f} dy {c.dy:.1f} angle {c.angle:.1f}",
        "  step        X        Y   height   cup      angle",
    ]
    for i, (x, y, h, cup, a) in enumerate(moves, 1):
        lines.append(
            f"  {i:>4} {x:>8.1f} {y:>8.1f} {h:>8.1f}   {CUPS[cup]:<7} {a:>6.1f}"
        )
    return "\n".join(lines)


def cause_for(moves: list[dict]) -> str:
    answers = [m["answer"] for m in moves]
    if any(a.startswith("rejected") for a in answers):
        return "move_rejected"
    if "timeout:at target" in answers:
        return "handshake_lost"
    if "timeout" in answers:
        return "out_of_reach"
    return ""


def parse_verdict(text: str, judged: Episode) -> Episode | None:
    """The episode as the operator labels it, or None when the text is not an outcome. Empty text accepts the judge's."""
    words = text.split()
    if not words:
        return judged
    if words[0] not in OUTCOMES:
        return None
    rest = words[1:]
    cause = rest.pop(0) if rest and rest[0] in CAUSES else ""
    return replace(
        judged,
        outcome=words[0],
        cause=cause,
        labelled_by="operator",
        note=" ".join(n for n in (judged.note, *rest) if n),
    )


def wait_until_ready(body, ask) -> bool:
    problem = body.ready()
    while problem:
        reply = ask(
            f"  {problem}. Fix it at the robot, then press Enter to check again, or q to stop: "
        )
        if reply.strip().lower() == "q":
            return False
        problem = body.ready()
    return True


def choose_block(body, ask, say) -> tuple[Block, tuple[Block, ...]] | None:
    """The block to move and the other blocks seen with it, or None to stop."""
    while True:
        blocks = sorted(body.look(), key=lambda b: (b.colour, b.x))
        if not blocks:
            if (
                ask(
                    "  No block seen. Place one in view and press Enter to look again, or q to stop: "
                )
                .strip()
                .lower()
                == "q"
            ):
                return None
            continue
        if len(blocks) == 1:
            return blocks[0], ()
        for i, b in enumerate(blocks, 1):
            say(f"  {i}  {b.colour} {b.kind} at X {b.x:.1f} Y {b.y:.1f}")
        pick = ask("  Which block? Number, or q to stop [1]: ").strip().lower()
        if pick == "q":
            return None
        if pick in ("", *(str(i) for i in range(1, len(blocks) + 1))):
            i = int(pick or 1) - 1
            return blocks[i], (*blocks[:i], *blocks[i + 1:])


def run(
    body,
    policy,
    targets,
    n,
    explore_mm,
    source,
    rng,
    keep,
    remote,
    local,
    ask=input,
    say=print,
    batch_id="",
) -> list[Episode]:
    done = []
    for i in range(n):
        say(f"\nAttempt {i + 1} of {n}")
        if not wait_until_ready(body, ask):
            break
        chosen = choose_block(body, ask, say)
        if chosen is None:
            break
        block, others = chosen
        target = targets[i % len(targets)]
        c, moves = planned(policy, block, target, explore_mm, rng, others=others, cup=cup_of(body))
        say(describe_plan(block, target, c, moves))
        bad = outside_limits(moves, body.limits)
        if bad:
            say(f"  Skipped: step {bad[0]} is outside the limit box.")
            continue
        answer = ask("  Type yes to move, s to skip, q to stop: ").strip().lower()
        if answer == "q":
            break
        if answer != "yes":
            continue
        labelled = operator_label(ask, say)(
            attempt(body, policy, block, target, source, explore_mm, rng, batch_id=batch_id, others=others)
        )
        t = with_images(labelled, body.images(), body.camera_setups())
        keep(t.episode)
        say(f"  Published {publish_or_keep(t, remote, local, say)}")
        done.append(t.episode)
    return done


def next_target(block: Block, targets, rng: random.Random, clear_mm: float = 60.0) -> Target:
    """A random target at least clear_mm from where the block sits, so each attempt moves it somewhere new."""
    free = [t for t in targets if ((t.x - block.x) ** 2 + (t.y - block.y) ** 2) ** 0.5 >= clear_mm]
    return rng.choice(free or list(targets))


def pause_for_reset(reason: str, ask, say) -> bool:
    say(f"  Paused: {reason}.")
    return ask("  Reset the table, then press Enter to continue, or q to stop: ").strip().lower() != "q"


def run_auto(
    body,
    policy,
    targets,
    n,
    explore_mm,
    source,
    rng,
    keep,
    remote,
    local,
    ask=input,
    say=print,
    batch_id="",
    max_failures=3,
    stopped=lambda: False,
) -> list[Episode]:
    if ask("Reset the table with one block in view and the arm clear, then press Enter to start, or q: ").strip().lower() == "q":
        return []
    done, failures = [], 0
    while len(done) < n and not stopped():
        problem = body.ready()
        if problem and not pause_for_reset(problem, ask, say):
            break
        if problem:
            continue
        blocks = body.look()
        if not blocks:
            if not pause_for_reset("no block is in view", ask, say):
                break
            continue
        block, others = blocks[0], tuple(blocks[1:])
        target = next_target(block, targets, rng)
        _, moves = planned(policy, block, target, explore_mm, rng, others=others, cup=cup_of(body))
        if outside_limits(moves, body.limits):
            failures += 1
            say(f"  Skipped: a move to X {target.x:.0f} Y {target.y:.0f} would leave the limit box.")
        else:
            ep = attempt(body, policy, block, target, source, explore_mm, rng, batch_id=batch_id, others=others)
            ep = replace(ep, cause=cause_for(ep.moves))
            t = with_images(ep, body.images(), body.camera_setups())
            keep(t.episode)
            say(f"  {len(done) + 1}/{n} {ep.outcome}" + (f" ({ep.cause})" if ep.cause else "") + f", published {publish_or_keep(t, remote, local, say)}")
            done.append(t.episode)
            failures = failures + 1 if ep.outcome == "move_failed" else 0
        if failures >= max_failures:
            if not pause_for_reset(f"{failures} attempts in a row could not move", ask, say):
                break
            failures = 0
    return done


def outside_box(limits, say):
    """A stack-run check that stops the run before any move leaves the limit box."""

    def check(step, correction, moves) -> str:
        bad = outside_limits(moves, limits)
        return f"step {bad[0]} of the {step.block.kind} at level {step.level} is outside the limit box" if bad else ""

    return check


def operator_label(ask, say):
    """A stack-run label that shows the judged outcome and lets the operator accept or change it."""

    def label(ep: Episode) -> Episode:
        ep = replace(ep, cause=cause_for(ep.moves) or ep.cause)
        say(f"  Judged: {ep.outcome}" + (f" ({ep.cause})" if ep.cause else ""))
        labelled = None
        while labelled is None:
            labelled = parse_verdict(ask("  Press Enter to accept, or type an outcome [cause] [note]: "), ep)
            if labelled is None:
                say(f"  Outcome must be one of: {', '.join(OUTCOMES)}")
        suggestion = suggest_cause(labelled.outcome, cause_for(ep.moves))
        while suggestion and not labelled.cause:
            cause = ask(f"  Cause, one of {', '.join(c for c in CAUSES if c)} [Enter: {suggestion}]: ").strip() or suggestion
            if cause in CAUSES:
                labelled = replace(labelled, cause=cause)
        return labelled

    return label


def run_stack(
    body, policy, tower, task, placed, explore_mm, source, rng, keep, remote, local, ask=input, say=print, batch_id="",
    log_stop=lambda reason: None,
) -> list[Episode]:
    """One attended stack or unstack run: the operator approves each step's moves and confirms each outcome.

    `log_stop(reason)` records why the run stopped early."""
    in_box = outside_box(body.limits, say)

    seen, not_ready = cell_ready(body, tower, task, ask, say, auto=False)
    if not_ready:
        log_stop(not_ready)
        return []

    def check(step, correction, moves) -> str:
        say(f"\n{task.capitalize()} level {step.level}")
        say(describe_plan(step.block, step.target, correction, moves))
        if not wait_until_ready(body, ask):
            return "stopped by the operator"
        if why := in_box(step, correction, moves):
            return why
        return "" if ask("  Type yes to move, or anything else to stop: ").strip().lower() == "yes" else "stopped by the operator"

    def publish(t):
        keep(t.episode)
        say(f"  Published {publish_or_keep(t, remote, local, say)}")

    steps, placed, why = stack_run(
        body, policy, tower, task, placed, source, publish, rng, explore_mm, batch_id, say,
        check=check, label=operator_label(ask, say), reseats=RESEATS, seen=seen,
    )
    say(f"\n{task.capitalize()} run {'finished' if not why else 'stopped: ' + why}, tower {list(placed)}.")
    if why:
        log_stop(why)
    return steps


def run_stack_auto(
    body, policy, tower, cycles, explore_mm, source, rng, keep, remote, local, ask=input, say=print, batch_id="",
    stopped=lambda: False, log_stop=lambda reason: None,
) -> list[Episode]:
    """Unattended cycles of a stack run and an unstack run, pausing for the operator to scatter the blocks when a run stops.

    A step whose after-look loses the cameras stays unjudged and the cycle goes on; `log_stop(reason)` records each stop."""
    if ask("Stand the blocks on the free spots with the arm clear, then press Enter to start, or q: ").strip().lower() == "q":
        return []
    seen, not_ready = cell_ready(body, tower, "stack", ask, say, auto=True)
    if not_ready:
        log_stop(not_ready)
        return []

    def publish(t):
        keep(t.episode)
        say(f"  published {publish_or_keep(t, remote, local, say)}")

    in_box = outside_box(body.limits, say)

    def check(step, correction, moves) -> str:
        return body.ready() or in_box(step, correction, moves)

    def reset(why: str) -> bool:
        log_stop(why)
        return pause_for_reset(f"{why}. Stand the blocks on the free spots", ask, say)

    return run_cycles(
        body, policy, tower, cycles, source, publish, rng, reset, explore_mm, batch_id, say,
        check=check, label=lambda ep: replace(ep, cause=cause_for(ep.moves) or ep.cause), stopped=stopped,
        reseats=RESEATS, seen=seen, unjudged=True,
    )


def run_stack_forever(
    body, policy, tower, area, cycles, explore_mm, source, rng, keep, remote, local, say=print, batch_id="",
    stopped=lambda: False, sleep=lambda s: None,
) -> tuple[list[Episode], str]:
    """Unattended self-resetting stack runs that never ask anything: a reset from whatever the cameras see, then a
    stack run, `cycles` times or until stopped, and why it stopped early or ''. Before each step it waits, polling
    every READY_POLL_S, until the controller is ready; a step is refused past the limit box."""

    def publish(t):
        keep(t.episode)
        say(f"  published {publish_or_keep(t, remote, local, say)}")

    in_box = outside_box(body.limits, say)

    def check(step, correction, moves) -> str:
        if problem := body.ready():
            say(f"  Waiting: {problem}.")
            while problem and not stopped():
                sleep(READY_POLL_S)
                problem = body.ready()
            if problem:
                return "stopped while the controller wasn't ready"
            say("  The controller is ready again.")
        return in_box(step, correction, moves)

    return run_forever(
        body, policy, tower, area, source, publish, rng, explore_mm, batch_id, say, check=check,
        label=lambda ep: replace(ep, cause=cause_for(ep.moves) or ep.cause), stopped=stopped, reseats=RESEATS,
        cycles=cycles,
    )
