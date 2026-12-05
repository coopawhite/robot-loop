"""Looks at the cell before a stack or unstack run's first move, and waits until it is set up."""

from robot_loop.domain import cell
from robot_loop.domain.model import Block
from robot_loop.domain.stack import Tower


def cell_ready(body, tower: Tower, task: str, ask, say, auto: bool) -> tuple[list[Block], str]:
    """The blocks seen and '' once the cell can start, else no blocks and why the run stops; attended, it looks again
    after each Enter until the cell is set up, and unattended it stops only for a problem that makes starting unsafe."""
    while True:
        seen = body.look()
        found = cell.problems(seen, tower, task)
        if not found:
            return seen, ""
        for problem in found:
            say(f"  {problem}")
        if auto:
            if stop := cell.unsafe(seen, tower, task):
                say("  Stopped before moving, because starting isn't safe.")
                return [], "starting isn't safe: " + "; ".join(stop)
            say("  Starting anyway: none of these makes the first move unsafe, and a step that needs a missing brick stops cleanly.")
            return seen, ""
        if ask("  Fix the cell, then press Enter to look again, or q to stop: ").strip().lower() == "q":
            return [], "the cell isn't set up, and the operator stopped: " + "; ".join(found)
