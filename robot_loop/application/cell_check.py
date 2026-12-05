"""Looks at the cell before a stack or unstack run's first move, and waits until it is set up."""

from robot_loop.domain import cell
from robot_loop.domain.stack import Tower


def cell_ready(body, tower: Tower, task: str, ask, say, auto: bool) -> bool:
    """True once the cell is set up; attended, it looks again after each Enter, and unattended it stops at the first problem."""
    while True:
        found = cell.problems(body.look(), tower, task)
        if not found:
            return True
        for problem in found:
            say(f"  {problem}")
        if auto:
            say("  Stopped before moving, because the cell isn't set up.")
            return False
        if ask("  Fix the cell, then press Enter to look again, or q to stop: ").strip().lower() == "q":
            return False
