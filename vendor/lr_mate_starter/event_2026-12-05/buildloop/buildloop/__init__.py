"""buildloop: the FANUC LR Mate builds what you ask for ("build a wall 4 bricks long"), one brick at a time,
looking with the pole cameras after every brick, judging it, learning from it and fixing what went wrong.

    python -m buildloop "build a tower 3 bricks high"          (see buildloop/__main__.py for every command)

    from buildloop import run_build, run_practice, evaluate_session, KitHands, Memory
Shared types: buildloop/types.py.  Every motion goes plan file -> `python -m realarm dryrun` -> (real mode only)
`python -m realarm run --real --deadman-start` (T1, the deadman).  The modules are imported on first use.
"""
from __future__ import annotations

__all__ = ["run_build", "run_practice", "evaluate_session", "unbuild", "KitHands", "Memory", "Session", "judge",
           "structure_report", "session_metrics", "before_session", "after_step"]

_WHERE = {"run_build": "loop", "run_practice": "loop", "evaluate_session": "loop", "unbuild": "loop",
          "KitHands": "execute", "Memory": "memory", "Session": "memory", "judge": "evaluate",
          "structure_report": "evaluate", "session_metrics": "evaluate", "before_session": "doctor",
          "after_step": "doctor"}


def __getattr__(name):
    if name in _WHERE:
        import importlib
        return getattr(importlib.import_module(f".{_WHERE[name]}", __name__), name)
    raise AttributeError(name)
