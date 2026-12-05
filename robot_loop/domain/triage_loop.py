"""Which finished runs start a triage round: the training bank's batches and evaluations, never the loop's own runs."""

from robot_loop.domain.suite import LAUNCHERS, REGRESSION_SEEDS

SCENARIOS = ("lrmate_batch", "rl_stack_eval")
ENDED = ("passed", "failed")  # a failed check still leaves the run's bundles
BEFORE = "finished before the loop's start"


def skip_reason(run: dict, since_us: int) -> str | None:
    """Why a completed Antioch run starts no round, or None when it does."""
    params = run.get("params") or {}
    if run.get("scenario") not in SCENARIOS:
        return f"scenario {run.get('scenario')}"
    if run.get("outcome") not in ENDED:
        return f"outcome {run.get('outcome')}"
    if run.get("completed_at", 0) < since_us:
        return BEFORE
    if params.get("origin") in LAUNCHERS:
        return f"launched by {params['origin']}"
    if int(params.get("seed", 1)) in REGRESSION_SEEDS:
        return f"regression-bank seed {params['seed']}"
    return None


def new_runs(runs: list[dict], seen: set[str], since_us: int) -> dict[str, str | None]:
    """Each completed run not seen before, by id, with why it starts no round, or None when it does."""
    return {r["scenario_run_id"]: skip_reason(r, since_us) for r in runs if r["scenario_run_id"] not in seen}


def settled(keys, seen, pending) -> tuple[bool, set[str]]:
    """Whether the real arm's new bundles are done arriving, because none came since the last look, and the new ones."""
    new = set(keys) - set(seen)
    return bool(new) and new == set(pending), new


def ready_session(sessions: list[dict]) -> str | None:
    """The first of the login's sessions that is running and ready to queue runs on."""
    return next((s["session_id"] for s in sessions if s.get("state") == "running" and s.get("access_phase") == "ready"),
                None)


def acted(log: dict) -> bool:
    """Whether a triage log's A/B already ended in a pull request, a #104 comment or abandonment, so it never runs
    again."""
    return bool(log.get("pr") or log.get("comment") or log.get("abandoned"))
