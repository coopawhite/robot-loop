"""Run both policies on fixed cases through an interchangeable task evaluator."""

from dataclasses import dataclass, field


@dataclass(frozen=True)
class Trial:
    completed: bool | None
    reason: str = ""
    evidence: dict = field(default_factory=dict)
    setup: dict | None = None


def paired_trials(cases, baseline, candidate, observe, cancelled=lambda: None):
    """Call the task evaluator once per arm, using the case's assigned order."""
    arms = (("baseline", baseline), ("candidate", candidate))
    for case in cases:
        results = {}
        for arm, policy in reversed(arms) if case.candidate_first else arms:
            cancelled()
            results[arm] = observe(case, policy)
        yield case, results
