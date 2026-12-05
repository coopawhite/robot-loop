"""Persist paired task evidence and check that observations match the manifest."""

import json
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path

from robot_loop.domain.reliability import (
    Gate,
    Pair,
    paired_gate,
    rate,
    zero_failure_runs,
)

ARMS = ("baseline", "candidate")


def fingerprint(value) -> str:
    canonical = json.dumps(
        value, sort_keys=True, separators=(",", ":"), allow_nan=False
    )
    return sha256(canonical.encode()).hexdigest()


def evaluate(
    path: Path,
    plan,
    looks,
    trials,
    *,
    task,
    signal,
    source,
    baseline,
    candidate,
    **metadata,
):
    manifest = {
        "task": task,
        "signal": signal,
        "source": source,
        "policies": {"baseline": baseline, "candidate": candidate},
        "holdout": [asdict(case) for case in plan],
        "looks": looks,
        "metadata": metadata,
    }
    digest = fingerprint(manifest)
    records = []
    for case, arms in trials:
        row = {"layout": case.id}
        for arm, trial in arms.items():
            observation = {
                "completed": trial.completed,
                "reason": trial.reason,
                "evidence": trial.evidence,
                "manifest": digest,
                "setup": fingerprint(trial.setup),
                "policy": fingerprint(manifest["policies"][arm]),
            }
            row[arm] = {**observation, "digest": fingerprint(observation)}
        records.append(row)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(
            {"manifest": manifest, "digest": digest, "trials": records}, indent=2
        )
        + "\n"
    )


def read_evaluation(path: Path, expected_digest: str | None = None):
    data = json.loads(path.read_text())
    trials = data["trials"]
    manifest = data.get("manifest")
    if manifest is None:
        return (
            Gate("abstain", (), "legacy evidence has no bound manifest"),
            trials,
            data,
        )
    expected = {case["id"]: fingerprint(case) for case in manifest["holdout"]}
    digest = fingerprint(manifest)
    if data.get("digest") != digest or (
        expected_digest is not None and expected_digest != digest
    ):
        return Gate("abstain", (), "manifest digest mismatch"), [], manifest
    for row in trials:
        for arm in ARMS:
            trial = row.get(arm)
            if trial is None or row["layout"] not in expected:
                continue
            if (
                trial.get("digest")
                != fingerprint({k: v for k, v in trial.items() if k != "digest"})
                or trial.get("manifest") != digest
                or trial.get("setup") != expected[row["layout"]]
                or trial.get("policy") != fingerprint(manifest["policies"][arm])
            ):
                return (
                    Gate(
                        "abstain", (), f"provenance mismatch for {row['layout']} {arm}"
                    ),
                    [],
                    manifest,
                )
    pairs = [
        Pair(row["layout"], *((row.get(arm) or {}).get("completed") for arm in ARMS))
        for row in trials
    ]
    gate = paired_gate(
        tuple(case["id"] for case in manifest["holdout"]),
        pairs,
        tuple(manifest["looks"]),
    )
    if gate.reason == "duplicate or unplanned layouts":
        trials = []
    return gate, trials, manifest


def show(path: Path, expected_digest: str | None = None):
    gate, trials, manifest = read_evaluation(path, expected_digest)
    planned = len(manifest["holdout"])
    if "task" in manifest:
        print(f"{manifest['task']} | {manifest['signal']} | {manifest['source']}")
        print(f"manifest sha256 {fingerprint(manifest)}")
    print(f"{gate.decision}: {gate.reason} ({planned} planned pairs)")
    for look in gate.looks:
        print(
            f"  n={look.pairs}: {look.candidate_only} candidate-only, {look.baseline_only} baseline-only; "
            f"adjusted 95% discordant-win bounds [{look.lower:.1%}, {look.upper:.1%}]"
        )
    for arm in ARMS:
        observed = [
            trial["completed"]
            for row in trials
            if (trial := row.get(arm)) is not None
            and type(trial.get("completed")) is bool
        ]
        print(
            f"{arm} | full task: {rate(sum(observed), len(observed))} | observed/planned {len(observed)}/{planned}"
        )
    targets = ", ".join(
        f"{t:.3g} → {zero_failure_runs(t / 100)}" for t in (90, 99, 99.9)
    )
    print(f"Fixed-run zero-failure targets (one-sided 95%): {targets}")
    return trials, manifest
