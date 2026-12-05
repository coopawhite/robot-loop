"""Writes site/public/models.json, every policy version and its evaluations, from the Versions table in docs/results.md and policies/*.json.
Run it from the repo root with `uv run python scripts/make_models_json.py` after a change to either."""

import json
import re
from pathlib import Path


def rows(markdown: str) -> list[list[str]]:
    table = markdown.split("## Versions", 1)[1].split("\n## ", 1)[0]
    lines = [line for line in table.splitlines() if line.startswith("|")][2:]
    return [[cell.strip().replace("`", "") for cell in line.strip("|").split("|")] for line in lines]


def evaluation(run, scenario, seed, camera, placed, stack) -> dict:
    stack_match = re.fullmatch(r"(\d+) of (\d+)", stack)
    return {
        "run": run,
        "scenario": scenario,
        "seed": int(seed),
        "camera": camera,
        "levels": [[int(p), int(t)] for _, p, t in re.findall(r"L(\d) (\d+)/(\d+)", placed)],
        "stack": [int(stack_match[1]), int(stack_match[2])] if stack_match else None,
    }


def versions(markdown: str, policies: dict[str, dict]) -> list[dict]:
    out: dict[str, dict] = {}
    for name, kind, trained, run, scenario, seed, camera, placed, stack in rows(markdown):
        if name not in out:
            policy = policies.get(name)
            out[name] = {
                "name": name,
                "landed": policy is not None,
                "type": kind,
                "trained_from": trained,
                "trained_on": policy["trained_on"] if policy else [],
                "evals": [],
            }
        if seed:
            out[name]["evals"].append(evaluation(run, scenario, seed, camera, placed, stack))
    return list(out.values())


def main() -> None:
    policies = {f"v{p['version']}": p for p in (json.loads(f.read_text()) for f in Path("policies").glob("v*.json"))}
    data = {"versions": versions(Path("docs/results.md").read_text(), policies)}
    Path("site/public/models.json").write_text(json.dumps(data, indent=1) + "\n")


if __name__ == "__main__":
    main()
