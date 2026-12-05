"""Writes site/public/timeline.json, every evaluation run, the merges that changed results and the day's effort, from docs/sim-runs.md, docs/rl-runs.md, gh and Antioch.
Run it from the repo root with `uv run python -m scripts.make_timeline_json`; it calls `gh` and `uv run antioch`."""

import json
import re
import subprocess
from datetime import UTC, datetime
from pathlib import Path
from zoneinfo import ZoneInfo

from robot_loop.domain.triage import wilson

SYDNEY = ZoneInfo("Australia/Sydney")
DAY = "2026-12-05"
ANTIOCH_RUNS = {"02dec105", "b4511ef5", "268b24db"}
MERGES = {
    23: "#23/#29 measured cell",
    84: "#84 calibration",
    106: "#106/#115 cup offset",
    116: "#116 train on own base",
    125: "#125 look camera",
    137: "#137 eval uploads bundles",
    131: "#131 38% faster sim",
    205: "#205 real camera error in the sim",
    244: "#244 promotion gate",
}
VERSIONS = {226: "v14"}
FLAGS = [
    ("7ff44c27", "v8", "v8 built 0/30 towers against v4's 3/30 in the same run"),
    (
        "16f0c1db",
        "look-trained network",
        "The look-trained network built 2/30 against v0's 22/30",
    ),
    (
        "268b24db",
        "triage-candidate",
        "The triage candidate built 0/10 on held-out seed 11 and lifted no brick",
    ),
    ("3fa694ee", "v2,v3", "v2 and v3 placed 0/90 at level 0 under the servo bias"),
    ("30ce6114", "v9", "v9 placed 0/60 at level 0 on seed 11 under the servo bias"),
    (
        "9d2baf49",
        "v13",
        "v13 built 2/60 towers against v0's 55/60 under the real camera error",
    ),
]


def minutes(stamp: datetime) -> int:
    local = stamp.astimezone(SYDNEY)
    return local.hour * 60 + local.minute if local.date().isoformat() == DAY else -1


def utc(hhmm: str) -> int:
    return minutes(datetime.fromisoformat(f"{DAY}T{hhmm}+00:00"))


def table(markdown: str, heading: str) -> list[list[str]]:
    part = markdown.split(heading, 1)[1].split("\n## ", 1)[0]
    lines = [line for line in part.splitlines() if line.startswith("|")][2:]
    return [
        [cell.strip().replace("`", "") for cell in line.strip("|").split("|")]
        for line in lines
    ]


def fractions(text: str) -> list[list[int]]:
    return [[int(k), int(n)] for k, n in re.findall(r"(\d+)/(\d+)", text)]


def family(policy: str) -> str:
    return (
        "v0"
        if policy == "v0"
        else "network"
        if policy in ("v4", "v8") or "network" in policy
        else "table"
    )


def point(run, t, policy, camera, l0, stack, scenario) -> dict:
    lo, hi = wilson(*stack)
    return {
        "run": run,
        "t": t,
        "policy": policy,
        "family": family(policy),
        "camera": camera,
        "scenario": scenario,
        "stack": stack,
        "ci": [round(lo, 3), round(hi, 3)],
        "l0": l0,
    }


def sim_points(markdown: str) -> list[dict]:
    out = []
    for run, started, _, policy, _, explore, _, placed, stack in table(
        markdown, "| Run |"
    ):
        if explore == "off":
            policy, _, error = policy.partition(", camera=")
            out.append(
                point(
                    run[:8],
                    minutes(datetime.fromisoformat(started + "+00:00")),
                    policy,
                    "real" if error.startswith("real") else "fixed",
                    fractions(placed)[0],
                    fractions(stack.replace(" of ", "/"))[0],
                    "lrmate_batch",
                )
            )
    return out


def rl_points(markdown: str) -> list[dict]:
    out = []
    for (
        run,
        started,
        commit,
        _,
        _,
        _,
        network,
        v0,
        v0_stack,
        tables,
        net,
        net_stack,
    ) in table(markdown, "## Full-arm evaluations"):
        if network == "untrained":
            continue
        name = "look-trained network" if "network" in network else network.split(",")[0]
        results = [("v0", v0, v0_stack), (name, net, net_stack)]
        for part in tables.split(";") if tables != "none" else []:
            names, counts = part.split(":", 1)
            results += [
                (table_name, counts, counts)
                for table_name in re.findall(r"v\d+", names)
            ]
        camera = "look" if "look" in commit else "servo"
        for policy, placed, stack in results:
            out.append(
                point(
                    run,
                    utc(started),
                    policy,
                    camera,
                    fractions(placed)[0],
                    fractions(stack)[-1],
                    "rl_stack_eval",
                )
            )
    return out


def antioch_points(runs: list[dict]) -> list[dict]:
    out = []
    for r in runs:
        short = r["scenario_run_id"][:8]
        if short in ANTIOCH_RUNS:
            res = r["results"]
            policy = Path(r["params"]["policy"]).stem
            policy = "triage-candidate" if "triage" in policy else policy
            stack = [round(res["stack_rate"] * res["stack_runs"]), res["stack_runs"]]
            camera = (
                "calibrated"
                if r["params"].get("camera_model") == "calibrated"
                else "fixed"
            )
            t = minutes(datetime.fromtimestamp(r["started_at"] / 1e6, UTC))
            out.append(
                point(
                    short,
                    t,
                    policy,
                    camera,
                    fractions(res["placed_by_level"]["stack@0"])[0],
                    stack,
                    r["scenario"],
                )
            )
    return out


def per_hour(times: list[int]) -> list[int]:
    counts = [0] * 24
    for t in times:
        if t >= 0:
            counts[t // 60] += 1
    return counts


def run(*cmd: str) -> str:
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout


def antioch_runs() -> list[dict]:
    items, cursor = [], None
    while True:
        page = json.loads(
            run(
                "uv",
                "run",
                "antioch",
                "scenario",
                "list",
                "--json",
                "--limit",
                "200",
                *(["--cursor", cursor] if cursor else []),
            )
        )
        items += page["items"]
        cursor = page.get("next_cursor")
        if not cursor:
            return items


def merges(prs: list[dict]) -> list[dict]:
    out = []
    for pr in prs:
        t = minutes(datetime.fromisoformat(pr["mergedAt"]))
        head = pr["title"].split(",")[0]
        if pr["number"] in MERGES:
            out.append(
                {
                    "n": pr["number"],
                    "t": t,
                    "label": MERGES[pr["number"]],
                    "kind": "change",
                }
            )
        elif pr["number"] in VERSIONS or re.search(r"polic(y|ies) v\d", head):
            label = VERSIONS.get(pr["number"]) or " ".join(re.findall(r"v\d+", head))
            out.append({"n": pr["number"], "t": t, "label": label, "kind": "version"})
    return sorted(out, key=lambda m: m["t"])


def main() -> None:
    prs = json.loads(
        run(
            "gh",
            "pr",
            "list",
            "--state",
            "merged",
            "--limit",
            "300",
            "--json",
            "number,title,mergedAt",
        )
    )
    issues = json.loads(
        run(
            "gh",
            "issue",
            "list",
            "--state",
            "all",
            "--limit",
            "500",
            "--json",
            "createdAt",
        )
    )
    runs = antioch_runs()
    points = (
        sim_points(Path("docs/sim-runs.md").read_text())
        + rl_points(Path("docs/rl-runs.md").read_text())
        + antioch_points(runs)
    )
    data = {
        "points": sorted(points, key=lambda p: p["t"]),
        "merges": merges(prs),
        "flags": [{"run": r, "policy": p, "text": text} for r, p, text in FLAGS],
        "effort": {
            "PRs merged": per_hour(
                [minutes(datetime.fromisoformat(p["mergedAt"])) for p in prs]
            ),
            "Antioch runs started": per_hour(
                [
                    minutes(datetime.fromtimestamp(r["queued_at"] / 1e6, UTC))
                    for r in runs
                ]
            ),
            "Issues opened": per_hour(
                [minutes(datetime.fromisoformat(i["createdAt"])) for i in issues]
            ),
        },
    }
    Path("site/public/timeline.json").write_text(json.dumps(data, indent=1) + "\n")


if __name__ == "__main__":
    main()
