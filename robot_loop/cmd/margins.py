"""Prints how close each sim stack step came to failing, and whether near misses come before failures.

uv run python -m robot_loop.cmd.margins [--from r2|local] [--root DIR] [--batch PREFIX]
"""

import argparse
import math
from collections import defaultdict
from itertools import pairwise
from statistics import quantiles

from robot_loop.adapters import block_file
from robot_loop.cmd import wiring
from robot_loop.domain import stack
from robot_loop.domain.judge import (
    PLACED_MM,
    SEATED_MM,
    near_miss,
    pick_margin,
    place_margins,
)
from robot_loop.domain.model import Block
from robot_loop.domain.triage import wilson

STEPS = ("pick", "place", "seat")


def grip_lip(ep) -> tuple[float, float] | None:
    """The cup lip at the grip: the first move that turns the vacuum on, where it arrived, else where it was sent."""
    for m in ep.moves:
        if len(m.get("to", [])) > 3 and m["to"][3] == 1:
            tool = (m.get("state") or {}).get("tool")
            return (
                (tool["x"], tool["y"])
                if m.get("answer") == "arrived" and tool
                else (m["to"][0], m["to"][1])
            )
    return None


def step_margins(ep, kinds) -> dict[str, tuple[float, float]]:
    """Each judged step's (margin, room) in mm; a failed step has a negative margin and later steps are absent."""
    kind = kinds[ep.block.kind]
    true = [b for b in (ep.truth or {}).values() if b.get("kind") == ep.block.kind]
    lip = grip_lip(ep)
    out = {}
    if true and lip:
        t = min(
            true, key=lambda b: math.dist((b["x"], b["y"]), (ep.block.x, ep.block.y))
        )
        out["pick"] = pick_margin(
            lip, (t["x"], t["y"]), t["angle"], kind.cup_room_along, kind.cup_room_across
        )
    if ep.outcome == "not_lifted":
        return out
    after = [
        Block(b["colour"], b["kind"], b["x"], b["y"], b["angle"], b["top"])
        for b in ep.seen
    ]
    place, seat = place_margins(ep.block, ep.target, after, kind.height)
    if place is not None:
        out["place"] = (place, PLACED_MM)
    if seat is not None:
        out["seat"] = (seat, SEATED_MM)
    return out


def rate(k: int, n: int) -> str:
    lo, hi = wilson(k, n)
    return f"{k}/{n} = {k / n if n else 0:.0%} [{lo:.0%}, {hi:.0%}]"


def spread(values) -> str:
    if len(values) < 2:
        return f"n={len(values)}"
    q = quantiles(values, n=4)
    return f"n={len(values):>4} p25 {q[0]:5.2f} median {q[1]:5.2f} p75 {q[2]:5.2f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS[1:], default="r2")
    ap.add_argument(
        "--root", default="outputs/telemetry", help="folder for --from local"
    )
    ap.add_argument(
        "--batch",
        action="append",
        default=[],
        help="only batch ids starting with this; repeatable",
    )
    a = ap.parse_args()
    kinds = {stack.kind_of(k.name): k for k in block_file.load().values()}
    eps = [
        ep
        for ep in wiring.open_reader(a.kind, a.root).episodes(sources=("sim",))
        if ep.task == "stack"
        and ep.outcome != "move_failed"
        and ep.truth
        and ep.block.kind in kinds
        and (
            not a.batch
            or any(ep.batch_id.removeprefix("sim-").startswith(b) for b in a.batch)
        )
    ]
    rows = []
    for ep in eps:
        m = step_margins(ep, kinds)
        near = ep.outcome == "placed" and any(near_miss(*m[s]) for s in m)
        rows.append((ep, m, near))
    print(
        f"{len(rows)} stack steps from {len({ep.batch_id for ep in eps})} batches; a margin is the share of its room left, negative past it"
    )

    print("\nmargin share left per step, kind@level and outcome")
    groups = defaultdict(list)
    for ep, m, _ in rows:
        for s, (margin, room) in m.items():
            groups[(s, f"{ep.block.kind}@{ep.level}", ep.outcome)].append(margin / room)
    for key in sorted(groups):
        print(f"  {key[0]:<5} {key[1]:<18} {key[2]:<11} {spread(groups[key])}")

    print(
        "\npick margin against the outcome (sanity: a negative margin should not lift)"
    )
    for sign, test in (("< 0", lambda v: v < 0), (">= 0", lambda v: v >= 0)):
        sub = [ep for ep, m, _ in rows if "pick" in m and test(m["pick"][0])]
        print(
            f"  margin {sign:<4} not_lifted {rate(sum(ep.outcome == 'not_lifted' for ep in sub), len(sub))}"
        )

    print("\nnear misses: steps that passed with under 20% of their room left")
    for s in STEPS:
        passed = [m[s] for _, m, _ in rows if s in m and m[s][0] >= 0]
        print(f"  {s:<5} {rate(sum(near_miss(*v) for v in passed), len(passed))}")
    placed = [near for ep, _, near in rows if ep.outcome == "placed"]
    print(f"  placed attempts with any near miss {rate(sum(placed), len(placed))}")

    print("\nwithin an attempt: the attempt fails after a step that passed")
    for step in ("pick", "place"):
        for label, want in (("near", True), ("clean", False)):
            sub = [
                ep
                for ep, m, _ in rows
                if step in m and m[step][0] >= 0 and near_miss(*m[step]) == want
            ]
            print(
                f"  {step:<5} {label:<5} -> fails {rate(sum(ep.outcome != 'placed' for ep in sub), len(sub))}"
            )

    print("\nnext attempt at the same kind@level in the same batch")
    seqs = defaultdict(list)
    for row in rows:
        seqs[(row[0].batch_id, row[0].block.kind, row[0].level)].append(row)
    pairs = [
        pair
        for seq in seqs.values()
        for pair in pairwise(sorted(seq, key=lambda r: r[0].time))
    ]
    for group in ["all", *sorted({f"{k}@{lvl}" for _, k, lvl in seqs})]:
        for label, want in (("near miss", True), ("clean pass", False)):
            sub = [
                n
                for p, n in pairs
                if p[0].outcome == "placed"
                and p[2] == want
                and group in ("all", f"{p[0].block.kind}@{p[0].level}")
            ]
            fails = sum(n[0].outcome != "placed" for n in sub)
            print(f"  {group:<18} after a {label:<10} P(fail) {rate(fails, len(sub))}")
    after_fail = [n for p, n in pairs if p[0].outcome != "placed"]
    print(
        f"  after a failure    P(fail) {rate(sum(n[0].outcome != 'placed' for n in after_fail), len(after_fail))}"
    )
    for label, want in (("failures", True), ("successes", False)):
        sub = [p for p, n in pairs if (n[0].outcome != "placed") == want]
        print(
            f"  {label:<9} whose previous attempt was a near miss {rate(sum(p[2] for p in sub), len(sub))}"
        )


if __name__ == "__main__":
    main()
