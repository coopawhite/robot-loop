"""Scores policies against the real arm's landed stack steps: how near each pick and place correction comes to the one the step shows was right.

uv run python -m robot_loop.cmd.real_check POLICY... [--from r2|local] [--root DIR] [--since TIME]
"""

import argparse

from robot_loop.adapters import local
from robot_loop.cmd import wiring
from robot_loop.domain.sim2real import real_check


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "policies", nargs="+", help="table policy files, such as policies/v0.json"
    )
    ap.add_argument("--from", dest="kind", choices=("r2", "local"), default="r2")
    ap.add_argument(
        "--root", default="outputs/telemetry", help="folder for --from local"
    )
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    a = ap.parse_args()
    eps = wiring.open_reader(a.kind, a.root).episodes(a.since, ("robot",))
    checks = {
        p: {c.key: c for c in real_check(eps, local.load_policy(p))} for p in a.policies
    }
    keys = sorted({k for c in checks.values() for k in c})
    print(
        "mean mm from the right correction, and steps it moves toward it of those landed; no correction is the baseline"
    )
    print("policy".ljust(24) + "".join(k.rjust(22) for k in keys))
    for p, c in checks.items():
        print(
            p.ljust(24)
            + "".join(
                f"{c[k].residual_mm:6.2f} {c[k].toward:3d}/{c[k].steps:<3d}".rjust(22)
                for k in keys
            )
        )


if __name__ == "__main__":
    main()
