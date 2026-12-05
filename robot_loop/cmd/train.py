"""Reads attempts from the tables and writes the next policy file, weighting real attempts above simulated ones.

uv run python -m robot_loop.cmd.train [--from basin|r2|local] [--since TIME] [--weight robot=1 --weight sim=0.2]
"""

import argparse
from collections import Counter
from dataclasses import replace

from robot_loop.adapters import local
from robot_loop.cmd import wiring
from robot_loop.domain.learn import train


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local")
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    ap.add_argument("--weight", action="append", default=[], metavar="SOURCE=W")
    ap.add_argument("--policies", default="policies")
    a = ap.parse_args()
    weights = {k: float(v) for k, v in (w.split("=") for w in a.weight)}
    eps = wiring.open_reader(a.kind, a.root).episodes(a.since)
    used = tuple(f"{a.kind}:{s}={n}" for s, n in sorted(Counter(ep.source for ep in eps).items()))
    old = local.load_policy(local.latest_policy(a.policies))
    new = replace(train(eps, old, used, weights), version=local.next_version(a.policies))
    out = local.save_policy(a.policies, new)
    print(f"wrote {out} from {len(eps)} attempts ({', '.join(used) or 'none'})")


if __name__ == "__main__":
    main()
