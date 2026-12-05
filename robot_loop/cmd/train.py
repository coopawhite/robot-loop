"""Reads attempts from the tables, leaving out the regression bank's, and writes the next policy file, weighting real
attempts above simulated ones.

uv run python -m robot_loop.cmd.train [--from basin|r2|local] [--source robot] [--base policies/v0.json] [--since TIME] [--foundation]
"""

import argparse
from collections import Counter
from dataclasses import replace
from pathlib import Path

from robot_loop.adapters import local
from robot_loop.cmd import wiring
from robot_loop.domain import suite
from robot_loop.domain.foundation import train_foundation
from robot_loop.domain.learn import train
from robot_loop.domain.model import Episode


def origin(ep: Episode) -> str:
    """The attempt's source, as `sim/real` for a sim batch on the real arm's camera model and `sim/photoreal` for one relabelled from photoreal frames."""
    for prefix in ("real", "photoreal"):
        if ep.batch_id.startswith(f"sim-{prefix}-"):
            return f"{ep.source}/{prefix}"
    return ep.source


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="kind", choices=wiring.READERS, default="basin")
    ap.add_argument("--root", default="outputs/telemetry", help="folder for --from local, or of dated rows files for --from rows")
    ap.add_argument("--since", help="ISO 8601 time; older attempts are ignored")
    ap.add_argument("--weight", action="append", default=[], metavar="SOURCE=W")
    ap.add_argument("--policies", default="policies")
    ap.add_argument("--source", action="append", default=[], help="train only on this source's attempts; repeatable")
    ap.add_argument("--base", type=Path, help="the policy to build on; by default the newest table policy in --policies")
    ap.add_argument("--foundation", action="store_true", help="share one camera correction across block kinds")
    ap.add_argument("--picks-only", action="store_true", help="keep the base policy's place corrections")
    a = ap.parse_args()
    weights = {k: float(v) for k, v in (w.split("=") for w in a.weight)}
    sources = tuple(a.source)
    eps = [
        ep for ep in wiring.open_reader(a.kind, a.root).episodes(a.since, sources)
        if (not sources or ep.source in sources) and not suite.held_out(ep)
    ]
    used = tuple(f"{a.kind}:{s}={n}" for s, n in sorted(Counter(map(origin, eps)).items()))
    old = local.load_policy(a.base or local.latest_policy(a.policies))
    fit = train_foundation if a.foundation else train
    new = replace(fit(eps, old, used, weights), version=local.next_version(a.policies))
    if a.picks_only:
        picks = {k: c for k, c in new.corrections.items() if "@" not in k}
        new = replace(new, corrections={**picks, **{k: c for k, c in old.corrections.items() if "@" in k}})
    out = local.save_policy(a.policies, new)
    print(f"wrote {out} on {a.base or 'the newest policy'} from {len(eps)} attempts ({', '.join(used) or 'none'})")


if __name__ == "__main__":
    main()
