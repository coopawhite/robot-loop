"""5-fold held-out real_check (AI-relabelled sim root as argv[1]) for picks-only policies trained on photoreal sim + real attempts, and a real-only places variant."""

import sys
from collections import defaultdict
from dataclasses import replace

from robot_loop.adapters import local
from robot_loop.cmd import wiring
from robot_loop.domain.learn import train
from robot_loop.domain.sim2real import real_check, real_labels

S = "/private/tmp/claude-501/s/472834116084/scratchpad"
sim = wiring.open_reader("local", f"{S}/imggen-out/b0-all").episodes(None, ("sim",))
ai = wiring.open_reader("local", sys.argv[1]).episodes(None, ("sim",))
real = [
    e
    for e in wiring.open_reader("local", f"{S}/imggen-real").episodes(None, ("robot",))
]
v0 = local.load_policy("policies/v0.json")
landed = sorted((e for e in real if real_labels(e)), key=lambda e: e.id)
print(
    f"ai {len(ai)} sim {len(sim)} real {len(real)} landed {len(landed)}",
    file=sys.stderr,
)


def picks_only(p, base):
    return replace(
        p,
        corrections={
            **{k: c for k, c in p.corrections.items() if "@" not in k},
            **{k: c for k, c in base.corrections.items() if "@" in k},
        },
    )


def places_only(p, base):
    return replace(
        p,
        corrections={
            **{k: c for k, c in base.corrections.items() if "@" not in k},
            **{k: c for k, c in p.corrections.items() if "@" in k},
        },
        slopes=base.slopes,
    )


def pooled(checks):
    out = defaultdict(lambda: [0, 0, 0.0])
    for cs in checks:
        for c in cs:
            o = out[c.key]
            o[0] += c.steps
            o[1] += c.toward
            o[2] += c.residual_mm * c.steps
    return {k: f"{v[2] / v[0]:5.2f} {v[1]}/{v[0]}" for k, v in sorted(out.items())}


fixed = {f"v{v}": local.load_policy(f"policies/v{v}.json") for v in (0, 16)}
fixed["v18"] = local.load_policy(f"{S}/imggen-out/pol-main/v18.json")
fixed["v19 (#287)"] = local.load_policy(f"{S}/ig/v19.json")
rows = {
    name: []
    for name in [*fixed, "v18 sim+real picks", "AI sim+real picks", "real-only picks"]
}
for k in range(5):
    test = landed[k::5]
    ids = {e.id for e in test}
    train_real = [e for e in real if e.id not in ids]
    for name, p in fixed.items():
        rows[name].append(real_check(test, p))
    rows["v18 sim+real picks"].append(
        real_check(test, picks_only(train(sim + train_real, v0), v0))
    )
    rows["AI sim+real picks"].append(
        real_check(test, picks_only(train(ai + train_real, v0), v0))
    )
    rows["real-only picks"].append(
        real_check(test, picks_only(train(train_real, v0), v0))
    )
keys = sorted({c.key for cs in rows["v0"] for c in cs})
print("policy".ljust(22) + "".join(k.rjust(18) for k in keys))
for name, cs in rows.items():
    p = pooled(cs)
    print(name.ljust(22) + "".join(p.get(k, "-").rjust(18) for k in keys))
