import collections
import glob
import json
from pathlib import Path

from robot_loop.domain.sim2real import cost_usd

tot = collections.Counter()
n = collections.Counter()
for f in glob.glob("/Users/paul/Documents/dev/robot-loop_data/imagegen/*/usage.jsonl"):
    for l in Path(f).read_text().splitlines():
        r = json.loads(l)
        k = (r["model"], r["quality"])
        tot[k] += cost_usd(r["usage"])
        n[k] += 1
for k in tot:
    print(k, n[k], round(tot[k], 2), round(tot[k] / n[k], 3))
print("total images", sum(n.values()) + 1, "est $", round(sum(tot.values()) + 0.05, 2))
