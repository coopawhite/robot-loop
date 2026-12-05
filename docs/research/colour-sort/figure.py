"""Plot a paired held-out layout from the saved world-state evidence."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

from robot_loop.adapters.fake.world import World
from robot_loop.domain.sorting import ZONES

folder = Path(__file__).parent
cases = [
    row
    for line in (folder / "cycles.jsonl").read_text().splitlines()
    if (row := json.loads(line))["condition"] == "bias" and row["seed"] == 1000
]
fig, axes = plt.subplots(1, 3, figsize=(10, 4), sharey=True, layout="constrained")
kinds = World([]).kinds
colours = {"yellow": "#e2b500", "khaki": "#93835d"}
for ax, scene, title in zip(
    axes,
    (cases[0]["scatter"], cases[0]["final"], cases[1]["final"]),
    ("Initial scatter", "v0 final", "v1 final"),
    strict=True,
):
    for colour, zone in ZONES.items():
        ax.add_patch(
            Rectangle(
                (zone.x - zone.width / 2, zone.y - zone.depth / 2),
                zone.width,
                zone.depth,
                facecolor=colours[colour],
                alpha=0.16,
            )
        )
        ax.text(zone.x, 640, colour, ha="center", fontsize=9)
    for b in scene:
        w, h = kinds[b["kind"]].footprint
        ax.add_patch(
            Rectangle(
                (b["x"] - w / 2, b["y"] - h / 2),
                w,
                h,
                facecolor=colours[b["colour"]],
                edgecolor="#474239",
            )
        )
    ax.set(
        xlim=(-450, 100),
        ylim=(125, 690),
        aspect="equal",
        title=title,
        xlabel="WORLD X (mm)",
    )
axes[0].set_ylabel("WORLD Y (mm)")
fig.suptitle("Four-brick sort with injected bias · held-out layout 1000")
fig.savefig(folder / "layout.png", dpi=150)
