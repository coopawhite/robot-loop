"""The pitch chart: the stack rate per policy version for each source, and step success per level for the newest versions."""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def write(path: Path, rates: dict[str, list[tuple[int, float]]], levels: dict[str, dict[int, tuple[int, int]]]) -> None:
    """`rates` holds (version, stack rate) per source; `levels` holds placed and tried steps per level, by bar label."""
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(8, 8))
    for source, points in sorted(rates.items()):
        top.plot([v for v, _ in points], [100 * r for _, r in points], marker="o", label=source)
    versions = sorted({v for points in rates.values() for v, _ in points})
    top.set_xticks(versions, [f"v{v}" for v in versions])
    top.set_ylim(0, 100)
    top.set_xlabel("policy version")
    top.set_ylabel("stack runs that built the tower (%)")
    top.set_title("Stack rate per policy version")
    top.legend()
    top.grid(alpha=0.3)

    all_levels = sorted({lvl for per in levels.values() for lvl in per})
    width = 0.8 / max(1, len(levels))
    for i, (label, per) in enumerate(levels.items()):
        xs = [lvl + i * width for lvl in all_levels]
        ys = [100 * per[lvl][0] / per[lvl][1] if lvl in per else 0 for lvl in all_levels]
        bars = bottom.bar(xs, ys, width, label=label)
        for bar, lvl in zip(bars, all_levels, strict=True):
            if lvl in per:
                bottom.annotate(f"{per[lvl][0]}/{per[lvl][1]}", (bar.get_x() + bar.get_width() / 2, bar.get_height()),
                                ha="center", va="bottom", fontsize=8)
    bottom.set_xticks([lvl + width * (len(levels) - 1) / 2 for lvl in all_levels], [f"level {lvl}" for lvl in all_levels])
    bottom.set_ylim(0, 105)
    bottom.set_ylabel("steps placed (%)")
    bottom.set_title("Step success per level, newest two versions")
    if levels:
        bottom.legend()
    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
