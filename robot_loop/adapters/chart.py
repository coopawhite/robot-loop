"""The pitch chart: the stack rate per policy version for each source, and step success per level for each source's newest versions."""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

OLDER_ALPHA = 0.45


def write(
    path: Path,
    rates: dict[str, list[tuple[int, float]]],
    levels: dict[tuple[str, int], dict[int, tuple[int, int]]],
) -> None:
    """`rates` holds (version, stack rate) per source; `levels` holds placed and tried steps per level, by source and version."""
    sources = sorted({*rates, *(s for s, _ in levels)})
    colour = {s: plt.get_cmap("tab10")(i % 10) for i, s in enumerate(sources)}
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(8, 8))

    for source, points in sorted(rates.items()):
        top.plot([v for v, _ in points], [100 * r for _, r in points], marker="o", color=colour[source], label=source)
    versions = sorted({v for points in rates.values() for v, _ in points})
    top.set_xticks(versions, [f"v{v}" for v in versions])
    top.set_ylim(0, 100)
    top.set_xlabel("policy version")
    top.set_ylabel("stack runs that built the tower (%)")
    top.set_title("Stack rate per policy version")
    if rates:
        top.legend()
    top.grid(alpha=0.3)

    all_levels = sorted({lvl for per in levels.values() for lvl in per})
    width = 0.8 / max(1, len(levels))
    for i, ((source, version), per) in enumerate(levels.items()):
        newest = version == max(v for s, v in levels if s == source)
        reached = [lvl for lvl in all_levels if lvl in per]
        bars = bottom.bar(
            [lvl + i * width for lvl in reached],
            [100 * per[lvl][0] / per[lvl][1] for lvl in reached],
            width,
            color=colour[source],
            alpha=1.0 if newest else OLDER_ALPHA,
            label=f"{source} v{version}",
        )
        for bar, lvl in zip(bars, reached, strict=True):
            bottom.annotate(f"{per[lvl][0]}/{per[lvl][1]}", (bar.get_x() + bar.get_width() / 2, bar.get_height()),
                            ha="center", va="bottom", fontsize=8)
    bottom.set_xticks([lvl + width * (len(levels) - 1) / 2 for lvl in all_levels], [f"level {lvl}" for lvl in all_levels])
    bottom.set_ylim(0, 125)
    bottom.set_yticks(range(0, 101, 20))
    bottom.set_ylabel("steps placed (%)")
    bottom.set_title("Step success per level, newest two versions of each source")
    if levels:
        bottom.legend(loc="upper center", ncols=min(4, len(levels)), fontsize=8)

    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
