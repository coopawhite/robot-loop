"""The pitch chart: the stack rate per policy version for each source, and step success per level for each source's newest versions.

Every rate carries its Wilson 95% interval as an error bar.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from robot_loop.domain.triage import wilson

OLDER_ALPHA = 0.45


def write(
    path: Path,
    rates: dict[str, list[tuple[int, int, int]]],
    levels: dict[tuple[str, int], dict[int, tuple[int, int]]],
) -> None:
    """`rates` holds (version, towers built, stack runs) per source; `levels` holds placed and tried steps per level, by source and version."""
    sources = sorted({*rates, *(s for s, _ in levels)})
    colour = {s: plt.get_cmap("tab10")(i % 10) for i, s in enumerate(sources)}
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(8, 8))

    for source, points in sorted(rates.items()):
        pct = [100 * k / n if n else 0.0 for _, k, n in points]
        bounds = [wilson(k, n) for _, k, n in points]
        top.errorbar([v for v, _, _ in points], pct, yerr=_spread(pct, bounds), marker="o", capsize=3,
                     color=colour[source], label=source)
    versions = sorted({v for points in rates.values() for v, _, _ in points})
    top.set_xticks(versions, [f"v{v}" for v in versions])
    top.set_ylim(0, 100)
    top.set_xlabel("policy version")
    top.set_ylabel("stack runs that built the tower (%, 95% interval)")
    top.set_title("Stack rate per policy version")
    if rates:
        top.legend()
    top.grid(alpha=0.3)

    all_levels = sorted({lvl for per in levels.values() for lvl in per})
    width = 0.8 / max(1, len(levels))
    for i, ((source, version), per) in enumerate(levels.items()):
        newest = version == max(v for s, v in levels if s == source)
        reached = [lvl for lvl in all_levels if lvl in per]
        pct = [100 * per[lvl][0] / per[lvl][1] for lvl in reached]
        bounds = [wilson(*per[lvl]) for lvl in reached]
        bars = bottom.bar(
            [lvl + i * width for lvl in reached],
            pct,
            width,
            yerr=_spread(pct, bounds),
            capsize=2,
            color=colour[source],
            alpha=1.0 if newest else OLDER_ALPHA,
            label=f"{source} v{version}",
        )
        for bar, lvl, (_, hi) in zip(bars, reached, bounds, strict=True):
            bottom.annotate(f"{per[lvl][0]}/{per[lvl][1]}", (bar.get_x() + bar.get_width() / 2, 100 * hi),
                            ha="center", va="bottom", fontsize=8)
    bottom.set_xticks([lvl + width * (len(levels) - 1) / 2 for lvl in all_levels], [f"level {lvl}" for lvl in all_levels])
    bottom.set_ylim(0, 125)
    bottom.set_yticks(range(0, 101, 20))
    bottom.set_ylabel("steps placed (%, 95% interval)")
    bottom.set_title("Step success per level, newest two versions of each source")
    if levels:
        bottom.legend(loc="upper center", ncols=min(4, len(levels)), fontsize=8)

    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def _spread(pct: list[float], bounds: list[tuple[float, float]]) -> list[list[float]]:
    return [[max(0.0, p - 100 * lo) for p, (lo, _) in zip(pct, bounds, strict=True)],
            [max(0.0, 100 * hi - p) for p, (_, hi) in zip(pct, bounds, strict=True)]]
