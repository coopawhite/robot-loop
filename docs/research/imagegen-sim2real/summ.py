"""Aggregates measure.py JSON lines into one row per variant."""

import json
import statistics as st
import sys
from pathlib import Path


def med(x):
    return round(st.median(x), 2) if x else None


def p90(x):
    return round(sorted(x)[int(0.9 * (len(x) - 1))], 2) if x else None


for path in sys.argv[1:]:
    rows = [
        json.loads(l) for l in Path(path).read_text().splitlines() if l.startswith("{")
    ]
    cams = [c for r in rows for c in r["cams"].values()]
    raw = [r["raw"] for r in rows if r["raw"]]
    tr = [r["tr"] for r in rows if r["tr"]]
    sh = [s for r in rows if r["raw_to_tr"] for s in r["raw_to_tr"]["shift"]]
    rawerr = [e for r in raw for e in r["err"]]
    trerr = [e for r in tr for e in r["err"]]

    def rate(rs, kind=None):
        f = sum(len([k for k in r["kinds"] if kind in (None, k)]) for r in rs)
        return f

    n = sum(r["n"] for r in raw)
    refm = [m for r in rows for m in r.get("ref_match", []) if m]
    print(
        json.dumps(
            {
                "variant": path.split("/")[-1],
                "episodes": len(rows),
                "frames": len(cams),
                "look_fails_tr": len(rows) - len(tr),
                "raw_found": f"{sum(r['found'] for r in raw)}/{n}",
                "tr_found": f"{sum(r['found'] for r in tr)}/{sum(r['n'] for r in tr)}",
                "tr_found_khaki": rate(tr, "khaki_tall_2x4"),
                "tr_found_yellow": rate(tr, "yellow_2x4"),
                "tr_extra": sum(r["extra"] for r in tr),
                "raw_err_med": med(rawerr),
                "tr_err_med": med(trerr),
                "tr_err_p90": p90(trerr),
                "shift_med": med(sh),
                "shift_p90": p90(sh),
                "moved_gt2": sum(s > 2 for s in sh),
                "shift_n": len(sh),
                "lost": sum(r["raw_to_tr"]["lost"] for r in rows if r["raw_to_tr"]),
                "added": sum(r["raw_to_tr"]["added"] for r in rows if r["raw_to_tr"]),
                "ref_matched": f"{sum(len(m['shift']) for m in refm)} (median {med([s for m in refm for s in m['shift']])} mm)",
                "marker_new_ids": sum(c["new_ids"] for c in cams),
                "marker_invented": sum(c.get("invented_ids", 0) for c in cams),
                "marker_lost_ids": sum(c["lost_ids"] for c in cams),
                "corner_px_med": med(
                    [
                        c["corner_px_1080"]
                        for c in cams
                        if c["corner_px_1080"] is not None
                    ]
                ),
                "corner_px_max": max(
                    [
                        c["corner_px_1080"]
                        for c in cams
                        if c["corner_px_1080"] is not None
                    ],
                    default=None,
                ),
                "pose_mm_med": med(
                    [c["pose_mm"] for c in cams if c["pose_mm"] is not None]
                ),
                "look_at_mm_med": med(
                    [c["look_at_mm"] for c in cams if c["look_at_mm"] is not None]
                ),
                "look_at_mm_max": max(
                    [c["look_at_mm"] for c in cams if c["look_at_mm"] is not None],
                    default=None,
                ),
            }
        )
    )
