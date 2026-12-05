"""Pack sessions (and today's other run data) into ONE zip with an index.html contact sheet.

    python -m capture pack --today                 today's capture sessions + realarm REAL/shadow runs + realcam
                                                   find/locate/rec/scenes + practice + servo_corrections.jsonl
    python -m capture pack <session folder> ...    just these
    options: --date YYYYMMDD, --no-video (stills, screens, logs only), --all-realarm (dry runs too), --out FILE

index.html sits at the top of the zip and is self-contained (thumbnails are embedded), so a teammate can open
it straight from the zip with a browser; INDEX.md says the same in text; pack.json lists every file with its
size.  Videos and JPEGs are stored as they are (already compressed); text is deflated.  Nothing is uploaded.
"""
from __future__ import annotations

import base64
import datetime as _dt
import html
import json
import os
import re
import time
import zipfile
from typing import Dict, Iterable, List, Optional, Tuple

import cv2

from . import settings as S

IMG = (".jpg", ".jpeg", ".png")
VID = (".mp4", ".avi")
STORED = IMG + VID + (".zip", ".mcap", ".parquet")
SKIP_NAMES = (".env",)
SKIP_EXT = (".pem", ".key", ".tmp", ".req")


def _skip(path: str) -> bool:
    n = os.path.basename(path).lower()
    return (n.startswith(".env") or n.endswith(SKIP_EXT) or n.startswith("active_") or n in ("stop",)
            or "credential" in n or "secret" in n)


def _walk(folder: str) -> Iterable[str]:
    for dp, dns, fs in os.walk(folder):
        dns[:] = sorted(d for d in dns if d not in ("packs", "__pycache__"))
        for f in sorted(fs):
            p = os.path.join(dp, f)
            if not _skip(p):
                yield p


def collect(date: Optional[str] = None, sessions: Optional[List[str]] = None, video: bool = True,
            all_realarm: bool = False) -> List[Tuple[str, str]]:
    """[(file on disk, name in the zip)]."""
    items: List[Tuple[str, str]] = []
    runs = S.runs_root()

    def add_folder(folder, arc_base):
        for p in _walk(folder):
            if not video and p.lower().endswith(VID):
                continue
            items.append((p, arc_base + "/" + os.path.relpath(p, folder).replace(os.sep, "/")))

    if sessions:
        for s in sessions:
            s = os.path.abspath(s)
            add_folder(s, "capture/" + os.path.basename(s))
        return items
    date = date or time.strftime("%Y%m%d")
    cap = S.capture_root()
    for n in sorted(os.listdir(cap)):
        if n.startswith(date) and os.path.isdir(os.path.join(cap, n)):
            add_folder(os.path.join(cap, n), "capture/" + n)
    ra = os.path.join(runs, "realarm")
    if os.path.isdir(ra):
        for n in sorted(os.listdir(ra)):
            d = os.path.join(ra, n)
            if not (n.startswith(date) and os.path.isdir(d)):
                continue
            if all_realarm or re.search(r"_(real|shadow)", n):
                add_folder(d, "realarm/" + n)
    rc = os.path.join(runs, "realcam")
    if os.path.isdir(rc):
        for n in sorted(os.listdir(rc)):
            d = os.path.join(rc, n)
            if os.path.isdir(d) and re.match(r"(find|locate|rec|scenes)_" + date, n):
                add_folder(d, "realcam/" + n)
        for n in ("servo_corrections.jsonl", "pick_run.json"):
            if os.path.isfile(os.path.join(rc, n)):
                items.append((os.path.join(rc, n), "realcam/" + n))
    pr = os.path.join(runs, "practice")
    if os.path.isdir(pr):
        for n in sorted(os.listdir(pr)):
            if n.startswith(date) and os.path.isdir(os.path.join(pr, n)):
                add_folder(os.path.join(pr, n), "practice/" + n)
    return items


def _thumb_b64(path: str, width: int) -> Optional[str]:
    if path.lower().endswith(VID):
        c = cv2.VideoCapture(path)
        ok, im = c.read()
        c.release()
        if not ok:
            return None
    else:
        im = cv2.imread(path)
        if im is None:
            return None
    h, w = im.shape[:2]
    if w > width:
        im = cv2.resize(im, (width, max(1, int(h * width / w))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 70])
    return base64.b64encode(buf.tobytes()).decode("ascii") if ok else None


def _pick_thumbs(items: List[Tuple[str, str]], max_n: int) -> List[Tuple[str, str]]:
    """Snapshots and find pictures first, then the first frame of each video piece, then stills and screens,
    spread evenly per folder so every session shows up."""
    def rank(arc):
        a = arc.lower()
        if "/snaps/" in a or re.search(r"(find|locate)_\d", a):
            return 0
        if a.endswith(VID):
            return 1
        if "/stills/" in a:
            return 2
        if "/screens/" in a:
            return 3
        return 4
    pics = [(p, a) for p, a in items if a.lower().endswith(IMG + VID) and "annotated" not in a.lower()]
    groups: Dict[tuple, List] = {}
    for p, a in pics:
        groups.setdefault((rank(a), "/".join(a.split("/")[:2])), []).append((p, a))
    out: List[Tuple[str, str]] = []
    for key in sorted(groups):
        if len(out) >= max_n:
            break
        g = groups[key]
        room = max_n - len(out)
        share = max(1, min(len(g), room if key[0] < 2 else max(4, room // max(1, len(groups)))))
        step = max(1, len(g) // share)
        out.extend(g[::step][:share])
    return out[:max_n]


def _when(path: str) -> str:
    return _dt.datetime.fromtimestamp(os.path.getmtime(path)).strftime("%H:%M:%S")


def build_index(items: List[Tuple[str, str]], title: str, max_thumbs: int, width: int) -> Tuple[str, str, dict]:
    thumbs = _pick_thumbs(items, max_thumbs)
    files = [{"name": a, "bytes": os.path.getsize(p), "modified": _dt.datetime.fromtimestamp(
        os.path.getmtime(p)).strftime("%Y-%m-%d %H:%M:%S")} for p, a in items]
    total = sum(f["bytes"] for f in files)
    by_top: Dict[str, List[dict]] = {}
    for f in files:
        by_top.setdefault("/".join(f["name"].split("/")[:2]), []).append(f)
    manifests = {}
    for p, a in items:
        if a.endswith("/manifest.json") and a.count("/") == 2:
            try:
                with open(p, encoding="utf-8") as fh:
                    manifests["/".join(a.split("/")[:2])] = json.load(fh)
            except (OSError, ValueError):
                pass
    h = ["<!doctype html><html><head><meta charset='utf-8'><title>" + html.escape(title) + "</title>",
         "<style>body{font-family:Segoe UI,Arial,sans-serif;margin:16px;background:#fafafa;color:#222}"
         "h2{margin-top:28px;border-bottom:1px solid #ccc}.g{display:flex;flex-wrap:wrap;gap:8px}"
         ".t{width:" + str(width) + "px;font-size:11px;background:#fff;border:1px solid #ddd;padding:3px}"
         ".t img{width:100%;display:block}table{border-collapse:collapse;font-size:12px}"
         "td,th{border-bottom:1px solid #eee;padding:2px 8px;text-align:left}td.n{text-align:right}</style>"
         "</head><body>",
         f"<h1>{html.escape(title)}</h1>",
         f"<p>{len(files)} files, {total / 1e6:.1f} MB. Made {time.strftime('%Y-%m-%d %H:%M:%S')} on the robot "
         "laptop. Unzip the whole file to open the videos and pictures; each capture session has manifest.json "
         "(what, when, cameras, counts), index_&lt;camera&gt;.csv (one row per frame, monotonic and wall-clock "
         "times), robot.jsonl (robot pose, read only) and NOTES.txt.</p>"]
    for key in sorted(manifests):
        m = manifests[key]
        cams = ", ".join(f"{r}: {c.get('video_frames', 0)} frames, {c.get('stills', 0)} stills, "
                         f"{c.get('dropped', 0)} dropped" for r, c in (m.get("cameras") or {}).items())
        h.append(f"<p><b>{html.escape(key)}</b> {html.escape(str(m.get('mode')))} started {html.escape(str(m.get('started')))}"
                 f", {m.get('duration_s', 0):.0f} s, codec {html.escape(str((m.get('video') or {}).get('codec')))}; "
                 f"{html.escape(cams)}; complete: {m.get('complete')}</p>")
    h.append("<h2>Pictures</h2><div class='g'>")
    md = [f"# {title}", "", f"{len(files)} files, {total / 1e6:.1f} MB. Open index.html for the pictures.", "",
          "## Thumbnails", ""]
    for p, a in thumbs:
        b = _thumb_b64(p, width)
        if b is None:
            continue
        h.append(f"<div class='t'><img src='data:image/jpeg;base64,{b}' alt=''>"
                 f"{html.escape(a)}<br>{_when(p)}</div>")
        md.append(f"- {_when(p)}  `{a}`")
    h.append("</div><h2>Every file</h2>")
    md += ["", "## Every file", ""]
    for key in sorted(by_top):
        fs = by_top[key]
        h.append(f"<h3>{html.escape(key)} ({len(fs)} files, {sum(f['bytes'] for f in fs) / 1e6:.1f} MB)</h3>"
                 "<table><tr><th>file</th><th>bytes</th><th>modified</th></tr>")
        md += [f"### {key}", ""]
        for f in fs:
            h.append(f"<tr><td><a href='{html.escape(f['name'])}'>{html.escape(f['name'])}</a></td>"
                     f"<td class='n'>{f['bytes']}</td><td>{f['modified']}</td></tr>")
            md.append(f"- `{f['name']}`  {f['bytes']} B  {f['modified']}")
        h.append("</table>")
        md.append("")
    h.append("</body></html>")
    return "\n".join(h), "\n".join(md) + "\n", {"title": title, "files": files, "bytes": total}


def pack(items: List[Tuple[str, str]], out: Optional[str] = None, title: Optional[str] = None,
         cfg: Optional[dict] = None) -> dict:
    cfg = cfg or S.load()
    if not items:
        raise SystemExit("nothing to pack (no sessions or runs for that day)")
    packs = os.path.join(S.capture_root(), "packs")
    os.makedirs(packs, exist_ok=True)
    out = out or os.path.join(packs, f"robot_data_{time.strftime('%Y%m%d_%H%M%S')}.zip")
    need = sum(os.path.getsize(p) for p, _ in items)
    free = S.free_gb(os.path.dirname(os.path.abspath(out))) * 1e9
    if free == free and free < need * 1.05 + 200e6:
        raise SystemExit(f"not enough disk for the zip: need about {need / 1e9:.1f} GB, {free / 1e9:.1f} GB free "
                         "(use --no-video, or pack single sessions)")
    title = title or f"Robot cell data {time.strftime('%Y-%m-%d')}"
    pc = cfg["pack"]
    index_html, index_md, listing = build_index(items, title, int(pc["max_thumbs"]), int(pc["thumb_width"]))
    seen = set()
    tmp = out + ".part"
    with zipfile.ZipFile(tmp, "w", allowZip64=True) as z:
        z.writestr("index.html", index_html, compress_type=zipfile.ZIP_DEFLATED)
        z.writestr("INDEX.md", index_md, compress_type=zipfile.ZIP_DEFLATED)
        z.writestr("pack.json", json.dumps(listing, indent=1), compress_type=zipfile.ZIP_DEFLATED)
        for p, a in items:
            if a in seen:
                continue
            seen.add(a)
            ct = zipfile.ZIP_STORED if a.lower().endswith(STORED) else zipfile.ZIP_DEFLATED
            z.write(p, a, compress_type=ct)
    os.replace(tmp, out)
    size = os.path.getsize(out)
    with open(os.path.join(packs, "LAST_PACK.txt"), "w", encoding="utf-8") as f:
        f.write(f"{out}\n{size} bytes ({size / 1e6:.1f} MB), {len(seen)} files\n")
    return {"zip": out, "bytes": size, "files": len(seen)}
