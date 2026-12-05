"""Read-only GitHub collector and loopback static server; Python standard library."""

import argparse
import io
import itertools
import json
import os
import re
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor
from datetime import UTC, datetime, timedelta
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parent
PUBLIC = ROOT / "public" / "dashboard"
REPO = "coopawhite/robot-loop"
RECENT_DAYS = 14
STREAMS = [
    (
        "arm",
        "Arm & cell",
        [13, 21, 36, 40, 58, 59, 61],
        "Resolve pole clearance, wrist/cup geometry and measured limits before a supervised stack.",
        "Measurement evidence → integrate guard/handshake/limits → operator-reported verification.",
    ),
    (
        "perception",
        "Perception",
        [16, 33, 58, 59],
        "Validate cup/flange references and wrist direction against real fixtures; seated-level estimates do not prove seating.",
        "Capture fixtures → validate error budget → integrate and record measured outcomes.",
    ),
    (
        "stack",
        "Stack & seating",
        [33, 34],
        "Reconcile park implementations, below-brick targeting and seating criteria with measured press depth.",
        "Resolve geometry inputs → review overlapping changes → fake stack → reported real-stack evidence.",
    ),
    (
        "sim",
        "Simulation",
        [27, 43, 53],
        "Resolve cold-render failures, calibrate grip assumptions and compare reproducible stack batches.",
        "Confirm inputs/run identifiers → collect batch results → compare baseline and learned policy.",
    ),
    (
        "learning",
        "Learning & data",
        [17, 42, 43, 54, 61],
        "Check schema/deployment evidence, learning integration and recorded evaluation results.",
        "Verify data contract → integrate storage/learner → compare evaluations; merge alone is insufficient.",
    ),
    (
        "pitch",
        "Demo & reliability",
        [42],
        "Publish measured reliability with denominators, run IDs and explicit verification boundaries.",
        "Collect comparable outcomes → explain limitations → present evidence-backed demo.",
    ),
]


def now():
    return datetime.now(UTC).isoformat(timespec="seconds").replace("+00:00", "Z")


class GitHubError(RuntimeError):
    """A sanitized GitHub failure with no response or credential text."""


def gh(endpoint, pages=False):
    command = ["gh", "api", "--method", "GET", endpoint]
    if pages:
        command += ["--paginate", "--slurp"]
    result = subprocess.run(
        command, check=False, capture_output=True, text=True, timeout=45
    )
    if result.returncode:
        # Never persist stderr, which can contain authentication or local configuration details.
        if "rate limit" in result.stderr.lower():
            raise GitHubError("GitHub request was rate-limited.")
        status = re.search(r"\bHTTP (\d{3})\b", result.stderr)
        if status:
            raise GitHubError(f"GitHub API request failed (HTTP {status[1]}).")
        raise GitHubError("GitHub API request failed.")
    value = json.loads(result.stdout)
    if pages:
        if not isinstance(value, list) or any(
            not isinstance(page, list) for page in value
        ):
            raise ValueError("Unexpected paginated API response")
        return list(itertools.chain.from_iterable(value))
    return value


def fetch_sources():
    prefix = f"repos/{REPO}"
    since = (datetime.now(UTC) - timedelta(days=RECENT_DAYS)).isoformat()
    endpoints = {
        "issues": f"{prefix}/issues?state=all&sort=updated&direction=desc&per_page=100",
        "pulls": f"{prefix}/pulls?state=all&sort=updated&direction=desc&per_page=100",
        "comments": f"{prefix}/issues/comments?since={since}&sort=updated&direction=desc&per_page=100",
        "review_comments": f"{prefix}/pulls/comments?since={since}&sort=updated&direction=desc&per_page=100",
    }
    with ThreadPoolExecutor(max_workers=4) as pool:
        futures = {
            key: pool.submit(gh, endpoint, True) for key, endpoint in endpoints.items()
        }
        raw = {key: future.result() for key, future in futures.items()}
        raw["issues"] = [i for i in raw["issues"] if "pull_request" not in i]

        # Fetch details/files for all open PRs, and review submissions for open or recent PRs.
        def enrich(pr):
            number = pr["number"]
            reviews = []
            if pr["state"] == "open":
                detail = gh(f"{prefix}/pulls/{number}")
                if detail["state"] != "open":
                    raise GitHubError(
                        "PR changed state during collection; retry next run"
                    )
                files = gh(f"{prefix}/pulls/{number}/files?per_page=100", True)
                detail["files"] = [f["filename"] for f in files]
                detail["files_complete"] = len(files) == detail.get(
                    "changed_files", len(files)
                )
                pr = detail
            if pr["state"] == "open" or pr["updated_at"] >= since:
                reviews = gh(f"{prefix}/pulls/{number}/reviews?per_page=100", True)
                for review in reviews:
                    review["number"] = number
            return pr, reviews

        enriched = list(pool.map(enrich, raw["pulls"]))
    raw["pulls"] = [pr for pr, _ in enriched]
    raw["reviews"] = [
        r
        for _, reviews in enriched
        for r in reviews
        if r.get("submitted_at") and r["submitted_at"] >= since
    ]
    raw["main_sha"] = gh(f"{prefix}/git/ref/heads/main")["object"]["sha"]
    return raw


def references(text):
    # Bare same-repository references only; links to other repositories are not inferred.
    return sorted({int(n) for n in re.findall(r"(?<![\w/#])#(\d+)\b", text or "")})


def excerpt(text, length=420):
    text = re.sub(r"\s+", " ", text or "").strip()
    return text[:length] + ("…" if len(text) > length else "")


def normalized(source, kind):
    body = source.get("body") or ""
    merged = source.get("merged_at")
    result = {
        "number": source["number"],
        "title": source["title"],
        "kind": kind,
        "url": source["html_url"],
        "author": (source.get("user") or {}).get("login", "deleted-user"),
        "assignees": [u["login"] for u in source.get("assignees", [])],
        "labels": [label["name"] for label in source.get("labels", [])],
        "state": "merged" if merged else source["state"],
        "created_at": source.get("created_at"),
        "updated_at": source["updated_at"],
        "closed_at": source.get("closed_at"),
        "merged_at": merged,
        "summary": excerpt(body),
        "references": references(body),
        "requested_mentions": sorted(
            set(re.findall(r"(?<![\w/])@([A-Za-z0-9][A-Za-z0-9-]{0,38})\b", body))
        ),
    }
    if kind == "PR":
        mergeable = source.get("mergeable")
        result.update(
            files=source.get("files", []),
            files_complete=source.get("files_complete", True),
            mergeability="mergeable"
            if mergeable is True
            else "conflicting"
            if mergeable is False
            else "unknown",
            mergeable_state=source.get("mergeable_state", "unknown"),
            draft=source.get("draft", False),
            head=source.get("head", {}).get("ref", ""),
            base=source.get("base", {}).get("ref", ""),
            head_sha=source.get("head", {}).get("sha", ""),
        )
    return result


def build_data(raw, collected_at):
    issues = [normalized(i, "Issue") for i in raw["issues"]]
    pulls = [normalized(p, "PR") for p in raw["pulls"]]
    open_prs = [p for p in pulls if p["state"] == "open"]
    all_items = issues + pulls
    for issue in issues:
        issue["inferred_owners"] = [
            {
                "login": pr["author"],
                "basis": f"Author of referencing open PR #{pr['number']}",
                "url": pr["url"],
            }
            for pr in open_prs
            if issue["number"] in pr["references"]
        ]
    comments = []
    for key, kind in [
        ("comments", "Issue/PR comment"),
        ("review_comments", "Inline review comment"),
        ("reviews", "PR review"),
    ]:
        for c in raw[key]:
            url = c.get("html_url", "")
            number_match = re.search(r"/(?:issues|pull)/(\d+)", url)
            comments.append(
                {
                    "kind": kind,
                    "number": c.get("number")
                    or (int(number_match[1]) if number_match else None),
                    "author": (c.get("user") or {}).get("login", "deleted-user"),
                    "url": url,
                    "summary": excerpt(c.get("body") or c.get("state", "")),
                    "created_at": c.get("created_at") or c.get("submitted_at"),
                    "updated_at": c.get("updated_at") or c.get("submitted_at"),
                    "body": c.get("body") or "",
                }
            )
    comments.sort(key=lambda c: c["updated_at"] or "", reverse=True)
    dependencies = []
    sources = [
        (i.get("body") or "", i["html_url"], f"#{i['number']} description")
        for i in raw["issues"] + raw["pulls"]
        if i["state"] == "open"
    ]
    sources += [
        (c["body"], c["url"], f"{c['kind']} by {c['author']}") for c in comments
    ]
    for body, url, label in sources:
        for line in body.splitlines():
            if references(line) and re.search(
                r"\b(blocked|blocking|depends|dependenc|before|after|wait|overlap|conflict|needs|waiting)\w*\b",
                line,
                re.IGNORECASE,
            ):
                dependencies.append(
                    {
                        "kind": "Reported dependency / integration note",
                        "summary": excerpt(line, 600),
                        "url": url,
                        "source": label,
                        "references": references(line),
                    }
                )
    overlaps = []
    for left, right in itertools.combinations(open_prs, 2):
        shared = sorted(set(left["files"]) & set(right["files"]))
        if shared:
            overlaps.append(
                {"left": left["number"], "right": right["number"], "files": shared}
            )
    roadmap = []
    known_streams = {stream[0] for stream in STREAMS}
    extra_streams = sorted(
        {
            label.removeprefix("stream:")
            for i in all_items
            if i["state"] == "open"
            for label in i["labels"]
            if label.startswith("stream:") and label != "stream:"
        }
        - known_streams
    )
    streams = STREAMS + [
        (
            key,
            key.replace("-", " ").title(),
            [],
            "Review the open work recorded under this workstream label.",
            "Confirm requirements → integrate changes → record verification evidence.",
        )
        for key in extra_streams
    ]
    for key, title, anchors, goal, phases in streams:
        linked = [
            i
            for i in issues
            if i["number"] in anchors or f"stream:{key}" in i["labels"]
        ]
        linked_ids = {i["number"] for i in linked}
        prs = [
            p
            for p in pulls
            if linked_ids.intersection(p["references"])
            or f"stream:{key}" in p["labels"]
        ]
        open_gates = sorted(
            (i for i in linked if i["state"] == "open"),
            key=lambda i: (
                "blocked" not in i["labels"],
                bool(i["assignees"]),
                i["number"],
            ),
        )
        unresolved = [i["number"] for i in open_gates]
        open_pulls = [p for p in prs if p["state"] == "open"]
        state = (
            "Open issues remain"
            if unresolved
            else "Open PRs remain; verification unknown"
            if open_pulls
            else "Linked issues closed; verification unknown"
            if linked
            else "No linked issue evidence"
        )
        roadmap.append(
            {
                "id": key,
                "title": title,
                "goal": goal,
                "phases": phases,
                "state": state,
                "issues": [i["number"] for i in linked],
                "open_issues": unresolved,
                "prs": [p["number"] for p in prs],
                "open_prs": [p["number"] for p in open_pulls],
                "closed_issues": [i for i in linked if i["state"] != "open"],
                "assignees": sorted(
                    {a for i in linked if i["state"] == "open" for a in i["assignees"]}
                ),
            }
        )
    activity = [
        {
            "kind": f"{i['kind']} opened",
            "author": i["author"],
            "timestamp": i["created_at"],
            "summary": f"#{i['number']} {i['title']}",
            "url": i["url"],
        }
        for i in all_items
    ]
    activity += [
        {
            "kind": c["kind"],
            "author": c["author"],
            "timestamp": c["updated_at"],
            "summary": c["summary"],
            "url": c["url"],
        }
        for c in comments
    ]
    activity.sort(key=lambda a: a["timestamp"] or "", reverse=True)
    cutoff = (
        datetime.fromisoformat(collected_at) - timedelta(days=RECENT_DAYS)
    ).isoformat()
    recent = sorted(
        [i for i in all_items if i["state"] != "open" and i["updated_at"] >= cutoff],
        key=lambda i: i["updated_at"],
        reverse=True,
    )
    blockers = [
        i
        for i in issues
        if i["state"] == "open"
        and (
            i["number"] in [40, 36, 34, 17, 16, 21, 33, 58, 59]
            or "blocked" in i["labels"]
        )
    ]
    for c in comments:
        del c["body"]
    return {
        "repo": REPO,
        "main_sha": raw["main_sha"],
        "collected_at": collected_at,
        "issues": [i for i in issues if i["state"] == "open"],
        "pulls": open_prs,
        "recent": recent,
        "comments": comments[:100],
        "comment_count": len(comments),
        "activity": activity[:100],
        "overlaps": overlaps,
        "dependencies": dependencies[:100],
        "dependency_count": len(dependencies),
        "roadmap": roadmap,
        "blockers": blockers,
        "coverage": f"All open issues/PRs, paginated. Closed work updated within {RECENT_DAYS} days. "
        "Issue/PR and inline comments updated within that window; submitted reviews for open/recent PRs. "
        "Latest 100 comments/activity/quoted integration notes shown. Main SHA is remote only. "
        "No commit push feed, deployments, CI logs, hardware or configuration inspected.",
    }


def atomic_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, suffix=".tmp", delete=False
        ) as handle:
            temporary = Path(handle.name)
            json.dump(value, handle, ensure_ascii=False, indent=2, allow_nan=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    finally:
        if temporary and temporary.exists():
            temporary.unlink()


def collection_due(previous, attempted, min_interval):
    if min_interval <= 0:
        return True
    try:
        age = (
            datetime.fromisoformat(attempted)
            - datetime.fromisoformat(previous["last_attempt"])
        ).total_seconds()
    except (KeyError, TypeError, ValueError):
        return True
    return age < 0 or age >= min_interval


def collect(path=PUBLIC / "data.json", min_interval=0):
    import fcntl

    path.parent.mkdir(parents=True, exist_ok=True)
    with (path.parent / ".collect.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        previous = json.loads(path.read_text()) if path.exists() else {}
        attempted = now()
        if not collection_due(previous, attempted, min_interval):
            print(
                "Recent collection attempt reused; activity burst coalesced.",
                flush=True,
            )
            return True
        stage = "fetch"
        try:
            sources = fetch_sources()
            stage = "build"
            data = build_data(sources, now())
            snapshot = {
                "health": "ok",
                "last_attempt": attempted,
                "last_success": data["collected_at"],
                "error": None,
                "data": data,
            }
        except (
            OSError,
            subprocess.SubprocessError,
            RuntimeError,
            ValueError,
            KeyError,
            TypeError,
        ) as error:
            reason = (
                str(error)
                if isinstance(error, GitHubError)
                else f"{type(error).__name__} during {stage}."
            )
            snapshot = {
                "health": "error",
                "last_attempt": attempted,
                "last_success": previous.get("last_success"),
                "data": previous.get("data"),
                "error": f"Collection failed: {reason} "
                "Last good data retained; run collect again to retry.",
            }
            print(snapshot["error"], flush=True)
        atomic_json(path, snapshot)
        return snapshot["health"] == "ok"


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, snapshot_ref=None, repository=ROOT.parent, **kwargs):
        self.snapshot_ref = snapshot_ref
        self.repository = repository
        super().__init__(*args, **kwargs)

    def send_head(self):
        url = urlsplit(self.path)
        if (
            self.snapshot_ref
            and url.path in ("/", "/index.html")
            and parse_qs(url.query).get("source") != ["local"]
        ):
            self.send_response(302)
            self.send_header("Location", "/?source=local")
            self.end_headers()
            return None
        if self.snapshot_ref and url.path == "/data.json":
            try:
                result = subprocess.run(
                    ["git", "show", f"{self.snapshot_ref}:data.json"],
                    cwd=self.repository,
                    env={
                        **os.environ,
                        "GIT_NO_LAZY_FETCH": "1",
                        "GIT_ALLOW_PROTOCOL": "",
                    },
                    capture_output=True,
                    check=True,
                    timeout=10,
                )
                json.loads(result.stdout)
            except (OSError, subprocess.SubprocessError, ValueError):
                self.send_error(
                    503,
                    "Snapshot unavailable. Fetch origin dashboard-data; see site/AGENTS.md.",
                )
                return None
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(result.stdout)))
            self.end_headers()
            return io.BytesIO(result.stdout)
        return super().send_head()

    def do_GET(self):
        if urlsplit(self.path).path not in [
            "/",
            "/index.html",
            "/app.js",
            "/style.css",
            "/data.json",
        ]:
            self.send_error(404)
            return
        super().do_GET()

    def do_HEAD(self):
        if urlsplit(self.path).path not in [
            "/",
            "/index.html",
            "/app.js",
            "/style.css",
            "/data.json",
        ]:
            self.send_error(404)
            return
        super().do_HEAD()

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; script-src 'self'; style-src 'self'; "
            "connect-src 'self'; img-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'",
        )
        super().end_headers()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["collect", "serve", "local"])
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--min-interval", type=int, default=0)
    args = parser.parse_args()
    if args.command == "collect":
        success = collect(min_interval=args.min_interval)
        print(
            "Collection command completed."
            if success
            else "Collection failed or busy; see site/public/dashboard/data.json."
        )
        raise SystemExit(0 if success else 1)
    server = ThreadingHTTPServer(
        ("127.0.0.1", args.port),
        partial(
            Handler,
            directory=str(PUBLIC),
            snapshot_ref=(
                "refs/remotes/origin/dashboard-data"
                if args.command == "local"
                else None
            ),
        ),
    )
    print(
        f"Dashboard: http://127.0.0.1:{args.port}/?source=local (Ctrl-C to stop)",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
